#!/usr/bin/env python3
"""Fit independently per acquisition, exchange YAMLs, and check all three per-device limits."""
import argparse
from datetime import datetime
from itertools import combinations
import json
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from try_corner_refinement import candidate, tier
from lidar_cube_core import KIT
from lidar_cube_joint import qualify_pair
from v02_batch import placement_workers,SLOTS
from v03_selection import prepare,SelectionFailure,init_worker
from v03_weighted_replay import append_metrics, corner_summary
from v04_effective_replay import evaluate
from v04_front_metrics import summarize


def selected_weights(report):
    solver=report.get('solver',{})
    selected=solver.get('selected')
    return next((a.get('fit_weights') for a in reversed(solver.get('attempts',[]))
                 if a.get('method')==selected and a.get('fit_weights')),None)

def score(rows):
    rank,cm=tier(rows)
    pairs=[p for r in rows for p in r['pairs'].values()]
    observed=[p for p in pairs if p.get('matched_planes')==3 and p.get('corner_distance_m') is not None]
    out=dict(passed=rank<3,measured=len(observed),
                cm=float(np.mean([100*p['corner_distance_m'] for p in observed])) if len(observed)==18 else None,
                problems=[(row['slot'],k,p.get('reason') or p.get('failure_detail') or p['quality'])
                          for row in rows for k,p in row['pairs'].items() if p['quality'] not in ('PASS','WARNING') or p.get('matched_planes')!=3])
    if pairs and all('solve_weighted' in p for p in pairs):
        out['weighted_corner_summary']=corner_summary(rows)
        out['weighted_pairs']={r['slot']:{k:p['solve_weighted'] for k,p in r['pairs'].items()} for r in rows}
    if pairs and all('expected_faces' in p for p in pairs):
        problems=[(r['slot'],msg) for r in rows for msg in r['summary']['replay_problems']]
        coverage=out['weighted_corner_summary']
        front=summarize(rows)
        total=front['total']
        out.update(passed=len(rows)==6 and len(pairs)==18 and not problems and 0<total['measured']==total['expected'],
                   cm=total['corner_cm'],measured=total['measured'],front_reference=front,problems=problems)
    return out

def replay(views,params,path,pool,snapshots=None):
    effective=bool(snapshots and all(w.get('axis_order') for w in snapshots.values()))
    try:obs,_=prepare(views,params,lambda _:None,lambda:False,extrinsics=path,pool=pool,face_first=effective,
                      replay_weights=snapshots if effective else None)
    except SelectionFailure as exc:return dict(passed=False,measured=0,cm=None,problems=[str(exc)])
    rows=[]
    for slot,(_,planes,sensors,metrics) in obs.items():
        if effective:
            pairs,summary=evaluate(snapshots[slot],planes,sensors,metrics)
            rows.append(dict(slot=slot,pairs=pairs,summary=summary))
            continue
        pairs={k:qualify_pair(m,k.split('-'),sensors) for k,m in metrics.items()}
        if snapshots is not None:
            if slot in snapshots:
                append_metrics(snapshots[slot],planes,pairs,sensors)
            else:
                for p in pairs.values():p['solve_weighted']=dict(available=False,reason='来源报告缺少该摆位的权重快照')
        rows.append(dict(slot=slot,pairs=pairs))
    return score(rows)

def check(method,refs,views,paths,pool,source_weights=None):
    own={};other={};pos=[];angles=[]
    for name,ref in refs.items():
        if method=='oneface':
            own[name]=score([dict(row,slot=view.slot) for row,view in zip(ref.get('validation',[]),views[name])])
            own[name]['passed'] &= bool(ref['accepted'] and paths[name].is_file())
            own[name]['reason']=ref.get('reason','')
        elif method=='original':
            own[name]=score([dict(slot=c['slot'],pairs=row['pairs']) for c,row in zip(ref['cases'],ref['validation'])])
            own[name]['passed'] &= bool(ref['solver']['accepted'] and paths[name].is_file())
        else:
            own[name]=replay(views[name],ref['params'],paths[name],pool)
    accepted=[s for s in refs if own[s]['passed']]
    for s in accepted:
        for d in refs:
            if d!=s:
                print(f'{method} · {s} → {d}',flush=True)
                snapshots=source_weights[s] if method=='oneface' else selected_weights(refs[s]) if method=='original' else None
                row=replay(views[d],refs[d]['params'],paths[s],pool,snapshots)
                row['weight_source']=s
                coverage=row.get('weighted_corner_summary',{})
                if method=='oneface' and row['passed'] and coverage.get('measured')!=coverage.get('expected',18):
                    row['passed']=False
                    row['problems'].append('同权重面映射不完整')
                if snapshots is None:
                    row['weight_note']='来源旧报告未记录求解权重' if method=='original' else '稳健角点配准没有固定面权重'
                other[s+' → '+d]=row
    for a,b in combinations(accepted,2):
        x,y=[yaml.safe_load(paths[n].read_text())[KIT] for n in (a,b)]
        for radar in x:
            p,q=x[radar],y[radar]
            pos.append(100*np.linalg.norm([p[k]-q[k] for k in 'xyz']))
            r,t=[Rotation.from_euler('xyz',[v[k] for k in ('roll','pitch','yaw')]) for v in (p,q)]
            angles.append(np.rad2deg((r.inv()*t).magnitude()))
    measured=[r['cm'] for r in other.values() if r['cm'] is not None]
    cm=float(np.mean(measured)) if measured else None
    p,ang=(float(max(pos)),float(max(angles))) if pos else (None,None)
    sensor_coverage=all(g['measured'] for r in (*own.values(),*other.values())
                        for g in r.get('front_reference',{}).get('by_sensor',{}).values())
    complete=len(accepted)==len(refs) and len(measured)==len(other) and sensor_coverage and all(r['passed'] for r in other.values())
    grade='未通过完整复验' if not complete else ('理想' if cm<=2 and p<=2 and ang<=1 else '放宽' if cm<=3 and p<=3 and ang<=1.5 else '超目标')
    sums=[s for r in other.values() for s in [r.get('weighted_corner_summary',{})]
          if s.get('measured') and s['measured']==s['expected']]
    expected=len(refs)*(len(refs)-1)
    weighted_cross=dict(complete_directions=len(sums),expected_directions=expected,
                        derived_corner_cm=float(np.mean([s['derived_corner_cm'] for s in sums])) if len(sums)==expected else None)
    return dict(grade=grade,cm=cm,max_position_cm=p,max_angle_deg=ang,local=own,cross=other,weighted_cross=weighted_cross)

def main():
    parser=argparse.ArgumentParser(description='同一设备多次标定的自动验收；输入各次独立采集的 V03 六包报告。')
    parser.add_argument('reports',type=Path,nargs='+')
    parser.add_argument('--output',type=Path,help='输出父目录，默认在第一份报告所属的设备数据目录')
    args=parser.parse_args()
    sources=[p.resolve() for p in args.reports]
    reports=[json.loads((p/'validation.json').read_text()) for p in sources]
    native=all(r.get('method')=='v04_oneface' for r in reports)
    if not native and any(r.get('method')=='v04_oneface' for r in reports):parser.error('请提供同一设备的 V04 报告')
    oneface=native or all(r.get('method')=='oneface_context_v1' for r in reports)
    if not oneface and any(r.get('method')=='oneface_context_v1' for r in reports):parser.error('请统一使用逐面结果或原 V03 报告')
    originals=[Path(r['source_report']) for r in reports] if oneface and not native else sources
    data_dirs=[Path(r.get('data_directory',p.parent)).resolve() for r,p in zip(reports,originals)]
    if len(sources)<2 or len(set(data_dirs))!=len(sources):
        parser.error('至少需要同一安装的两个不同采集目录，每个目录提供一份报告。')
    names=[p.name for p in data_dirs]
    if len(set(names))!=len(names):parser.error('采集目录名称需可区分。')
    parent=(args.output or sources[0].parent).resolve();parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=parent) as tmp:
        stage=Path(tmp)/'result';stage.mkdir(); refs={};views={};paths={'oneface':{}} if oneface else {'original':{},'mount_ridge':{}}
        snapshots={}
        front_ref=None
        for n,p,orig,data_dir,report in zip(names,sources,originals,data_dirs,reports):
            r=json.loads((orig/'validation.json').read_text()) if oneface else report
            if r.get('validation_method')!='adaptive_ten_seed' or [c['slot'] for c in r['cases']]!=list(SLOTS) or len(r['initial'])!=6:
                raise ValueError(f'{p} 不是完整的 V03 自适应初始选面报告')
            if oneface:
                from types import SimpleNamespace
                from v02_batch import valid_bounds
                if native:
                    if any(Path(c['bag']).name!=c['bag'] or c['bag'] in ('','.','..') for c in r['cases']):raise ValueError('无效原包路径')
                    views[n]=[SimpleNamespace(slot=c['slot'],bag=data_dir/c['bag'],bounds=valid_bounds(c['bounds'])) for c in r['cases']]
                else:
                    from try_oneface_weights import inputs
                    _,views[n]=inputs(orig,data_dir)
                refs[n]=dict(report,params=r['params'])
                paths['oneface'][n]=p/'suggested_extrinsics.yaml'
                if report['accepted']:
                    snapshots[n]=json.loads((p/'weights.json').read_text())
            else:
                y,views[n]=candidate(r,data_dir)
                refs[n]=r
            front_frame=r['scene_sources'][SLOTS[0]]['frames']['front']
            if oneface:
                from lidar_cube_core import Bag,static_edges,lookup
                from lidar_cube_joint import xyz_record
                f=xyz_record(lookup(static_edges(Bag(views[n][0].bag)),KIT,front_frame))
            else:f=y[KIT][front_frame]
            fpose=(front_frame,np.array([f[k] for k in 'xyz']),Rotation.from_euler('xyz',[f[k] for k in ('roll','pitch','yaw')]))
            if front_ref is not None and (front_ref[0]!=fpose[0] or np.linalg.norm(front_ref[1]-fpose[1])>1e-6
                    or (front_ref[2].inv()*fpose[2]).magnitude()>1e-6):
                raise ValueError('报告中锁定的前雷达基准不同，无法按同一安装比较。')
            front_ref=fpose
            if oneface:continue
            paths['original'][n]=p/'suggested_extrinsics.yaml'
            directory=stage/'candidates'/n;directory.mkdir(parents=True)
            paths['mount_ridge'][n]=directory/'corner.yaml';paths['mount_ridge'][n].write_text(yaml.safe_dump(y))
        ctx=mp.get_context('spawn');stop=ctx.Event()
        with ProcessPoolExecutor(max(1,placement_workers(6)),mp_context=ctx,initializer=init_worker,initargs=(stop,)) as pool:
            try:results={m:check(m,refs,views,pp,pool,snapshots) for m,pp in paths.items()}
            finally:stop.set()
        qualifying=[m for m,r in results.items() if r['grade'] in ('理想','放宽')]
        def priority(m):
            r=results[m]
            return (r['grade']!='理想',max(r['cm']/3,r['max_position_cm']/3,r['max_angle_deg']/1.5),r['cm'])
        selected=min(qualifying,key=priority) if qualifying else None
        if selected is not None:
            deliver=stage/'qualified';deliver.mkdir()
            for n,src in paths[selected].items():shutil.copyfile(src,deliver/(n+'.yaml'))
        (stage/'comparison.json').write_text(json.dumps(dict(sources=list(map(str,sources)),selected=selected,results=results),
                                                        ensure_ascii=False,indent=2,allow_nan=False))
        out=parent/('repeat_check_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));stage.rename(out)
    for m,r in results.items():print(m,r['grade'],r['cm'],r['max_position_cm'],r['max_angle_deg'])
    print('选用', selected, out)
if __name__=='__main__':main()
