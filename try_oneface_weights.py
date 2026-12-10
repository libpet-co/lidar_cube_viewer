#!/usr/bin/env python3
"""Optional per-face identity, uncertainty-weighted solve and fresh six-bag verification."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
import json
import multiprocessing as mp
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import numpy as np
import yaml
from scipy.spatial import cKDTree
from lidar_cube_core import Bag,KIT,MAPPING_SIDES,lookup,static_edges
from lidar_cube_joint import Capture,correspondence,face_weight,fit_joint,qualify_pair,xyz_record
from lidar_cube_processing import FilterConfig,filter_points
from v02_batch import SLOTS,sides_for,valid_bounds,placement_workers
from v03_planes import support_width
from v03_selection import init_worker,prepare,SelectionFailure
from v03_weighted_replay import append_metrics,corner_summary
from experimental_oneface.votes import face_votes
from experimental_oneface.channel import analyze,fetch,beam_check,plane


def write(path, data):
    path.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')


def inputs(source, data):
    report=json.loads((source/'validation.json').read_text(encoding='utf-8'))
    cases=report['cases']
    if (report.get('version')!='V03' or 'selection' not in report or
            [c['slot'] for c in cases]!=list(SLOTS) or len(report['initial'])!=len(cases)):
        raise ValueError('需要含六个完整初始三面观测的 V03 报告')
    views=[]
    for c in cases:
        name=c['bag']
        if Path(name).name!=name or name in ('','.','..'):
            raise ValueError(f"无效包名 {name!r}")
        bag=data/name
        if not bag.is_dir():raise FileNotFoundError(f'缺少原包 {bag}')
        views.append(SimpleNamespace(slot=c['slot'],bag=bag,bounds=valid_bounds(c['bounds'])))
    if len({v.bag.resolve() for v in views})!=6:raise ValueError('六个摆位需要六个不同包')
    return report,views


def reconstruct(report, views, pool):
    context={}
    def save(slot,side,seeds,items):
        context[slot,side]={seed:dict(normals=t.normals,c=t.corner) for seed,t in zip(seeds,items)}
    observations,record=prepare(views,report['params'],print,lambda:False,pool=pool,on_votes=save)
    if record['confirmed_seeds']!=report['selection']['confirmed_seeds']:
        raise ValueError('重建的种子与原报告不同，请检查原包、ROI 和软件版本')
    params=report['params']
    fc=FilterConfig(params['analysis_voxel'],params['filter_min_neighbors'],params['filter_radius'])
    snap={};caps=[];info=[];original_total=0.;raw_total=0.;rejected=[]
    known={}
    for v,row in zip(views,report['initial']):
        clouds,planes,sensors,pairs=observations.pop(v.slot)
        sides=sides_for(v.slot)
        if v.slot!=row['slot']:raise ValueError('原报告的初始行摆位不匹配')
        frames=clouds.provenance['sensor_frames']
        edges=static_edges(Bag(v.bag));old={s:lookup(edges,KIT,frames[s]) for s in sides}
        for s,p in old.items():
            if s in known:
                f,b=known[s];gap=b.inverse()@p
                if f!=frames[s] or np.linalg.norm(gap.translation)>1e-6 or gap.rotation.magnitude()>1e-6:
                    raise ValueError(f'{v.slot} 的 {s} 安装基准不同')
            known[s]=frames[s],p
        order={s:([0,1,2] if s=='front' else correspondence(dict(pairs=pairs),'front',s)) for s in sides}
        cross=correspondence(dict(pairs=pairs),*sides[1:])
        if [cross[j] for j in order[sides[1]]]!=order[sides[2]]:raise ValueError(f'{v.slot} 对应不闭合')
        surfaces=[[planes[s][j].points for j in order[s]] for s in sides]
        ns=[x['normal'] for x in row['sensors']['front']['faces']]
        cap=Capture(v.bag,None,'',None,sides,frames,old,surfaces,dict(front_normals=ns))
        caps.append(cap)
        slot=dict(front_normals=ns,by_sensor={},faces={});snap[v.slot]=slot
        for s,patches in zip(sides,surfaces):
            print(f'{v.slot} · {s} · 单面身份及通道诊断',flush=True)
            saved=row['sensors'][s]['faces']; ref=sensors[s]['faces']
            if len(saved)!=3 or any(a['inlier_count']!=b['inlier_count'] or
                    not np.allclose([*a['normal'],a['offset_m']],[*b['normal'],b['offset_m']],atol=1e-9,rtol=0)
                    for a,b in zip(saved,ref)):
                raise ValueError(f'{v.slot}/{s} 重建三面与源报告不一致')
            ordered=[saved[i] for i in order[s]]
            from v04_weights import measure
            sw,details,vi,bad,old_sum,new_sum=measure(v,s,ordered,patches,fc,context,old,clouds)
            info.extend(vi);rejected.extend(bad);original_total+=old_sum;raw_total+=new_sum
            slot['by_sensor'][s]=sw;slot['faces'][s]=details
    scale=original_total/raw_total if raw_total else 0.
    weights=[]
    for v,cap in zip(views,caps):
        group=[]
        for s in cap.sides:
            values=snap[v.slot]['by_sensor'][s]
            for k,entry in enumerate(snap[v.slot]['faces'][s]):
                values[k]*=scale;entry['weight']=values[k]
            group.append(values)
        weights.append(group)
    return caps,weights,snap,info,dict(all_faces_confirmed=not rejected,used_faces=54-len(rejected),rejected=rejected,scale=scale,sigma0_mm=10)


def execute(source,data,stage,pool):
    r,views=inputs(source,data)
    caps,weights,snap,votes,identity=reconstruct(r,views,pool)
    write(stage/'weights.json',snap);write(stage/'face_votes.json',votes);write(stage/'identity.json',identity)
    geometry={}
    try:
        poses=fit_joint(caps,lambda:False,MAPPING_SIDES,support_weighting=True,position_penalty=.02,face_weights=weights,geometry=geometry)
    except (ValueError,np.linalg.LinAlgError) as exc:
        return dict(accepted=False,stage='有效面联合求解',reason=str(exc),geometry=geometry)
    finally:
        write(stage/'geometry.json',geometry)
    anchor=caps[0].baseline['front'];old={s:t for cap in caps for s,t in cap.baseline.items()}
    frames={s:f for cap in caps for s,f in cap.frames.items()}
    result={KIT:{frames[s]:xyz_record(old[s] if s=='front' else anchor@t@anchor.inverse()@old[s])
                 for s,t in zip(MAPPING_SIDES,poses)}}
    path=stage/'candidate.yaml';path.write_text(yaml.safe_dump(result),encoding='utf-8')
    obs,selection=prepare(views,r['params'],print,lambda:False,extrinsics=path,pool=pool)
    rows=[]
    for slot,(_,planes,stats,metrics) in obs.items():
        pairs={k:qualify_pair(v,k.split('-'),stats) for k,v in metrics.items()}
        append_metrics(snap[slot],planes,pairs)
        rows.append(dict(slot=slot,pairs=pairs,sensors=stats))
    checked=corner_summary(rows)
    ok=(checked['measured']==18 and checked['raw_measured']==18 and
        all(v['quality'] in ('PASS','WARNING') and v.get('matched_planes')==3 for row in rows for v in row['pairs'].values()))
    if ok:path.rename(stage/'suggested_extrinsics.yaml')
    return dict(accepted=ok,stage='同权重复验',reason='' if ok else '六包原始评级或同权重面映射未通过',
                weighted=checked,selection=selection,validation=rows)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('report',type=Path,help='V03 结果目录（含 validation.json）')
    ap.add_argument('--data',type=Path,help='六个原包所在目录，默认取报告的上一级')
    ap.add_argument('--output',type=Path,help='新实验结果的父目录，默认取数据目录')
    ap.add_argument('--workers',type=int,default=4)
    args=ap.parse_args();source=args.report.resolve()
    data=(args.data or source.parent).resolve();out=(args.output or data).resolve()
    if args.workers<1:ap.error('--workers 至少为 1')
    out.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=out) as tmp:
        stage=Path(tmp)/'result';stage.mkdir()
        ctx=mp.get_context('spawn');stop=ctx.Event()
        with ProcessPoolExecutor(min(args.workers,placement_workers(6)),mp_context=ctx,initializer=init_worker,initargs=(stop,)) as pool:
            try:result=execute(source,data,stage,pool)
            except SelectionFailure as exc:
                result=dict(accepted=False,stage='选面',reason=str(exc),selection=exc.record)
            except (OSError,KeyError,ValueError,np.linalg.LinAlgError) as exc:
                result=dict(accepted=False,stage='输入或计算',reason=str(exc))
            finally:stop.set()
        write(stage/'validation.json',dict(source_report=str(source),data_directory=str(data),method='oneface_context_v1',
              local_validation='通过' if result['accepted'] else '失败',cross_validation='待同机独立采集验收',**result))
        directory=out/('oneface_trial_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        stage.rename(directory)
    print(f"{'通过' if result['accepted'] else '未交付'}  {result['reason']}  {directory}",flush=True)
    return 0 if result['accepted'] else 2
if __name__=='__main__':raise SystemExit(main())
