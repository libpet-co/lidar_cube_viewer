#!/usr/bin/env python3
"""Optional source-only corner refinement following a V03 adaptive calibration."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
from itertools import combinations
import json
import multiprocessing as mp
import os
from pathlib import Path
import shutil
import tempfile
from types import SimpleNamespace

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from lidar_cube_core import Bag, KIT, MAPPING_SIDES, Transform, lookup, static_edges
from lidar_cube_joint import qualify_pair, xyz_record
from v02_batch import SLOTS, placement_workers, sides_for, valid_bounds
from v03_selection import init_worker, prepare, SelectionFailure


def candidate(report, directory):
    """Estimate a front-locked correction from the selected corners of this capture only."""
    left, right, first, second = [], [], [], []
    old, frames, views = {}, {}, []
    for case, row in zip(report['cases'], report['initial']):
        slot = case['slot']
        if Path(case['bag']).name != case['bag'] or case['bag'] in ('.','..',''):
            raise ValueError(f'{slot} 的包名无效')
        bag = directory / case['bag']
        views.append(SimpleNamespace(slot=slot, bag=bag, bounds=valid_bounds(case['bounds'])))
        edges = static_edges(Bag(bag))
        corners = {}
        for side in sides_for(slot):
            frame = report['scene_sources'][slot]['frames'][side]
            pose = lookup(edges, KIT, frame)
            if side in old:
                difference = old[side].inverse() @ pose
                if frames[side]!=frame or np.linalg.norm(difference.translation)>1e-6 or difference.rotation.magnitude()>1e-6:
                    raise ValueError(f'{slot} 的 {side} 安装基准与本次其他摆位不一致')
            old[side], frames[side] = pose, frame
            faces = row['sensors'][side]['faces']
            if len(faces)!=3 or row['sensors'][side]['summary']['quality']=='FAIL':
                raise ValueError(f'{slot} 的 {side} 缺少合格的三面')
            corners[side] = np.linalg.solve([f['normal'] for f in faces], [-f['offset_m'] for f in faces])
        for a,b in combinations(corners,2):
            left.append(corners[a]); right.append(corners[b])
            first.append(MAPPING_SIDES.index(a)); second.append(MAPPING_SIDES.index(b))
    anchor = old['front']
    origins = np.array([(anchor.inverse() @ old[s]).translation for s in MAPPING_SIDES])
    ia, ib = np.array(first), np.array(second)
    ca, cb = np.array(left)-origins[ia], np.array(right)-origins[ib]

    def residual(x):
        x=np.vstack([np.zeros(6),x.reshape(-1,6)])
        rot=Rotation.from_rotvec(x[:,:3]).as_matrix()
        d=(np.einsum('nij,nj->ni',rot[ia],ca)+origins[ia]+x[ia,3:]
           -(np.einsum('nij,nj->ni',rot[ib],cb)+origins[ib]+x[ib,3:]))
        size=np.linalg.norm(d,axis=1)/.035
        scale=np.ones(len(size))
        outside=size>1
        scale[outside]=np.sqrt(2*size[outside]-1)/size[outside]
        return np.r_[(d*scale[:,None]).ravel(),(1.5*x[1:,3:]).ravel(),(.8*x[1:,:3]).ravel()]

    solution=least_squares(residual,np.zeros(18))
    if not solution.success:
        raise ValueError(solution.message)
    mounts={frames['front']:xyz_record(anchor)}
    for side,origin,dx in zip(MAPPING_SIDES[1:],origins[1:],solution.x.reshape(-1,6)):
        rot=Rotation.from_rotvec(dx[:3])
        correction=Transform(rot,origin+dx[3:]-rot.apply(origin))
        mounts[frames[side]]=xyz_record(anchor@correction@anchor.inverse()@old[side])
    return {KIT:mounts}, views


def tier(rows):
    pairs=[m for row in rows for m in row['pairs'].values()]
    valid=(len(rows)==6 and all(len(row['pairs'])==3 for row in rows)
           and all(m['quality'] in ('PASS','WARNING') and m.get('matched_planes')==3
                   and m.get('corner_distance_m') is not None for m in pairs))
    if not valid:return 3,None
    cm=float(np.mean([m['corner_distance_m'] for m in pairs])*100)
    return (0 if cm<=2 else 1 if cm<=3 else 2),cm


def main():
    ap=argparse.ArgumentParser(description='六包角点配准实验。只有本批复验通过且跨入更好的角点档位才采用候选。')
    ap.add_argument('report',type=Path,help='现有 V03 自适应六包报告目录')
    ap.add_argument('--output',type=Path,help='结果父目录；默认保存在设备数据目录')
    args=ap.parse_args(); source=args.report.resolve()
    report=json.loads((source/'validation.json').read_text())
    if (report.get('validation_method')!='adaptive_ten_seed' or [c['slot'] for c in report['cases']]!=list(SLOTS)
            or len(report['initial'])!=6):
        raise ValueError('需要含六个初始观测的 V03 自适应复验报告')
    baseline,old_cm=tier(report['validation'])
    if not report['solver']['accepted'] or not (source/'suggested_extrinsics.yaml').is_file():
        baseline,old_cm=3,None
    y,views=candidate(report,source.parent)
    parent=(args.output or source.parent).resolve();parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=parent) as temp:
        stage=Path(temp)/'result';stage.mkdir();path=stage/'candidate.yaml'
        path.write_text(yaml.safe_dump(y)); rows=[]; reason=''; selection={}
        try:
            ctx=mp.get_context('spawn');stop=ctx.Event()
            with ProcessPoolExecutor(max(1,placement_workers(6)),mp_context=ctx,initializer=init_worker,initargs=(stop,)) as pool:
                try:obs,selection=prepare(views,report['params'],print,lambda:False,extrinsics=path,pool=pool)
                finally:stop.set()
            for slot,(_,_,sensors,metrics) in obs.items():
                pairs={k:qualify_pair(v,k.split('-'),sensors) for k,v in metrics.items()}
                rows.append(dict(slot=slot,pairs=pairs,sensors=sensors))
        except SelectionFailure as exc:
            reason=str(exc); selection=exc.record
        rank,cm=tier(rows)
        selected='稳健角点配准' if rank<min(2,baseline) else '原版' if baseline<3 else '无合格交付'
        if selected!='无合格交付':
            shutil.copyfile(path if selected=='稳健角点配准' else source/'suggested_extrinsics.yaml',stage/'selected_extrinsics.yaml')
        (stage/'comparison.json').write_text(json.dumps(dict(source=str(source),baseline_cm=old_cm,
            candidate_cm=cm,selected=selected,reason=reason,selection=selection,rows=rows),
            ensure_ascii=False,allow_nan=False,indent=2))
        out=parent/('corner_trial_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        stage.rename(out)
    print(f'{selected}；本批角点（cm） {old_cm} → {cm}；{out}')
if __name__=='__main__':main()
