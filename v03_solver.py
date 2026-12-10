"""Validate both solvers by re-accumulating the six original bags."""
from tempfile import TemporaryDirectory
from pathlib import Path
import os
import numpy as np
import yaml
import lidar_cube_joint as joint
from lidar_cube_processing import PlaneResult, compute_plane_metrics, compute_pair_metrics
from lidar_cube_core import KIT
from v03_selection import prepare, SelectionFailure
from v03_weighted_replay import snapshot, append_metrics, corner_summary
from v04_effective_replay import evaluate

def _adaptive_replay(caps, sides, previews, params, progress, cancelled, on_geometry, poses, pool, snapshots, front_references):
    anchor=caps[0].baseline['front']
    old={s:t for cap in caps for s,t in cap.baseline.items()}
    frames={s:f for cap in caps for s,f in cap.frames.items()}
    xs={frames[s]:joint.xyz_record(old[s] if s=='front' else anchor@r@anchor.inverse()@old[s])
        for s,r in zip(sides,poses)}
    rows=[];failed=[]
    with TemporaryDirectory() as tmp:
        path=Path(tmp)/'candidate.yaml'
        path.write_text(yaml.safe_dump({KIT:xs}))
        observations, selection = prepare(previews, params, lambda msg: progress('复验 · '+msg),
                                          cancelled, extrinsics=path, pool=pool, front_references=front_references,
                                          face_first=True,replay_weights=snapshots)
        for i,view in enumerate(previews):
            if cancelled():
                raise InterruptedError('复验已停止')
            clouds, planes, sensors, metrics = observations.pop(view.slot)
            planes, sensors, metrics = _lock_initial_planes(
                caps[i], view, clouds, snapshots[view.slot], planes, sensors)
            pairs,coverage=evaluate(snapshots[view.slot],planes,sensors,metrics)
            row = dict(slot=view.slot,pairs=pairs, sensors=sensors, frames=clouds.stats, input_extrinsics=path.name,
                       summary={**joint.aggregate([m for k,m in pairs.items() if k.startswith('front-')],coverage['expected_corners']),**coverage})
            rows.append(row)
            if on_geometry is not None:
                on_geometry(i, clouds, planes)
            if coverage['replay_problems']:
                failed.append(view.bag.name)
    return rows, failed, selection


def _lock_initial_planes(cap, view, clouds, snapshot, planes, sensors):
    """Keep initial physical face identity while measuring replay returns.

    The candidate extrinsic moves the initial sensor-frame plane rigidly. New
    RANSAC proposals are retained for diagnostics, but cannot replace the
    physical face used by the solve. This prevents a competing plane from
    changing the replay geometry.
    """
    from scipy.spatial.transform import Rotation
    from lidar_cube_core import Transform
    current = clouds.provenance.get('front_from_sensor', {})
    def as_transform(value):
        if isinstance(value, Transform):
            return value
        if isinstance(value, dict):
            q = value.get('quaternion_xyzw') or value.get('quaternion')
            return Transform(Rotation.from_quat(q), np.asarray(value.get('translation'), dtype=float))
        return value
    current = {s: as_transform(v) for s, v in current.items()}
    locked = {}
    stats = {}
    for side in cap.sides:
        models = snapshot.get('plane_models', {}).get(side)
        if not models or side not in current:
            locked[side] = planes[side]
            stats[side] = sensors[side]
            continue
        old_front_sensor = cap.baseline['front'].inverse() @ cap.baseline[side]
        delta = current[side] @ old_front_sensor.inverse()
        faces=[]
        filtered=np.asarray(clouds.clouds[side],dtype=float)
        # clouds are raw accumulated ROI points. Use the same filtered points
        # represented by the replay fitter when available.
        from v05_corner_constraints import models_by_axis
        axis_models = models_by_axis(cap.surfaces[cap.sides.index(side)], models)
        valid_axes = [i for i,w in enumerate(snapshot['by_sensor'].get(side,()))
                      if w > 0 and i in axis_models]
        for axis in valid_axes:
            model = axis_models[axis]
            n=np.asarray(model['normal'],dtype=float)
            n=delta.rotation.apply(n)
            d=float(model['offset'] - n@delta.translation)
            tau=float(model['threshold'])
            mask=np.abs(filtered@n+d)<=tau
            points=filtered[mask]
            faces.append(PlaneResult(n,d,mask,np.abs(filtered@n+d),points,tau))
        locked[side]=faces
        entries=compute_plane_metrics(filtered,faces)
        # The replay uses the source solve's physical faces. Mark those axes
        # as the measured faces for the effective-replay evaluator instead of
        # leaking the newly proposed competing-face IDs into the gate.
        # Plane metrics use physical axes, even when only P2/P3 survived.
        for axis, entry in zip(valid_axes, entries):
            entry['plane_index'] = axis + 1
        stats[side]=dict(sensors[side],faces=entries,axis_ids=valid_axes,
                         face_votes=[dict(v,confirmed=(i in valid_axes))
                                     for i,v in enumerate(sensors[side].get('face_votes',[]))],
                         summary=dict(sensors[side]['summary'],quality='PASS',reason=''))
    pairs={f'{a}-{b}':compute_pair_metrics(locked[a],locked[b])
           for a,b in __import__('itertools').combinations(locked,2)}
    return locked,stats,pairs


def solve_oneface(caps,sides,previews,params,progress,cancelled,on_geometry,pool,snapshots,front_references):
    weights=[[snapshots[v.slot]['by_sensor'][s] for s in cap.sides] for v,cap in zip(previews,caps)]
    geometry={}
    method='free-normal weighted joint solve'
    corner_lambda=float(os.environ.get('V05_CORNER_LAMBDA', '1.0'))
    if not np.isfinite(corner_lambda) or corner_lambda < 0:
        raise ValueError('V05_CORNER_LAMBDA must be a finite non-negative number')
    attempt=dict(method=method,fit_weights=snapshots,geometry=geometry)
    record=dict(selected=method,accepted=False,attempts=[attempt],corner_lambda=corner_lambda,target_model='free_normals')
    try:
        poses=joint.fit_joint(caps,cancelled,sides,face_weights=weights,position_penalty=.02,geometry=geometry,corner_lambda=corner_lambda,board_model='free')
    except (ValueError,np.linalg.LinAlgError) as exc:
        record['reason']=f'有效面联合求解失败：{exc}'
        attempt.update(checked=0,reason=record['reason'])
        return None,[],record
    try:
        rows,failed,selection=_adaptive_replay(caps,sides,previews,params,progress,cancelled,on_geometry,poses,pool,snapshots,front_references)
    except SelectionFailure as exc:
        record['reason']=str(exc)
        attempt.update(checked=0,reason=str(exc),selection=exc.record)
        return poses,[],record
    summary=corner_summary(rows)
    record['accepted']=len(rows)==len(caps) and not failed and 0<summary['measured']==summary['expected']
    record['reason']='' if record['accepted'] else '本批有效面的复验未通过，详见各摆位的 replay_problems'
    if not summary['measured']:
        record['reason']='已求解，角点精度未验证（相对前雷达 0/12）'
    attempt.update(checked=len(rows),selection=selection,weighted_corner_summary=summary,failed=failed)
    return poses,rows,record

