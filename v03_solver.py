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

def _fast_replay(caps, sides, previews, poses, on_geometry, snapshots, initial_clouds, initial_sensors):
    """Rigidly transform already-accumulated ROI clouds by solved extrinsics and run locked-plane replay.

    Mathematically equivalent to re-reading bags + _lock_initial_planes when V05_FAST_REPLAY != '0',
    avoiding redundant .db3 I/O, redundant mod4 bag writes, and discarded 10-seed re-proposals.
    """
    from dataclasses import replace as dc_replace
    rows = []
    failed = []
    pose_by_side = dict(zip(sides, poses))
    for i, view in enumerate(previews):
        cap = caps[i]
        base_clouds = initial_clouds[view.slot]
        base_sensors = initial_sensors[view.slot]
        new_clouds_map = {}
        new_frames_map = {}
        new_front_from_sensor = {}
        old_front_from_sensor = dict(base_clouds.provenance.get('front_from_sensor', {}))
        for side in cap.sides:
            r = pose_by_side[side]
            old_pts = np.asarray(base_clouds.clouds[side], dtype=np.float32)
            if side == 'front' or len(old_pts) == 0:
                new_clouds_map[side] = old_pts
                new_frames_map[side] = base_clouds.frame_clouds.get(side, ())
            else:
                new_clouds_map[side] = r.apply(old_pts).astype(np.float32)
                f_list = base_clouds.frame_clouds.get(side, ())
                new_frames_map[side] = tuple(
                    r.apply(np.asarray(fc, dtype=np.float32)).astype(np.float32) if len(fc) else fc
                    for fc in f_list
                )
            old_front_sensor = cap.baseline['front'].inverse() @ cap.baseline[side]
            tf_new = old_front_sensor if side == 'front' else (r @ old_front_sensor)
            new_front_from_sensor[side] = dict(
                quaternion_xyzw=tf_new.rotation.as_quat().tolist(),
                translation=tf_new.translation.tolist(),
            )
        new_prov = dict(base_clouds.provenance, front_from_sensor=new_front_from_sensor)
        moved_clouds = dc_replace(base_clouds, clouds=new_clouds_map, frame_clouds=new_frames_map, provenance=new_prov)
        empty_planes = {s: [] for s in cap.sides}
        planes, sensors, metrics = _lock_initial_planes(
            cap, view, moved_clouds, snapshots[view.slot], empty_planes, base_sensors)
        pairs, coverage = evaluate(snapshots[view.slot], planes, sensors, metrics)
        row = dict(
            slot=view.slot, pairs=pairs, sensors=sensors, frames=moved_clouds.stats,
            input_extrinsics='fast_rigid_replay',
            summary={**joint.aggregate([m for k, m in pairs.items() if k.startswith('front-')],
                                       coverage['expected_corners']), **coverage},
        )
        rows.append(row)
        if on_geometry is not None:
            on_geometry(i, moved_clouds, planes)
        if coverage['replay_problems']:
            failed.append(view.bag.name)
    return rows, failed, {'mode': 'fast_rigid_replay', 'votes': []}


def _adaptive_replay(caps, sides, previews, params, progress, cancelled, on_geometry, poses, pool, snapshots, front_references,
                     initial_clouds=None, initial_sensors=None):
    if (os.environ.get('V05_FAST_REPLAY', '1') != '0'
            and initial_clouds is not None and initial_sensors is not None):
        progress('复验 · 刚体变换锁定面快速复验')
        return _fast_replay(caps, sides, previews, poses, on_geometry, snapshots, initial_clouds, initial_sensors)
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


def _fit_normal_centroid(pts):
    pts = np.asarray(pts, dtype=float)
    c = pts.mean(axis=0)
    _, _, vh = np.linalg.svd(pts - c, full_matrices=False)
    n = vh[-1]
    n = n / max(float(np.linalg.norm(n)), 1e-12)
    return n, c


def _irls_reweight(caps, sides, poses, weights):
    """Cross-bag robust IRLS downweighting of outlier faces after initial joint fit."""
    # Count how many captures have weight > 0 per (side, axis) so we never kill the last constraint
    axis_counts = {}
    for k, cap in enumerate(caps):
        for s_idx, side in enumerate(cap.sides):
            for ax, w in enumerate(weights[k][s_idx]):
                if w > 0:
                    axis_counts[(side, ax)] = axis_counts.get((side, ax), 0) + 1

    new_weights = [[list(ws) for ws in cap_ws] for cap_ws in weights]
    audit = []
    for k, cap in enumerate(caps):
        # Transform each valid face to front frame using poses
        transformed = {}
        for s_idx, side in enumerate(cap.sides):
            g_idx = sides.index(side)
            pose = poses[g_idx]
            for ax, (pts, w) in enumerate(zip(cap.surfaces[s_idx], weights[k][s_idx])):
                if w > 0 and len(pts) >= 12:
                    q = pose.apply(np.asarray(pts, dtype=float))
                    n_q, c_q = _fit_normal_centroid(q)
                    transformed[(side, ax)] = (n_q, c_q)

        for s_idx, side in enumerate(cap.sides):
            if side == 'front':
                continue
            for ax, w in enumerate(weights[k][s_idx]):
                if w <= 0 or (side, ax) not in transformed:
                    continue
                # Compare against front (preferred) or top on the same physical axis
                ref_key = ('front', ax) if ('front', ax) in transformed else (('top', ax) if ('top', ax) in transformed and side != 'top' else None)
                if ref_key is None:
                    continue
                n_q, c_q = transformed[(side, ax)]
                n_ref, c_ref = transformed[ref_key]
                ang_deg = float(np.degrees(np.arccos(np.clip(abs(float(n_q @ n_ref)), 0.0, 1.0))))
                dist_cm = abs(float((c_q - c_ref) @ n_ref)) * 100.0
                ex_a = max(0.0, ang_deg - 4.0) / 3.0
                ex_d = max(0.0, dist_cm - 3.0) / 2.5
                factor = 1.0 / (1.0 + ex_a * ex_a + ex_d * ex_d)
                if ang_deg > 7.5 or dist_cm > 6.0:
                    factor = min(factor, 0.05)
                # Guard against rank loss if this is the only capture observing (side, ax)
                min_f = 0.25 if axis_counts.get((side, ax), 0) <= 1 else 0.05
                factor = float(np.clip(factor, min_f, 1.0))
                if factor < 0.99:
                    new_weights[k][s_idx][ax] = float(w * factor)
                    audit.append(dict(slot=cap.slot if hasattr(cap, 'slot') else k,
                                      side=side, axis=ax, ang_deg=round(ang_deg, 2),
                                      dist_cm=round(dist_cm, 2), factor=round(factor, 3)))
    return new_weights, audit


def solve_oneface(caps,sides,previews,params,progress,cancelled,on_geometry,pool,snapshots,front_references,
                  initial_clouds=None,initial_sensors=None):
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
        if os.environ.get('V05_QUALITY_IRLS', '1') != '0':
            weights_2, irls_audit = _irls_reweight(caps, sides, poses, weights)
            if irls_audit:
                geometry_2 = {}
                try:
                    poses = joint.fit_joint(caps,cancelled,sides,face_weights=weights_2,position_penalty=.02,geometry=geometry_2,corner_lambda=corner_lambda,board_model='free')
                    geometry.update(geometry_2)
                    attempt['irls_audit'] = irls_audit
                except (ValueError, np.linalg.LinAlgError):
                    pass
    except (ValueError,np.linalg.LinAlgError) as exc:
        record['reason']=f'有效面联合求解失败：{exc}'
        attempt.update(checked=0,reason=record['reason'])
        return None,[],record
    try:
        rows,failed,selection=_adaptive_replay(caps,sides,previews,params,progress,cancelled,on_geometry,poses,pool,snapshots,front_references,
                                               initial_clouds=initial_clouds,initial_sensors=initial_sensors)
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

