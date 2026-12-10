"""Deterministic 2D orthogonal cross-section L-shape + 2-iter ortho3 selector.

Activated via V05_SELECTOR=ortho2d. Avoids local-PCA normal estimation (which
collapses on sparse 4-6 scanline side-radar faces) by:
  1. Extracting an initial orthogonal 3-axis frame from clean `top` (fallback `front`)
     via a single deterministic trihedral hypothesis (seed=0).
  2. For each sensor, running 2 self-iterations of:
       - Top-face peeling along vertical axis e2;
       - 2D cross-section (u0, u1) L-shape mode finding & 4 cm edge stripping
         with +-3.5 cm symmetric band;
       - Per-face SVD + forced orthogonal refinement (`refine_ortho_trihedral`).
  3. Computing deterministic 85% subsample `u_seed_mm` for downstream weighting.
"""
from concurrent.futures import FIRST_COMPLETED, wait
from concurrent.futures.process import BrokenProcessPool
from dataclasses import replace
from itertools import combinations
import os

import numpy as np

import lidar_cube_processing as proc
from lidar_cube_core import AccumulationRequest, accumulate
from lidar_cube_joint import face_weight
from experimental_oneface.votes import anchors
from v03_consensus import hypotheses
from v03_guidance import annotate_faces
from v03_planes import support_width
import v03_selection as legacy
from v04_face_selection import _plane_stability, front_target
from v05_advanced_filter import refine_ortho_trihedral


def _peak_1d(vals, bin_w=0.01, win_half=0.025, ref_val=None, search_half=0.18):
    """Deterministic kernel-smoothed 1D histogram mode, optionally anchored near ref_val."""
    vals = np.asarray(vals, dtype=np.float64)
    if ref_val is not None:
        in_win = vals[np.abs(vals - float(ref_val)) <= search_half]
        if len(in_win) >= 15:
            vals = in_win
    if len(vals) < 10:
        return float(np.median(vals)) if len(vals) else (float(ref_val) if ref_val is not None else 0.0)
    lo, hi = float(vals.min()), float(vals.max())
    if hi - lo < 1e-4:
        return 0.5 * (lo + hi)
    grid = np.arange(lo, hi + bin_w, bin_w)
    diffs = np.abs(vals[:, None] - grid[None, :])
    weights = np.maximum(0.0, 1.0 - (diffs / max(win_half, 1e-4)) ** 2)
    scores = weights.sum(axis=0)
    idx = int(np.argmax(scores))
    center = float(grid[idx])
    near = vals[np.abs(vals - center) <= win_half]
    return float(np.median(near)) if len(near) >= 5 else center


def _fit_svd_plane(pts, all_pts, thresh=0.02):
    pts = np.asarray(pts, dtype=np.float64)
    f = proc.fit_plane(pts, float(thresh))
    all_res = np.abs(all_pts @ f.normal + f.offset)
    return replace(f, points=pts, inlier_mask=all_res <= float(thresh))


def _orthonormal_frame_from_faces(faces):
    """Order 3 plane normals so axis 2 is vertical-most (z > 0), right-handed, and return centroid projections."""
    ns = [np.asarray(f.normal, dtype=np.float64) for f in faces]
    iz = int(np.argmax([abs(n[2]) for n in ns]))
    sign2 = 1.0 if ns[iz][2] >= 0 else -1.0
    e2 = ns[iz] * sign2
    e2 /= max(float(np.linalg.norm(e2)), 1e-12)
    others = [i for i in range(3) if i != iz]
    e0_raw = ns[others[0]]
    e0 = e0_raw - float(e0_raw @ e2) * e2
    e0 /= max(float(np.linalg.norm(e0)), 1e-12)
    e1 = np.cross(e2, e0)
    e1 /= max(float(np.linalg.norm(e1)), 1e-12)
    if float(e1 @ ns[others[1]]) < 0:
        e1 = -e1
    axes = np.vstack((e0, e1, e2))
    ordered_idx = [others[0], others[1], iz]
    ref_pos = []
    for k, fi in enumerate(ordered_idx):
        pts = getattr(faces[fi], 'points', None)
        if pts is not None and len(pts) > 0:
            ref_pos.append(float(np.mean(pts, axis=0) @ axes[k]))
        else:
            ref_pos.append(None)
    if any(x is None for x in ref_pos):
        return axes, None
    return axes, np.array(ref_pos, dtype=np.float64)


def _discover_initial_axes(filtered, voxel, fixed_front=None):
    """Get initial 3 orthogonal axes & reference plane positions without local PCA."""
    if fixed_front is not None and len(fixed_front) >= 5 and fixed_front[2] is not None and fixed_front[4] is not None:
        axes = np.asarray(fixed_front[2], dtype=np.float64)
        f_items = fixed_front[4]
        if all(p is not None and p.points is not None and len(p.points) > 0 for p, _ in f_items):
            ref_pos = np.array([float(np.mean(p.points, axis=0) @ axes[k]) for k, (p, _) in enumerate(f_items)], dtype=np.float64)
            return axes, ref_pos
        return axes, None
    # Prefer top (16-line clean LiDAR without 96-line mod4 sawtooth)
    for side in ('top', 'front', 'left', 'right'):
        if side not in filtered or len(filtered[side]) < 60:
            continue
        opts = hypotheses(filtered[side], voxel, 0)
        valid = [h for h in opts if len(h.planes) == 3 and all(
            support_width(p.points, p.normal) >= 0.06 for p in h.planes)]
        if valid:
            best = max(valid, key=lambda h: h.score)
            return _orthonormal_frame_from_faces(best.planes)
    pts = filtered.get('front', next(iter(filtered.values())))
    _, _, vh = np.linalg.svd(pts - pts.mean(axis=0), full_matrices=False)
    axes, _ = _orthonormal_frame_from_faces([
        type('F', (), {'normal': vh[0], 'offset': 0.0})(),
        type('F', (), {'normal': vh[1], 'offset': 0.0})(),
        type('F', (), {'normal': vh[2], 'offset': 0.0})(),
    ])
    return axes, None


def _extract_sensor_ortho2d(pts, init_axes, ref_pos=None, band=0.035, edge_cut=0.04, n_iters=2):
    """2-iteration 2D cross-section L-shape extraction + forced ortho3."""
    pts = np.asarray(pts, dtype=np.float64)
    if len(pts) < 40:
        return [None, None, None], None, None

    axes = np.asarray(init_axes, dtype=np.float64).copy()
    cur_ref = None if ref_pos is None else np.asarray(ref_pos, dtype=np.float64).copy()
    last_faces = [None, None, None]
    last_pre_ortho = None

    for it in range(n_iters):
        e0, e1, e2 = axes[0], axes[1], axes[2]
        u0 = pts @ e0
        u1 = pts @ e1
        u2 = pts @ e2
        r0 = None if cur_ref is None else float(cur_ref[0])
        r1 = None if cur_ref is None else float(cur_ref[1])
        r2 = None if cur_ref is None else float(cur_ref[2])
        win = 0.18 if it == 0 else 0.08

        # Step 1: Locate top-face peak along e2 anchored near reference
        p2 = _peak_1d(u2, bin_w=0.01, win_half=0.025, ref_val=r2, search_half=win)
        # Side points strictly away from top face
        m_side = np.abs(u2 - p2) > 0.045
        if m_side.sum() < 40:
            m_side = np.abs(u2 - p2) > 0.03

        # Step 2: In 2D cross-section (u0, u1) of m_side, find L-shape arms
        if m_side.sum() >= 20:
            p0 = _peak_1d(u0[m_side], bin_w=0.01, win_half=0.025, ref_val=r0, search_half=win)
            p1 = _peak_1d(u1[m_side], bin_w=0.01, win_half=0.025, ref_val=r1, search_half=win)
        else:
            p0 = _peak_1d(u0, bin_w=0.01, win_half=0.025, ref_val=r0, search_half=win)
            p1 = _peak_1d(u1, bin_w=0.01, win_half=0.025, ref_val=r1, search_half=win)

        d0 = np.abs(u0 - p0)
        d1 = np.abs(u1 - p1)
        d2 = np.abs(u2 - p2)

        def _pick_masks(ec):
            m0 = m_side & (d0 < band) & (d1 > ec)
            m1 = m_side & (d1 < band) & (d0 > ec)
            m2 = (d2 < band) & (d0 > ec) & (d1 > ec)
            return [m0, m1, m2]

        masks = _pick_masks(edge_cut)
        relaxed = _pick_masks(0.02)
        for k in range(3):
            if masks[k].sum() < 25 and relaxed[k].sum() > masks[k].sum():
                masks[k] = relaxed[k]

        faces = []
        for k in range(3):
            if masks[k].sum() >= 15:
                faces.append(_fit_svd_plane(pts[masks[k]], pts, thresh=0.02))
            else:
                faces.append(None)

        if all(f is not None for f in faces):
            for k in range(3):
                if float(faces[k].normal @ axes[k]) < 0:
                    faces[k] = replace(faces[k], normal=-faces[k].normal, offset=-faces[k].offset)
            pre_dev = max(
                abs(90.0 - float(np.degrees(np.arccos(np.clip(abs(float(a.normal @ b.normal)), 0.0, 1.0)))))
                for a, b in combinations(faces, 2)
            )
            last_pre_ortho = pre_dev
            ortho_faces, _ = refine_ortho_trihedral(faces)
            last_faces = ortho_faces
            axes = np.vstack([f.normal for f in ortho_faces])
            cur_ref = np.array([float(np.mean(f.points, axis=0) @ f.normal) for f in ortho_faces], dtype=np.float64)
        else:
            last_faces = faces
            break

    # Trim final face points to +-2.0cm core around the converged ortho3 planes
    if all(f is not None for f in last_faces):
        trimmed = []
        for k, f in enumerate(last_faces):
            res = np.abs(f.points @ f.normal + f.offset)
            keep = res <= 0.02
            if keep.sum() >= 15:
                sub = f.points[keep]
                new_off = -float(f.normal @ np.mean(sub, axis=0))
                new_res = np.abs(sub @ f.normal + new_off)
                all_res = np.abs(pts @ f.normal + new_off)
                trimmed.append(replace(f, points=sub, offset=new_off, residuals=new_res,
                                       inlier_mask=all_res <= 0.02))
            else:
                trimmed.append(f)
        last_faces = trimmed

    return last_faces, last_pre_ortho, axes


def _subsample_u_seed_mm(face, n_trials=10, frac=0.85):
    """Deterministic 85% subsample stability estimate in mm."""
    pts = np.asarray(face.points, dtype=np.float64)
    if len(pts) < 20:
        return 12.0
    anc = anchors(pts, face.normal, face.offset)
    rng = np.random.default_rng(42)
    m = max(12, int(round(len(pts) * frac)))
    offsets = []
    for _ in range(n_trials):
        idx = rng.choice(len(pts), size=m, replace=False)
        sub = pts[idx]
        c = sub.mean(axis=0)
        _, _, vh = np.linalg.svd(sub - c, full_matrices=False)
        n = vh[-1]
        if float(n @ face.normal) < 0:
            n = -n
        d = -float(n @ c)
        offsets.append(anc @ n + d)
    arr = np.asarray(offsets, dtype=np.float64)
    return float(np.max(np.std(arr, axis=0)) * 1000.0)


def _resolve_slot_ortho2d(filtered, voxel, fixed_front=None):
    init_axes, ref_pos = _discover_initial_axes(filtered, voxel, fixed_front)
    # Reference center from front or top
    ref_pts = filtered.get('front', next(iter(filtered.values())))
    center = np.median(ref_pts, axis=0)

    by_side = {}
    for side, pts in filtered.items():
        if side == 'front' and fixed_front is not None and len(fixed_front) >= 5 and fixed_front[4] is not None:
            by_side[side] = list(fixed_front[4])
            continue
        faces, pre_dev, _ = _extract_sensor_ortho2d(pts, init_axes, ref_pos=ref_pos, band=0.035, edge_cut=0.04, n_iters=2)
        items = []
        for k in range(3):
            f = faces[k]
            if f is None or len(f.points) < 15:
                vote = dict(
                    axis=k, confirmed=False, votes=0, runnerup_votes=0,
                    u_seed_mm=None, u_ref_mm=None, reasons=['2D截面点数不足'],
                    anchors_xyz=[], original_support_weight=0.0,
                )
                items.append((None, vote))
                continue
            cov = float(support_width(f.points, f.normal))
            reasons = []
            if cov < 0.06:
                reasons.append('覆盖短边不足')
            confirmed = len(reasons) == 0
            u_seed = _subsample_u_seed_mm(f)
            anc = anchors(f.points, f.normal, f.offset)
            vote = dict(
                axis=k,
                confirmed=confirmed,
                votes=10 if confirmed else 0,
                runnerup_votes=0,
                u_seed_mm=round(u_seed, 3),
                u_ref_mm=0.0,
                reasons=reasons,
                anchors_xyz=anc.tolist(),
                original_support_weight=float(face_weight(f.points)),
                pre_ortho_right_angle_deviation_deg=float(pre_dev) if pre_dev is not None else None,
            )
            items.append((f, vote))
        by_side[side] = items
    return init_axes, center, by_side


def _worker(slot, req, fc, fixed_front=None):
    clouds = accumulate(req)
    filtered = {s: proc.filter_points(clouds.clouds[s], fc) for s in req.calibration_sides}
    axes, center, by_side = _resolve_slot_ortho2d(filtered, fc.voxel_size, fixed_front)
    return clouds, filtered, axes, center, by_side


def prepare_ortho2d(previews, params, progress, cancelled, *,
                    extrinsics=None, pool=None, front_references=None, replay_weights=None):
    fc = proc.FilterConfig(
        voxel_size=params['analysis_voxel'],
        neighbor_radius=params['filter_radius'],
        min_neighbors=params['filter_min_neighbors'],
    )
    log = dict(seeds=[0], confirmed_seeds=[0], seed_failures={}, votes=[], unscored_slots=[],
               selector='ortho2d_deterministic')
    if extrinsics is not None:
        if front_references is None:
            front_references = {}
            progress('重建本次目标采集的初始前雷达参考面')
            prepare_ortho2d(previews, params, progress, cancelled, pool=pool,
                            front_references=front_references)
        log['fixed_front_slots'] = [v.slot for v in previews]
        if replay_weights is not None:
            from v04_effective_replay import masked_references
            front_references = masked_references(front_references, replay_weights)

    requests, jobs, results = {}, {}, {}
    for index, view in enumerate(previews, 1):
        legacy.checkpoint(cancelled)
        sides = ('front', 'left' if view.slot.startswith('FLT_') else 'right', 'top')
        progress(f'{index}/6 · {view.slot} · 2D正交截面L形提面')
        req = AccumulationRequest(str(view.bag), '', view.bounds, calibration_sides=sides)
        if extrinsics is not None:
            req = replace(req, extrinsics_source='yaml', extrinsics=str(extrinsics))
        requests[view.slot] = req
        fixed = front_references[view.slot] if extrinsics is not None else None
        if pool is not None:
            try:
                jobs[pool.submit(_worker, view.slot, req, fc, fixed)] = view.slot
            except (OSError, BrokenProcessPool):
                pool = None
    while jobs:
        legacy.checkpoint(cancelled)
        done, _ = wait(jobs, timeout=0.2, return_when=FIRST_COMPLETED)
        for job in done:
            slot = jobs.pop(job)
            try:
                results[slot] = job.result()
            except BrokenProcessPool:
                continue
            progress(f'{len(results)}/6 · {slot} 提面完成')

    out = {}
    for view in previews:
        legacy.checkpoint(cancelled)
        if view.slot not in results:
            fixed = front_references[view.slot] if extrinsics is not None else None
            clouds = accumulate(requests[view.slot], cancelled=cancelled)
            filtered = {s: proc.filter_points(clouds.clouds[s], fc) for s in requests[view.slot].calibration_sides}
            axes, center, by_side = _resolve_slot_ortho2d(filtered, fc.voxel_size, fixed)
            results[view.slot] = (clouds, filtered, axes, center, by_side)

        cloud, filtered, axes, center, sides = results.pop(view.slot)
        planes, stats = {}, {}
        for s, items in sides.items():
            ids = [k for k, (p, vote) in enumerate(items) if vote['confirmed'] and p is not None]
            faces = [items[k][0] for k in ids]
            proc.count_raw_inliers(cloud.clouds[s], faces, nearest=True)
            pts = filtered[s]
            entries = proc.compute_plane_metrics(pts, faces)
            for k, entry in zip(ids, entries):
                if entry['quality'] == 'FAIL':
                    items[k][1].update(confirmed=False, reasons=['单面质量 FAIL'])
            ids = [k for k in ids if items[k][1]['confirmed'] and items[k][0] is not None]
            faces = planes[s] = [items[k][0] for k in ids]

            pre_ortho_dev = None
            saved_pre = [items[k][1].get('pre_ortho_right_angle_deviation_deg') for k in ids]
            if any(x is not None for x in saved_pre):
                pre_ortho_dev = next(x for x in saved_pre if x is not None)

            proc.count_raw_inliers(cloud.clouds[s], faces, nearest=True)
            entries = proc.compute_plane_metrics(pts, faces)
            annotate_faces(entries, faces, np.asarray(view.bounds), cloud.clouds[s], fc.voxel_size, True)
            for k, entry in zip(ids, entries):
                entry['plane_index'] = k + 1
            summary = proc.summarize_plane_fit(s, entries)
            if pre_ortho_dev is not None:
                summary['pre_ortho_right_angle_deviation_deg'] = float(pre_ortho_dev)
            votes = [vote for _, vote in items]
            for face, vote in items:
                vote['original_support_weight'] = 0.0 if face is None else face_weight(face.points)
            if len(ids) < 3:
                summary['reason'] = '；'.join(
                    f'P{k+1} ' + '、'.join(d['reasons']) for k, d in enumerate(votes) if not d['confirmed']
                ) + '。缺少实测三面交点'
            stats[s] = dict(
                summary=summary, faces=entries, axis_ids=ids, face_votes=votes,
                filtered_points=len(pts),
                plane_fit_method='ortho2d',
                plane_refinement=[],
            )
            rejected = [(k, p) for k, (p, _) in enumerate(items) if k not in ids and p is not None]
            counts = {k: (entry['raw_inlier_count'], entry['inlier_count']) for k, entry in zip(ids, entries)}
            if rejected:
                audit_faces = [replace(f) for f in faces] + [replace(p) for _, p in rejected]
                proc.count_raw_inliers(cloud.clouds[s], audit_faces)
                for (k, p), copy in zip(rejected, audit_faces[len(faces):]):
                    counts[k] = (copy.raw_inlier_count, len(p.points))
            stats[s]['display_counts'] = [
                dict(plane_index=k + 1, valid=k in ids,
                     raw_inlier_count=counts.get(k, (None, None))[0],
                     inlier_count=counts.get(k, (None, None))[1])
                for k in range(3)
            ]
            if s == 'front' and axes is not None:
                stats[s]['reference_axes'] = axes.tolist()
            log['votes'].append(dict(slot=view.slot, sensor=s,
                                     strongest=min(d['votes'] for d in votes), faces=votes))

        if extrinsics is None and front_references is not None:
            front_references[view.slot] = (
                legacy._front_key(requests[view.slot], fc, cloud.clouds['front']),
                front_target(planes['front']), axes, center, sides['front'],
                {s: d['axis_ids'] for s, d in stats.items()},
            )
        pairs = {f'{a}-{b}': proc.compute_pair_metrics(planes[a], planes[b]) for a, b in combinations(planes, 2)}
        out[view.slot] = (cloud, planes, stats, pairs)
    return out, log
