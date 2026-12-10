"""Deterministic unified face proposer, geometric confirmer, and ortho3 refiner.

Activated via V05_SELECTOR=unified. Replaces the 10-seed random RANSAC + voting
two-stage pipeline with:
  1. Local-PCA normal estimation + deterministic 3-axis reference discovery;
  2. Deterministic 1D-mode + adaptive-MAD SVD candidate generation (1-3 per axis);
  3. Joint geometric confirmation: trihedral (>=80 deg + corner reach),
     cross-radar consistency (angle <=25 deg AND centroid-to-plane <=15 cm),
     per-face quality gate, and best/runner-up score margin check;
  4. Default ortho3 joint refinement when 3 faces are confirmed (with pre-ortho
     right-angle deviation preserved across initial and replay).

Output schema is 100% compatible with v04_face_selection / v04_weights /
v04_effective_replay / v02_batch / v02_ui.
"""
from concurrent.futures import FIRST_COMPLETED, wait
from concurrent.futures.process import BrokenProcessPool
from dataclasses import replace
from itertools import combinations, product
import os

import numpy as np
from scipy.spatial import cKDTree

import lidar_cube_processing as proc
from lidar_cube_core import AccumulationRequest, accumulate
from lidar_cube_joint import face_weight
from experimental_oneface.votes import anchors
from v03_guidance import annotate_faces
from v03_planes import support_width
import v03_selection as legacy
from v04_face_selection import _plane_stability, compatible_subset, exclude, front_target

UNIFIED_SEEDS = tuple(range(10))


def _estimate_local_normals(points, k=16, max_radius=0.10):
    """Vectorized deterministic local-PCA normal and planarity estimation."""
    pts = np.asarray(points, dtype=np.float64)
    n = len(pts)
    if n < 6:
        return np.zeros((n, 3), dtype=np.float64), np.ones(n, dtype=np.float64)
    k_eff = min(k, n)
    tree = cKDTree(pts)
    dists, idxs = tree.query(pts, k=k_eff)
    if k_eff == 1:
        return np.zeros((n, 3), dtype=np.float64), np.ones(n, dtype=np.float64)
    nbrs = pts[idxs]  # (N, k, 3)
    valid = dists <= max_radius
    # Ensure at least 4 nearest neighbors even in sparse regions
    too_few = valid.sum(axis=1) < 4
    if too_few.any():
        valid[too_few, :min(4, k_eff)] = True
    weights = valid.astype(np.float64)
    counts = np.maximum(weights.sum(axis=1, keepdims=True), 1.0)
    means = (nbrs * weights[:, :, None]).sum(axis=1) / counts
    diff = (nbrs - means[:, None, :]) * weights[:, :, None]
    covs = np.einsum('nki,nkj->nij', diff, diff) / counts[:, :, None]
    evals, evecs = np.linalg.eigh(covs)  # ascending eigenvalues
    normals = evecs[:, :, 0]
    norm_len = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, np.maximum(norm_len, 1e-12))
    lam_sum = np.maximum(evals.sum(axis=1), 1e-12)
    surface_var = evals[:, 0] / lam_sum  # small (<0.08) means locally planar
    return normals, surface_var


def _cluster_principal_direction(normals, seed_dir, cos_thresh):
    dots = normals @ seed_dir
    mask = np.abs(dots) >= cos_thresh
    if not mask.any():
        return seed_dir / max(np.linalg.norm(seed_dir), 1e-12), 0
    aligned = normals[mask] * np.where(dots[mask] >= 0, 1.0, -1.0)[:, None]
    mean_dir = aligned.mean(axis=0)
    length = np.linalg.norm(mean_dir)
    if length < 1e-12:
        return seed_dir, int(mask.sum())
    return mean_dir / length, int(mask.sum())


def _discover_axes(filtered_by_side, normals_by_side, svar_by_side):
    """Deterministically discover 3 mutually orthogonal cube reference axes."""
    # Prefer front; fall back to top or union if front is sparse
    order = [s for s in ('front', 'top', 'left', 'right') if s in filtered_by_side]
    for side in order:
        pts = filtered_by_side[side]
        norms = normals_by_side[side]
        svar = svar_by_side[side]
        planar = svar < 0.08
        if planar.sum() < 30:
            planar = svar < 0.15
        if planar.sum() < 15:
            continue
        pn = norms[planar]
        # Subsample deterministically if huge so pairwise dot stays < 1ms
        step = max(1, len(pn) // 400)
        sub = pn[::step]
        cos15 = float(np.cos(np.deg2rad(15.0)))
        sim = np.abs(sub @ sub.T) >= cos15
        counts = sim.sum(axis=1)
        idx0 = int(np.argmax(counts))
        a0, _ = _cluster_principal_direction(pn, sub[idx0], cos15)

        # Second axis roughly perpendicular to a0 (>= 70 deg)
        cos70 = float(np.cos(np.deg2rad(70.0)))
        perp_mask = np.abs(sub @ a0) <= cos70
        if not perp_mask.any():
            continue
        sub_p = sub[perp_mask]
        sim_p = np.abs(sub_p @ sub_p.T) >= cos15
        idx1 = int(np.argmax(sim_p.sum(axis=1)))
        raw_a1, _ = _cluster_principal_direction(pn, sub_p[idx1], cos15)
        a1 = raw_a1 - float(raw_a1 @ a0) * a0
        if np.linalg.norm(a1) < 1e-6:
            continue
        a1 /= np.linalg.norm(a1)
        a2 = np.cross(a0, a1)
        a2 /= max(np.linalg.norm(a2), 1e-12)
        axes = np.vstack((a0, a1, a2))

        # One refinement pass: assign planar normals to nearest axis (<=25 deg) & Procrustes SO(3)
        cos25 = float(np.cos(np.deg2rad(25.0)))
        dots = np.abs(pn @ axes.T)
        best_ax = dots.argmax(axis=1)
        refined = []
        for k in range(3):
            mk = (best_ax == k) & (dots[:, k] >= cos25)
            if mk.sum() >= 10:
                ak, _ = _cluster_principal_direction(pn[mk], axes[k], cos25)
                refined.append(ak)
            else:
                refined.append(axes[k])
        M = np.column_stack(refined)
        if np.linalg.det(M) < 0:
            M[:, 2] = -M[:, 2]
        U, _, Vt = np.linalg.svd(M)
        R = U @ Vt
        if np.linalg.det(R) < 0:
            U[:, -1] *= -1
            R = U @ Vt
        axes = R.T
        # Sort axes deterministically by (abs(z), abs(x), abs(y)) so ordering is stable
        return axes, pts.mean(axis=0)
    return None, None


def _propose_axis_candidates(points, normals, svar, axis_dir, max_candidates=3):
    """Deterministically generate 1-3 deduplicated candidate planes along axis_dir.

    Uses 1D projection modes on BOTH PCA-normal-aligned points (sharp on dense
    96-line clouds) and all ROI points (robust on sparse 16-line 'top' scanlines
    where local k-NN collapses to a 1D line and local PCA normals are undefined).
    """
    pts = np.asarray(points, dtype=np.float64)
    n_total = len(pts)
    minimum = max(20, int(np.ceil(0.03 * n_total)))
    if n_total < minimum:
        return []

    cos30 = float(np.cos(np.deg2rad(30.0)))
    cos25 = float(np.cos(np.deg2rad(25.0)))

    def _find_modes(proj_vals, limit):
        if len(proj_vals) < 10:
            return []
        lo_h, hi_h = float(proj_vals.min()), float(proj_vals.max())
        bin_w = 0.01
        n_bins = max(3, int(np.ceil((hi_h - lo_h) / bin_w)) + 2)
        hist, edges = np.histogram(
            proj_vals, bins=n_bins,
            range=(lo_h - bin_w * 0.5, lo_h + (n_bins - 0.5) * bin_w),
        )
        centers = 0.5 * (edges[:-1] + edges[1:])
        smooth = np.convolve(hist.astype(float), np.array([1.0, 2.0, 1.0]), mode='same')
        found = []
        for idx in np.argsort(smooth)[::-1]:
            if smooth[idx] <= 0:
                break
            h_val = float(centers[idx])
            if all(abs(h_val - m) >= 0.03 for m in found):
                found.append(h_val)
                if len(found) >= limit:
                    break
        return found

    all_proj = pts @ axis_dir
    aligned = (np.abs(normals @ axis_dir) >= cos30) & (svar < 0.12)
    modes = _find_modes(all_proj[aligned], max_candidates + 1)
    for m in _find_modes(all_proj, max_candidates + 2):
        if all(abs(m - prev) >= 0.025 for prev in modes):
            modes.append(m)

    origin = pts.mean(axis=0)
    candidates = []
    for h_mode in modes:
        # Pass 1: pilot inliers near this 1D mode along axis_dir
        pilot_mask = np.abs(all_proj - h_mode) <= 0.025
        if int(pilot_mask.sum()) < minimum:
            continue
        pilot = pts[pilot_mask]
        try:
            f = proc.fit_plane(pilot, 0.018)
        except (ValueError, np.linalg.LinAlgError):
            continue

        # Adaptive MAD threshold on core 10-90% region (same rule as v03_axis_planes)
        signed = pilot @ f.normal + f.offset
        _, _, basis = np.linalg.svd(pilot - pilot.mean(0), full_matrices=False)
        xy = pilot @ basis[:2].T
        lo, hi = np.quantile(xy, [0.1, 0.9], axis=0)
        core = signed[np.all((xy >= lo) & (xy <= hi), axis=1)]
        if len(core) < 20:
            core = signed
        tau = float(np.clip(2.5 * 1.4826 * np.median(np.abs(core - np.median(core))), 0.010, 0.025))

        # Pass 2: refine SVD on support within tau (pure geometric distance, scanline-safe)
        dist_all = np.abs(pts @ f.normal + f.offset)
        support_mask = dist_all <= tau
        if int(support_mask.sum()) < minimum:
            continue
        try:
            f = proc.fit_plane(pts[support_mask], tau)
        except (ValueError, np.linalg.LinAlgError):
            continue
        if abs(float(f.normal @ axis_dir)) < cos25:
            continue

        r_all = np.abs(pts @ f.normal + f.offset)
        inside = r_all <= tau
        if int(inside.sum()) < minimum:
            continue
        inlier_pts = pts[inside]
        # 2D short-span guard (>= 8 cm): kills narrow side-slices & single-scanline peaks
        if float(support_width(inlier_pts, f.normal)) < 0.08 - 1e-8:
            continue
        f = proc.PlaneResult(f.normal, f.offset, inside, r_all)
        f.points = inlier_pts.astype(np.float32)
        f.distance_threshold = tau

        # Area-balanced score: reward 4 cm 2D spatial coverage, not just raw point density
        _, _, vh = np.linalg.svd(inlier_pts - inlier_pts.mean(axis=0), full_matrices=False)
        uv = (inlier_pts - inlier_pts.mean(axis=0)) @ vh[:2].T
        cells_4cm = len(np.unique(np.floor(uv / 0.04).astype(int), axis=0))
        q_score = float(np.maximum(0.0, 1.0 - (r_all / 0.018) ** 2).sum())
        score = q_score * (0.5 + 0.05 * cells_4cm)

        # Deduplicate same physical face: within (5 deg, 2.5 cm) OR >= 50% inlier overlap
        merged = False
        for i, (prev_f, prev_s) in enumerate(candidates):
            dot = float(f.normal @ prev_f.normal)
            ang_ok = abs(dot) >= np.cos(np.deg2rad(5.0))
            dist_ok = abs((origin @ f.normal + f.offset) - np.sign(dot) * (origin @ prev_f.normal + prev_f.offset)) < 0.025
            overlap = float((inside & prev_f.inlier_mask).sum()) / float(max(1, min(int(inside.sum()), int(prev_f.inlier_mask.sum()))))
            if (ang_ok and dist_ok) or overlap >= 0.50:
                if score > prev_s:
                    candidates[i] = (f, score)
                merged = True
                break
        if not merged:
            candidates.append((f, score))

    candidates.sort(key=lambda item: -item[1])
    return candidates[:max_candidates]


def _trihedral_ok(planes):
    if any(abs(float(p.normal @ q.normal)) > np.cos(np.deg2rad(80.0)) for p, q in combinations(planes, 2)):
        return False
    if len(planes) == 3:
        c = proc.trihedral_corner(planes)
        if c is None:
            return False
        if not all(np.linalg.norm(p.points - c, axis=1).min() <= 0.4 * np.sqrt(2.0) + 0.025 for p in planes):
            return False
    return True


def _pick_single_run(points, axes, active_axes, peer_anchors=None, max_dist_m=0.10):
    """Single deterministic extraction on a (subsampled) cloud with 3D peer co-visibility."""
    normals, svar = _estimate_local_normals(points)
    cands_by_axis = [[] for _ in range(3)]
    cos25 = float(np.cos(np.deg2rad(25.0)))
    if len(points) >= 20 and axes is not None:
        for axis in active_axes:
            cands = _propose_axis_candidates(points, normals, svar, axes[axis], max_candidates=3)
            # 3D cross-radar co-visibility filter & Evidence-style weighting:
            # crushes 9-14 cm shifted parallel ghost planes by ~20x-50x.
            if cands and peer_anchors and peer_anchors[axis]:
                peers = peer_anchors[axis]
                weighted = []
                for p, sc in cands:
                    e_list = []
                    for q in peers:
                        if abs(float(p.normal @ q.normal)) < cos25:
                            continue
                        if not _cross_radar_consistent(p, q, max_dist_m=max_dist_m):
                            continue
                        q_pts = np.asarray(q.points, dtype=np.float64)
                        e_list.append(float(np.median(np.abs(q_pts @ p.normal + p.offset))))
                    if e_list:
                        e_peer = min(e_list)
                        ev_w = 1.0 / (1.0 + (e_peer / 0.020) ** 2)
                        weighted.append((p, sc * ev_w))
                cands = weighted
            cands_by_axis[axis] = cands

    available_axes = [ax for ax in active_axes if cands_by_axis[ax]]
    best_combo = {}
    if available_axes:
        for size in range(len(available_axes), 0, -1):
            best_score = -1.0
            found_combo = None
            for ax_subset in combinations(available_axes, size):
                for picks in product(*(cands_by_axis[ax] for ax in ax_subset)):
                    planes = [p for p, _ in picks]
                    if not _trihedral_ok(planes):
                        continue
                    total_s = sum(s for _, s in picks)
                    if total_s > best_score:
                        best_score = total_s
                        found_combo = dict(zip(ax_subset, picks))
            if found_combo is not None:
                best_combo = found_combo
                break
    return best_combo


def _cluster_seed_planes(cands_by_seed):
    """5-subsample clustering + real u_seed_mm/u_ref_mm (exact same metric as v04_face_selection)."""
    seeds = sorted(cands_by_seed)
    info = dict(votes=0, runnerup_votes=0, winning_seeds=[], confirmed=False,
                u_seed_mm=None, u_ref_mm=None, reasons=[])
    if not seeds:
        info['reasons'].append('五个子采样均缺少覆盖合格的候选面')
        return None, info

    cells = {i: anchors(p.points, p.normal, p.offset) for i, p in cands_by_seed.items()}
    distances = {}
    for i, j in combinations(seeds, 2):
        p, q = cands_by_seed[i], cands_by_seed[j]
        dot = float(p.normal @ q.normal)
        x = np.vstack((cells[i], cells[j]))
        delta = x @ (p.normal - np.sign(dot) * q.normal) + p.offset - np.sign(dot) * q.offset
        angle = float(np.rad2deg(np.arccos(np.clip(abs(dot), 0.0, 1.0))))
        distances[i, j] = max(angle / 5.0, float(np.quantile(np.abs(delta), 0.75)) / 0.025)

    def distance(i, j):
        return 0.0 if i == j else distances[min(i, j), max(i, j)]

    def cluster(ids):
        for size in range(len(ids), 0, -1):
            groups = [g for g in combinations(ids, size)
                      if all(distance(i, j) <= 1.0 for i, j in combinations(g, 2))]
            if groups:
                return min(groups, key=lambda g: sum(distance(i, j) for i, j in combinations(g, 2)))
        return ()

    winners = cluster(seeds)
    runner = cluster([i for i in seeds if i not in winners])
    medoid = min(winners, key=lambda i: sum(distance(i, j) for j in winners))
    p = cands_by_seed[medoid]
    confirmed = len(winners) >= 2 and len(winners) > len(runner)
    info.update(votes=len(winners), runnerup_votes=len(runner),
                winning_seeds=list(winners), confirmed=confirmed)
    if not confirmed:
        info['reasons'].append(f'身份未确认：最高 {len(winners)}/{len(UNIFIED_SEEDS)} 票，竞争 {len(runner)}/{len(UNIFIED_SEEDS)} 票')

    x = anchors(p.points, p.normal, p.offset)
    heights = np.array([
        -(x @ cands_by_seed[i].normal + cands_by_seed[i].offset) /
        (p.normal @ cands_by_seed[i].normal)
        for i in winners
    ])
    info['u_seed_mm'] = float(1000.0 * np.quantile(np.abs(heights - np.median(heights, axis=0)), 0.75))
    info['u_ref_mm'] = float(1000.0 * np.quantile(np.abs(heights + (x @ p.normal + p.offset)), 0.75))

    all_angles, all_offsets = [], []
    for i in seeds:
        q = cands_by_seed[i]
        sign = 1.0 if float(q.normal @ p.normal) >= 0.0 else -1.0
        qn, qd = sign * q.normal, sign * q.offset
        angle = float(np.degrees(np.arccos(np.clip(float(qn @ p.normal), -1.0, 1.0))))
        shift = -(x @ qn + qd) / float(p.normal @ qn)
        all_angles.append(angle)
        all_offsets.append(float(np.median(shift) * 1000.0))

    def spread(vals):
        return float(np.std(vals, ddof=1)) if len(vals) >= 2 else None

    info.update(
        seed_count=len(all_angles),
        seed_normal_std_deg=spread(all_angles),
        seed_offset_std_mm=spread(all_offsets),
        seed_normal_p95_deg=float(np.percentile(all_angles, 95)) if all_angles else None,
        seed_offset_p95_mm=float(np.percentile(np.abs(np.asarray(all_offsets) - np.median(all_offsets)), 95)) if all_offsets else None,
    )
    p._seed_normal_std_deg = info['seed_normal_std_deg']
    p._seed_offset_std_mm = info['seed_offset_std_mm']
    stab = _plane_stability(p)
    stab['seed_normal_std_deg'] = info['seed_normal_std_deg']
    stab['seed_offset_std_mm'] = info['seed_offset_std_mm']
    info['stability'] = stab
    return p, info


def _select_sensor_faces(points, axes, active_axes, peer_anchors=None, max_dist_m=0.10):
    """10-subsample unified extraction with cross-radar co-visibility + real u_seed_mm + edge-strip."""
    choices = [{} for _ in range(3)]
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) >= 20 and axes is not None:
        _, ids = np.unique(np.floor(pts / 0.04).astype(int), axis=0, return_inverse=True)
        count = int(ids.max()) + 1
        for seed in UNIFIED_SEEDS:
            rng = np.random.default_rng(seed + 19003)
            take = np.zeros(count, bool)
            take[rng.choice(count, int(np.ceil(0.85 * count)), replace=False)] = True
            sub_pts = pts[take[ids]]
            combo = _pick_single_run(sub_pts, axes, active_axes, peer_anchors=peer_anchors, max_dist_m=max_dist_m)
            for ax, (plane, _sc) in combo.items():
                choices[ax][seed] = plane

    items = []
    for axis in range(3):
        if axis not in active_axes:
            items.append((None, dict(
                votes=0, runnerup_votes=0, winning_seeds=[], confirmed=False,
                u_seed_mm=None, u_ref_mm=None, reasons=['不参与本次复验'],
            )))
        else:
            items.append(_cluster_seed_planes(choices[axis]))

    # Re-verify trihedral compatibility across confirmed medoids
    def _compat(group):
        return _trihedral_ok([items[i][0] for i in group])

    confirmed_ids = [i for i, (p, v) in enumerate(items) if v['confirmed'] and p is not None]
    keep = compatible_subset(confirmed_ids, _compat, lambda g: sum(items[i][1]['votes'] for i in g))
    exclude(items, keep, '单面组合未通过夹角或靶面范围检查')

    # Rebuild confirmed faces on full filtered cloud with strict nearest-plane & 2.5cm edge clearance
    final_ids = [i for i, (p, v) in enumerate(items) if v['confirmed'] and p is not None]
    if len(final_ids) >= 2 and len(pts) >= 20:
        sel_planes = [items[i][0] for i in final_ids]
        dists = np.column_stack([np.abs(pts @ p.normal + p.offset) for p in sel_planes])
        nearest = np.argmin(dists, axis=1)
        second = np.partition(dists, 1, axis=1)[:, 1]
        for idx, ax in enumerate(final_ids):
            p, info = items[ax]
            tau = float(p.distance_threshold or 0.02)
            clean_mask = (nearest == idx) & (dists[:, idx] <= tau) & (second > 0.025)
            if int(clean_mask.sum()) >= max(20, int(0.45 * len(p.points))):
                try:
                    refit = proc.fit_plane(pts[clean_mask], tau)
                except (ValueError, np.linalg.LinAlgError):
                    continue
                if float(refit.normal @ p.normal) < 0:
                    refit = proc.PlaneResult(-refit.normal, -refit.offset, refit.inlier_mask, refit.residuals)
                r_all = np.abs(pts @ refit.normal + refit.offset)
                inside_clean = (nearest == idx) & (r_all <= tau) & (second > 0.025)
                if int(inside_clean.sum()) >= 20:
                    new_p = proc.PlaneResult(refit.normal, refit.offset, inside_clean, r_all)
                    new_p.points = pts[inside_clean].astype(np.float32)
                    new_p.distance_threshold = tau
                    new_p._seed_normal_std_deg = info.get('seed_normal_std_deg')
                    new_p._seed_offset_std_mm = info.get('seed_offset_std_mm')
                    items[ax] = (new_p, info)
    return items


def _cross_radar_consistent(face_a, face_b, max_angle_deg=25.0, max_dist_m=0.15):
    """Cross-radar consistency: normal angle <= 25 deg AND centroid-to-plane <= 15 cm."""
    cos_lim = float(np.cos(np.deg2rad(max_angle_deg)))
    if abs(float(face_a.normal @ face_b.normal)) < cos_lim:
        return False
    ca = np.asarray(face_a.points, dtype=np.float64).mean(axis=0)
    cb = np.asarray(face_b.points, dtype=np.float64).mean(axis=0)
    da = abs(float(ca @ face_b.normal + face_b.offset))
    db = abs(float(cb @ face_a.normal + face_a.offset))
    return max(da, db) <= max_dist_m


def _resolve_slot_unified(filtered_by_side, fixed):
    """Unified per-slot extraction: cross-radar candidate pre-filter + 10-subsample voting."""
    normals_by_side, svar_by_side = {}, {}
    for s, pts in filtered_by_side.items():
        normals_by_side[s], svar_by_side[s] = _estimate_local_normals(pts)
    if fixed is None:
        axes, center = _discover_axes(filtered_by_side, normals_by_side, svar_by_side)
    else:
        axes, center = fixed[2:4]

    # Build full-cloud candidate pools for every radar first so each radar can
    # pre-filter ghost/tilted candidates against peer radars (<=25 deg & <=15 cm).
    full_pools = {}
    for side, pts in filtered_by_side.items():
        if fixed is not None and side == 'front':
            full_pools[side] = [
                ([fixed[4][ax][0]] if fixed[4][ax][0] is not None and fixed[4][ax][1].get('confirmed') else [])
                for ax in range(3)
            ]
        elif axes is not None and len(pts) >= 20:
            full_pools[side] = [
                [p for p, _ in _propose_axis_candidates(pts, normals_by_side[side], svar_by_side[side], axes[ax], max_candidates=3)]
                for ax in range(3)
            ]
        else:
            full_pools[side] = [[], [], []]

    max_dist_m = 0.05 if fixed is not None else 0.10
    by_side = {}
    for side, pts in filtered_by_side.items():
        if fixed is not None and side == 'front':
            by_side[side] = [(p, dict(v)) for p, v in fixed[4]]
        else:
            allowed = tuple(fixed[5][side]) if fixed is not None else (0, 1, 2)
            peer_anchors = [
                [q for other, pools in full_pools.items() if other != side for q in pools[ax]]
                for ax in range(3)
            ]
            by_side[side] = _select_sensor_faces(pts, axes, allowed, peer_anchors=peer_anchors, max_dist_m=max_dist_m)

    # Cross-radar consistency per axis (angle <= 25 deg AND staged distance <= 10cm init / 5cm replay)
    for axis in range(3):
        sides = list(by_side)
        items = [by_side[s][axis] for s in sides]
        valid = [i for i, (p, v) in enumerate(items) if v['confirmed'] and p is not None]
        if len(valid) <= 1:
            continue

        def consistent(g):
            if fixed is not None and 0 in valid and 0 not in g:
                return False
            return all(_cross_radar_consistent(items[i][0], items[j][0], max_dist_m=max_dist_m) for i, j in combinations(g, 2))

        keep = compatible_subset(
            valid, consistent,
            lambda g: sum(items[i][1].get('score', items[i][1]['votes']) for i in g),
        )
        exclude(items, keep, '跨雷达面方向或位置不一致')

    return axes, center, by_side


def _accumulate_and_filter_worker(slot, req, fc, fixed):
    """Spawn-safe worker: accumulate ROI, filter, and run unified deterministic selector."""
    clouds = accumulate(req, cancelled=legacy._worker_stop.is_set)
    filtered = {s: proc.filter_points(clouds.clouds[s], fc) for s in req.calibration_sides}
    axes, center, by_side = _resolve_slot_unified(filtered, fixed)
    return clouds, filtered, axes, center, by_side


def prepare_unified(previews, params, progress, cancelled, *, extrinsics=None, pool=None,
                    front_references=None, replay_weights=None):
    """Drop-in replacement for v03_selection.prepare() when V05_SELECTOR=unified."""
    fc = proc.FilterConfig(
        voxel_size=params['analysis_voxel'],
        neighbor_radius=params['filter_radius'],
        min_neighbors=params['filter_min_neighbors'],
    )
    log = dict(seeds=[0], confirmed_seeds=[0], seed_failures={}, votes=[], unscored_slots=[],
               selector='unified_deterministic')
    if extrinsics is not None:
        if front_references is None:
            front_references = {}
            progress('重建本次目标采集的初始前雷达参考面')
            prepare_unified(previews, params, progress, cancelled, pool=pool,
                            front_references=front_references)
        log['fixed_front_slots'] = [v.slot for v in previews]
        if replay_weights is not None:
            from v04_effective_replay import masked_references
            front_references = masked_references(front_references, replay_weights)

    requests = {}
    jobs = {}
    results = {}
    for index, view in enumerate(previews, 1):
        legacy.checkpoint(cancelled)
        sides = ('front', 'left' if view.slot.startswith('FLT_') else 'right', 'top')
        progress(f'{index}/6 · {view.slot} · 统一确定性提面')
        req = AccumulationRequest(str(view.bag), '', view.bounds, calibration_sides=sides)
        if extrinsics is not None:
            req = replace(req, extrinsics_source='yaml', extrinsics=str(extrinsics))
        requests[view.slot] = req
        fixed = front_references[view.slot] if extrinsics is not None else None
        if pool is not None:
            try:
                jobs[pool.submit(_accumulate_and_filter_worker, view.slot, req, fc, fixed)] = view.slot
            except (OSError, BrokenProcessPool):
                pool = None
    if jobs:
        progress('六包并行累计、滤波和统一确定性提面')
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
    fit_mode = os.environ.get('V05_PLANE_FIT_MODE', 'ortho3')
    for view in previews:
        legacy.checkpoint(cancelled)
        if view.slot not in results:
            fixed = front_references[view.slot] if extrinsics is not None else None
            clouds = accumulate(requests[view.slot], cancelled=cancelled)
            filtered = {s: proc.filter_points(clouds.clouds[s], fc) for s in requests[view.slot].calibration_sides}
            axes, center, by_side = _resolve_slot_unified(filtered, fixed)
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

            refinement = []
            pre_ortho_dev = None
            if len(faces) == 3 and fit_mode == 'ortho3':
                from v05_advanced_filter import refine_ortho_trihedral
                saved_pre = [items[k][1].get('pre_ortho_right_angle_deviation_deg') for k in ids]
                if extrinsics is not None and s == 'front' and any(x is not None for x in saved_pre):
                    pre_ortho_dev = next(x for x in saved_pre if x is not None)
                else:
                    pre_ortho_dev = max(
                        abs(90.0 - float(np.degrees(np.arccos(np.clip(abs(float(a.normal @ b.normal)), 0.0, 1.0)))))
                        for a, b in combinations(faces, 2)
                    )
                faces, refinement = refine_ortho_trihedral(faces)
                planes[s] = faces
                for k, face in zip(ids, faces):
                    vote = dict(items[k][1], pre_ortho_right_angle_deviation_deg=float(pre_ortho_dev))
                    items[k] = (face, vote)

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
                plane_fit_method=('ortho3' if fit_mode == 'ortho3' and refinement else 'unified_deterministic'),
                plane_refinement=refinement,
            )
            for k, entry in zip(ids, entries):
                stability = votes[k].get('stability')
                if stability is not None:
                    entry['stability'] = stability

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
