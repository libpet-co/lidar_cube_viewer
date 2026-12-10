#!/usr/bin/env python3
"""Independent wall-plane LiDAR channel bias diagnosis and calibration."""

from __future__ import annotations

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import json
import math
import os
import sys
import time

import numpy as np
import yaml

from lidar_cube_core import (Bag, BASE, PointCloud2, deserialize_message,
                             lookup, read_xyz, stamp_ns, static_edges)
from lidar_cube_processing import extract_plane


POINT_TYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2",
               5: "i4", 6: "u4", 7: "f4", 8: "f8"}
DEFAULT_CHANNEL_FIELDS = ("channel", "ring")
OPTIONAL_FIELDS = ("distance", "azimuth", "elevation", "intensity",
                   "return_type", "time_stamp")


def _field_dtype(msg, names):
    fields = {field.name: field for field in msg.fields}
    if any(name not in fields for name in names):
        return None
    endian = ">" if msg.is_bigendian else "<"
    return np.dtype({
        "names": list(names),
        "formats": [endian + POINT_TYPES[fields[name].datatype] for name in names],
        "offsets": [fields[name].offset for name in names],
        "itemsize": msg.point_step,
    })


def _decode_message(msg, include_optional=False):
    fields = {field.name: field for field in msg.fields}
    channel_field = next((name for name in DEFAULT_CHANNEL_FIELDS if name in fields), None)
    if channel_field is None:
        raise ValueError("PointCloud2 缺少 channel 和 ring 字段")
    names = ("x", "y", "z", channel_field)
    dtype = _field_dtype(msg, names)
    values = np.ndarray(
        (msg.height, msg.width),
        dtype=dtype,
        buffer=bytes(msg.data),
        strides=(msg.row_step, msg.point_step),
    ).reshape(-1)
    xyz = np.column_stack([values[name] for name in ("x", "y", "z")]).astype(
        np.float64, copy=False)
    channels = values[channel_field].astype(np.int64, copy=False)
    optional = {}
    if include_optional:
        for name in OPTIONAL_FIELDS:
            if name in fields:
                optional_dtype = _field_dtype(msg, (name,))
                optional_values = np.ndarray(
                    (msg.height, msg.width),
                    dtype=optional_dtype,
                    buffer=bytes(msg.data),
                    strides=(msg.row_step, msg.point_step),
                ).reshape(-1)
                optional[name] = optional_values[name].copy()
    return xyz, channels, channel_field, optional


def _plane_from_weighted_points(points, weights, reference=None):
    weights = np.asarray(weights, dtype=np.float64)
    points = np.asarray(points, dtype=np.float64)
    total = float(weights.sum())
    if len(points) < 3 or total <= 0:
        raise ValueError("平面拟合点数不足")
    center = (points * weights[:, None]).sum(axis=0) / total
    centered = points - center
    covariance = (centered * weights[:, None]).T @ centered / total
    _, _, vh = np.linalg.svd(covariance, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    if reference is not None and normal @ reference < 0:
        normal = -normal
    return normal, float(-normal @ center)


def _plane_residual(points, normal, offset):
    return np.asarray(points) @ np.asarray(normal) + float(offset)


def _plane_basis(normal, points):
    centered = points - points.mean(axis=0)
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    basis = vh[:2]
    if np.linalg.matrix_rank(basis) < 2:
        raise ValueError("主平面覆盖不足")
    return basis


def _balanced_plane(points, channels, basis, grid_deg=2.0, iterations=5):
    points = np.asarray(points, dtype=np.float64)
    channels = np.asarray(channels, dtype=np.int64)
    azimuth = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    azimuth_bin = np.floor((azimuth + 180.0) / grid_deg).astype(np.int64)
    # Encode (channel, azimuth_bin) into a single sortable 1D key for fast grouping.
    az_offset = int(azimuth_bin.min()) if len(azimuth_bin) else 0
    az_span = int(azimuth_bin.max() - az_offset) + 2 if len(azimuth_bin) else 1
    flat_key = channels * az_span + (azimuth_bin - az_offset)
    order = np.argsort(flat_key, kind="mergesort")
    sorted_keys = flat_key[order]
    sorted_pts = points[order]
    sorted_ch = channels[order]
    splits = np.flatnonzero(np.diff(sorted_keys)) + 1
    starts = np.concatenate(([0], splits))
    ends = np.concatenate((splits, [len(sorted_keys)]))
    representatives = np.empty((len(starts), 3), dtype=np.float64)
    representative_channels = np.empty(len(starts), dtype=np.int64)
    for idx, (s, e) in enumerate(zip(starts, ends)):
        representatives[idx] = np.median(sorted_pts[s:e], axis=0)
        representative_channels[idx] = sorted_ch[s]
    if len(representatives) < 3:
        raise ValueError("通道方位网格代表点不足")

    unique_channels, counts = np.unique(representative_channels, return_counts=True)
    channel_weight = {
        int(channel): 1.0 / float(count)
        for channel, count in zip(unique_channels, counts)
    }
    weights = np.asarray([channel_weight[int(channel)]
                          for channel in representative_channels])
    normal, offset = _plane_from_weighted_points(representatives, weights)
    for _ in range(iterations):
        residual = _plane_residual(representatives, normal, offset)
        scale = max(0.008, 1.4826 * np.median(np.abs(residual - np.median(residual))))
        robust = np.minimum(1.0, scale / np.maximum(np.abs(residual), 1e-12))
        normal, offset = _plane_from_weighted_points(
            representatives, weights * robust, reference=normal)
    return dict(
        normal=normal,
        offset=offset,
        representatives=representatives,
        representative_channels=representative_channels,
        grid_count=int(len(representatives)),
    )


def _finite_filter(points, channels, frame_ids, min_range, max_range,
                   azimuth_min, azimuth_max, elevation_min, elevation_max):
    points = np.asarray(points)
    finite = np.isfinite(points).all(axis=1)
    ranges = np.linalg.norm(points, axis=1)
    azimuth = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    elevation = np.degrees(np.arctan2(
        points[:, 2], np.hypot(points[:, 0], points[:, 1])))
    keep = finite & (ranges >= min_range)
    if max_range is not None:
        keep &= ranges <= max_range
    if azimuth_min is not None:
        keep &= azimuth >= azimuth_min
    if azimuth_max is not None:
        keep &= azimuth <= azimuth_max
    if elevation_min is not None:
        keep &= elevation >= elevation_min
    if elevation_max is not None:
        keep &= elevation <= elevation_max
    return points[keep], channels[keep], frame_ids[keep]


def _vertical_component(normal, side, rot_to_base=None):
    normal = np.asarray(normal, dtype=np.float64)
    if rot_to_base is not None:
        return float(abs((rot_to_base @ normal)[2]))
    if side == "top":
        return float(abs(normal[2]))
    return float(abs(normal[0]))


def _matches_plane_mode(normal, offset, side, args, rot_to_base=None):
    mode = getattr(args, "plane_mode", "dominant")
    if mode == "dominant":
        return True
    vertical_z = _vertical_component(normal, side, rot_to_base)
    perp_dist = abs(float(offset))
    if mode == "wall":
        return vertical_z < 0.40 and perp_dist <= args.max_wall_distance_m
    if mode == "floor":
        return vertical_z > 0.80 and perp_dist <= 1.5
    return True


def _extract_wall(points, channels, frame_ids, args, side="unknown", rot_to_base=None):
    if len(points) < 100:
        raise ValueError("距离/视角过滤后点数不足")
    rng = np.random.default_rng(args.random_seed)
    rem_points = points
    rem_channels = channels
    rem_frames = frame_ids
    candidates_tried = []
    chosen = None
    first_candidate = None
    max_candidates = max(1, int(getattr(args, "max_plane_candidates", 4)))

    for rank in range(1, max_candidates + 1):
        if len(rem_points) < max(100, args.min_ransac_inliers):
            break
        if len(rem_points) > args.ransac_points:
            sample_ids = rng.choice(len(rem_points), args.ransac_points, replace=False)
            sample = rem_points[sample_ids]
        else:
            sample = rem_points
        ransac = extract_plane(
            sample,
            distance_threshold=args.plane_threshold_m,
            max_iterations=args.ransac_iterations,
            min_inliers=args.min_ransac_inliers,
            random_seed=args.random_seed + rank - 1,
            min_plane_angle_deg=10.0,
        )
        if ransac is None:
            break
        normal = np.asarray(ransac.normal, dtype=np.float64)
        offset = float(ransac.offset)
        if offset < 0:
            normal, offset = -normal, -offset
        residual = np.abs(_plane_residual(rem_points, normal, offset))
        inliers = residual <= args.plane_threshold_m
        vertical_z = _vertical_component(normal, side, rot_to_base)
        cand = dict(
            rank=rank,
            normal=normal,
            offset=offset,
            vertical_z=vertical_z,
            sample_points=int(len(sample)),
            sample_inliers=int(ransac.inlier_mask.sum()),
            all_inliers=int(inliers.sum()),
            wall_points=rem_points[inliers],
            wall_channels=rem_channels[inliers],
            wall_frames=rem_frames[inliers],
        )
        candidates_tried.append(dict(
            rank=rank, normal=normal.tolist(), offset=offset,
            vertical_z=vertical_z, inliers=int(inliers.sum()),
        ))
        if first_candidate is None:
            first_candidate = cand
        if _matches_plane_mode(normal, offset, side, args, rot_to_base):
            chosen = cand
            break
        rem_points = rem_points[~inliers]
        rem_channels = rem_channels[~inliers]
        rem_frames = rem_frames[~inliers]

    fallback_used = False
    if chosen is None:
        if first_candidate is None:
            raise ValueError("RANSAC 未找到主大平面")
        chosen = first_candidate
        fallback_used = True

    normal, offset = chosen["normal"], chosen["offset"]
    wall_points = chosen["wall_points"]
    wall_channels = chosen["wall_channels"]
    wall_frames = chosen["wall_frames"]
    if len(wall_points) < 100:
        raise ValueError("主平面内点不足")
    basis = _plane_basis(normal, wall_points)
    uv = wall_points @ basis.T
    if args.edge_margin_m > 0:
        lower = uv.min(axis=0) + args.edge_margin_m
        upper = uv.max(axis=0) - args.edge_margin_m
    else:
        lower = np.quantile(uv, args.edge_quantile, axis=0)
        upper = np.quantile(uv, 1.0 - args.edge_quantile, axis=0)
    interior = np.all((uv >= lower) & (uv <= upper), axis=1)
    # Also exclude grazing-incidence points before balanced IRLS and RMS metrics.
    wall_ranges = np.linalg.norm(wall_points, axis=1)
    wall_rays = wall_points / np.maximum(wall_ranges[:, None], 1e-12)
    incidence_ok = (wall_ranges > 1e-6) & (np.abs(wall_rays @ normal) >= args.incidence_min)
    keep = interior & incidence_ok
    wall_points = wall_points[keep]
    wall_channels = wall_channels[keep]
    wall_frames = wall_frames[keep]
    if len(wall_points) < 100:
        raise ValueError("剔除边缘与掠射角后主平面内点不足")
    balanced = _balanced_plane(
        wall_points, wall_channels, basis,
        grid_deg=args.azimuth_grid_deg, iterations=args.irls_iterations)
    residual = _plane_residual(wall_points, balanced["normal"], balanced["offset"])
    return dict(
        points=wall_points,
        channels=wall_channels,
        frames=wall_frames,
        ransac=dict(
            normal=np.asarray(normal).tolist(),
            offset=float(offset),
            plane_mode=getattr(args, "plane_mode", "dominant"),
            selected_rank=int(chosen["rank"]),
            vertical_z=float(chosen["vertical_z"]),
            fallback_used=fallback_used,
            candidates_tried=candidates_tried,
            sample_points=int(chosen["sample_points"]),
            sample_inliers=int(chosen["sample_inliers"]),
            all_inliers=int(chosen["all_inliers"]),
        ),
        plane=balanced,
        coverage=dict(
            width_m=float(upper[0] - lower[0]),
            height_m=float(upper[1] - lower[1]),
            uv_min=lower.tolist(),
            uv_max=upper.tolist(),
        ),
        residual=residual,
    )


def _mad(values):
    values = np.asarray(values, dtype=np.float64)
    if not len(values):
        return None
    median = np.median(values)
    return float(np.median(np.abs(values - median)))


def _metrics(points, channels, frames, plane):
    normal, offset = plane["normal"], plane["offset"]
    residual = _plane_residual(points, normal, offset)
    values = np.abs(residual)
    unique_frames = np.unique(frames)
    frame_rms = []
    frame_p95 = []
    for frame in unique_frames:
        current = np.abs(residual[frames == frame])
        if len(current):
            frame_rms.append(float(np.sqrt(np.mean(current ** 2)) * 1000.0))
            frame_p95.append(float(np.percentile(current, 95) * 1000.0))
    ranges = np.linalg.norm(points, axis=1)
    return dict(
        cumulative_rms_mm=float(np.sqrt(np.mean(residual ** 2)) * 1000.0),
        cumulative_p95_mm=float(np.percentile(values, 95) * 1000.0),
        single_frame_rms_mean_mm=float(np.mean(frame_rms)) if frame_rms else None,
        single_frame_rms_median_mm=float(np.median(frame_rms)) if frame_rms else None,
        single_frame_p95_mean_mm=float(np.mean(frame_p95)) if frame_p95 else None,
        frame_count=int(len(unique_frames)),
        point_count=int(len(points)),
        mean_range_m=float(np.mean(ranges)),
    )


def _channel_diagnostics(points, channels, frames, plane, args):
    normal, offset = plane["normal"], plane["offset"]
    ranges = np.linalg.norm(points, axis=1)
    valid_range = ranges > 1e-6
    rays = points / np.maximum(ranges[:, None], 1e-12)
    ray_normal = rays @ normal
    incidence = np.abs(ray_normal)
    valid = valid_range & (incidence >= args.incidence_min)
    residual = _plane_residual(points, normal, offset)
    range_bias = 1000.0 * residual / ray_normal
    elevation = np.degrees(np.arctan2(
        points[:, 2], np.hypot(points[:, 0], points[:, 1])))
    azimuth = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    theta = np.radians(elevation)
    phi = np.arctan2(points[:, 1], points[:, 0])
    e_theta = np.column_stack((
        -np.sin(theta) * np.cos(phi),
        -np.sin(theta) * np.sin(phi),
        np.cos(theta),
    ))
    elev_denominator = ranges * (e_theta @ normal)
    elev_valid = valid & (np.abs(elev_denominator) >= args.elevation_denominator_min)
    elev_bias = np.full(len(points), np.nan)
    elev_bias[elev_valid] = -np.degrees(
        residual[elev_valid] / elev_denominator[elev_valid])
    valid_channels = []
    rows = {}
    frames_unique = np.unique(frames)
    split_frame = np.median(frames_unique) if len(frames_unique) else 0
    az_bounds = np.quantile(azimuth[valid], [1.0 / 3.0, 2.0 / 3.0]) if valid.any() else [0, 0]
    adjacent_source = {}

    for channel in np.unique(channels[valid]):
        selected = valid & (channels == channel)
        count = int(selected.sum())
        if count < args.min_channel_points:
            continue
        channel_range = range_bias[selected]
        channel_elev = elev_bias[selected & elev_valid]
        first = selected & (frames <= split_frame)
        second = selected & (frames > split_frame)
        first_median = float(np.median(range_bias[first])) if first.any() else None
        second_median = float(np.median(range_bias[second])) if second.any() else None
        disagreement = (
            abs(first_median - second_median)
            if first_median is not None and second_median is not None else None)
        horizontal = []
        for label, lo, hi in (
            ("left", -np.inf, az_bounds[0]),
            ("middle", az_bounds[0], az_bounds[1]),
            ("right", az_bounds[1], np.inf),
        ):
            segment = selected & (azimuth >= lo) & (azimuth < hi)
            horizontal.append(dict(
                segment=label,
                samples=int(segment.sum()),
                median_mm=float(np.median(range_bias[segment]))
                if segment.any() else None,
            ))
        horizontal_values = [x["median_mm"] for x in horizontal
                             if x["median_mm"] is not None]
        horizontal_disagreement = (
            float(max(horizontal_values) - min(horizontal_values))
            if len(horizontal_values) >= 2 else None)
        max_horiz = getattr(args, "max_horizontal_disagreement_mm", None)
        reject_reasons = []
        if disagreement is not None and disagreement > args.max_half_disagreement_mm:
            reject_reasons.append(f"half_disagreement>{args.max_half_disagreement_mm}mm")
        if max_horiz is not None and max_horiz > 0:
            if horizontal_disagreement is None:
                reject_reasons.append("insufficient_horizontal_segments")
            elif horizontal_disagreement > max_horiz:
                reject_reasons.append(f"horizontal_disagreement>{max_horiz}mm")
        row = dict(
            channel=int(channel),
            samples=count,
            range_bias_mm=float(np.median(channel_range)),
            range_bias_mad_mm=_mad(channel_range),
            range_bias_rms_mm=float(np.sqrt(np.mean(
                (channel_range - np.median(channel_range)) ** 2))),
            elevation_bias_deg=float(np.median(channel_elev))
            if len(channel_elev) else None,
            elevation_bias_mad_deg=_mad(channel_elev),
            elevation_bias_rms_deg=float(np.sqrt(np.mean(
                (channel_elev - np.median(channel_elev)) ** 2)))
            if len(channel_elev) else None,
            plane_residual_rms_mm=float(np.sqrt(np.mean(
                residual[selected] ** 2)) * 1000.0),
            first_half_median_mm=first_median,
            second_half_median_mm=second_median,
            half_disagreement_mm=disagreement,
            horizontal_segments=horizontal,
            horizontal_disagreement_mm=horizontal_disagreement,
            reject_reasons=reject_reasons,
            accepted=len(reject_reasons) == 0,
        )
        rows[int(channel)] = row
        valid_channels.append(int(channel))
        adjacent_source[int(channel)] = row["range_bias_mm"]

    sorted_channels = sorted(adjacent_source)
    jumps = []
    for first_channel, second_channel in zip(sorted_channels, sorted_channels[1:]):
        jumps.append(dict(
            first_channel=first_channel,
            second_channel=second_channel,
            jump_mm=float(adjacent_source[second_channel] -
                           adjacent_source[first_channel]),
            abs_jump_mm=float(abs(adjacent_source[second_channel] -
                                  adjacent_source[first_channel])),
            first_bias_mm=float(adjacent_source[first_channel]),
            second_bias_mm=float(adjacent_source[second_channel]),
        ))
    jumps.sort(key=lambda row: row["abs_jump_mm"], reverse=True)

    per_frame = {}
    if valid.any():
        v_ch = channels[valid]
        v_fr = frames[valid]
        v_rb = range_bias[valid]
        fr_span = int(v_fr.max()) + 2
        cf_key = v_ch * fr_span + v_fr
        order = np.argsort(cf_key, kind="mergesort")
        s_key = cf_key[order]
        s_ch = v_ch[order]
        s_rb = v_rb[order]
        splits = np.flatnonzero(np.diff(s_key)) + 1
        starts = np.concatenate(([0], splits))
        ends = np.concatenate((splits, [len(s_key)]))
        tmp_frames = defaultdict(list)
        for s, e in zip(starts, ends):
            if (e - s) >= args.min_frame_channel_points:
                tmp_frames[int(s_ch[s])].append(float(np.median(s_rb[s:e])))
        for channel in valid_channels:
            vals = tmp_frames.get(channel, [])
            if len(vals) >= 3:
                per_frame[channel] = vals
    correlations = []
    for index, first_channel in enumerate(valid_channels):
        for second_channel in valid_channels[index + 1:]:
            n = min(len(per_frame.get(first_channel, [])),
                    len(per_frame.get(second_channel, [])))
            if n >= 3:
                x = np.asarray(per_frame[first_channel][:n])
                y = np.asarray(per_frame[second_channel][:n])
                if np.ptp(x) > 1e-9 and np.ptp(y) > 1e-9:
                    correlations.append(float(np.corrcoef(x, y)[0, 1]))

    return dict(
        channels=rows,
        valid_channel_count=int(len(rows)),
        channel_temporal_correlation_median=(
            float(np.median(correlations)) if correlations else None),
        channel_temporal_correlation_count=int(len(correlations)),
        adjacent_jumps_top10=jumps[:10],
        valid_point_count=int(valid.sum()),
        incidence_median=float(np.median(incidence[valid]))
        if valid.any() else None,
        range_bias_point_median_mm=float(np.median(range_bias[valid]))
        if valid.any() else None,
    )


def _correct_points(points, channels, bias_by_channel):
    corrected = np.asarray(points, dtype=np.float64).copy()
    ranges = np.linalg.norm(corrected, axis=1)
    bias = np.asarray([bias_by_channel.get(int(channel), 0.0)
                       for channel in channels], dtype=np.float64) / 1000.0
    valid = ranges > 1e-6
    scale = np.ones(len(corrected), dtype=np.float64)
    scale[valid] = (ranges[valid] - bias[valid]) / ranges[valid]
    corrected[valid] *= scale[valid, None]
    return corrected


def _cross_bag_consistency(bag_rows):
    by_side = defaultdict(list)
    for bag in bag_rows:
        for channel, row in bag["diagnostics"]["channels"].items():
            if row.get("accepted") and row.get("range_bias_mm") is not None:
                by_side[(bag["side"], int(channel))].append(row)
    result = {}
    sides = sorted({side for side, _ in by_side})
    for side in sides:
        channels = sorted({channel for s, channel in by_side if s == side})
        rows = []
        for channel in channels:
            values = [row["range_bias_mm"] for (s, ch), entries in by_side.items()
                      if s == side and ch == channel for row in entries]
            elevations = [row["elevation_bias_deg"] for (s, ch), entries in by_side.items()
                          if s == side and ch == channel
                          for row in entries if row["elevation_bias_deg"] is not None]
            if len(values) >= 2:
                rows.append(dict(
                    channel=channel,
                    range_bias_mm=values,
                    elevation_bias_deg=elevations,
                    range_median_abs_diff=float(np.median(
                        np.abs(np.asarray(values) - np.median(values)))),
                    range_mean_abs_diff=float(np.mean(
                        np.abs(np.asarray(values) - np.median(values)))),
                    elevation_median_abs_diff=float(np.median(
                        np.abs(np.asarray(elevations) - np.median(elevations))))
                    if elevations else None,
                    elevation_mean_abs_diff=float(np.mean(
                        np.abs(np.asarray(elevations) - np.median(elevations))))
                    if elevations else None,
                ))
        result[side] = dict(
            common_channel_count=int(len(rows)),
            channels=rows,
        )
    return result


def _resolve_topics(bag, selection):
    lidar = bag.lidar_topics()
    if selection == "auto":
        return lidar
    requested = [value.strip().lower() for value in selection.split(",") if value.strip()]
    return {side: lidar[side] for side in requested if side in lidar}


def _mod4_sawtooth(channels_dict):
    by_ch = {int(c): float(row["range_bias_mm"])
             for c, row in channels_dict.items()
             if row.get("accepted") and row.get("range_bias_mm") is not None}
    buckets = {0: [], 1: [], 2: [], 3: []}
    for base in range(0, 96, 4):
        if all((base + k) in by_ch for k in range(4)):
            vals = [by_ch[base + k] for k in range(4)]
            mu = float(np.mean(vals))
            for k in range(4):
                buckets[k].append(vals[k] - mu)
    if not buckets[0]:
        return dict(block_count=0, mod4_ptp_mm=None, mod4_medians_mm=None)
    medians = [float(np.median(buckets[k])) for k in range(4)]
    return dict(
        block_count=int(len(buckets[0])),
        mod4_ptp_mm=float(max(medians) - min(medians)),
        mod4_medians_mm=medians,
    )


def _expand_inputs(paths):
    expanded = []
    for raw in paths:
        path = Path(raw).expanduser().resolve()
        if path.is_dir() and not list(path.glob("*.db3")):
            children = sorted(
                child for child in path.iterdir()
                if child.is_dir() and list(child.glob("*.db3"))
            )
            if children:
                expanded.extend(children)
                continue
        expanded.append(path)
    return expanded


def _process_bag_topic(task):
    path, side, topic, args = task
    path = Path(path).expanduser().resolve()
    bag = Bag(path)
    try:
        edges = static_edges(bag)
    except Exception:
        edges = {}
    all_points = []
    all_channels = []
    all_frames = []
    field_names = None
    channel_field = None
    frame_id = None
    optional_ranges = {}
    timestamps = []
    for frame, raw in enumerate(bag.records(topic)):
        msg = deserialize_message(raw, PointCloud2)
        points, channels, field, optional = _decode_message(
            msg, include_optional=(field_names is None))
        if field_names is None:
            field_names = [item.name for item in msg.fields]
            channel_field = field
            frame_id = msg.header.frame_id
            for name, values in optional.items():
                finite = np.asarray(values)[np.isfinite(values)]
                if len(finite):
                    optional_ranges[name] = [
                        float(np.min(finite)), float(np.max(finite))]
        points, channels, frame_ids = _finite_filter(
            points, channels, np.full(len(points), frame, dtype=np.int32),
            args.min_range, args.max_range, args.azimuth_min,
            args.azimuth_max, args.elevation_min, args.elevation_max)
        if len(points):
            all_points.append(points)
            all_channels.append(channels)
            all_frames.append(frame_ids)
            timestamps.append(stamp_ns(msg.header.stamp))
    if not all_points:
        raise ValueError(f"{path} / {side} 过滤后没有有效点")
    points = np.concatenate(all_points)
    channels = np.concatenate(all_channels)
    frames = np.concatenate(all_frames)
    rot_to_base = None
    if edges and frame_id:
        try:
            rot_to_base = lookup(edges, BASE, frame_id).rotation.as_matrix()
        except Exception:
            rot_to_base = None
    wall = _extract_wall(
        points, channels, frames, args, side=side, rot_to_base=rot_to_base)
    metrics = _metrics(wall["points"], wall["channels"], wall["frames"], wall["plane"])
    diagnostics = _channel_diagnostics(
        wall["points"], wall["channels"], wall["frames"], wall["plane"], args)
    diagnostics["mod4_sawtooth"] = _mod4_sawtooth(diagnostics["channels"])
    rinfo = wall["ransac"]
    print(f"{path.name} {side}: frames={len(timestamps)}, plane_rank=#{rinfo['selected_rank']} "
          f"(|d|={rinfo['offset']:.2f}m, nz={rinfo['vertical_z']:.2f}, "
          f"rms={metrics['cumulative_rms_mm']:.2f}mm, ch={diagnostics['valid_channel_count']})",
          flush=True)
    return dict(
        bag=str(path), side=side, topic=topic,
        frame_count=int(len(timestamps)), input_points=int(len(points)),
        field_names=field_names, channel_field=channel_field,
        channel_min=int(channels.min()), channel_max=int(channels.max()),
        optional_field_ranges=optional_ranges,
        timestamps_ns=timestamps[:3] + timestamps[-3:]
        if len(timestamps) > 6 else timestamps,
        wall=wall,
        metrics=metrics,
        diagnostics=diagnostics,
    )


def _discover_bag_tasks(inputs, topic_selection, args):
    tasks = []
    for raw_path in inputs:
        path = Path(raw_path).expanduser().resolve()
        bag = Bag(path)
        topics = _resolve_topics(bag, topic_selection)
        for side, topic in sorted(topics.items()):
            tasks.append((str(path), side, topic, args))
    if not tasks:
        raise ValueError(f"所有输入 bag 中均未找到匹配的雷达话题（--topics {topic_selection}）")
    return tasks


def _read_bag(path, topic_selection, args):
    tasks = _discover_bag_tasks([path], topic_selection, args)
    return [_process_bag_topic(task) for task in tasks]


def _refit_bias_task(task):
    side, bag_str, points, channels, frames, metrics_before, diagnostics_before, bias_map, args = task
    corrected_points = _correct_points(points, channels, bias_map)
    _, corrected_metrics, corrected_diagnostics = _refit_and_measure(
        corrected_points, channels, frames, args)
    return side, dict(
        bag=bag_str, metrics_before=metrics_before,
        metrics_after=corrected_metrics,
        diagnostics_before=diagnostics_before,
        diagnostics_after=corrected_diagnostics,
        adjacent_jumps_before=diagnostics_before["adjacent_jumps_top10"],
        adjacent_jumps_after=corrected_diagnostics["adjacent_jumps_top10"],
    )


def _serializable_bag_row(row):
    wall = row.pop("wall")
    result = {key: value for key, value in row.items()}
    result["ransac"] = wall["ransac"]
    result["plane"] = dict(
        normal=np.asarray(wall["plane"]["normal"]).tolist(),
        offset=float(wall["plane"]["offset"]),
        grid_count=int(wall["plane"]["grid_count"]),
    )
    result["coverage"] = wall["coverage"]
    return result



def _correct_elevation_points(points, channels, bias_by_channel):
    corrected = np.asarray(points, dtype=np.float64).copy()
    ranges = np.linalg.norm(corrected, axis=1)
    valid = ranges > 1e-6
    azimuth = np.arctan2(corrected[:, 1], corrected[:, 0])
    elevation = np.arctan2(
        corrected[:, 2], np.hypot(corrected[:, 0], corrected[:, 1]))
    delta = np.radians(np.asarray([
        bias_by_channel.get(int(channel), 0.0)
        for channel in channels
    ], dtype=np.float64))
    new_elevation = elevation + delta
    corrected[valid, 0] = ranges[valid] * np.cos(new_elevation[valid]) * np.cos(azimuth[valid])
    corrected[valid, 1] = ranges[valid] * np.cos(new_elevation[valid]) * np.sin(azimuth[valid])
    corrected[valid, 2] = ranges[valid] * np.sin(new_elevation[valid])
    return corrected


def _refit_and_measure(points, channels, frames, args):
    initial_normal, _ = _plane_from_weighted_points(
        points, np.ones(len(points)))
    basis = _plane_basis(initial_normal, points)
    plane = _balanced_plane(
        points, channels, basis,
        grid_deg=args.azimuth_grid_deg, iterations=args.irls_iterations)
    diagnostics = _channel_diagnostics(points, channels, frames, plane, args)
    diagnostics["mod4_sawtooth"] = _mod4_sawtooth(diagnostics["channels"])
    return plane, _metrics(points, channels, frames, plane), diagnostics


def _apply_bias_and_measure(rows, bias_by_side, args, executor=None):
    tasks = [
        (row["side"], row["bag"], row["wall"]["points"], row["wall"]["channels"],
         row["wall"]["frames"], row["metrics"], row["diagnostics"],
         bias_by_side.get(row["side"], {}), args)
        for row in rows
    ]
    mapped = list(executor.map(_refit_bias_task, tasks)) if executor is not None else [
        _refit_bias_task(t) for t in tasks
    ]
    result = {}
    for side, entry in mapped:
        result.setdefault(side, []).append(entry)
    return result



def _apply_elevation_and_measure(rows, bias_by_side, args):
    result = {}
    for row in rows:
        side = row["side"]
        wall = row["wall"]
        corrected_points = _correct_elevation_points(
            wall["points"], wall["channels"], bias_by_side.get(side, {}))
        corrected_plane, corrected_metrics, corrected_diagnostics = _refit_and_measure(
            corrected_points, wall["channels"], wall["frames"], args)
        result.setdefault(side, []).append(dict(
            bag=row["bag"], metrics_before=row["metrics"],
            metrics_after=corrected_metrics,
            diagnostics_before=row["diagnostics"],
            diagnostics_after=corrected_diagnostics,
            adjacent_jumps_before=row["diagnostics"]["adjacent_jumps_top10"],
            adjacent_jumps_after=corrected_diagnostics["adjacent_jumps_top10"],
        ))
    return result


def _robust_linear_trend(channels, values, iterations=5):
    x = np.asarray(channels, dtype=np.float64)
    y = np.asarray(values, dtype=np.float64)
    if len(x) < 4 or np.ptp(x) < 1e-9:
        return 0.0, float(np.median(y)) if len(y) else 0.0
    x_mean = float(np.mean(x))
    xc = x - x_mean
    w = np.ones(len(x), dtype=np.float64)
    slope, intercept = 0.0, float(np.median(y))
    for _ in range(iterations):
        A = np.column_stack((xc, np.ones_like(xc)))
        Aw = A * w[:, None]
        coef, _, _, _ = np.linalg.lstsq(Aw, y * w, rcond=None)
        slope, intercept = float(coef[0]), float(coef[1])
        resid = y - (slope * xc + intercept)
        scale = max(1.0, 1.4826 * float(np.median(np.abs(resid - np.median(resid)))))
        w = np.minimum(1.0, (1.345 * scale) / np.maximum(np.abs(resid), 1e-9))
    # Convert back to slope * ch + b0
    return slope, intercept - slope * x_mean


def _resolve_workers(requested, task_count):
    if task_count <= 1:
        return 1
    if requested is None or requested <= 0:
        cpu = os.cpu_count() or 2
        return max(1, min(task_count, cpu - 1))
    return max(1, min(task_count, int(requested)))


def estimate(inputs, args):
    t0 = time.monotonic()
    inputs = _expand_inputs(inputs)
    tasks = _discover_bag_tasks(inputs, args.topics, args)
    workers = _resolve_workers(getattr(args, "workers", 0), len(tasks))
    executor = ProcessPoolExecutor(max_workers=workers) if workers > 1 else None
    try:
        if executor is not None:
            print(f"并行处理 {len(tasks)} 个雷达大平面任务（workers={workers}，输入包数={len(inputs)}）...", flush=True)
            rows = list(executor.map(_process_bag_topic, tasks))
        else:
            rows = [_process_bag_topic(task) for task in tasks]
        grouped = defaultdict(list)
        for row in rows:
            grouped[row["side"]].append(row)

        # Detrend each bag's accepted channels individually before cross-bag median
        # so per-bag plane offset AND low-frequency plane-tilt slopes do not leak into YAML.
        detrend_mode = getattr(args, "detrend_mode", "linear")
        accepted = defaultdict(list)
        bag_centers = []
        for row in rows:
            valid_pairs = [
                (int(ch), float(diagnostic["range_bias_mm"]))
                for ch, diagnostic in sorted(row["diagnostics"]["channels"].items())
                if diagnostic["accepted"] and diagnostic["range_bias_mm"] is not None
            ]
            if detrend_mode == "linear" and len(valid_pairs) >= 4:
                chs = [p[0] for p in valid_pairs]
                vals = [p[1] for p in valid_pairs]
                slope, intercept = _robust_linear_trend(chs, vals)
            else:
                slope = 0.0
                intercept = float(np.median([p[1] for p in valid_pairs])) if valid_pairs else 0.0
            bag_centers.append(dict(
                bag=row["bag"], side=row["side"], detrend_mode=detrend_mode,
                slope_mm_per_ch=float(slope), intercept_mm=float(intercept),
            ))
            for channel, diagnostic in row["diagnostics"]["channels"].items():
                if diagnostic["accepted"] and diagnostic["range_bias_mm"] is not None:
                    ch_int = int(channel)
                    centered_item = dict(diagnostic)
                    centered_item["centered_range_bias_mm"] = float(
                        diagnostic["range_bias_mm"] - (slope * ch_int + intercept))
                    accepted[(row["side"], ch_int)].append(centered_item)

        raw_bias = {}
        cross_bag_rejected = []
        max_spread = getattr(args, "max_cross_bag_spread_mm", None)
        for (side, channel), diagnostics in sorted(accepted.items()):
            vals = [item["centered_range_bias_mm"] for item in diagnostics]
            if (max_spread is not None and max_spread > 0
                    and len(vals) >= 2 and (max(vals) - min(vals)) > max_spread):
                cross_bag_rejected.append(dict(
                    side=side, channel=int(channel),
                    values_mm=[float(v) for v in vals],
                    spread_mm=float(max(vals) - min(vals)),
                    reason=f"cross_bag_spread>{max_spread}mm",
                ))
                continue
            raw_bias.setdefault(side, {})[channel] = float(np.median(vals))
        centered_bias = {}
        radar_centers = {}
        for side, values in raw_bias.items():
            center = float(np.median(list(values.values())))
            radar_centers[side] = center
            centered_bias[side] = {
                int(channel): float(value - center)
                for channel, value in values.items()
            }

        raw_elevation = {}
        centered_elevation = {}
        elevation_corrected = {}
        if getattr(args, "check_elevation", False):
            for (side, channel), diagnostics in sorted(accepted.items()):
                values = [item["elevation_bias_deg"] for item in diagnostics
                          if item["elevation_bias_deg"] is not None]
                if values:
                    raw_elevation.setdefault(side, {})[channel] = float(np.median(values))
            for side, values in raw_elevation.items():
                center = float(np.median(list(values.values())))
                centered_elevation[side] = {
                    int(channel): float(value - center)
                    for channel, value in values.items()
                }
            elevation_corrected = _apply_elevation_and_measure(
                rows, centered_elevation, args)

        corrected = _apply_bias_and_measure(rows, centered_bias, args, executor=executor)
    finally:
        if executor is not None:
            executor.shutdown(wait=True)

    cross = _cross_bag_consistency(rows)
    elapsed_s = time.monotonic() - t0
    output = Path(args.output_dir).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    yaml_name = getattr(args, "yaml_name", "wall_channel_bias.yaml")
    yaml_path = output / yaml_name
    json_path = yaml_path.with_suffix(".json")

    yaml_path.write_text(yaml.safe_dump(
        {"radars": {
            side: {"bias_mm": values}
            for side, values in sorted(centered_bias.items())
        }},
        allow_unicode=True, sort_keys=False), encoding="utf-8")

    report_rows = []
    for row in rows:
        report_rows.append(_serializable_bag_row(dict(row)))
    config = {}
    for key, value in vars(args).items():
        if key == "output_dir":
            continue
        if isinstance(value, Path):
            config[key] = str(value)
        elif isinstance(value, (list, tuple)):
            config[key] = [str(item) if isinstance(item, Path) else item
                           for item in value]
        else:
            config[key] = value
    report = dict(
        inputs=[str(Path(path).expanduser().resolve()) for path in inputs],
        config=config,
        topics=[dict(bag=row["bag"], side=row["side"], topic=row["topic"])
                for row in rows],
        radars=dict(
            raw_bias_mm=raw_bias,
            centered_bias_mm=centered_bias,
            raw_elevation_bias_deg=raw_elevation,
            centered_elevation_bias_deg=centered_elevation,
            radar_center_mm=radar_centers,
            bag_center_mm=bag_centers,
            cross_bag_rejected=cross_bag_rejected,
            bags=report_rows,
        ),
        corrected_metrics=corrected,
        elevation_corrected_metrics=elevation_corrected,
        cross_bag_consistency=cross,
        v05_target_dir=args.v05_target_dir,
        notes=[
            "所有点云平面拟合与通道偏差均在雷达自身坐标系完成，未用外参变换点云。",
            "wall/floor 模式下若 bag 含 /tf_static，仅用旋转判断候选平面是否为竖直墙面或水平地面。",
            "每个 bag 先扣除自身已采纳通道中位数，再跨 bag 取中位数并最终中心化。",
            "输出 YAML 与 v05_channel_bias.py 的 radars.bias_mm 格式兼容。",
        ],
    )
    json_path.write_text(json.dumps(report, ensure_ascii=False, indent=2),
                         encoding="utf-8")
    print("\n=== 补偿结果汇总 ===")
    for side in sorted(centered_bias):
        entries = corrected.get(side, [])
        rms_b = np.mean([e["metrics_before"]["cumulative_rms_mm"] for e in entries])
        rms_a = np.mean([e["metrics_after"]["cumulative_rms_mm"] for e in entries])
        p95_b = np.mean([e["metrics_before"]["cumulative_p95_mm"] for e in entries])
        p95_a = np.mean([e["metrics_after"]["cumulative_p95_mm"] for e in entries])
        m4_b = [e["diagnostics_before"]["mod4_sawtooth"]["mod4_ptp_mm"] for e in entries
                if e["diagnostics_before"]["mod4_sawtooth"]["mod4_ptp_mm"] is not None]
        m4_a = [e["diagnostics_after"]["mod4_sawtooth"]["mod4_ptp_mm"] for e in entries
                if e["diagnostics_after"]["mod4_sawtooth"]["mod4_ptp_mm"] is not None]
        m4_str = (f"{np.mean(m4_b):.2f} -> {np.mean(m4_a):.2f} mm"
                  if m4_b and m4_a else "N/A")
        print(f"  {side:5s}: ch={len(centered_bias[side]):2d} | bags={len(entries)} | "
              f"RMS {rms_b:.2f} -> {rms_a:.2f} mm | P95 {p95_b:.2f} -> {p95_a:.2f} mm | "
              f"mod4 {m4_str}")
    print(f"Elapsed: {elapsed_s:.2f}s (workers={workers})")
    print(f"YAML: {yaml_path}")
    print(f"JSON: {json_path}")
    return yaml_path, json_path, report


def _build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path,
                        help="一个或多个 bag 目录，或包含多个 bag 子目录的父目录")
    parser.add_argument("--topics", default="auto",
                        help="auto 或逗号分隔雷达名，例如 front,left,right,top")
    parser.add_argument("--plane-mode", choices=("wall", "floor", "dominant"),
                        default="wall",
                        help="主平面筛选模式：wall（竖直大墙面，默认）、floor（地面）、dominant（最大平面）")
    parser.add_argument("--max-plane-candidates", type=int, default=4)
    parser.add_argument("--max-wall-distance-m", type=float, default=3.5)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--yaml-name", default="wall_channel_bias.yaml")
    parser.add_argument("--check-elevation", action="store_true",
                        help="额外运行俯仰角偏差对照评估（默认跳过以加快速度）")
    parser.add_argument("--v05-target-dir", default="")
    parser.add_argument("--min-range", type=float, default=0.5)
    parser.add_argument("--max-range", type=float)
    parser.add_argument("--azimuth-min", type=float)
    parser.add_argument("--azimuth-max", type=float)
    parser.add_argument("--elevation-min", type=float)
    parser.add_argument("--elevation-max", type=float)
    parser.add_argument("--plane-threshold-m", type=float, default=0.03)
    parser.add_argument("--ransac-iterations", type=int, default=300)
    parser.add_argument("--ransac-points", type=int, default=150000)
    parser.add_argument("--min-ransac-inliers", type=int, default=1000)
    parser.add_argument("--edge-quantile", type=float, default=0.10)
    parser.add_argument("--edge-margin-m", type=float, default=0.0)
    parser.add_argument("--azimuth-grid-deg", type=float, default=2.0)
    parser.add_argument("--irls-iterations", type=int, default=5)
    parser.add_argument("--incidence-min", type=float, default=0.60)
    parser.add_argument("--elevation-denominator-min", type=float, default=0.05)
    parser.add_argument("--min-channel-points", type=int, default=200)
    parser.add_argument("--min-frame-channel-points", type=int, default=10)
    parser.add_argument("--max-half-disagreement-mm", type=float, default=5.0)
    parser.add_argument("--max-horizontal-disagreement-mm", type=float, default=12.0,
                        help="同通道墙面左/中/右三段中位差上限（mm），<=0 表示不启用")
    parser.add_argument("--max-cross-bag-spread-mm", type=float, default=10.0,
                        help="同一通道跨多包去趋势后极差上限（mm），<=0 表示不启用")
    parser.add_argument("--detrend-mode", choices=("linear", "median"), default="linear",
                        help="逐包去趋势模式：linear（扣除截距+线性斜率，防平面倾角耦合，默认）或 median（仅扣中位数）")
    parser.add_argument("--workers", type=int, default=0,
                        help="并行工作进程数：0=自动按 CPU 核数并行，1=串行")
    parser.add_argument("--random-seed", type=int, default=0)
    return parser


def main(argv=None):
    parser = _build_parser()
    args = parser.parse_args(argv)
    if args.output_dir is None:
        expanded = _expand_inputs(args.bags)
        parents = [Path(path).expanduser().resolve().parent for path in expanded]
        common = Path(os.path.commonpath([str(path) for path in parents]))
        args.output_dir = common / "wall_channel_bias_results"
    estimate(args.bags, args)


if __name__ == "__main__":
    main()

