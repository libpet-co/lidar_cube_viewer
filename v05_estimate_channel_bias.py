#!/usr/bin/env python3
"""Estimate per-channel LiDAR range bias from one six-bag V05 capture."""

from __future__ import annotations

import argparse
from collections import defaultdict
from pathlib import Path
import json
import os
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from lidar_cube_core import Transform
from v02_batch import PARAMS, SLOTS, discover, preview
from v03_selection import prepare
from experimental_oneface.channel import fetch


INTERSECTION_MARGIN_M = 0.02
INCIDENCE_MIN = 0.25
HALF_DISAGREEMENT_MAX_MM = 5.0
MIN_CHANNEL_SAMPLES = 30


def _progress(message):
    print(message, flush=True)


def _mount_from_provenance(value):
    return Transform(
        Rotation.from_quat(np.asarray(value["quaternion_xyzw"], dtype=float)),
        np.asarray(value["translation"], dtype=float),
    )


def _plane_in_sensor(face, mount):
    rotation = mount.rotation.as_matrix()
    normal_world = np.asarray(face.normal, dtype=float)
    offset_world = float(face.offset)
    normal_sensor = rotation.T @ normal_world
    offset_sensor = offset_world + float(normal_world @ mount.translation)
    length = np.linalg.norm(normal_sensor)
    return normal_sensor / length, offset_sensor / length


def _face_samples(points_front, channels, frames, faces, face_index, mounts):
    normals = np.asarray([face.normal for face in faces], dtype=float)
    offsets = np.asarray([face.offset for face in faces], dtype=float)
    residuals = points_front @ normals.T + offsets
    own = np.argmin(np.abs(residuals), axis=1)
    face = faces[face_index]
    threshold = float(face.distance_threshold or 0.02)
    keep = (own == face_index) & (np.abs(residuals[:, face_index]) <= threshold)

    for other_index, other in enumerate(faces):
        if other_index == face_index:
            continue
        sine = np.linalg.norm(np.cross(normals[face_index], normals[other_index]))
        if sine > 1e-6:
            distance_to_line = np.abs(residuals[:, other_index]) / sine
            keep &= distance_to_line >= INTERSECTION_MARGIN_M

    mount = mounts
    points_sensor = mount.inverse().apply(points_front[keep])
    channel_values = channels[keep]
    frame_values = frames[keep]
    normal_sensor, offset_sensor = _plane_in_sensor(face, mount)
    ranges = np.linalg.norm(points_sensor, axis=1)
    valid = ranges > 1e-6
    rays = np.zeros_like(points_sensor)
    rays[valid] = points_sensor[valid] / ranges[valid, None]
    incidence = np.abs(rays @ normal_sensor)
    valid &= incidence >= INCIDENCE_MIN
    ray_normal = rays @ normal_sensor
    bias = 1000.0 * (
        points_sensor @ normal_sensor + offset_sensor
    ) / ray_normal
    return bias[valid], channel_values[valid], frame_values[valid]


def estimate(data_root, output_yaml, report_json=None, params=None):
    data_root = Path(data_root).expanduser().resolve()
    output_yaml = Path(output_yaml).expanduser().resolve()
    if report_json is None:
        report_json = output_yaml.with_suffix(".json")
    else:
        report_json = Path(report_json).expanduser().resolve()

    saved_env = {name: os.environ.get(name) for name in
                 ("V05_CHANNEL_BIAS_YAML", "V05_CORRECTED_BAG_DIR")}
    os.environ.pop("V05_CHANNEL_BIAS_YAML", None)
    os.environ.pop("V05_CORRECTED_BAG_DIR", None)
    try:
        found = discover(data_root)
        previews = []
        for slot in SLOTS:
            candidates = found.get(slot, [])
            if len(candidates) != 1:
                raise ValueError(
                    f"{slot} 需要恰好一个 bag，当前发现 {len(candidates)} 个")
            previews.append(preview(candidates[0], slot, use_map=True))

        active_params = dict(PARAMS)
        if params:
            active_params.update(params)
        observations, selection = prepare(
            previews, active_params, _progress, lambda: False,
            pool=None, face_first=False)
    finally:
        for name, value in saved_env.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value

    estimates = defaultdict(list)
    diagnostics = []
    for view in previews:
        clouds, planes, stats, pairs = observations[view.slot]
        provenance = clouds.provenance
        mounts = {
            side: _mount_from_provenance(value)
            for side, value in provenance["front_from_sensor"].items()
        }
        for side, faces in planes.items():
            bag_path = str(view.bag)
            points_front, channels, frames, _ = fetch(
                bag_path, side, mounts[side], view.bounds)
            for face_index, face in enumerate(faces):
                values, point_channels, point_frames = _face_samples(
                    points_front, channels, frames, faces, face_index, mounts[side])
                if not len(values):
                    continue
                for channel in np.unique(point_channels):
                    selected = point_channels == channel
                    channel_values = values[selected]
                    channel_frames = point_frames[selected]
                    if len(channel_values) < MIN_CHANNEL_SAMPLES:
                        diagnostics.append(dict(
                            slot=view.slot, side=side, face=face_index,
                            channel=int(channel), samples=int(len(channel_values)),
                            accepted=False, reason="fewer than 30 valid samples"))
                        continue
                    split = np.median(channel_frames)
                    first = channel_values[channel_frames <= split]
                    second = channel_values[channel_frames > split]
                    if not len(first) or not len(second):
                        diagnostics.append(dict(
                            slot=view.slot, side=side, face=face_index,
                            channel=int(channel), samples=int(len(channel_values)),
                            accepted=False, reason="missing first or second half"))
                        continue
                    first_median = float(np.median(first))
                    second_median = float(np.median(second))
                    disagreement = abs(first_median - second_median)
                    row = dict(
                        slot=view.slot, side=side, face=face_index,
                        channel=int(channel), samples=int(len(channel_values)),
                        first_samples=int(len(first)), second_samples=int(len(second)),
                        first_median_mm=first_median,
                        second_median_mm=second_median,
                        half_disagreement_mm=float(disagreement),
                        median_mm=float(np.median(channel_values)),
                        accepted=disagreement <= HALF_DISAGREEMENT_MAX_MM,
                    )
                    diagnostics.append(row)
                    if row["accepted"]:
                        estimates[(side, int(channel))].append(row)

    raw = {}
    for (side, channel), rows in sorted(estimates.items()):
        medians = np.asarray([row["median_mm"] for row in rows], dtype=float)
        samples = sum(row["samples"] for row in rows)
        raw.setdefault(side, {})[channel] = dict(
            bias_mm=float(np.median(medians)),
            observations=len(rows),
            samples=int(samples),
            median_abs_deviation_mm=float(
                np.median(np.abs(medians - np.median(medians))))
        )

    centered = {}
    for side, channels in raw.items():
        center = float(np.median([row["bias_mm"] for row in channels.values()]))
        centered[side] = {
            int(channel): float(row["bias_mm"] - center)
            for channel, row in channels.items()
        }
        for channel, row in channels.items():
            row["radar_median_mm"] = center
            row["centered_bias_mm"] = centered[side][channel]

    result = {
        "radars": {
            side: {"bias_mm": values}
            for side, values in sorted(centered.items())
        }
    }
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    output_yaml.write_text(
        yaml.safe_dump(result, allow_unicode=True, sort_keys=False),
        encoding="utf-8")
    report = dict(
        data_root=str(data_root),
        output_yaml=str(output_yaml),
        observations=raw,
        centered_bias_mm=centered,
        diagnostics=diagnostics,
        selection=selection,
    )
    report_json.parent.mkdir(parents=True, exist_ok=True)
    report_json.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return result, report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data_root", type=Path)
    parser.add_argument("output_yaml", type=Path)
    parser.add_argument("--report-json", type=Path)
    args = parser.parse_args(argv)
    estimate(args.data_root, args.output_yaml, args.report_json)


if __name__ == "__main__":
    main()

