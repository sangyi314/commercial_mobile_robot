#!/usr/bin/env python3
"""Normalize closed Runner captures using independent Gazebo fixture poses and raw scans."""
import argparse
from bisect import bisect_left, bisect_right
import json
from math import atan2, cos, floor, hypot, sin
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import LaserScan

from tools.p2.evaluate_prediction import NS, digest, rows, truth_at

TARGETS = {"static": ("p202_target",), "crossing": ("p202_target", "p202_second"),
           "head_on": ("p202_target",), "occlusion": ("p202_target", "p202_occluder"),
           "sharp_turn": ("p202_target",), "stop_go": ("p202_target",)}


def scans(bag):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=["/scan"]))
    while reader.has_next():
        _, raw, _ = reader.read_next()
        msg = deserialize_message(raw, LaserScan)
        first = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
        last = first + floor(max(0, len(msg.ranges) - 1) * (msg.time_increment * NS) + .5)
        yield last, msg


def visible_beams(scan, laser, heading, center, radius):
    distance = np.asarray(scan.ranges)
    angle = heading + scan.angle_min + scan.angle_increment * np.arange(len(distance))
    delta = np.asarray(center) - laser
    along = delta[0] * np.cos(angle) + delta[1] * np.sin(angle)
    across_sq = (delta @ delta) - along * along
    hit = along - np.sqrt(np.maximum(0., radius * radius - across_sq))
    geometric = (along > 0.) & (across_sq <= radius * radius) & (hit >= scan.range_min) & (hit <= scan.range_max)
    # This labels actual returns near an independently known cylinder surface.
    measured = geometric & np.isfinite(distance) & (np.abs(distance - hit) <= .04)
    return int(np.sum(measured)), int(np.sum(geometric))


def capture_windows(run):
    design = run / "runtime/p2-dataset-windows.json"
    if design.is_file():
        return json.loads(design.read_text())
    window = json.loads((run / "runtime/p2-hold.json").read_text())
    family = window["scene"]["kind"]
    if family == "static":
        raise ValueError("a stationary integration trial does not exercise ego motion")
    return [{**window, "id": run.name + "-development-pilot", "family": family,
             "split": "development", "occlusion_ms": None}]


def convert(run, output):
    output.mkdir(parents=True, exist_ok=False)
    source = run / "runtime/p2-fixture-truth.jsonl"
    windows = capture_windows(run)
    starts = [w["start_ns"] for w in windows]
    if any(a["end_ns"] > b["start_ns"] for a, b in zip(windows, windows[1:])):
        raise ValueError("overlapping acquisition windows")
    raw = {row["stamp_ns"]: row["poses"] for row in rows(source)}
    stamps = sorted(raw)
    robot = "turtlebot3_waffle"
    first = raw[stamps[0]][robot]
    x, y = first[1:3]
    yaw = 2 * atan2(first[3], first[4])
    odom = np.array([[cos(yaw), sin(yaw)], [-sin(yaw), cos(yaw)]])
    poses = {}
    for name in (robot, "p202_target", "p202_second", "p202_occluder"):
        selected = [t for t in stamps if name in raw[t]]
        xy = np.array([raw[t][name][1:3] for t in selected])
        poses[name] = selected, xy
    radii = json.loads((run / "runtime/p2-fixture-actors.json").read_text())["radii"]
    record = {"schema": "cmr.p2.prediction-eval/1", "frame_id": "odom",
              "source_level": "E2_RECORDED_SIM_SENSOR",
              "reference": "Gazebo model centers from independent transport, transformed at the stationary origin",
              "world_from_odom_xy_yaw": [x, y, yaw],
              "visibility": "number of real scan returns within 0.04 m of independently intersected fixture cylinders",
              "sequences": []}
    with (output / "truth.jsonl").open("x") as dest:
        for w in windows:
            names = TARGETS[w["family"]]
            first_i = bisect_left(stamps, w["start_ns"])
            last_i = bisect_right(stamps, w["end_ns"])
            subset = stamps[first_i:last_i]
            if not subset:
                raise ValueError("missing independent pose interval")
            for t in subset:
                pose = raw[t][robot]
                rotation = abs(2 * atan2(pose[3], pose[4]) - yaw)
                if hypot(pose[1]-x, pose[2]-y) > .03 or rotation > .03:
                    raise ValueError("stationary ground-truth origin does not apply to this run")
                for name in names:
                    target = raw[t].get(name)
                    if target is None:
                        continue
                    xy = odom @ [target[1]-x, target[2]-y]
                    print(json.dumps({"sequence": w["id"], "target": name,
                                      "stamp_ns": t, "xy": xy.tolist()}), file=dest)
            record["sequences"].append({"id": w["id"], "group": w["id"], "split": w["split"],
                "start_ns": w["start_ns"], "end_ns": w["end_ns"],
                "family": w["family"],
                "source": "E2_RECORDED_SIM_SENSOR", "targets": list(names)})
    count = 0
    with (output / "anchors.jsonl").open("x") as dest:
        for t, scan in scans(run / "bag"):
            i = bisect_right(starts, t) - 1
            if i < 0 or t >= windows[i]["end_ns"]:
                continue
            w = windows[i]
            laser = np.array([x - .064 * cos(yaw), y - .064 * sin(yaw)])
            metadata = {}
            for name in TARGETS[w["family"]]:
                at = truth_at(poses[name], t)
                if at is None:
                    metadata[name] = {"visibility": "unknown"}
                    continue
                measured, total = visible_beams(scan, laser, yaw, at, radii[name])
                distance = float(np.linalg.norm(at-laser))
                metadata[name] = {"visibility": "hidden" if measured == 0 else
                                  "partial" if measured < total else "visible",
                                  "distance_band": "<1m" if distance < 1 else "1–2m" if distance < 2 else "≥2m",
                                  "occlusion_band": str(w.get("occlusion_ms") or "none"),
                                  "visible_beams": measured, "geometric_beams": total}
            print(json.dumps({"sequence": w["id"], "stamp_ns": t, "targets": metadata}), file=dest)
            count += 1
    if count == 0:
        raise ValueError("no raw scan anchors")
    for name in ("truth", "anchors"):
        path = output / (name + ".jsonl")
        record[name] = {"path": path.name, "sha256": digest(path)}
    record["raw_anchors"] = count
    record["independent_pose"] = {"path": str(source), "sha256": digest(source)}
    record["raw_bag"] = {str(p): digest(p) for p in sorted((run / "bag").iterdir()) if p.is_file()}
    (output / "dataset.json").write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    convert(args.run, args.output)


if __name__ == "__main__":
    main()
