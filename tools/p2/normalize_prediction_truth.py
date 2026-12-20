#!/usr/bin/env python3
"""Prepare independent reference traces for a read-only replay of archived P2 trials."""
import argparse
from bisect import bisect_right
import csv
from hashlib import file_digest
import json
from math import hypot
from pathlib import Path


def sha(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def references(path):
    with path.open() as stream:
        if path.suffix == ".jsonl":
            yield from map(json.loads, stream)
        else:
            for row in csv.DictReader(stream):
                yield {"window": row["window"], "stamp_ns": int(row["stamp_ns"]),
                       "visibility": json.loads(row["truth"])}


def convert(trial, family, output):
    manifest = trial / "evaluation-manifest.json"
    first = json.loads(manifest.read_text())
    windows = sorted(first["windows"], key=lambda w: w["start_ns"])
    starts = [w["start_ns"] for w in windows]
    index = {w["id"]: w for w in windows}
    if any(a["end_ns"] > b["start_ns"] for a, b in zip(windows, windows[1:])):
        raise ValueError("overlapping archived windows")
    source = "E2_RECORDED_SIM_SENSOR"
    dataset = {"schema": "cmr.p2.prediction-eval/1", "frame_id": "odom",
               "reference": "Gazebo model centers expressed in odom via archived initial translation",
               "sequences": [{"id": w["id"], "start_ns": w["start_ns"], "end_ns": w["end_ns"],
                              "group": f"{first['run_id']}/{w['id']}", "split": "development",
                              "seed": w["seed"], "duration_s": (w["end_ns"] - w["start_ns"]) / 10**9,
                              "family": family, "source": source} for w in windows]}
    output.mkdir(parents=True, exist_ok=False)
    raw_truth = trial / "run/runtime/p2-truth.jsonl"
    raw_anchors = trial / "evaluation/observations.jsonl"
    if not raw_anchors.is_file():
        raw_anchors = trial / "evaluation/frames.csv"
    x, y = first["world_from_odom_xy"]
    raw_counts = {"truth": 0, "anchors": 0}
    with raw_truth.open() as poses, (output / "truth.jsonl").open("x") as dest:
        previous = None
        for row in map(json.loads, poses):
            pose = row["protobuf"]
            value = pose["header"].get("stamp", {})
            stamp = int(value.get("sec", 0)) * 10**9 + int(value.get("nsec", 0))
            j = bisect_right(starts, stamp) - 1
            if j < 0 or stamp > windows[j]["end_ns"]:
                continue
            if previous == stamp:
                continue
            if previous is not None and stamp < previous:
                raise ValueError("unsorted Gazebo pose stamps")
            previous = stamp
            for model in pose["pose"]:
                name = model["name"]
                if name in windows[j]["target_names"]:
                    p = model["position"]
                    row = {"sequence": windows[j]["id"], "stamp_ns": stamp, "target": name,
                           "xy": [p.get("x", 0) - x, p.get("y", 0) - y]}
                    print(json.dumps(row, allow_nan=False), file=dest)
                    raw_counts["truth"] += 1
    with (output / "anchors.jsonl").open("x") as dest:
        for row in references(raw_anchors):
            w = index[row["window"]]
            targets = {}
            for name, item in row["visibility"].items():
                beams = item["visible_beams"]
                xy = item["position"]
                distance = hypot(*xy) if xy is not None else None
                distance_band = ("unknown" if distance is None else
                                 "<1m" if distance < 1 else "1–2m" if distance < 2 else "≥2m")
                targets[name] = {
                    "visibility": "hidden" if not beams else "partial" if item["visible_fraction"] < 1 else "visible",
                    "occlusion_band": str(w["hidden_ms"]) + "ms"
                    if "hidden_ms" in w and name == "p202_target" else "none",
                    "distance_band": distance_band}
            print(json.dumps({"sequence": row["window"], "stamp_ns": row["stamp_ns"], "targets": targets}),
                  file=dest)
            raw_counts["anchors"] += 1
    for name in raw_counts:
        file = output / (name + ".jsonl")
        dataset[name] = {"path": file.name, "sha256": sha(file), "records": raw_counts[name]}
    dataset["archived_inputs"] = {str(p.resolve()): sha(p) for p in (manifest, raw_truth, raw_anchors)}
    bag = trial / "run/bag"
    dataset["raw_bag"] = {str(p.resolve()): sha(p) for p in sorted(bag.iterdir()) if p.is_file()}
    dataset["split_reason"] = "Previously evaluated archives are development-only; 10 s occlusion windows do not count as 30 s cohorts."
    (output / "dataset.json").write_text(json.dumps(dataset, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("family", choices=("crossing", "occlusion"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    convert(args.trial, args.family, args.output)


if __name__ == "__main__":
    main()
