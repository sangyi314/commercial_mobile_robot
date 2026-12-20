#!/usr/bin/env python3
"""Compare legacy and current G03 tracks by the same recorded scans and truth stamps."""
import argparse
from collections import Counter, defaultdict
from math import dist
import json
from pathlib import Path

from tools.p2.evaluate_prediction import digest, match, rows


def evaluate(trial, old_path, current_path, inputs_path, output):
    frames = {r["stamp_ns"]: r for r in rows(current_path) if r["status"] in (0, 1)}
    old = {r["reference_time_ns"]: r for r in rows(old_path) if r["kind"] == "committed"}
    inputs = {r["stamp_ns"]: r for r in rows(inputs_path)}
    observations = trial / "evaluation/observations.jsonl"
    design = json.loads((trial / "evaluation-manifest.json").read_text())
    windows = {r["id"]: r for r in design["windows"]}
    totals, buckets, losses = Counter(), defaultdict(Counter), Counter()
    last = {}
    switches = Counter()
    with output.with_suffix(".jsonl").open("x") as samples:
        for row in rows(observations):
            stamp = row["stamp_ns"]
            window = windows[row["window"]]
            batch = frames.get(stamp, {})
            legacy = old.get(stamp, {})
            current_tracks = [t for t in batch.get("tracks", []) if "points" in t]
            legacy_tracks = [t for t in legacy.get("tracks", []) if t["age_eligible"] and legacy["health"] == 0]
            det = inputs.get(stamp, {}).get("detections", [])
            truth = {k: v["position"] for k, v in row["visibility"].items() if v["visible_beams"] >= 3}
            if not truth:
                continue
            new_pairs = match(truth, [t["state"][:2] for t in current_tracks])
            old_pairs = match(truth, [t["state"][:2] for t in legacy_tracks])
            det_pairs = match(truth, [d[:2] for d in det if d[-1] != 0])
            detected = [i + 1 for i, d in enumerate(det) if d[-1] != 0]
            counts = Counter(visible=len(truth), original_live=len(row["matches"]),
                             legacy_replay=len(old_pairs), current_replay=len(new_pairs),
                             detector_matched=len(det_pairs), frames=int(bool(batch)))
            totals.update(counts)
            buckets[str(window.get("hidden_ms", "crossing"))].update(counts)
            for mode, pairs, tracks, key in (("current_replay", new_pairs, current_tracks, "id"),
                                             ("legacy_replay", old_pairs, legacy_tracks, "track_id")):
                for name, idx in pairs.items():
                    tie = (mode, row["window"], name)
                    track_id = tracks[idx][key]
                    switches[mode] += int(tie in last and last[tie] != track_id)
                    last[tie] = track_id
            for name in set(row["matches"]) - set(new_pairs):
                target = truth[name]
                tentative = [t["id"] for t in batch.get("tracks", [])
                             if t["lifecycle"] == 0 and dist(t["state"][:2], target) <= .30]
                aged = [t["id"] for t in batch.get("tracks", [])
                        if t["lifecycle"] != 0 and "points" not in t and dist(t["state"][:2], target) <= .30]
                edges = [e for e in batch.get("constraints", [])
                         if name in det_pairs and e[1] == detected[det_pairs[name]]]
                if not batch:
                    cause = "no_committed_frame"
                elif name not in det_pairs:
                    cause = "no_same_input_detection"
                elif tentative:
                    cause = "tentative_track"
                elif aged:
                    cause = "over_age"
                elif any(e[5] for e in edges):
                    cause = "ambiguous_edges"
                elif not any(e[3] and e[4] for e in edges):
                    cause = "no_edge_through_both_gates"
                else:
                    cause = "spatial_match_failure"
                losses[cause] += 1
                print(json.dumps({"stamp_ns": stamp, "window": window["id"], "truth_id": name,
                    "cause": cause, "tentative_ids": tentative, "aged_ids": aged,
                    "edges": edges, "legacy_live": row["matches"][name],
                    "current_usable": [t["id"] for t in current_tracks]}), file=samples)
    report = {"same_visible_denominator": dict(totals), "by_hidden_ms": buckets,
              "legacy_live_match_missing_in_current": losses, "id_switches": switches,
              "reference": "Original archived E2 visible surface centroids and 0.30 m gate",
              "comparison_scope": "A/B offline core on the same recorded detections; original live match recorded separately",
              "input_sha256": {str(f): digest(f) for f in (observations, old_path, current_path, inputs_path)}}
    output.write_text(json.dumps(report, indent=2) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for field in ("trial", "legacy", "current", "input", "output"):
        ap.add_argument(field, type=Path)
    args = ap.parse_args()
    evaluate(args.trial, args.legacy, args.current, args.input, args.output)


if __name__ == "__main__":
    main()
