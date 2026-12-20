#!/usr/bin/env python3
"""Score fixed-grid forecasts against independent, time-aligned target trajectories."""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from hashlib import file_digest
import json
from math import isfinite, pi
from pathlib import Path
import resource
import time

import numpy as np
from scipy.optimize import linear_sum_assignment

NS = 10**9
OFFSETS = tuple(i * 500_000_000 for i in range(7))
MAX_TRUTH_GAP_NS = 50_000_000
MATCH_GATE_M = .30
CHI2_95_2D = 5.99146
FAMILIES = {"static_ego", "crossing", "head_on", "occlusion", "sharp_turn", "stop_go"}


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def rows(path):
    with path.open() as stream:
        yield from map(json.loads, stream)


def load_manifest(path):
    manifest = json.loads(path.read_text())
    if manifest["schema"] != "cmr.p2.prediction-eval/1" or manifest["frame_id"] != "odom":
        raise ValueError("unknown evaluation contract")
    files = {}
    for name in ("truth", "anchors"):
        ref = manifest[name]
        files[name] = (path.parent / ref["path"]).resolve()
        if digest(files[name]) != ref["sha256"]:
            raise ValueError(f"{name} hash mismatch")
    sequences, groups = {}, {}
    for sequence in manifest["sequences"]:
        ident, group, split = sequence["id"], sequence["group"], sequence["split"]
        if (ident in sequences or not group or split not in {"development", "calibration", "test"}
                or groups.setdefault(group, split) != split
                or sequence["family"] not in FAMILIES
                or not 0 < sequence["start_ns"] < sequence["end_ns"]):
            raise ValueError("duplicate sequence, invalid split or group leakage")
        sequences[ident] = sequence
    return files, sequences


def load_truth(path, sequences):
    truth = defaultdict(list)
    for row in rows(path):
        segment, ident, stamp = row["sequence"], row["target"], row["stamp_ns"]
        span = sequences[segment]
        if (not span["start_ns"] <= stamp <= span["end_ns"] or not ident
                or len(row["xy"]) != 2 or not all(map(isfinite, row["xy"]))):
            raise ValueError("invalid independent truth")
        truth[segment, ident].append((stamp, row["xy"]))
    result = {}
    for key, series in truth.items():
        times, xy = map(list, zip(*sorted(series), strict=True))
        if len(times) != len(set(times)):
            raise ValueError(f"duplicate truth stamp for {key}")
        result[key] = times, np.asarray(xy, dtype=float)
    return result


def truth_at(series, stamp):
    if series is None:
        return None
    times, xy = series
    i = bisect_left(times, stamp)
    if i < len(times) and times[i] == stamp:
        return xy[i]
    if i == 0 or i == len(times) or times[i] - times[i-1] > MAX_TRUTH_GAP_NS:
        return None
    weight = (stamp - times[i-1]) / (times[i] - times[i-1])
    return xy[i-1] + weight * (xy[i] - xy[i-1])


def match(truth_position, positions):
    """Maximum-cardinality matching inside a fixed metric gate, then minimize distance."""
    if not truth_position or not positions:
        return {}
    names = sorted(truth_position)
    real = len(positions)
    a = np.asarray([truth_position[name] for name in names])
    raw = np.linalg.norm(a[:, None, :] - np.asarray(positions)[None, :, :], axis=2)
    penalty = 1 + MATCH_GATE_M * min(len(names), real)
    costs = np.column_stack((np.where(raw <= MATCH_GATE_M, raw, np.inf),
                             np.full((len(names), len(names)), penalty)))
    i, j = linear_sum_assignment(costs)
    return {names[row]: int(column) for row, column in zip(i, j, strict=True) if column < real}


def ellipse(delta, flat):
    matrix = np.asarray(flat, dtype=float).reshape(2, 2)
    if not np.isfinite(matrix).all() or not np.allclose(matrix, matrix.T, atol=1e-12, rtol=1e-10):
        return None, None, None
    try:
        root = np.linalg.cholesky(matrix)
    except np.linalg.LinAlgError:
        # A singular PSD matrix has no invertible 2D error ellipse.
        return None, None, None
    scaled = np.linalg.solve(root, delta)
    distance2 = float(scaled @ scaled)
    area = float(pi * CHI2_95_2D * root[0, 0] * root[1, 1])
    if not isfinite(distance2) or not isfinite(area):
        return None, None, None
    return distance2 <= CHI2_95_2D, area, distance2


def psd2(flat):
    if len(flat) != 4 or not all(map(isfinite, flat)):
        return False
    a, b, c, d = flat
    scale = max(map(abs, flat))
    return a >= 0 and d >= 0 and (scale == 0 or (
        abs(b - c) <= 1e-9 * scale and (a/scale) * (d/scale) >= (b/scale)**2 - 1e-12))


def eligible(track, stamp):
    if "points" not in track:
        return False
    observed, expiry = track["last_observed_ns"], track["expiry_ns"]
    return (0 < observed <= stamp < expiry <= min(stamp + 200_000_000, observed + NS)
            and tuple(p["offset_ns"] for p in track["points"]) == OFFSETS
            and all(len(p["xy"]) == 2 and psd2(p["cov"]) and all(map(isfinite, p["xy"])) for p in track["points"]))


def age_bucket(seconds):
    if seconds is None:
        return "missing"
    if seconds < .2:
        return "[0,.2)"
    if seconds < .5:
        return "[.2,.5)"
    return "[.5,1)"


def describe(values):
    if not values:
        return {"n": 0}
    p50, p95 = np.quantile(values, [.5, .95])
    return {"n": len(values), "p50": float(p50), "p95": float(p95),
            "mean": float(np.mean(values)), "max": float(max(values))}


def fraction(n, d):
    return {"numerator": n, "denominator": d, "fraction": n / d if d else None}


def point_summary(samples):
    known = [p for p in samples if p["truth_known"]]
    distances = [p["error_m"] for p in known if p["error_m"] is not None]
    ellipses = [p for p in known if p["covered"] is not None]
    covered = sum(p["covered"] for p in ellipses)
    return {"available": fraction(len(distances), len(known)),
            "coverage_conditional": fraction(covered, len(ellipses)),
            "coverage_all": fraction(covered, len(known)),
            "truth_missing": len(samples) - len(known),
            "ellipse_unavailable_with_paired_position": len(distances) - len(ellipses),
            "error_m": describe(distances), "ellipse_area_m2": describe([p["area_m2"] for p in ellipses])}


def bootstrap(samples):
    # Entire base trajectory groups, never individual anchors, are resampled.
    totals = defaultdict(lambda: [0, 0])
    for row in samples:
        counts = totals[row["group"]]
        counts[0] += row["covered"] is True
        counts[1] += row["truth_known"]
    if len(totals) < 5:
        return {"groups": len(totals), "status": "INSUFFICIENT_GROUPS"}
    counts = np.asarray(list(totals.values()))
    rng = np.random.default_rng(20261113)
    draw = counts[rng.integers(len(counts), size=(2000, len(counts)))].sum(axis=1)
    draw = draw[draw[:, 1] > 0]
    return {"groups": len(totals), "rounds": 2000, "seed": 20261113,
            "coverage_all_ci95": np.quantile(draw[:, 0] / draw[:, 1], [.025, .975]).tolist()
            if len(draw) else None}


def plot(points, summary, output):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    h = [ns / NS for ns in OFFSETS]
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True, layout="constrained")
    for metric, label in (("coverage_conditional", "Given valid ellipse"),
                          ("coverage_all", "All truth samples"), ("available", "Position available")):
        ax[0].plot(h, [summary[str(k)][metric]["fraction"] for k in OFFSETS], "o-", label=label)
    ax[0].axhline(.95, ls=":", color=".5")
    ax[0].set(ylabel="Fraction", ylim=(0, 1.04))
    ax[0].legend(loc="best")
    for metric in ("p50", "p95"):
        ax[1].plot(h, [summary[str(k)]["error_m"].get(metric) for k in OFFSETS], "o-", label=metric)
    ax[1].set(xlabel="Prediction horizon [s]", ylabel="Distance [m]")
    ax[1].legend()
    for panel in ax:
        panel.grid(alpha=.25)
    fig.savefig(output / "horizon.png", dpi=160)
    plt.close(fig)
    groups = defaultdict(list)
    for row in points:
        if row["offset_ns"] == OFFSETS[-1] and row["error_m"] is not None:
            groups[row["visibility"]].append(row["error_m"])
    if not groups:
        return
    fig, ax = plt.subplots(figsize=(8, 4), layout="constrained")
    ax.boxplot(list(groups.values()), labels=list(groups), showfliers=True)
    ax.set(ylabel="FDE [m]", xlabel="Independent visibility at forecast origin")
    fig.savefig(output / "visibility.png", dpi=160)
    plt.close(fig)


def evaluate(manifest, predictions_path, output, split, figures=True):
    started = time.perf_counter()
    files, sequences = load_manifest(manifest)
    truth = load_truth(files["truth"], sequences)
    predictions = {}
    for row in rows(predictions_path):
        stamp = row["stamp_ns"]
        if row["status"] in (0, 1):
            if stamp in predictions or len({t["id"] for t in row["tracks"]}) != len(row["tracks"]):
                raise ValueError("duplicate forecast stamp or ID")
            predictions[stamp] = row["tracks"]
    output.mkdir(parents=True, exist_ok=False)
    sums, horizons, strata = [], defaultdict(list), defaultdict(list)
    seen, counts = set(), Counter()
    with (output / "points.jsonl").open("x") as point_log, (output / "anchors.jsonl").open("x") as anchor_log:
        for anchor in rows(files["anchors"]):
            sequence, stamp = anchor["sequence"], anchor["stamp_ns"]
            span = sequences[sequence]
            if span["split"] != split:
                continue
            if (sequence, stamp) in seen or not span["start_ns"] <= stamp < span["end_ns"]:
                raise ValueError("duplicate anchor or outside declared sequence")
            seen.add((sequence, stamp))
            refs = anchor["targets"]
            positions = {name: truth_at(truth.get((sequence, name)), stamp) for name in refs}
            candidates = predictions.get(stamp, [])
            available = [p for p in candidates if eligible(p, stamp)]
            pairs = match({k: q for k, q in positions.items() if q is not None},
                          [p["points"][0]["xy"] for p in available])
            counts.update({"snapshots_present": int(stamp in predictions), "expected_targets": len(refs),
                           "matched": len(pairs), "predictions_present": len(available),
                           "predictions_unmatched": len(available) - len(pairs),
                           "tentative": sum(p["lifecycle"] == 0 for p in candidates),
                           "ineligible_or_invalid": len(candidates) - len(available)})
            for name, metadata in sorted(refs.items()):
                series = truth.get((sequence, name))
                pred = available[pairs[name]] if name in pairs else None
                age = (stamp - pred["last_observed_ns"]) / NS if pred else None
                record = {"sequence": sequence, "group": span["group"], "family": span["family"],
                          "source": span["source"], "stamp_ns": stamp, "target": name,
                          "track_id": pred["id"] if pred else None, "age_s": age,
                          "visibility": metadata.get("visibility", "unknown"),
                          "occlusion_band": metadata.get("occlusion_band", "unknown"),
                          "distance_band": metadata.get("distance_band", "unknown")}
                result = []
                for i, offset in enumerate(OFFSETS):
                    actual = truth_at(series, stamp + offset)
                    paired = pred is not None and actual is not None
                    delta = np.asarray(pred["points"][i]["xy"]) - actual if paired else None
                    covered, area, d2 = ellipse(delta, pred["points"][i]["cov"]) if paired else (None, None, None)
                    point = {**record, "offset_ns": offset, "truth_known": actual is not None,
                             "truth_xy": actual.tolist() if actual is not None else None,
                             "prediction_xy": pred["points"][i]["xy"] if pred else None,
                             "error_m": float(np.linalg.norm(delta)) if paired else None,
                             "covered": covered, "area_m2": area, "prediction_residual_d2": d2}
                    print(json.dumps(point, allow_nan=False), file=point_log)
                    horizons[offset].append(point)
                    result.append(point["error_m"])
                    if offset:
                        for label in ("family", "source", "visibility", "distance_band", "occlusion_band"):
                            strata[label, record[label]].append(point)
                        strata["age_s", age_bucket(age)].append(point)
                partial = [err for err in result[1:] if err is not None]
                complete = len(partial) == 6
                entry = {**record, "future_points": len(partial), "ade_m": float(np.mean(partial)) if complete else None,
                         "fde_m": result[-1] if complete else None,
                         "partial_ade_m": float(np.mean(partial)) if 0 < len(partial) < 6 else None,
                         "fate": ("scored" if complete else "future_truth_missing" if pred else
                                  "anchor_truth_missing" if positions[name] is None else
                                  "no_valid_match" if stamp in predictions else "no_snapshot")}
                print(json.dumps(entry, allow_nan=False), file=anchor_log)
                sums.append(entry)
    if not seen or not sums:
        raise ValueError("no applicable sequence anchors")
    by_horizon = {str(offset): point_summary(horizons[offset]) for offset in OFFSETS}
    future = [row for offset in OFFSETS[1:] for row in horizons[offset]]
    report = {"schema": "cmr.p2.prediction-eval-report/1", "split": split,
              "manifest_sha256": digest(manifest), "prediction_stream_sha256": digest(predictions_path),
              "anchors": len(seen), "counts": dict(counts),
              "target_anchor_outcome": dict(Counter(a["fate"] for a in sums)),
              "precision": fraction(counts["matched"], counts["predictions_present"]),
              "ade_m": describe([t["ade_m"] for t in sums if t["ade_m"] is not None]),
              "fde_m": describe([t["fde_m"] for t in sums if t["fde_m"] is not None]),
              "partial_ade_m": describe([t["partial_ade_m"] for t in sums if t["partial_ade_m"] is not None]),
              "future": point_summary(future), "bootstrap": bootstrap(future),
              "horizon": by_horizon,
              "strata": {f"{field}={key}": point_summary(value) for (field, key), value in sorted(strata.items())},
              "sequences": len({s for s, _ in seen})}
    if figures:
        plot(future, by_horizon, output)
    report["evaluation_wall_s"] = time.perf_counter() - started
    report["evaluation_peak_rss_kib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    (output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--predictions", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--split", required=True, choices=("development", "calibration", "test"))
    args = parser.parse_args()
    evaluate(args.manifest, args.predictions, args.output, args.split)


if __name__ == "__main__":
    main()
