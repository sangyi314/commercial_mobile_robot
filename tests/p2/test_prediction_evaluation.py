from hashlib import file_digest
import json

import numpy as np
import pytest
from scipy.stats import binom

from tools.p2.evaluate_prediction import (CHI2_95_2D, OFFSETS, ellipse, evaluate, load_manifest,
                                          match, truth_at)


def jsonl(path, values):
    path.write_text("".join(json.dumps(value) + "\n" for value in values))
    with path.open("rb") as stream:
        return {"path": path.name, "sha256": file_digest(stream, "sha256").hexdigest()}


def test_fixed_identity_and_missing_denominators(tmp_path):
    stamp = 10**10
    name = "first"
    seq = {"id": name, "group": "base-1", "split": "development", "start_ns": stamp,
           "end_ns": stamp + 4 * 10**9, "source": "FIXTURE", "family": "crossing"}
    truth = [{"sequence": name, "stamp_ns": stamp + h, "target": "a", "xy": [i, 0.]}
             for i, h in enumerate(OFFSETS)]
    truth += [{"sequence": name, "stamp_ns": stamp + h, "target": "b", "xy": [0., 0.] if i else [4., 0.]}
              for i, h in enumerate(OFFSETS[:-1])]
    manifest_path = tmp_path / "dataset.json"
    manifest = {"schema": "cmr.p2.prediction-eval/1", "frame_id": "odom", "sequences": [seq],
                "truth": jsonl(tmp_path / "truth.jsonl", truth),
                "anchors": jsonl(tmp_path / "anchors.jsonl",
                    [{"sequence": name, "stamp_ns": stamp, "targets": {"a": {}, "b": {}}},
                     {"sequence": name, "stamp_ns": stamp + OFFSETS[1], "targets": {"a": {}}}])}
    manifest_path.write_text(json.dumps(manifest))
    forecast = {"stamp_ns": stamp, "status": 0, "tracks": [
        {"id": 1, "lifecycle": 1, "last_observed_ns": stamp - 10**8, "expiry_ns": stamp + 2 * 10**8,
         "points": [{"offset_ns": h, "xy": [0., 0.], "cov": [1., 0., 0., 4.]} for h in OFFSETS]}]}
    predictions = tmp_path / "predictions.jsonl"
    jsonl(predictions, [forecast])
    out = tmp_path / "report"
    result = evaluate(manifest_path, predictions, out, "development", figures=False)
    assert result["ade_m"]["mean"] == 3.5
    assert result["fde_m"]["mean"] == 6.
    assert result["future"]["available"]["numerator"] == 6
    assert result["future"]["available"]["denominator"] == 16
    assert result["future"]["coverage_conditional"]["numerator"] == 2
    assert result["future"]["coverage_all"]["denominator"] == 16
    assert result["future"]["truth_missing"] == 2
    assert result["future"]["ellipse_area_m2"]["p50"] == pytest.approx(2 * np.pi * CHI2_95_2D, abs=1e-12)
    assert result["bootstrap"]["status"] == "INSUFFICIENT_GROUPS"
    assert result["target_anchor_outcome"] == {"scored": 1, "no_valid_match": 1, "no_snapshot": 1}
    manifest["sequences"].append({**seq, "id": "bad", "split": "test"})
    manifest_path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="leakage"):
        load_manifest(manifest_path)


def test_truth_gap_and_independent_assignment():
    truth = ([0, 50_000_000, 101_000_000], np.array([[0, 0], [2, 0], [3, 0]]))
    assert truth_at(truth, 25_000_000).tolist() == [1., 0.]
    assert truth_at(truth, 50_000_001) is None
    assert truth_at(truth, -1) is None
    assert match({"a": [.2, 0.], "b": [0., 0.]}, [[.1, 0.], [.45, 0.]]) == {"a": 1, "b": 0}
    assert ellipse([0., 0.], [1., 2., 2., 1.]) == (None, None, None)


def test_ellipse_coverage_independent_gaussian():
    rng = np.random.default_rng(20261113)
    a = np.array([[2., 0.], [1., 3.]])
    cov = a @ a.T
    offsets = (a @ rng.standard_normal((2, 1000))).T
    covered = sum(ellipse(x, cov.ravel())[0] for x in offsets)
    lower, upper = binom.interval(.99, 1000, .95)
    assert (lower, upper) == (931, 967)
    assert lower <= covered <= upper
