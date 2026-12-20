"""Frozen group selections for the six P2-04 trajectory families."""
from collections import Counter
import json
from pathlib import Path
from random import Random

FAMILIES = ("static_ego", "crossing", "head_on", "occlusion", "sharp_turn", "stop_go")
SPLITS = {"development": 6, "calibration": 2, "test": 2}


def load_design(path):
    data = json.loads(Path(path).read_text())
    groups = data["groups"]
    if (data["schema"] != "cmr.p2.prediction-acquisition/1" or data["duration_s"] != 30
            or data["window_s"] != 33 or len(groups) != 60
            or len({row["id"] for row in groups}) != 60
            or len({row["seed"] for row in groups}) != 60):
        raise ValueError("invalid P2-04 acquisition design")
    if Counter((r["family"], r["split"]) for r in groups) != {
        (family, split): count for family in FAMILIES for split, count in SPLITS.items()
    }:
        raise ValueError("dataset split is incomplete")
    for row in groups:
        occlusion = row["occlusion_ms"]
        if (type(row["seed"]) is not int or not 0 <= row["seed"] < 2**32
                or (occlusion not in (200, 500, 1000, 2000) if row["family"] == "occlusion"
                    else occlusion is not None)):
            raise ValueError("invalid seed or occlusion stratum")
    return data


def trajectory(group):
    """One seeded path per acquisition group, independent of detector/tracker output."""
    rng = Random(group["seed"])
    # Vary depth, center line, angular rate, entry time and seed direction.
    return (rng.uniform(2.15, 2.55), rng.uniform(-.12, .12), rng.uniform(.25, .46),
            rng.uniform(3.0, 6.0), rng.choice((-1, 1)))
