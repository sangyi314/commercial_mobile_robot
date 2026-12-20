#!/usr/bin/env python3
"""Audit the five MIT test recordings in DROW v2 with the compiled CMR spatial pipeline."""
import argparse
import csv
from hashlib import file_digest, sha256
import json
from math import isfinite
from pathlib import Path
import subprocess
from zipfile import ZipFile

import numpy as np

DATA_URL = "https://github.com/RWTHVision/DROW/releases/tag/v2"
ARCHIVE_SHA256 = "1537422ab02e14de0cbd60dfde60ca9efb354e9d48e4d7bcca5ecfcdbe0df227"


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def spatial_replay(bundle, executable, output):
    if digest(bundle) != ARCHIVE_SHA256:
        raise ValueError("DROW archive does not match the reviewed v2 release")
    output.mkdir(parents=True, exist_ok=False)
    result = {"dataset": DATA_URL, "archive_sha256": ARCHIVE_SHA256, "binary_sha256": digest(executable),
              "source_level": "E3_RECORDED_REAL_LIDAR_SPATIAL",
              "scope": "laser-frame geometry and clustering; no per-beam time, IMU, continuous target IDs, or robot stop",
              "recordings": []}
    with ZipFile(bundle) as archive:
        names = sorted(n for n in archive.namelist()
                       if n.startswith("DROWv2-data/test/") and n.endswith(".bag.csv") and "reha" not in n)
        if len(names) != 5:
            raise ValueError("unexpected official test recording inventory")
        for name in names:
            archive_name = Path(name)
            raw_csv = output / (archive_name.stem + ".clusters.csv")
            log = output / (archive_name.stem + ".stderr")
            # Keep the source ZIP as downloaded. Evaluate a single audited member at a time.
            packet_hash = sha256()
            stamps = []
            previous_index = -1
            with archive.open(name) as source, raw_csv.open("x") as out, log.open("x") as err:
                with subprocess.Popen([str(executable)], stdin=subprocess.PIPE, stdout=out, stderr=err) as process:
                    assert process.stdin is not None
                    for raw in source:
                        packet_hash.update(raw)
                        fields = raw.rstrip().split(b",")
                        if len(fields) != 452:
                            raise ValueError(f"{name}: expected sequence, timestamp and 450 ranges")
                        index, stamp = int(fields[0]), float(fields[1])
                        if index <= previous_index or not isfinite(stamp) or (stamps and stamp <= stamps[-1]):
                            raise ValueError(f"{name}: non-increasing source sequence or timestamp")
                        previous_index = index
                        stamps.append(stamp)
                        process.stdin.write(b" ".join(fields) + b"\n")
                    process.stdin.close()
                    if process.wait(timeout=30) != 0:
                        raise ValueError(f"{name}: spatial replay failed; see {log}")
            with raw_csv.open() as stream:
                rows = list(csv.DictReader(stream))
            if not rows or len(rows) != len(stamps):
                raise ValueError("partial spatial replay")
            gaps = np.diff(stamps)
            result["recordings"].append({
                "member": name, "member_sha256": packet_hash.hexdigest(),
                "recorded_scans": len(rows), "duration_s": stamps[-1] - stamps[0],
                "scan_dt_p50_s": float(np.quantile(gaps, .5)),
                "scan_dt_p99_s": float(np.quantile(gaps, .99)), "max_scan_dt_s": float(max(gaps)),
                "valid_beams": sum(int(row["finite_in_range"]) for row in rows),
                "invalid_beams": sum(int(row["invalid"]) for row in rows),
                "scans_with_clusters": sum(int(row["clusters"]) > 0 for row in rows),
                "capacity_exceeded": sum(int(row["over_capacity"]) for row in rows),
                "raw_report_sha256": digest(raw_csv),
            })
    result["total_duration_s"] = sum(row["duration_s"] for row in result["recordings"])
    result["total_scans"] = sum(row["recorded_scans"] for row in result["recordings"])
    result["status"] = "PASS" if (result["total_duration_s"] >= 600 and all(
        row["scans_with_clusters"] > 0 and row["capacity_exceeded"] == 0 for row in result["recordings"])) else "FAIL"
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("binary", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    return spatial_replay(args.archive, args.binary, args.output)["status"] != "PASS"


if __name__ == "__main__":
    raise SystemExit(main())
