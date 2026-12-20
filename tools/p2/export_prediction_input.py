#!/usr/bin/env python3
"""Decode only recorded detector packets with the matching cmr_interfaces overlay."""
import argparse
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path

from cmr_interfaces.msg import DetectionArray
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions


def export(bag, run, output):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    topic = f"/cmr_perception/{run}/detections"
    if {t.name: t.type for t in reader.get_all_topics_and_types()}.get(topic) != \
            "cmr_interfaces/msg/DetectionArray":
        raise ValueError("bag lacks the original detector stream")
    legacy = hasattr(DetectionArray(), "meta")
    reader.set_filter(StorageFilter(topics=[topic]))
    digest = sha256()
    packets, accepted = 0, 0
    with output.open("x") as stream, output.with_suffix(".jsonl").open("x") as rows:
        while reader.has_next():
            _, data, _ = reader.read_next()
            digest.update(len(data).to_bytes(8, "big"))
            digest.update(data)
            packets += 1
            msg = deserialize_message(data, DetectionArray)
            if legacy:
                if msg.meta.schema_version != "cmr.p2/1.1":
                    raise ValueError("unexpected legacy data contract")
                if msg.health == msg.INVALID or msg.reference_time_ns <= 0:
                    continue
                stamp, frame, complete = msg.reference_time_ns, msg.meta.frame_id, msg.health == msg.OK
                points = [[*d.centroid, *d.covariance, *d.extent_min, *d.extent_max, d.classification]
                          for d in msg.detections]
            else:
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                frame, complete = msg.header.frame_id, msg.complete
                points = [[*d.position, *d.covariance, *d.extent_xyxy, d.classification]
                          for d in msg.detections]
            if frame != "odom" or stamp <= 0 or not all(isfinite(v) for point in points for v in point):
                raise ValueError("invalid source fields")
            print(stamp, int(complete), len(points), *(v for point in points for v in point), file=stream)
            print(json.dumps({"stamp_ns": stamp, "complete": complete, "detections": points}), file=rows)
            accepted += 1
    if not accepted:
        raise ValueError("no detector observations")
    report = {"bag": str(bag), "run": run, "source": topic, "version": "1.1" if legacy else "2.1",
              "packets": packets, "observations": accepted, "cdr_stream_sha256": digest.hexdigest()}
    output.with_suffix(".info.json").write_text(json.dumps(report, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("run")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.bag, args.run, args.output)


if __name__ == "__main__":
    main()
