"""Audit a recorded cmr.p2/2.1 detection and tracking run without replaying ROS."""
import argparse
from collections import Counter
from hashlib import file_digest
import json
import math
from pathlib import Path

from cmr_interfaces.msg import DetectionArray, PredictionArray, TrackArray
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def stamp(time):
    if time.sec < 0 or not 0 <= time.nanosec < 1_000_000_000:
        raise ValueError("invalid time field")
    return time.sec * 1_000_000_000 + time.nanosec


def covariance(values, dimension, positive=False):
    matrix = np.asarray(values).reshape(dimension, dimension)
    if not np.isfinite(matrix).all():
        return False
    scale = float(np.max(np.abs(matrix)))
    if scale <= 0.0:
        return False
    normalized = matrix / scale
    if not np.allclose(normalized, normalized.T, atol=1e-10, rtol=0):
        return False
    smallest = float(np.linalg.eigvalsh(normalized)[0])
    return smallest > 0 if positive else smallest >= -1e-10


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def audit(bag, run):
    prefix = f"/cmr_perception/{run}"
    scan_topic = "/scan"
    detections, tracks = prefix + "/detections", prefix + "/tracks"
    types = {scan_topic: LaserScan, detections: DetectionArray, tracks: TrackArray}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    available = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    expected = {scan_topic: "sensor_msgs/msg/LaserScan", detections: "cmr_interfaces/msg/DetectionArray",
                tracks: "cmr_interfaces/msg/TrackArray"}
    if any(available.get(topic) != name for topic, name in expected.items()):
        raise ValueError("bag lacks a required scan, detection or track topic")
    reader.set_filter(StorageFilter(topics=list(types)))
    counts = Counter()
    classified = Counter()
    lifecycles = Counter()
    last_time = {}
    scan_times = set()
    detection_times = set()
    previous_ids = set()
    retired_ids = set()
    diagnostics = []
    max_speed = 0.0

    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        counts[topic] += 1
        timing = stamp(msg.header.stamp)
        if topic == scan_topic:
            if math.isfinite(msg.time_increment) and msg.time_increment >= 0:
                scan_times.add(timing + math.floor(max(0, len(msg.ranges) - 1) *
                                                  (msg.time_increment * 1e9) + 0.5))
            continue
        if msg.header.frame_id != "odom" or timing <= last_time.get(topic, 0):
            diagnostics.append([topic, timing, "invalid frame or time order"])
        last_time[topic] = timing

        if topic == detections:
            detection_times.add(timing)
            counts["empty_detection_batches"] += not msg.detections
            counts["partial_detection_batches"] += not msg.complete
            for detection in msg.detections:
                classified[detection.classification] += 1
                x, y = detection.position
                xmin, ymin, xmax, ymax = detection.extent_xyxy
                if (not all(map(math.isfinite, detection.extent_xyxy)) or
                        not (xmin - 1e-9 <= x <= xmax + 1e-9 and ymin - 1e-9 <= y <= ymax + 1e-9) or
                        detection.classification > detection.UNKNOWN or
                        not covariance(detection.covariance, 2, positive=True)):
                    diagnostics.append([topic, timing, "invalid detection"])
            continue

        ids = set()
        for track in msg.tracks:
            if (track.track_id <= 0 or track.track_id in ids or track.track_id in retired_ids or
                    not all(map(math.isfinite, track.state)) or
                    not 0 <= track.observation_age_s <= 2.0 or track.lifecycle > track.COASTING or
                    not covariance(track.covariance, 4)):
                diagnostics.append([topic, timing, "invalid or revived track"])
            ids.add(track.track_id)
            lifecycles[track.lifecycle] += 1
            if track.lifecycle != track.TENTATIVE and track.observation_age_s < 1.0:
                max_speed = max(max_speed, math.hypot(*track.state[2:]))
        retired_ids.update(previous_ids - ids)
        previous_ids = ids

    missing_measurement = sorted(detection_times - scan_times)
    diagnostics.extend([detections, timing, "no matching source scan"] for timing in missing_measurement)
    if not counts[scan_topic] or not counts[detections] or not counts[tracks]:
        diagnostics.append(["pipeline", 0, "one or more streams are empty"])
    return {"schema": "cmr.p2/2.1", "status": "FAIL" if diagnostics else "PASS",
            "bag_files": {path.name: digest(path) for path in sorted(bag.iterdir())
                          if path.suffix in {".mcap", ".yaml"}},
            "counts": dict(counts), "classifications": dict(classified),
            "lifecycles": dict(lifecycles), "max_usable_track_speed_m_s": max_speed,
            "diagnostics": diagnostics}



def pairing_diagnostics(pending, markers, paired_stamps):
    if set(markers) != {"RECORDING_START", "RECORDING_END"} or markers["RECORDING_END"] <= markers["RECORDING_START"]:
        return [], [["pipeline", 0, "missing or reversed recording markers"]]
    begin, end = markers["RECORDING_START"], markers["RECORDING_END"]
    boundary = [[t, sorted(messages)] for t, messages in sorted(pending.items()) if not begin <= t <= end]
    faults = [["pipeline", t, "unpaired snapshot inside recording interval"]
              for t in sorted(pending) if begin <= t <= end]
    if not any(begin <= t <= end for t in paired_stamps):
        faults.append(["pipeline", 0, "no paired snapshot inside recording interval"])
    return boundary, faults

def audit_forecasts(run):
    bag = run / "bag"
    prefix = f"/cmr_perception/{run.name}"
    event_topic = "/cmr_experiment/events"
    types = {prefix + "/tracks": TrackArray, prefix + "/predictions": PredictionArray, event_topic: String}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=list(types)))
    pending = {}
    counts = Counter()
    errors = []
    last, markers = {}, {}
    paired_stamps = []
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if topic == event_topic:
            event = json.loads(msg.data)
            marker = event["type"]
            if marker in {"RECORDING_START", "RECORDING_END"}:
                if event["run_id"] != run.name or marker in markers:
                    errors.append([event_topic, 0, "recording marker identity or duplicate"])
                markers[marker] = round(event["ros_s"] * 1e9)
            continue
        t = stamp(msg.header.stamp)
        counts[topic] += 1
        if msg.header.frame_id != "odom" or t <= last.get(topic, 0):
            errors.append([topic, t, "frame or timestamp"])
        last[topic] = t
        pair = pending.setdefault(t, {})
        pair[topic] = msg
        if len(pair) != 2:
            continue
        tracks = {track.track_id: track for track in pair[prefix + "/tracks"].tracks
                  if track.lifecycle != track.TENTATIVE and 0 <= track.observation_age_s < 1}
        predictions = pair[prefix + "/predictions"].predictions
        del pending[t]
        counts["paired_snapshots"] += 1
        paired_stamps.append(t)
        counts["predicted_targets"] += len(predictions)
        if set(tracks) != {item.track_id for item in predictions} or len(predictions) != len(tracks):
            errors.append([topic, t, "eligible IDs or duplicate"])
            continue
        for item in predictions:
            track = tracks[item.track_id]
            observed = t - round(item.observation_age_s * 1e9)
            if (item.observation_age_s != track.observation_age_s
                    or stamp(item.valid_until) != min(t + 200_000_000, observed + 1_000_000_000)
                    or tuple(stamp(p.offset) for p in item.points) != tuple(i * 500_000_000 for i in range(7))):
                errors.append([topic, t, "age, validity or horizon"])
                continue
            for i, point in enumerate(item.points):
                if (not covariance(point.covariance, 2) or
                        not np.allclose(point.position, [track.state[j] + .5*i*track.state[j+2] for j in range(2)],
                                        rtol=1e-10, atol=1e-10)):
                    errors.append([topic, t, "mean or covariance"])
                    break
            if not np.allclose(item.points[0].covariance, [track.covariance[i] for i in (0, 1, 4, 5)],
                               rtol=1e-10, atol=1e-10):
                errors.append([topic, t, "h=0 differs from state"])
    boundary, pairing_faults = pairing_diagnostics(pending, markers, paired_stamps)
    errors.extend(pairing_faults)
    return {"counts": dict(counts), "recording_markers_ns": markers,
            "unpaired_before_or_after_recording_markers": boundary,
            "diagnostics": errors, "status": "FAIL" if errors else "PASS"}


def distribution(values):
    if not values:
        return {"n": 0}
    p50, p95, p99 = np.quantile(values, [.5, .95, .99])
    return {"n": len(values), "p50": float(p50), "p95": float(p95), "p99": float(p99),
            "max": max(values)}


def audit_probe(run):
    raw = run / "runtime/p2-prediction-probe.jsonl"
    hold_path = run / "runtime/p2-hold.json"
    hold = json.loads(hold_path.read_text()) if hold_path.is_file() else None
    scans, detection_times, forecast_times = {}, {}, {}
    rejections, recent = Counter(), set()
    ages, first_forecasts = [], {}
    total_detect = 0
    with raw.open() as stream:
        for row in map(json.loads, stream):
            if row["kind"] == "rejected":
                rejections[row["reason"]] += 1
                continue
            t = row.get("stamp_ns")
            if t is None or hold and not hold["start_ns"] <= t <= hold["end_ns"]:
                continue
            if row["kind"] == "scan":
                scans[t] = row["receive_ns"]
            if row["kind"] == "detection":
                detection_times[t] = row["receive_ns"]
                total_detect += 1
            if row["kind"] != "prediction":
                continue
            forecast_times[t] = row["receive_ns"]
            for item in row["observations"]:
                obs = item["observation_ns"]
                ages.append((row["clock_ns"] - obs) / 1e6)
                key = (item["track_id"], obs)
                received = item["scan_receive_ns"]
                if key in recent or received is None:
                    continue
                recent.add(key)
                elapsed = row["receive_ns"] - received
                if elapsed >= 0:
                    first_forecasts[key] = (received, row['receive_ns'])
    delay = [((received - scans[t]) / 1e6) for t, received in detection_times.items()
             if t in scans and received >= scans[t]]
    durations = [((b-a)/1e6) for a, b in zip(forecast_times, list(forecast_times)[1:])]
    end_stat = distribution([(end - start) / 1e6 for start, end in first_forecasts.values()])
    linked = [(detection_times[obs], end) for (_, obs), (_, end) in first_forecasts.items()
              if obs in detection_times]
    post_detection = [(end - detection) / 1e6 for detection, end in linked if end >= detection]
    return {
        "hold": hold, "probe_sha256": digest(raw), "observed_scans": len(scans),
        "observed_detection_batches": total_detect, "source_scan_without_detection": len(set(scans) - set(detection_times)),
        "observed_forecasts": len(forecast_times), "consumer_rejections": dict(rejections),
        "forecast_reference_intervals_ms": distribution(durations),
        "scan_receipt_to_detection_receipt_ms": distribution(delay),
        "scan_receipt_to_first_forecast_receipt_ms": end_stat,
        "detection_receipt_to_first_forecast_receipt_ms": distribution(post_detection),
        "forecast_links_without_observed_detection": len(first_forecasts) - len(linked),
        "forecast_before_detection_observer_order": len(linked) - len(post_detection),
        "elapsed_target_p99_le_50_ms": end_stat["p99"] <= 50 if first_forecasts else None,
        "observation_age_at_consumer_ros_ms": distribution(ages),
    }



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--run", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--predictions", action="store_true")
    args = parser.parse_args()
    result = audit(args.bag, args.run)
    if args.predictions:
        run = args.bag.parent
        if run.name != args.run:
            raise ValueError("forecast audit must use the original run directory")
        result["forecasts"] = audit_forecasts(run)
        result["probe"] = audit_probe(run)
        if result["forecasts"]["status"] != "PASS":
            result["status"] = "FAIL"
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    return result["status"] != "PASS"


if __name__ == "__main__":
    raise SystemExit(main())
