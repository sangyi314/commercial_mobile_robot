"""P2-01 offline audits and explicitly isolated ROS protocol tests."""
import csv
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.p2_case("P201.DeterministicAudit")
def test_deterministic_audit(p2_manifest):
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import LaserScan
    from tools.p2.audit_bag import digest, inspect_files, open_reader

    parent = Path(p2_manifest["evidence"]) / "tests/P201.DeterministicAudit"
    parent.mkdir(parents=True, exist_ok=True)
    for number in range(1, 10000):
        attempt = parent / f"attempt-{number:03}"
        try:
            attempt.mkdir(exist_ok=False)
            break
        except FileExistsError:
            continue
    else:
        pytest.fail("audit attempt namespace exhausted")

    def run_audit(bag, output):
        result = subprocess.run(
            [sys.executable, "tools/p2/audit_bag.py", "--bag", str(bag),
             "--output", str(output), "--recorded-clock", "simulation"],
            capture_output=True, text=True, timeout=60, check=False)
        (attempt / (output.name + ".log")).write_text(result.stdout + result.stderr)
        assert result.returncode == 0

    inputs = p2_manifest["audit_inputs"]
    assert len(inputs) == 2
    for number, source in enumerate(inputs):
        bag = Path(source["bag"])
        assert digest(bag / "bag_0.mcap") == source["sha256"]
        before = inspect_files(bag)[1]
        first, second = (attempt / f"bag-{number}-{i}" for i in (1, 2))
        for output in (first, second):
            run_audit(bag, output)
        for name in ("audit.json", "samples.csv"):
            assert (first / name).read_bytes() == (second / name).read_bytes()
        assert inspect_files(bag)[1] == before

    # Use a new, explicitly synthetic copy with one corrupt stamp and no static TF.
    source = Path(inputs[0]["bag"])
    fixture = attempt / "fixture"
    reader = open_reader(source)
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/clock", "/scan", "/tf"]))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(fixture), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    for entry in reader.get_all_topics_and_types():
        if entry.name in ("/clock", "/scan", "/tf"):
            writer.create_topic(entry)
    changed = False
    while reader.has_next():
        name, raw, bag_ns = reader.read_next()
        if name == "/scan" and not changed:
            scan = deserialize_message(raw, LaserScan)
            scan.header.stamp.sec += 2
            raw = serialize_message(scan)
            changed = True
        writer.write(name, raw, bag_ns)
    del writer
    assert changed
    run_audit(fixture, attempt / "fixture-audit")
    with (attempt / "fixture-audit/samples.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert any("FUTURE_STAMP" in row["issues"] for row in rows)
    assert all("TF_UNAVAILABLE" in row["issues"] for row in rows)



@pytest.mark.p2_case("P201.ArrivalBagOrder")
def test_frozen_arrival_survives_tf_before_clock(p2_manifest):
    from tools.delivery.inspect_delivery_bag import inspect
    from tools.p2.audit_bag import digest

    case = p2_manifest["arrival_bag_order"]
    run = Path(case["run"])
    for relative, expected in case["sha256"].items():
        assert digest(run / relative) == expected
    report = inspect(run)
    assert report["valid"], report["errors"]
    first = report["arrivals"][0]
    assert first["valid"]
    assert first["from_s"] == pytest.approx(84.336, abs=1e-9)
    assert first["to_s"] == pytest.approx(85.344, abs=1e-9)
    assert first["to_s"] - first["from_s"] >= 1.0
    assert first["samples"] == 85
    for relative, expected in case["sha256"].items():
        assert digest(run / relative) == expected


@pytest.mark.p2_case("P205.ForecastBagPairing")
def test_forecast_pairing_respects_recorder_markers():
    from tools.p2.audit_perception import pairing_diagnostics

    marks = {"RECORDING_START": 20, "RECORDING_END": 28}
    pending = {18: {"/tracks": None}, 25: {"/predictions": None}, 30: {"/tracks": None}}
    boundary, failures = pairing_diagnostics(pending, marks, [23, 27])
    assert boundary == [[18, ["/tracks"]], [30, ["/tracks"]]]
    assert failures == [["pipeline", 25, "unpaired snapshot inside recording interval"]]
    del pending[25]
    assert pairing_diagnostics(pending, marks, [23, 27])[1] == []
    assert pairing_diagnostics(pending, marks, [10])[1]
    assert pairing_diagnostics(pending, {}, [23])[1]


@pytest.mark.p2_case("P205.FreshSimulationHandover")
def test_p2_synthetic_handover_waits_for_fresh_query(monkeypatch):
    from tools.delivery import records
    from tools.delivery.session import DeliverySession

    common = {"state": "WAIT_HANDOVER", "handover_id": "handover-1",
              "handover_entry_version": 42, "handover_remaining_ms": 800}
    stale = {**common, "detail": '{"record":"expired"}'}
    renewed = {**common, "detail": '{"record":"renewed"}'}
    decode = lambda value: {
        "handover_until": 1_000, "arrival_until": 200 if value == "expired" else 265,
        "stop_until": 270, "arrived": True, "stopped": True,
    }
    monkeypatch.setattr(records, "decode_record", decode)
    session = DeliverySession.__new__(DeliverySession)
    session.p = {"p2_v1": {}}
    session.d = {"handover_policy": "synthetic"}
    events = []
    session.log = lambda event, data: events.append((event, data))

    def wait(mission, predicate, budget, description):
        assert mission == "case_m1" and budget == 0.8
        assert not predicate(stale)
        assert predicate(renewed)
        with pytest.raises(RuntimeError, match="identity changed"):
            predicate({**renewed, "handover_entry_version": 43})
        events.append(("fresh", mission))
        return renewed

    def command(operation, mission, budget, **values):
        assert events[-1] == ("fresh", "case_m1")
        assert operation == "handover" and mission == "case_m1"
        assert values == {"handover_id": "handover-1", "handover_entry_version": 42,
                          "source": "synthetic"}
        events.append(("sent", mission))
        return {"code": "CONFIRMED"}

    class Budget:
        def child(self, remaining):
            return remaining

    session.wait = wait
    session.command = command
    session.handover("case_m1", stale, Budget())
    assert [event for event, _ in events] == [
        "P2_HANDOVER_WAIT_FOR_FRESH_PROOF", "fresh", "sent"]


def test_runner_input_trace_is_opt_in(tmp_path):
    from unittest.mock import Mock
    from tools.p2.runner_profile import start_estimation

    supervisor = Mock()
    spec = {"mode": "shadow", "perception": {"instantaneous_scan": True}}
    for enabled in (False, True):
        if enabled:
            spec["trace_inputs"] = True
        start_estimation(supervisor, tmp_path, {"p2_v1": spec}, {}, tmp_path)
        args = supervisor.spawn.call_args.args[1]
        traces = [arg for arg in args if arg.startswith("trace_path:=")]
        assert traces == ([f"trace_path:={tmp_path}/runtime/p2-input-time.csv"] if enabled else [])
