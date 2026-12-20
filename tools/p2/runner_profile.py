"""Narrow P2 opt-in delta applied only after the original Runner validates P1 inputs."""
from pathlib import Path
import json
from hashlib import sha256
import math
import re
import subprocess
import time
import xml.etree.ElementTree as ET

import yaml

P2_SCHEMA = "cmr.p2/2.0"
TB3_URDF = Path("/opt/ros/jazzy/share/nav2_minimal_tb3_sim/urdf/turtlebot3_waffle.urdf")

from tools.runner.runner_core import atomic_write_new, digest, strict_json
from tools.p2.provenance import source_fingerprint


def verified_file(ref):
    path = Path(ref["path"])
    if not path.is_absolute() or not path.is_file() or digest(path) != ref["sha256"]:
        raise ValueError(f"P2 input identity mismatch: {path}")
    return path


def apply(profile, profile_path, spec_path, identity):
    if profile.get("profile_version") != 4 or profile["delivery_v1"]["case"] != "G01D":
        raise ValueError("P2 motion and hold experiments require the delegated Mission/Gate profile")
    spec = strict_json(Path(spec_path).read_text())
    fields = {"schema", "run_id", "p1_profile_sha256", "mode", "hold_sim_seconds", "maneuver",
              "model", "qualification"}
    if "trace_inputs" in spec and type(spec["trace_inputs"]) is not bool:
        raise ValueError("trace_inputs must be a boolean")
    if set(spec) - {"perception", "scene", "trace_inputs"} != fields or spec["schema"] != P2_SCHEMA or spec["run_id"] != identity:
        raise ValueError("P2 run profile schema or identity mismatch")
    if not re.fullmatch(r"[a-z][a-z0-9_]{1,70}", identity):
        raise ValueError("P2 run identifier invalid for Gate")
    if spec["p1_profile_sha256"] != digest(profile_path):
        raise ValueError("P2 profile must bind the exact reviewed P1 parent")
    mode = spec["mode"]
    if mode not in ("calibration", "shadow", "replacement"):
        raise ValueError("P2 unknown estimation mode")
    hold = spec["hold_sim_seconds"]
    if type(hold) is not int or hold not in (0, 60, 330, 600, 1800):
        raise ValueError("P2 unexpected hold duration")
    if spec["maneuver"] not in ("delivery", "stationary", "straight", "rotate_left", "rotate_right"):
        raise ValueError("P2 unknown maneuver")
    if mode == "calibration":
        if spec["model"] is not None:
            raise ValueError("calibration only records the original sensor path")
    else:
        verified_file(spec["model"])
    if mode == "replacement":
        qualification = strict_json(verified_file(spec["qualification"]).read_text())
        head = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
        if (qualification.get("code_sha256") != source_fingerprint() or
                qualification.get("model") != spec["model"] or
                qualification["head"] != head or qualification["schema"] != P2_SCHEMA or
                qualification.get("scope") != "GAZEBO_TAKEOVER_SMOKE"):
            raise ValueError("P2 replacement requires identified shadow and P1 regression evidence")
        for field, case in (("shadow", "P201.ShadowSmoke"), ("p1_regression", "P201.TakeoverP1")):
            report = strict_json(verified_file(qualification[field]).read_text())
            if (report.get("status") != "PASS" or report.get("case") != case or
                    report.get("head") != head or report.get("code_sha256") != qualification["code_sha256"] or
                    (field == "shadow" and (report.get("estimation_mode") != "shadow" or
                    report.get("model") != spec["model"]))):
                raise ValueError(f"P2 replacement prerequisite has not passed: {field}")
        original = yaml.safe_load(Path(profile["execution_v1"]["bridge"]).read_text())
        profile["p2_bridge"] = replacement_bridge(original)
    elif spec["qualification"] is not None:
        raise ValueError("qualification applies only to replacement")
    perception = spec.get("perception")
    if "perception" in spec:
        if mode == "calibration" or not isinstance(perception, dict) or set(perception) - {
                "instantaneous_scan", "map_from_odom"} or type(perception.get("instantaneous_scan")) is not bool:
            raise ValueError("invalid P2 perception profile")
        alignment = perception.get("map_from_odom", [])
        if (not isinstance(alignment, list) or len(alignment) not in (0, 3) or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in alignment)):
            raise ValueError("P2 map alignment requires qualified x, y and yaw")
    scene = spec.get("scene")
    if "scene" in spec:
        from tools.p2.pipeline_scene import KINDS
        if not isinstance(scene, dict) or not perception or mode != "shadow" or spec["maneuver"] != "stationary":
            raise ValueError("scene requires the stationary Shadow pipeline")
        if scene.get("kind") == "dataset":
            from tools.p2.prediction_dataset import FAMILIES, load_design
            if set(scene) != {"kind", "family", "plan"} or scene["family"] not in FAMILIES[1:] or hold != 330:
                raise ValueError("invalid acquisition scene")
            load_design(verified_file(scene["plan"]))
        elif (set(scene) != {"kind", "seed"} or scene["kind"] not in KINDS
              or type(scene["seed"]) is not int or not 0 <= scene["seed"] < 2**32 or hold != 60):
            raise ValueError("invalid integration scene")
    elif hold == 330:
        raise ValueError("330-second hold requires frozen dataset groups")
    if hold == 1800 and (mode != "shadow" or spec["maneuver"] != "stationary" or not perception):
        raise ValueError("extended hold requires the stationary shadow pipeline")
    namespace = f"/cmr_perception/{identity}"
    profile["recording"]["topics"] += ["/imu", "/joint_states"]
    if mode != "calibration":
        profile["recording"]["topics"] += [
            f"{namespace}/{suffix}" for suffix in ("wheel_odom", "imu_validated",
                                                   "odometry/filtered", "filter_output_internal")]
    if perception:
        profile["recording"]["topics"] += [f"{namespace}/{topic}" for topic in
                                             ("detections", "tracks", "predictions", "filter_clock")]
        if perception.get("map_from_odom") and "/map" not in profile["recording"]["topics"]:
            profile["recording"]["topics"].append("/map")
    if hold:
        profile["budgets"]["work"] += 2 * hold
    if hold >= 330:
        # A closed MCAP audit scans the whole record. This budget is only for
        # post-shutdown inspection, outside all Gate and task timing.
        profile["budgets"]["finalize"] += hold // 4
    profile["environment"]["CMR_P2_INDEX_STOP_OBSERVATIONS"] = "1"
    profile["p2_v1"] = spec
    return profile



def handover_evidence_fresh(reply, expected):
    """Read the P1 lease times in a simulation query before issuing handover."""
    if reply["state"] != "WAIT_HANDOVER":
        return False
    if (reply["handover_id"], reply["handover_entry_version"]) != expected:
        raise RuntimeError("handover identity changed after the independent stop proof")
    remaining = reply["handover_remaining_ms"]
    if remaining <= 0:
        return False
    from tools.delivery.records import decode_record
    record = decode_record(json.loads(reply["detail"])["record"])
    now = record["handover_until"] - remaining
    return record["stopped"] and record["arrived"] and now < min(
        record["stop_until"], record["arrival_until"])


def replacement_bridge(bridge):
    def is_old_tf(row):
        return row.get("ros_topic_name") == "/tf" and row.get("gz_topic_name") == "/tf" and (
            row.get("direction") == "GZ_TO_ROS" and row.get("ros_type_name") == "tf2_msgs/msg/TFMessage")

    result = [row for row in bridge if not is_old_tf(row)]
    if len(result) != len(bridge) - 1 or any(
            row.get("ros_topic_name") == "/tf" or row.get("gz_topic_name") == "/tf"
            for row in result):
        raise ValueError("P2 replacement requires exactly one removable old dynamic TF route")
    return result


def mount_imu(robot_bytes, urdf_bytes):
    """Put the existing sensor on the physical base at the advertised URDF pose."""
    robot = ET.fromstring(robot_bytes)
    model = robot.find("model")
    detached = model.find("link[@name='imu_link']")
    base = model.find("link[@name='base_link']")
    sensor = detached.find("sensor[@name='tb3_imu']")
    urdf = ET.fromstring(urdf_bytes)
    joint = urdf.find("joint[@name='imu_joint']")
    origin = joint.find("origin")
    if (sensor is None or len(detached) != 1 or sensor.find("pose") is not None or
            any(j.findtext("child") == "imu_link" or j.findtext("parent") == "imu_link"
                for j in model.findall("joint")) or joint.get("type") != "fixed" or
            joint.find("parent").get("link") != "base_link" or
            joint.find("child").get("link") != "imu_link" or
            sensor.get("type") != "imu" or sensor.findtext("gz_frame_id") != "imu_link" or
            len(list(model.iterfind(".//sensor[@type='imu']"))) != 1):
        raise ValueError("P2 IMU source model differs from the reviewed detached-link layout")
    mount = origin.get("xyz") + " " + origin.get("rpy")
    if len(mount.split()) != 6 or not all(math.isfinite(float(x)) for x in mount.split()):
        raise ValueError("P2 IMU URDF extrinsics malformed")
    ET.SubElement(sensor, "pose").text = mount
    detached.remove(sensor)
    model.remove(detached)
    base.append(sensor)
    return ET.tostring(robot, encoding="utf-8", xml_declaration=True), ET.tostring(sensor)


def robot_snapshot(path, wheel_hz=100):
    robot, sensor = mount_imu(Path(path).read_bytes(), TB3_URDF.read_bytes())
    tree = ET.fromstring(robot)
    frequency = tree.find(".//plugin[@name='gz::sim::systems::DiffDrive']/odom_publish_frequency")
    if frequency is None or frequency.text != "30":
        raise ValueError("unexpected original DiffDrive publishing rate")
    # Keep the calibrated wheel sample rate and the shadow TF cadence used by downstream consumers.
    frequency.text = str(wheel_hz)
    return ET.tostring(tree, encoding="utf-8", xml_declaration=True), sensor + f"|wheel-odom-hz={wheel_hz}".encode()


def verify_lateral_calibration(robot, model, constraint, wheel_hz):
    (plugin,) = ET.fromstring(robot).findall(".//plugin[@name='gz::sim::systems::DiffDrive']")
    command = plugin.find("topic")
    if command is None or not re.fullmatch(r"/cmr_execution/[a-z][a-z0-9_]{1,70}/drive", command.text or ""):
        raise ValueError("calibration expects the delegated DiffDrive command route")
    command.text = "/cmr_execution/IDENTITY/drive"
    wheel_hash = sha256(ET.canonicalize(ET.tostring(plugin), strip_text=True).encode()).hexdigest()
    report = strict_json(verified_file(constraint["qualification"]).read_text())
    variance = constraint.get("variance_m2_s2")
    if (model["source_level"] != "E2_SIM_SENSOR" or
            constraint.get("kind") != "SIM_DIFF_DRIVE_ZERO_VY" or
            type(constraint.get("dynamic_pose_noise")) is not bool or
            type(variance) not in (int, float) or not math.isfinite(variance) or variance <= 0 or
            constraint["wheel_source_sha256"] != wheel_hash or report["wheel_source_sha256"] != wheel_hash or
            report["variance_m2_s2"] != variance or report["source_level"] != "E2_RECORDED_SIM_SENSOR" or
            report.get("wheel_odom_publish_frequency_hz", 334) != wheel_hz or
            report["heldout_peaks_covered"] is not True or not report["development"] or not report["holdout"]):
        raise ValueError("lateral observation requires source-matched independent slip calibration")


def snapshot(run, profile):
    spec = profile["p2_v1"]
    model = verified_file(spec["model"]).read_bytes() if spec["model"] else None
    calibration = strict_json(model.decode()) if model else {}
    lateral = calibration.get("wheel_lateral_constraint")
    # Historical lateral reports are bound to 334 Hz. New reports bind an explicit rate.
    wheel_hz = calibration.get("wheel_odom_publish_frequency_hz", 334 if lateral is not None else 100)
    if type(wheel_hz) is not int or wheel_hz not in (100, 334):
        raise ValueError("unsupported calibrated wheel source rate")
    robot, sensor = robot_snapshot(profile["files"]["robot"]["path"], wheel_hz)
    if lateral is not None:
        verify_lateral_calibration(robot, calibration, lateral, wheel_hz)
    atomic_write_new(run / "artifacts/robot.sdf", robot)
    sensor_hash = sha256(sensor).hexdigest()
    atomic_write_new(run / "artifacts/p2-imu-source.json", json.dumps({
        "sensor_sha256": sensor_hash,
        "original_robot_sha256": profile["files"]["robot"]["sha256"],
        "mount_link": "base_link", "published_frame": "imu_link",
        "wheel_odom_publish_frequency_hz": wheel_hz, "original_frequency_hz": 30,
    }).encode())
    if model:
        atomic_write_new(run / "artifacts/p2-mount.urdf", TB3_URDF.read_bytes())
        if calibration.get("sensor_sha256") != sensor_hash or calibration.get("qualification") != "PASS":
            raise ValueError("P2 covariance model does not qualify this IMU source")
        atomic_write_new(run / "artifacts/p2-model.json", model)
    if spec["mode"] == "replacement":
        bridge = run / "artifacts/execution_bridge.yaml"
        original = Path(profile["execution_v1"]["bridge"])
        if replacement_bridge(yaml.safe_load(original.read_text())) != profile["p2_bridge"]:
            raise ValueError("P2 bridge changed after validation")
        atomic_write_new(run / "artifacts/p2-old-execution-bridge.yaml", original.read_bytes())
        atomic_write_new(bridge, yaml.safe_dump(profile["p2_bridge"]).encode())
        atomic_write_new(run / "artifacts/p2-replacement-evidence.json",
                         verified_file(spec["qualification"]).read_bytes())


def configure_motion(run, profile, catalog, nav_config):
    maneuver = profile["p2_v1"]["maneuver"]
    if maneuver == "delivery":
        return
    poses = {entry["station_id"]: entry["pose"] for entry in catalog["stations"]}
    target, home = poses["delivery"], poses["home"]
    target["position"] = dict(home["position"])
    yaw = 0.0
    if maneuver == "straight":
        target["position"]["x"] += 1.0
    elif maneuver != "stationary":
        yaw = math.pi / 2 if maneuver == "rotate_left" else -math.pi / 2
    target["orientation"] = dict(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    checker = nav_config["controller_server"]["ros__parameters"]["general_goal_checker"]
    # AMCL heading error and Nav2 goal tolerance both contribute to the
    # independent endpoint error. Leave margin below the 0.10 rad test gate.
    yaw_tolerance = 0.035 if maneuver in ("rotate_left", "rotate_right") else 0.06
    checker.update(xy_goal_tolerance=0.05, yaw_goal_tolerance=yaw_tolerance)
    if maneuver in ("rotate_left", "rotate_right"):
        checker.update(plugin="nav2_controller::StoppedGoalChecker",
                       trans_stopped_velocity=0.01, rot_stopped_velocity=0.10)
    atomic_write_new(run / "artifacts/p2-maneuver.json",
                     json.dumps({"maneuver": maneuver, "target": target, "start": home}).encode())


def start_estimation(supervisor, run, profile, env, root):
    perception = profile["p2_v1"].get("perception")
    arguments = []
    launch = "p2_estimation.launch.py"
    if perception:
        launch = "p2_system.launch.py"
        arguments = ["instantaneous_scan:=" + str(perception["instantaneous_scan"]).lower(),
                     "map_from_odom:=" + json.dumps(perception.get("map_from_odom", [])),
                     "prediction_report:=" + str(run / "runtime/p2-prediction-probe.jsonl")]
    if profile["p2_v1"].get("trace_inputs"):
        arguments.append("trace_path:=" + str(run / "runtime/p2-input-time.csv"))
    return supervisor.spawn("p2-estimation", [
        "ros2", "launch", "--noninteractive", "cmr_tracking_ros", launch,
        "run_id:=" + run.name, "mode:=" + profile["p2_v1"]["mode"],
        "model_file:=" + str(run / "artifacts/p2-model.json"),
        "runner_artifacts:=" + str(run / "artifacts"),
    ] + arguments, env, root)


def observe_hold(seconds, run, link, gaz, budget, scene=None, fixture=None):
    """Allow physics to advance with no Mission submit and an untouched Gate."""
    if not seconds:
        return
    def sim_now():
        sec, nsec = (gaz.latest["stats"]["protobuf"]["sim_time"].get(k, 0)
                     for k in ("sec", "nsec"))
        return int(sec) * 1_000_000_000 + int(nsec)

    dataset = None
    if scene:
        from tools.p2.pipeline_scene import PARKED, positions
        place, drain = fixture
        if scene["kind"] == "dataset":
            from tools.p2.prediction_dataset import load_design, trajectory
            from tools.p2.pipeline_scene import dataset_positions
            design = load_design(verified_file(scene["plan"]))
            dataset = [(g, trajectory(g)) for g in design["groups"] if g["family"] == scene["family"]]
            place(PARKED)
        else:
            place(positions(scene["kind"], 0.0, scene["seed"]))
    before = sim_now()
    wall = time.monotonic()
    next_update = before
    atomic_write_new(run / "runtime/p2-hold-start.json",
                     json.dumps({"start_ns": before, "steady": wall}).encode())
    link.rpc("mark", {"name": "P2_HOLD_START"}, budget.child(3))
    while sim_now() - before < seconds * 1_000_000_000:
        budget.require()
        link.pump()
        if scene:
            drain()
            now = sim_now()
            if scene["kind"] != "static" and now >= next_update:
                elapsed = (now - before) / 1e9
                if dataset:
                    sequence, offset = divmod(elapsed, 33.)
                    if int(sequence) >= len(dataset):
                        break
                    group, parameters = dataset[int(sequence)]
                    place(PARKED if offset < 3. else dataset_positions(group, parameters, offset - 3.))
                else:
                    place(positions(scene["kind"], elapsed, scene["seed"]))
                next_update = now + 55_000_000
    if scene:
        place(PARKED)
    if dataset:
        atomic_write_new(run / "runtime/p2-dataset-windows.json", json.dumps([
            {**g, "start_ns": before + (i * 33 + 3) * 1_000_000_000,
             "end_ns": before + (i + 1) * 33 * 1_000_000_000}
            for i, (g, _) in enumerate(dataset)
        ], indent=2).encode())
    link.rpc("mark", {"name": "P2_HOLD_END"}, budget.child(3))
    atomic_write_new(run / "runtime/p2-hold.json", json.dumps({
        "start_ns": before, "end_ns": sim_now(), "steady_seconds": time.monotonic() - wall,
        "mission_submit_during_hold": False, "scene": scene,
    }).encode())
