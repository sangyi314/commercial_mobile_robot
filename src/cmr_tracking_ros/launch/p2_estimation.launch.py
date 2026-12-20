"""Start the wheel/IMU estimator for a Runner trial or an isolated replay."""
import json
import math
import os
from pathlib import Path
import re
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def verify_replacement(artifacts, namespace):
    token = os.environ.get("CMR_OWNERSHIP_TOKEN", "")
    if not token.endswith(":p2-estimation") or not (artifacts / "p2-replacement-evidence.json").is_file():
        raise ValueError("replacement must be started by the qualified Runner")
    bridge = yaml.safe_load((artifacts / "execution_bridge.yaml").read_text())
    if any(row.get("ros_topic_name") in ("/tf", "/tf_static") for row in bridge):
        raise ValueError("a public TF route is still present in the old bridge")

    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    context = Context()
    rclpy.init(args=[], context=context)
    probe = rclpy.create_node("p2_replacement_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    seen = set()

    def observe(msg):
        seen.update((t.header.frame_id, t.child_frame_id) for t in msg.transforms)

    probe.create_subscription(TFMessage, "/tf", observe, QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
    probe.create_subscription(TFMessage, "/tf_static", observe,
                              QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        until = time.monotonic() + 5
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.05)
            if any(child == "base_footprint" for _, child in seen):
                raise ValueError("an old transform to base_footprint is still present")
        owners = probe.get_publishers_info_by_topic("/tf")
        if any((p.node_namespace, p.node_name) != ("/", "robot_state_publisher") for p in owners):
            raise ValueError("unexpected dynamic TF publisher before takeover")
        odom = probe.get_publishers_info_by_topic("/odom")
        if len(odom) != 1 or (odom[0].node_namespace, odom[0].node_name) != (namespace, "execution_bridge"):
            raise ValueError("expected exactly one raw odometry bridge")
        with (artifacts.parent / "runtime/p2-replacement-preflight.json").open("x") as stream:
            json.dump({"raw_odom_owner": namespace + "/execution_bridge",
                       "observed_edges_before_takeover": sorted(seen),
                       "tf_publishers_before_takeover": [p.node_name for p in owners]}, stream)
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=context)


def fixed_mount(urdf, joint_name, child_frame):
    robot = ET.parse(urdf).getroot()
    mount = []
    for name, parent, child in (("base_joint", "base_footprint", "base_link"),
                                (joint_name, "base_link", child_frame)):
        joint = robot.find(f"joint[@name='{name}']")
        if (joint is None or joint.get("type") != "fixed"
                or joint.find("parent").get("link") != parent or joint.find("child").get("link") != child):
            raise ValueError(f"expected fixed mounting joint {name}")
        origin = joint.find("origin")
        for attribute in ("xyz", "rpy"):
            values = [float(x) for x in origin.get(attribute, "0 0 0").split()]
            if len(values) != 3 or not all(map(math.isfinite, values)):
                raise ValueError(f"invalid {attribute} for {name}")
            mount.extend(values)
    return mount


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    run, mode = value("run_id"), value("mode")
    if run == "RUN_ID" or not re.fullmatch(r"[A-Za-z0-9_]{1,71}", run):
        raise ValueError("run_id must identify an existing run or isolated replay")
    if mode not in ("shadow", "replacement"):
        raise ValueError("unknown estimation mode")
    attached = bool(value("runner_artifacts"))
    source = value("source_node")
    source_namespace = value("source_namespace")
    if attached:
        source, source_namespace = "execution_bridge", f"/cmr_execution/{run}"
    elif not source or not source_namespace.startswith("/"):
        raise ValueError("isolated replay requires an explicit publisher")
    if mode == "replacement":
        if not attached:
            raise ValueError("replacement requires a qualified Runner")
        verify_replacement(Path(value("runner_artifacts")), source_namespace)
    model = json.loads(Path(value("model_file")).read_text())
    keys = ("wheel_vx_variance", "imu_wz_variance", "imu_wz_bias")
    if (model["schema"] != "cmr.p2/1.1" or
            any(type(model[k]) not in (int, float) or not math.isfinite(model[k]) for k in keys)
            or min(model[keys[0]], model[keys[1]]) <= 0
            or (attached and model.get("source_level") != "E2_SIM_SENSOR")):
        raise ValueError("invalid sensor covariance model")
    lateral = model.get("wheel_lateral_constraint")
    wheel_vy_variance = 0.0
    ekf_parameters = {}
    if lateral is not None:
        variance = lateral.get("variance_m2_s2")
        if (model.get("source_level") != "E2_SIM_SENSOR" or
                lateral.get("kind") != "SIM_DIFF_DRIVE_ZERO_VY" or
                type(variance) not in (int, float) or not math.isfinite(variance) or variance <= 0 or
                type(lateral.get("dynamic_pose_noise")) is not bool):
            raise ValueError("invalid simulated lateral observation model")
        wheel_vy_variance = float(variance)
        ekf_parameters["dynamic_process_noise_covariance"] = lateral["dynamic_pose_noise"]

    urdf = (Path(value("runner_artifacts")) / "p2-mount.urdf" if attached else
            Path(get_package_share_directory("nav2_minimal_tb3_sim")) / "urdf/turtlebot3_waffle.urdf")
    trace = value("trace_path")
    if trace and (not Path(trace).is_absolute() or Path(trace).exists()):
        raise ValueError("trace_path must be an unused absolute path")
    namespace = f"/cmr_perception/{run}"
    imu_mount = fixed_mount(urdf, "imu_joint", "imu_link")
    adapter = Node(package="cmr_tracking_ros", executable="sensor_health_node", namespace=namespace,
                   parameters=[{**{key: float(model[key]) for key in keys},
                                "imu_mount_rpy": imu_mount[3:6] + imu_mount[9:12], "source_node": source,
                                "wheel_vy_variance": wheel_vy_variance,
                                "source_namespace": source_namespace, "trace_path": trace,
                                "broadcast_tf": mode == "replacement"}], output="screen")
    ekf_config = Path(get_package_share_directory("cmr_tracking_ros")) / "config/ekf.yaml"
    if lateral is not None:
        wheel_config = yaml.safe_load(ekf_config.read_text())["/**"]["ros__parameters"]["odom0_config"]
        if [i for i, fused in enumerate(wheel_config) if fused] != [6]:
            raise ValueError("lateral calibration requires the original longitudinal observation")
        wheel_config[7] = True
        ekf_parameters["odom0_config"] = wheel_config
    ekf = Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
               namespace=namespace, parameters=[str(ekf_config), ekf_parameters],
               remappings=[("/clock", f"{namespace}/filter_clock"), ("/tf", "filter_tf"),
                           ("/tf_static", "filter_tf_static"), ("odometry/filtered", "filter_output_internal")],
               output="screen")
    nodes = [adapter, ekf]
    perception = value("perception")
    timing = value("instantaneous_scan")
    if perception not in ("true", "false") or timing not in ("true", "false"):
        raise ValueError("perception and instantaneous_scan expect true or false")
    if perception == "true":
        settings = {"use_sim_time": True, "instantaneous_scan": timing == "true",
                    "scan_mount": fixed_mount(urdf, "scan_joint", "base_scan")}
        alignment = json.loads(value("map_from_odom"))
        if alignment:
            settings["map_from_odom"] = [float(component) for component in alignment]
        nodes.append(Node(package="cmr_tracking_ros", executable="detection_node",
                          namespace=namespace, parameters=[str(ekf_config.parent / "detection.yaml"), settings],
                          remappings=[("/clock", f"{namespace}/filter_clock"),
                                      ("scan", "/scan"), ("map", "/map")], output="screen"))
        nodes.append(Node(package="cmr_tracking_ros", executable="tracking_node",
                          namespace=namespace, parameters=[{"use_sim_time": True}],
                          remappings=[("/clock", f"{namespace}/filter_clock")], output="screen"))
    probe = value("use_prediction_probe")
    markers = value("prediction_markers")
    report = value("prediction_report")
    if probe not in ("true", "false") or markers not in ("true", "false"):
        raise ValueError("invalid probe option")
    if report and (not Path(report).is_absolute() or Path(report).exists()):
        raise ValueError("prediction_report must be an unused absolute path")
    if probe == "true":
        if perception != "true":
            raise ValueError("the prediction probe requires the perception pipeline")
        nodes.append(Node(package="cmr_tracking_ros", executable="prediction_probe.py",
                          namespace=namespace, parameters=[{"use_sim_time": True,
                              "report_path": report, "markers": markers == "true"}],
                          remappings=[("/clock", f"{namespace}/filter_clock"), ("scan", "/scan")],
                          output="screen"))
    return [RegisterEventHandler(OnProcessExit(
        target_action=node, on_exit=[EmitEvent(event=Shutdown(reason="P2 run ended"))]))
            for node in nodes] + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("run_id"),
        DeclareLaunchArgument("mode", default_value="shadow"),
        DeclareLaunchArgument("source_node", default_value=""),
        DeclareLaunchArgument("source_namespace", default_value="/"),
        DeclareLaunchArgument("trace_path", default_value=""),
        DeclareLaunchArgument("runner_artifacts", default_value=""),
        DeclareLaunchArgument("model_file"),
        DeclareLaunchArgument("perception", default_value="false"),
        DeclareLaunchArgument("instantaneous_scan", default_value="false"),
        DeclareLaunchArgument("map_from_odom", default_value="[]"),
        DeclareLaunchArgument("use_prediction_probe", default_value="false"),
        DeclareLaunchArgument("prediction_report", default_value=""),
        DeclareLaunchArgument("prediction_markers", default_value="false"),
        OpaqueFunction(function=setup),
    ])
