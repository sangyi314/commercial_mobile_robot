"""Check the installed P2 adapter and robot_localization in an isolated ROS domain."""

import csv
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
from uuid import uuid4

import pytest

pytestmark = pytest.mark.ros_contract
NS = 1_000_000_000


class Fixture:
    def __init__(self, root, launch_args=(), *, launch_file="p2_estimation.launch.py"):
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu
        from tf2_msgs.msg import TFMessage

        self.rclpy, self.root = rclpy, root
        self.run = "test_" + uuid4().hex[:10]
        self.space = "/cmr_perception/" + self.run
        self.Clock, self.Odom, self.Imu, self.Transform, self.Tf = Clock, Odometry, Imu, TransformStamped, TFMessage
        self.context = Context()
        rclpy.init(args=[], context=self.context)
        self.node = rclpy.create_node("p201_fixture", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        time.sleep(0.25)
        assert self.node.get_node_names_and_namespaces() == [("p201_fixture", "/")]
        self.pubs = {key: self.node.create_publisher(msg, topic, 5) for key, msg, topic in
                     (("clock", Clock, "/clock"), ("wheel", Odometry, "/odom"), ("imu", Imu, "/imu"))}
        self.dynamic = self.node.create_publisher(TFMessage, "/tf", 10)
        self.static = self.node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.filtered, self.imu, self.wheel, self.clock = [], [], [], []
        for msg, topic, records in ((Odometry, "odometry/filtered", self.filtered),
                                     (Imu, "imu_validated", self.imu), (Odometry, "wheel_odom", self.wheel),
                                     (Clock, "filter_clock", self.clock)):
            self.node.create_subscription(msg, self.space + "/" + topic, records.append,
                                          qos_profile_sensor_data)
        model = root / "model.json"
        model.write_text(json.dumps({"schema": "cmr.p2/1.1", "wheel_vx_variance": 0.001,
                                     "imu_wz_variance": 0.001, "imu_wz_bias": 0.05}))
        self.trace = root / "inputs.csv"
        self.log = (root / "launch.log").open("x")
        self.now = 10 * NS
        self.wheel_velocity, self.imu_velocity = 0.15, 0.35
        self.process = subprocess.Popen(
            ["ros2", "launch", "--noninteractive", "cmr_tracking_ros", launch_file,
             f"run_id:={self.run}", "source_node:=p201_fixture", f"model_file:={model}",
             *launch_args], stdout=self.log, stderr=subprocess.STDOUT,
            start_new_session=True)

    @staticmethod
    def stamp(wire, value):
        wire.sec, wire.nanosec = divmod(value, NS)

    @staticmethod
    def ns(wire):
        return wire.sec * NS + wire.nanosec

    def send(self, key, stamp):
        if key == "clock":
            msg = self.Clock()
            self.stamp(msg.clock, stamp)
        elif key == "wheel":
            msg = self.Odom()
            self.stamp(msg.header.stamp, stamp)
            msg.header.frame_id, msg.child_frame_id = "odom", "base_footprint"
            msg.pose.pose.orientation.w = 1.0
            msg.twist.twist.linear.x = self.wheel_velocity
        else:
            msg = self.Imu()
            self.stamp(msg.header.stamp, stamp)
            msg.header.frame_id = "imu_link"
            msg.angular_velocity.z = self.imu_velocity
        self.pubs[key].publish(msg)

    def transform(self, parent, child, *, z=0.0, w=1.0, x=0.0):
        msg = self.Transform()
        self.stamp(msg.header.stamp, self.now)
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.rotation.x, msg.transform.rotation.z, msg.transform.rotation.w = x, z, w
        return msg

    def spin(self, seconds, predicate=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if predicate and predicate():
                return True
            self.executor.spin_once(timeout_sec=0.001)
        return predicate is None or predicate()

    def drive(self, seconds, *, omit=(), predicate=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert self.process.poll() is None
            if "clock" not in omit:
                self.now += 10_000_000
            for key in ("clock", "wheel", "imu"):
                if key not in omit:
                    self.send(key, self.now)
            self.spin(0.009)
            if predicate and predicate():
                return True
        return predicate is None or predicate()

    def ready(self):
        assert self.drive(6, predicate=lambda: len(self.filtered) >= 10)
        assert self.imu and self.wheel

    def row(self, topic, stamp, reason):
        if self.trace.exists():
            with self.trace.open() as stream:
                return next((r for r in csv.DictReader(stream)
                             if r["topic"] == topic and r["stamp_ns"] == str(stamp)
                             and r["reason"] == reason), None)
        return None

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGTERM)
                self.process.wait(timeout=5)
        self.log.close()
        self.executor.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown(context=self.context)


@pytest.fixture
def source(p2_manifest, request):
    assert 73 <= int(os.environ["ROS_DOMAIN_ID"]) <= 100
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    root = Path(p2_manifest["evidence"]) / ("r2-" + uuid4().hex[:12])
    root.mkdir(parents=True)
    timed = request.node.get_closest_marker("p2_case").args == ("P201.FaultTime",)
    sensor = Fixture(root, [f"trace_path:={root / 'inputs.csv'}"] if timed else [])
    try:
        yield sensor
    finally:
        sensor.close()


@pytest.mark.p2_case("P201.HealthRecovery")
@pytest.mark.parametrize("missing", ["wheel", "imu", "clock"])
def test_filter_withholds_output_after_sustained_loss(source, missing):
    source.ready()
    assert not source.trace.exists()
    source.drive(0.45, omit=(missing,))
    stopped = len(source.filtered)
    active_input = source.wheel if missing == "imu" else source.imu
    active_count = len(active_input)
    source.drive(0.28, omit=(missing,))
    assert len(source.filtered) == stopped
    if missing != "clock":
        assert len(active_input) > active_count
    assert source.drive(2.0, predicate=lambda: len(source.filtered) > stopped)


@pytest.mark.p2_case("P201.HealthRecovery")
def test_sensor_inputs_can_use_separate_publishers(source):
    source.ready()
    other = source.rclpy.create_node("sensor_fixture", context=source.context)
    try:
        source.pubs["wheel"] = other.create_publisher(source.Odom, "/odom", 5)
        source.pubs["imu"] = other.create_publisher(source.Imu, "/imu", 5)
        # Keep the fixture publishers alive so neither topic has a sole writer.
        source.spin(0.3)
        before = source.now
        assert source.drive(1.5, predicate=lambda: all(
            source.ns(stream[-1].header.stamp) > before for stream in (source.wheel, source.imu)))
    finally:
        other.destroy_node()


@pytest.mark.p2_case("P201.ResetRace")
def test_clock_writer_change_stops_estimator(source):
    source.ready()
    assert source.node.destroy_publisher(source.pubs["clock"])
    source.pubs["clock"] = source.node.create_publisher(source.Clock, "/clock", 5)
    assert source.spin(5, lambda: source.process.poll() is not None)
    assert "Clock or EKF writer changed" in (source.root / "launch.log").read_text()


@pytest.mark.p2_case("P201.ResetRace")
@pytest.mark.parametrize("repeat", range(3))
def test_clock_reset_stops_the_whole_estimator(source, repeat):
    source.ready()
    public_before = len(source.filtered)
    old_time = source.now
    source.now -= 3 * NS
    source.send("clock", source.now)
    for i in range(50):
        source.send("imu", old_time + i * 1000)
        source.send("wheel", old_time + i * 1000)
    assert source.spin(5, lambda: source.process.poll() is not None)
    assert "CLOCK_RESET" in (source.root / "launch.log").read_text()
    assert all(source.ns(msg.header.stamp) >= old_time - 3 * NS + NS
               for msg in source.filtered[public_before:])
    stopped = len(source.filtered)
    source.spin(0.3)
    assert len(source.filtered) == stopped


@pytest.mark.p2_case("P201.FaultTime")
def test_clock_can_arrive_after_both_measurements(source):
    source.ready()
    before = source.now
    assert source.spin(0.1, lambda: source.ns(source.clock[-1].clock) == before)
    stamp = before + 12_000_000
    source.send("wheel", stamp)
    source.send("imu", stamp)
    source.spin(0.007)
    assert not any(source.ns(msg.header.stamp) == stamp for msg in source.imu + source.wheel)
    source.now = stamp
    source.send("clock", stamp)
    assert source.spin(0.2, lambda: all(source.row(topic, stamp, "NONE")
                                      for topic in ("/odom", "/imu")))
    assert int(source.row("/odom", stamp, "NONE")["receive_ros_ns"]) == before
    assert int(source.row("/imu", stamp, "NONE")["receive_ros_ns"]) == before
    future = source.now + 80_000_000
    source.send("imu", future)
    source.send("wheel", stamp)
    assert source.drive(0.35, predicate=lambda: source.row("/imu", future, "FUTURE_STAMP")
                        and source.row("/odom", stamp, "DUPLICATE_STAMP"))


@pytest.mark.p2_case("P201.FaultTime")
def test_late_clock_cannot_revive_expired_samples(source):
    source.ready()
    stamp = source.now + 10_000_000
    for key in ("wheel", "imu"):
        source.send(key, stamp)
    source.spin(0.06)
    source.now = stamp
    source.send("clock", stamp)
    assert source.spin(0.2, lambda: all(source.row(topic, stamp, "FUTURE_STAMP")
                                      for topic in ("/odom", "/imu")))
    assert not any(source.ns(msg.header.stamp) == stamp for msg in source.imu + source.wheel)


@pytest.mark.p2_case("P201.FaultTime")
@pytest.mark.parametrize("key,topic,limit", [("imu", "/imu", 100), ("wheel", "/odom", 200)])
def test_maximum_measurement_age_is_inclusive(source, key, topic, limit):
    source.ready()
    source.drive(0.40, omit=(key,))
    assert source.spin(0.1, lambda: source.ns(source.clock[-1].clock) == source.now)
    edge = source.now - limit * 1_000_000
    source.send(key, edge - 1)
    source.send(key, edge)
    assert source.spin(0.22, lambda: source.row(topic, edge - 1, "INPUT_STALE")
                       and source.row(topic, edge, "NONE"))


@pytest.mark.p2_case("P201.TFOwnership")
def test_estimator_ignores_conflicting_public_tf(source):
    # A plausible conflicting IMU mounting rotation would invert gyro z if used.
    source.static.publish(source.Tf(transforms=[source.transform("base_footprint", "imu_link", x=1.0, w=0.0)]))
    second = source.node.create_publisher(source.Tf, "/tf", 10)
    source.ready()
    before = len(source.filtered)
    for _ in range(10):
        legitimate = source.transform("odom", "base_footprint")
        bad = source.transform("odom", "base_footprint")
        bad.transform.translation.x = 40.0
        source.dynamic.publish(source.Tf(transforms=[legitimate]))
        second.publish(source.Tf(transforms=[bad]))
        source.drive(0.04)
    assert len(source.filtered) > before
    assert all(abs(msg.angular_velocity.z - 0.30) < 1e-9 for msg in source.imu)
    assert all(abs(msg.pose.pose.position.x) < 1.0 for msg in source.filtered)
    topics = source.node.get_subscriber_names_and_types_by_node("sensor_health", source.space)
    assert not {"/tf", "/tf_static", "/scan"} & {topic for topic, _ in topics}


@pytest.mark.p2_case("P201.TFOwnership")
def test_official_downstream_tf_waits_for_an_async_sample(source):
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    source.ready()
    buffer = Buffer()
    listener = TransformListener(buffer, source.node, spin_thread=False)
    try:
        extrinsic = source.transform("base_footprint", "base_scan")
        source.static.publish(source.Tf(transforms=[extrinsic]))
        assert source.spin(1.0, lambda: buffer.can_transform("base_footprint", "base_scan", Time()))
        stamp = Time(nanoseconds=source.now)
        assert not buffer.can_transform("odom", "base_scan", stamp)
        source.dynamic.publish(source.Tf(transforms=[source.transform("odom", "base_footprint")]))
        assert source.spin(1.0, lambda: buffer.can_transform("odom", "base_scan", stamp))
        assert source.ns(buffer.lookup_transform("odom", "base_scan", stamp).header.stamp) == source.now
    finally:
        listener.unregister()


@pytest.mark.p2_case("P201.TFOwnership")
def test_replacement_monitor_stops_on_duplicate_edge(source):
    # Run only the adapter variant with takeover output enabled in an isolated test
    # namespace. The normal Runner launch and real EKF are exercised separately.
    prefix = subprocess.check_output(["ros2", "pkg", "prefix", "cmr_tracking_ros"], text=True).strip()
    binary = Path(prefix) / "lib/cmr_tracking_ros/sensor_health_node"
    command = [str(binary), "--ros-args", "-r", "__ns:=" + source.space + "_monitor",
               "-p", "source_node:=p201_fixture", "-p", "broadcast_tf:=true",
               "-p", "imu_mount_rpy:=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]"]
    with (source.root / "conflict.log").open("x") as log:
        monitor = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            assert source.spin(4, lambda: any(
                p.node_namespace == source.space + "_monitor"
                for p in source.node.get_publishers_info_by_topic("/tf")))
            source.dynamic.publish(source.Tf(transforms=[source.transform("odom", "base_footprint")]))
            assert source.spin(3, lambda: monitor.poll() is not None)
            assert monitor.returncode == 2
            assert "Duplicate TF owner" in (source.root / "conflict.log").read_text()
        finally:
            if monitor.poll() is None:
                monitor.terminate()
                monitor.wait(timeout=5)


@pytest.fixture
def perception(p2_manifest, request):
    from cmr_interfaces.msg import DetectionArray
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan

    assert 73 <= int(os.environ["ROS_DOMAIN_ID"]) <= 100
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    add_tracks = p2_manifest.get("track_pipeline", True)
    mode = getattr(request, "param", "rolling")
    launch = ["perception:=true"]
    if mode == "map":
        launch += ["instantaneous_scan:=true", "map_from_odom:=[0.0,0.0,0.0]"]
    root = Path(p2_manifest["evidence"]) / ("pipeline-" + uuid4().hex[:12])
    root.mkdir(parents=True)
    source = Fixture(root, launch)
    source.scan = source.node.create_publisher(LaserScan, "/scan", 5)
    source.detections, source.tracks = [], []
    source.node.create_subscription(DetectionArray, source.space + "/detections", source.detections.append, 10)
    if add_tracks:
        from cmr_interfaces.msg import TrackArray

        source.node.create_subscription(TrackArray, source.space + "/tracks", source.tracks.append, 10)
    source.map = source.node.create_publisher(OccupancyGrid, "/map",
                                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        yield source
    finally:
        source.close()


def send_scan(source, stamp, *, distance=1.0, increment=0.0, frame="base_scan"):
    from sensor_msgs.msg import LaserScan

    scan = LaserScan()
    source.stamp(scan.header.stamp, stamp)
    scan.header.frame_id = frame
    scan.angle_min, scan.angle_max, scan.angle_increment = -0.02, 0.02, 0.01
    scan.time_increment = struct.unpack("=f", struct.pack("=f", increment))[0]
    scan.scan_time = 4 * increment
    scan.range_min, scan.range_max = 0.1, 4.0
    scan.ranges = [distance] * 5
    source.scan.publish(scan)
    return scan


def expected_centroid(source, scan):
    def planar_pose(stamp):
        for before, after in zip(source.filtered, source.filtered[1:]):
            t0, t1 = (source.ns(msg.header.stamp) for msg in (before, after))
            if t0 <= stamp <= t1:
                q0, q1 = (msg.pose.pose for msg in (before, after))
                u = (stamp - t0) / (t1 - t0)
                a0, a1 = (2 * math.atan2(q.orientation.z, q.orientation.w) for q in (q0, q1))
                yaw = a0 + u * math.remainder(a1 - a0, math.tau)
                return ((1 - u) * q0.position.x + u * q1.position.x,
                        (1 - u) * q0.position.y + u * q1.position.y, yaw)
        pytest.fail(f"Pose samples did not cover {stamp}")

    result = []
    for i, radius in enumerate(scan.ranges):
        stamp = source.ns(scan.header.stamp) + round(i * scan.time_increment * NS)
        x, y, yaw = planar_pose(stamp)
        angle = scan.angle_min + i * scan.angle_increment
        beam_x, beam_y = -0.064 + radius * math.cos(angle), radius * math.sin(angle)
        result.append((x + math.cos(yaw) * beam_x - math.sin(yaw) * beam_y,
                       y + math.sin(yaw) * beam_x + math.cos(yaw) * beam_y))
    return [sum(row[i] for row in result) / len(result) for i in range(2)]


@pytest.mark.p2_case("P202.FaultTFClock")
def test_pipeline_projects_each_beam_at_measurement_time(perception):
    source = perception
    source.ready()
    assert source.drive(0.12)
    source.dynamic.publish(source.Tf(transforms=[source.transform("odom", "base_footprint", x=300.0)]))
    source.static.publish(source.Tf(transforms=[source.transform("base_footprint", "base_scan", x=400.0)]))
    # A rolling scan first arrives without the following EKF sample.
    first = source.now - 35_000_000
    scan = send_scan(source, first, increment=0.01)
    source.spin(0.008)
    assert not source.detections
    assert source.drive(1.0, predicate=lambda: len(source.detections) == 1)
    observed = source.detections[0]
    assert observed.header.frame_id == "odom"
    assert source.ns(observed.header.stamp) == first + round(4 * scan.time_increment * NS)
    assert observed.complete and len(observed.detections) == 1
    position = observed.detections[0]
    assert list(position.position) == pytest.approx(expected_centroid(source, scan), abs=5e-7)
    assert position.classification == position.UNKNOWN
    assert position.extent_xyxy[0] < position.position[0] < position.extent_xyxy[2]
    assert position.covariance[0] > 0 and position.covariance[3] > 0
    assert position.covariance[0] * position.covariance[3] > position.covariance[1] ** 2

    send_scan(source, first, increment=0.01)
    send_scan(source, source.now, frame="unverified_lidar", increment=0.01)
    send_scan(source, source.now)
    assert source.drive(0.2)
    assert len(source.detections) == 1
    # Valid scan timing with no new fusion samples cannot be satisfied by latest TF.
    assert source.drive(0.45, omit=("imu",))
    send_scan(source, source.now - 35_000_000, increment=0.01)
    assert source.drive(0.20, omit=("imu",))
    assert len(source.detections) == 1


def send_map(source):
    from nav_msgs.msg import OccupancyGrid

    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = 0.05
    grid.info.width = grid.info.height = 80
    grid.info.origin.position.x = grid.info.origin.position.y = -2.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [100 if x == 58 else 0 for _ in range(grid.info.height) for x in range(grid.info.width)]
    source.map.publish(grid)


@pytest.mark.parametrize("perception", ["map"], indirect=True)
@pytest.mark.p2_case("P203.Pipeline")
def test_pipeline_map_occlusion_expiry_and_clock_reset(perception):
    source = perception
    source.wheel_velocity, source.imu_velocity = 0.0, 0.05
    source.ready()
    send_map(source)
    assert source.drive(0.15)

    def observe(distance):
        before = len(source.detections)
        send_scan(source, source.now - 10_000_000, distance=distance)
        assert source.drive(0.6, predicate=lambda: len(source.detections) > before)
        assert source.drive(0.085)
        return source.detections[-1]

    wall = observe(1.0).detections
    assert len(wall) == 1 and wall[0].classification == wall[0].STATIC_SUPPORTED
    assert source.tracks and all(not batch.tracks for batch in source.tracks)

    for index in range(5):
        hits = observe(0.48 + 0.015 * index).detections
        assert len(hits) == 1 and hits[0].classification == hits[0].POTENTIAL_DYNAMIC
    tracked = source.tracks[-1].tracks
    assert len(tracked) == 1 and tracked[0].lifecycle == tracked[0].CONFIRMED
    identity = tracked[0].track_id
    assert 0 < tracked[0].state[2] < 3.0

    missed = observe(math.inf)
    assert missed.complete and not missed.detections
    assert source.tracks[-1].tracks[0].lifecycle == tracked[0].COASTING
    previous_age = source.tracks[-1].tracks[0].observation_age_s
    assert source.drive(0.4)
    coast = source.tracks[-1].tracks[0]
    assert coast.track_id == identity and coast.observation_age_s > previous_age
    assert source.drive(1.0, predicate=lambda: source.tracks[-1].tracks[0].observation_age_s >= 1.0)
    assert source.drive(1.5, predicate=lambda: not source.tracks[-1].tracks)
    observe(0.60)
    assert source.tracks[-1].tracks[0].track_id > identity
    epochs = [source.ns(batch.header.stamp) for batch in source.tracks]
    assert epochs == sorted(set(epochs))

    source.send("clock", NS)
    assert source.spin(6.0, lambda: source.process.poll() is not None)
    counts = len(source.detections), len(source.tracks)
    source.send("clock", 2 * NS)
    send_scan(source, 2 * NS, distance=0.60)
    source.spin(0.15)
    assert counts == (len(source.detections), len(source.tracks))



@pytest.mark.p2_case("P204.PredictionWire")
def test_installed_prediction_pipeline(p2_manifest):
    from cmr_interfaces.msg import PredictionArray, TrackArray
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data

    assert 73 <= int(os.environ["ROS_DOMAIN_ID"]) <= 100
    root = Path(p2_manifest["evidence"]) / ("forecast-" + uuid4().hex[:12])
    root.mkdir(parents=True)
    report = root / "probe.jsonl"
    source = Fixture(root, ("instantaneous_scan:=true", f"prediction_report:={report}",
                            "prediction_markers:=true"), launch_file="p2_system.launch.py")
    source.wheel_velocity, source.imu_velocity = 0.0, 0.05
    forecasts, tracks = [], {}
    source.scan = source.node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    source.node.create_subscription(PredictionArray, source.space + "/predictions", forecasts.append, 10)
    source.node.create_subscription(TrackArray, source.space + "/tracks",
        lambda msg: tracks.update({source.ns(msg.header.stamp): msg}), 10)
    try:
        source.ready()
        assert source.drive(3, predicate=lambda: len(source.node.get_subscriptions_info_by_topic("/scan")) >= 2)
        for i in range(5):
            send_scan(source, source.now - 10_000_000, distance=0.48 + .015 * i)
            source.drive(.12)
        good = [batch for batch in forecasts if batch.predictions and
                source.ns(batch.header.stamp) in tracks]
        assert good
        sample = good[-1]
        forecast = sample.predictions[0]
        state = next(t for t in tracks[source.ns(sample.header.stamp)].tracks
                     if t.track_id == forecast.track_id)
        assert sample.header.frame_id == "odom"
        assert forecast.observation_age_s == state.observation_age_s
        assert [source.ns(point.offset) for point in forecast.points] == [i * NS // 2 for i in range(7)]
        for i, point in enumerate(forecast.points):
            assert list(point.position) == pytest.approx(
                [state.state[j] + .5 * i * state.state[j+2] for j in range(2)], abs=1e-10)
        assert list(forecast.points[0].covariance) == pytest.approx(
            [state.covariance[i] for i in (0, 1, 4, 5)], abs=1e-10)
        assert (source.ns(forecast.valid_until) - source.ns(sample.header.stamp)) == 200_000_000
        assert source.drive(.4)
        assert forecasts[-1].predictions[0].track_id == forecast.track_id
        assert forecasts[-1].predictions[0].observation_age_s > forecast.observation_age_s
        assert source.drive(1.5, predicate=lambda: not forecasts[-1].predictions)
        rows = [json.loads(line) for line in report.read_text().splitlines()]
        assert any(r.get("state") == "AVAILABLE" for r in rows)
        assert any(r.get("state") == "EMPTY" for r in rows)
        assert not any(r["kind"] == "rejected" for r in rows)
        assert any(row["observations"] and row["observations"][0]["scan_receive_ns"]
                   for row in rows if row["kind"] == "prediction")
        scan_topics = source.node.get_publisher_names_and_types_by_node("prediction_probe", source.space)
        assert not any("cmd_vel" in topic for topic, _ in scan_topics)
        assert any(topic.endswith("/predictions_markers") for topic, _ in scan_topics)
        source.send("clock", NS)
        assert source.spin(5.0, lambda: source.process.poll() is not None)
        previous = len(forecasts)
        source.send("clock", source.now + NS)
        source.spin(.15)
        assert len(forecasts) == previous
    finally:
        source.close()


@pytest.mark.p2_case("P205.ProbeExpiry")
def test_read_only_probe_rejects_corruption_and_times_out(p2_manifest):
    import rclpy
    from cmr_interfaces.msg import PredictionArray, Prediction, PredictionPoint
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    assert 73 <= int(os.environ["ROS_DOMAIN_ID"]) <= 100
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    root = Path(p2_manifest["evidence"]) / ("probe-" + uuid4().hex[:12])
    root.mkdir(parents=True)
    report = root / "probe.jsonl"
    run = "/cmr_perception/test_" + uuid4().hex[:10]
    prefix = Path(subprocess.check_output(["ros2", "pkg", "prefix", "cmr_tracking_ros"],
                                          text=True).strip())
    rclpy.init(args=[])
    fixture = rclpy.create_node("prediction_protocol_fixture")
    producer = fixture.create_publisher(PredictionArray, run + "/predictions", 5)
    clock = fixture.create_publisher(Clock, run + "/clock", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    def set_clock(stamp):
        msg = Clock()
        Fixture.stamp(msg.clock, stamp)
        for _ in range(3):
            clock.publish(msg)
            time.sleep(.025)

    def received(kind, **fields):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if report.is_file():
                for line in report.read_text().splitlines(keepends=True):
                    if not line.endswith("\n"):
                        continue
                    row = json.loads(line)
                    if row["kind"] == kind and all(row.get(k) == v for k, v in fields.items()):
                        return row
            time.sleep(.01)
        pytest.fail(f"Missing {kind} {fields}")

    def send(stamp, until=None, age=.04, frame="odom", invalid_cov=False, duplicate=False, bad_grid=False):
        msg = PredictionArray()
        msg.header.frame_id = frame
        Fixture.stamp(msg.header.stamp, stamp)
        track = Prediction(track_id=1, observation_age_s=age)
        Fixture.stamp(track.valid_until, until if until is not None else stamp + NS // 5)
        for i in range(7):
            point = PredictionPoint(position=[1., 2.],
                                    covariance=[1., 2., 2., 1.] if invalid_cov else [1., 0., 0., 1.])
            Fixture.stamp(point.offset, i * NS // 2 + (i if bad_grid else 0))
            track.points.append(point)
        msg.predictions = [track, track] if duplicate else [track]
        producer.publish(msg)

    with (root / "launch.log").open("x") as log:
        proc = subprocess.Popen(
            [str(prefix / "lib/cmr_tracking_ros/prediction_probe.py"), "--ros-args",
             "-r", "__ns:=" + run, "-r", "/clock:=" + run + "/clock", "-p", "use_sim_time:=true",
             "-p", f"report_path:={report}"], stdout=log, stderr=subprocess.STDOUT)
        try:
            until = time.monotonic() + 5
            while not (producer.get_subscription_count() and clock.get_subscription_count()):
                assert proc.poll() is None and time.monotonic() < until
                time.sleep(.02)
            before = 10 * NS
            time.sleep(.18)
            set_clock(before)
            for reason, kwargs in (
                ("frame or order", {"frame": "map"}), ("observation age", {"age": -.01}),
                ("position or covariance", {"invalid_cov": True}), ("track identity", {"duplicate": True}),
                ("horizon", {"bad_grid": True}), ("expiry", {"until": before}),
            ):
                send(before, **kwargs)
                received("rejected", reason=reason)
            send(before)
            received("status", state="AVAILABLE")
            set_clock(before + 200_000_000)
            received("status", state="EXPIRED")
            for step, delay in enumerate((50, 100, 200), 1):
                stamp = before + step * NS
                set_clock(stamp + delay * 1_000_000)
                send(stamp)
                report_row = received("prediction", stamp_ns=stamp)
                if delay < 200:
                    assert report_row["observations"][0]["observation_ns"] == stamp - 40_000_000
                else:
                    assert report_row["expired"] == 1 and not report_row["observations"]
            before += 3 * NS
            send(before - 1)
            received("rejected", reason="frame or order")
            send(before + NS // 5)
            last = received("prediction", stamp_ns=before + NS // 5)
            stalled = received("status", state="STALLED")
            assert 300_000_000 <= stalled["steady_ns"] - last["receive_ns"] <= 360_000_000
            set_clock(NS)
            received("status", state="RESET")
            count = sum(r.get("kind") == "prediction" for r in map(json.loads, report.read_text().splitlines()))
            set_clock(before + NS)
            send(before + NS)
            time.sleep(.1)
            assert count == sum(r.get("kind") == "prediction" for r in map(json.loads, report.read_text().splitlines()))
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(5)
            fixture.destroy_node()
            rclpy.try_shutdown()



@pytest.mark.p2_case("P205.ProducerExit")
@pytest.mark.parametrize("binary", ["detection_node", "tracking_node", "ekf_node"])
def test_pipeline_exits_when_an_owned_producer_stops(p2_manifest, binary):
    import re
    from cmr_interfaces.msg import PredictionArray
    from sensor_msgs.msg import LaserScan

    assert 73 <= int(os.environ["ROS_DOMAIN_ID"]) <= 100
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    root = Path(p2_manifest["evidence"]) / ("producer-exit-" + uuid4().hex[:12])
    root.mkdir(parents=True)
    source = Fixture(root, ("instantaneous_scan:=true",), launch_file="p2_system.launch.py")
    source.wheel_velocity, source.imu_velocity = 0.0, 0.05
    forecasts = []
    source.scan = source.node.create_publisher(LaserScan, "/scan", 5)
    source.node.create_subscription(PredictionArray, source.space + "/predictions", forecasts.append, 10)
    try:
        source.ready()
        assert source.drive(2, predicate=lambda: source.node.count_subscribers("/scan") >= 1)
        for i in range(5):
            send_scan(source, source.now - 10_000_000, distance=.5)
            source.drive(.12)
        assert any(msg.predictions for msg in forecasts)
        log = (root / "launch.log").read_text()
        found = re.search(r"\[" + binary + r"-\d+\]: process started with pid \[(\d+)\]", log)
        assert found, log
        pid = int(found[1])
        assert os.getpgid(pid) == source.process.pid
        os.kill(pid, signal.SIGTERM)
        assert source.spin(7.0, lambda: source.process.poll() is not None)
        assert source.spin(.2)
        seen = len(forecasts)
        for _ in range(12):
            source.now += 10_000_000
            for source_key in ("clock", "wheel", "imu"):
                source.send(source_key, source.now)
            send_scan(source, source.now - 10_000_000, distance=.5)
            source.spin(.01)
        assert len(forecasts) == seen
        assert source.node.count_publishers(source.space + "/predictions") == 0
    finally:
        source.close()
