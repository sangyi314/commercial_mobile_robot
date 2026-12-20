#!/usr/bin/env python3
"""Read-only PredictionArray consumer and optional RViz/evidence output."""
from collections import OrderedDict
import json
from math import floor, isfinite
import time

from cmr_interfaces.msg import DetectionArray, PredictionArray, TrackArray
from geometry_msgs.msg import Point
import rclpy
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

NS = 1_000_000_000
HORIZONS_NS = tuple(i * 500_000_000 for i in range(7))
MAX_FUTURE_NS = 20_000_000
MAX_STALL_NS = 300_000_000


def ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        raise ValueError("invalid time")
    return stamp.sec * NS + stamp.nanosec


def checked_covariance(covariance):
    a, b, c, d = covariance
    if not all(map(isfinite, covariance)) or a < 0 or d < 0:
        return False
    scale = max(abs(a), abs(b), abs(c), abs(d))
    if scale == 0:
        return True
    return abs(b - c) <= 1e-9 * scale and (a / scale) * (d / scale) >= (b / scale) ** 2 - 1e-12


def check(msg, now, previous):
    stamp = ns(msg.header.stamp)
    if msg.header.frame_id != "odom" or stamp <= previous:
        raise ValueError("frame or order")
    if now <= 0 or stamp - now > MAX_FUTURE_NS or now - stamp >= MAX_STALL_NS:
        raise ValueError("message age")
    ids = set()
    for track in msg.predictions:
        age = track.observation_age_s
        until = ns(track.valid_until)
        if track.track_id <= 0 or track.track_id in ids:
            raise ValueError("track identity")
        ids.add(track.track_id)
        if not isfinite(age) or not 0 <= age < 1:
            raise ValueError("observation age")
        observed = stamp - round(age * NS)
        if (observed <= 0 or not stamp < until
                or until - stamp > 200_000_000 or until - observed > NS + 1):
            raise ValueError("expiry")
        if tuple(ns(point.offset) for point in track.points) != HORIZONS_NS:
            raise ValueError("horizon")
        if any(not all(map(isfinite, point.position)) or not checked_covariance(point.covariance)
               for point in track.points):
            raise ValueError("position or covariance")
    return stamp


class Probe(Node):
    def __init__(self):
        super().__init__("prediction_probe")
        self.declare_parameter("report_path", "")
        self.declare_parameter("markers", False)
        path = self.get_parameter("report_path").value
        self.report = open(path, "x", buffering=1) if path else None
        self.scans = OrderedDict()
        self.last_stamp = 0
        self.received = 0
        self.snapshot = None
        self.reset = False
        self.status = "WAITING"
        self.create_subscription(PredictionArray, "predictions", self.receive, 5)
        if self.report:
            self.create_subscription(LaserScan, "scan", self.record_scan, qos_profile_sensor_data)
            self.create_subscription(DetectionArray, "detections", self.record_detection, 5)
        self.marker_pub = {}
        if self.get_parameter("markers").value:
            for name in ("detections", "tracks", "predictions"):
                self.marker_pub[name] = self.create_publisher(MarkerArray, name + "_markers", 1)
            self.create_subscription(DetectionArray, "detections", self.draw_detections, 5)
            self.create_subscription(TrackArray, "tracks", self.draw_tracks, 5)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.watchdog = self.create_timer(0.02, self.tick, clock=self.steady)
        self.jump_handler = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=False), post_callback=self.clock_reset)

    def write(self, kind, **fields):
        if self.report:
            self.report.write(json.dumps({"kind": kind, **fields}, allow_nan=False) + "\n")

    def record_scan(self, msg):
        received = time.monotonic_ns()
        try:
            stamp = ns(msg.header.stamp)
        except ValueError:
            return
        end = stamp + floor(max(0, len(msg.ranges) - 1) * (msg.time_increment * NS) + 0.5) if (
            stamp > 0 and isfinite(msg.time_increment) and msg.time_increment >= 0) else 0
        if not end:
            return
        self.scans[end] = received
        while len(self.scans) > 512:
            self.scans.popitem(last=False)
        self.write("scan", stamp_ns=end, receive_ns=received)

    def record_detection(self, msg):
        self.write("detection", stamp_ns=ns(msg.header.stamp), receive_ns=time.monotonic_ns(),
                   complete=msg.complete, detections=len(msg.detections))

    def transition(self, state, reason=""):
        if state != self.status:
            self.status = state
            self.get_logger().info(f"{state} {reason}".rstrip())
            self.write("status", state=state, reason=reason, steady_ns=time.monotonic_ns(),
                       clock_ns=self.get_clock().now().nanoseconds)
        if state != "AVAILABLE":
            self.snapshot = None
            if "predictions" in self.marker_pub:
                self.draw("predictions", None, [])

    def clock_reset(self, _jump):
        self.reset = True
        self.scans.clear()
        self.transition("RESET", "restart in a new run scope")
        for name in ("detections", "tracks"):
            if name in self.marker_pub:
                self.draw(name, None, [])

    def receive(self, msg):
        received = time.monotonic_ns()
        if self.reset:
            return
        now = self.get_clock().now().nanoseconds
        try:
            stamp = check(msg, now, self.last_stamp)
        except ValueError as exc:
            self.write("rejected", receive_ns=received, reason=str(exc), clock_ns=now)
            self.transition("INVALID", str(exc))
            return
        self.last_stamp, self.received = stamp, received
        observations = []
        usable = [track for track in msg.predictions if now < ns(track.valid_until)]
        for track in usable:
            observed = stamp - round(track.observation_age_s * NS)
            observations.append({"track_id": track.track_id, "observation_ns": observed,
                                 "expiry_ns": ns(track.valid_until),
                                 "scan_receive_ns": self.scans.get(observed)})
        self.write("prediction", stamp_ns=stamp, receive_ns=received, clock_ns=now,
                   observations=observations, expired=len(msg.predictions) - len(usable))
        if not observations:
            self.transition("EXPIRED" if msg.predictions else "EMPTY")
            return
        msg.predictions = usable
        self.snapshot = msg
        self.transition("AVAILABLE")
        self.draw_predictions(msg)

    def tick(self):
        if self.reset or not self.received:
            return
        now = self.get_clock().now().nanoseconds
        if time.monotonic_ns() - self.received >= MAX_STALL_NS:
            if self.status != "STALLED":
                self.transition("STALLED", "no recent prediction")
                for name in ("detections", "tracks"):
                    if name in self.marker_pub:
                        self.draw(name, None, [])
        elif self.snapshot is not None:
            valid = [p for p in self.snapshot.predictions if now < ns(p.valid_until)]
            if not valid:
                self.transition("EXPIRED")
            elif len(valid) != len(self.snapshot.predictions):
                self.snapshot.predictions = valid
                self.draw_predictions(self.snapshot)

    def draw(self, name, header, lines, marker_type=Marker.LINE_STRIP):
        if name not in self.marker_pub or self.reset and header is not None:
            return
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = "odom"
        markers = [clear]
        for i, line in enumerate(lines):
            marker = Marker(header=header, id=i, type=marker_type, action=Marker.ADD)
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = 0.045
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = {
                "detections": (1., .6, .15, 1.), "tracks": (.3, .8, 1., 1.),
                "predictions": (.4, 1., .4, 1.),
            }[name]
            marker.lifetime = Duration(seconds=0.3).to_msg()
            marker.points = [Point(x=float(x), y=float(y), z=.12) for x, y in line]
            markers.append(marker)
        self.marker_pub[name].publish(MarkerArray(markers=markers))

    def draw_detections(self, msg):
        if msg.header.frame_id == "odom":
            self.draw("detections", msg.header, [[d.position for d in msg.detections]], Marker.POINTS)

    def draw_tracks(self, msg):
        if msg.header.frame_id == "odom":
            lines = [[(x, y), (x + .5 * vx, y + .5 * vy)] for t in msg.tracks
                     for x, y, vx, vy in [t.state] if t.lifecycle != t.TENTATIVE]
            self.draw("tracks", msg.header, lines)

    def draw_predictions(self, msg):
        self.draw("predictions", msg.header, [[p.position for p in t.points] for t in msg.predictions])


def main():
    rclpy.init()
    probe = Probe()
    try:
        rclpy.spin(probe)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if probe.report:
            probe.report.close()
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
