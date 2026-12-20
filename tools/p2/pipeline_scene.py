"""Runner-owned Gazebo fixtures for software integration, with separate pose readback.

The actor-only set_pose_vector and independent capture reuse the P2-02/03
archived detection_scene.py transport. No fixture message enters the ROS graph.
"""
from contextlib import contextmanager
from collections import deque
import json
from math import cos, hypot, isfinite, pi, sin
import os
import select
import sys
from threading import Lock
import xml.etree.ElementTree as ET

from tools.runner.runner_core import write_json

NS = 10**9
ACTORS = {"p202_target": .16, "p202_second": .16, "p202_occluder": .115}
PARKED = {name: (26.0 + i, 25.0) for i, name in enumerate(ACTORS)}
LASER = (-2.064, -.5)
KINDS = {"static", "crossing", "occlusion"}


def world_with_actors(original):
    tree = ET.fromstring(original)
    world = tree.find("world")
    if world is None or world.get("name") != "default":
        raise ValueError("expected reviewed Runner world")
    for name, radius in ACTORS.items():
        if world.find(f"model[@name='{name}']") is not None:
            raise ValueError("integration actor already present")
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "true"
        x, y = PARKED[name]
        ET.SubElement(model, "pose").text = f"{x} {y} .24 0 0 0"
        link = ET.SubElement(model, "link", name="body")
        for tag in ("collision", "visual"):
            element = ET.SubElement(link, tag, name=tag)
            cylinder = ET.SubElement(ET.SubElement(element, "geometry"), "cylinder")
            ET.SubElement(cylinder, "radius").text = str(radius)
            ET.SubElement(cylinder, "length").text = "0.48"
    return ET.tostring(tree, encoding="utf-8", xml_declaration=True)


def positions(kind, seconds, seed):
    x, y = LASER
    if kind == "static":
        return {**PARKED, "p202_target": (x + 2.38, y + .35)}
    angle = seconds * .4 + 2 * pi * (seed % 83) / 83
    side = .46 * sin(angle)
    if kind == "crossing":
        return {**PARKED, "p202_target": (x + 2.38, y + side),
                "p202_second": (x + 3.02, y - side)}
    hidden = 3 <= seconds % 10 < 3 + (.2, .5, 1., 2.)[int(seconds // 10) % 4]
    blocker = side if hidden else side + .54
    return {**PARKED, "p202_target": (x + 2.4, y + side),
            "p202_occluder": (x + 1.1, y + (1.1 / 2.4) * blocker)}



def dataset_positions(group, parameters, seconds):
    depth, center, rate, activation, direction = parameters
    family = group["family"]
    x, y = LASER
    side = center + direction * .42 * sin(rate * seconds)
    if family == "crossing":
        return {**PARKED, "p202_target": (x + depth, y + side),
                "p202_second": (x + depth + .63, y - side)}
    if family == "head_on":
        approach = .64 * (1 - cos(rate * seconds))
        return {**PARKED, "p202_target": (x + depth + .4 - approach, y + center)}
    if family == "sharp_turn":
        first = min(seconds, activation)
        second = min(max(seconds - activation, 0), 8.)
        return {**PARKED, "p202_target": (x + depth + .055 * first, y + center + direction * .09 * second)}
    if family == "stop_go":
        age = seconds % 12
        run = min(age, 3.) + max(0., min(age, 10.) - 7.)
        progress = 6. - run if int(seconds / 12) % 2 else run
        return {**PARKED, "p202_target": (x + depth, y + center + direction * .075 * (progress - 3.))}
    if family == "occlusion":
        hidden = activation <= seconds < activation + group["occlusion_ms"] / 1e3
        blocker = side if hidden else side + .54
        return {**PARKED, "p202_target": (x + depth, y + side),
                "p202_occluder": (x + 1.1, y + (1.1 / depth) * blocker)}
    raise ValueError("ego-motion windows use the original Mission path")


def check_actor(name, x, y):
    if name not in ACTORS or not all(isfinite(v) for v in (x, y)) or hypot(x - LASER[0], y - LASER[1]) < .75:
        raise ValueError("pose command outside the simulation fixture")


def pose_service(run_id):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, NodeOptions

    partition = os.environ["GZ_PARTITION"]
    if partition != "cmr_" + run_id:
        raise ValueError("fixture worker needs the owned Runner partition")
    options = NodeOptions()
    options.partition = partition
    node = Node(options)
    for raw in sys.stdin:
        data = json.loads(raw)
        if {a["name"] for a in data} != set(ACTORS) or len(data) != len(ACTORS):
            raise ValueError("invalid fixture pose vector")
        request = Pose_V()
        for a in data:
            check_actor(a["name"], a["x"], a["y"])
            p = request.pose.add()
            p.name, p.id = a["name"], a["id"]
            p.position.x, p.position.y, p.position.z = a["x"], a["y"], .24
            p.orientation.w = 1.
        ok, reply = node.request("/world/default/set_pose_vector", request, Pose_V, Boolean, 500)
        print(json.dumps({"acknowledged": bool(ok and reply.data)}), flush=True)


@contextmanager
def fixtures(supervisor, run, link, env, root, budget):
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, NodeOptions

    def observe(msg):
        stamp = msg.header.stamp
        poses = {p.name: (p.id, p.position.x, p.position.y, p.orientation.z, p.orientation.w)
                 for p in msg.pose if p.name in ACTORS or p.name == "turtlebot3_waffle"}
        with lock:
            if len(queue) >= 4096:
                overflow[0] = True
                return
            queue.append((stamp.sec * NS + stamp.nsec, poses))

    def drain():
        with lock:
            if overflow[0]:
                raise RuntimeError("fixture pose capture overflow")
            rows = list(queue)
            queue.clear()
        for ns, poses in rows:
            actors.update({name: pose[0] for name, pose in poses.items() if name in ACTORS})
            print(json.dumps({"stamp_ns": ns, "poses": poses}), file=truth)

    def place(points):
        packet = [{"name": name, "id": actors[name], "x": x, "y": y} for name, (x, y) in points.items()]
        mover.process.stdin.write(json.dumps(packet).encode() + b"\n")
        mover.process.stdin.flush()
        limit = budget.child(2)
        while not select.select([mover.process.stdout], [], [], 0)[0]:
            limit.require()
            link.pump()
            drain()
        result = json.loads(mover.process.stdout.readline())
        print(json.dumps({"actors": packet, **result}), file=requests)
        if not result["acknowledged"]:
            raise RuntimeError("Gazebo rejected the fixture placement")

    queue, lock, actors, overflow = deque(), Lock(), {}, [False]
    topic = "/world/default/pose/info"
    options = NodeOptions()
    options.partition = env["GZ_PARTITION"]
    node = Node(options)
    if not node.subscribe(Pose_V, topic, observe):
        raise RuntimeError("cannot subscribe to independent model pose")
    mover = None
    try:
        with (run / "runtime/p2-fixture-truth.jsonl").open("x") as truth, \
                (run / "runtime/p2-fixture-requests.jsonl").open("x") as requests:
            limit = budget.child(5)
            while set(actors) != set(ACTORS):
                limit.require()
                link.pump()
                drain()
            service = "/world/default/set_pose_vector"
            if len(node.service_info(service)) != 1:
                raise RuntimeError("fixture service requires one provider")
            mover = supervisor.spawn("p2-fixtures", [sys.executable, "-B", "-m", "tools.p2.pipeline_scene",
                                                    run.name], env, root, ipc=True)
            write_json(run / "runtime/p2-fixture-actors.json", {"ids": actors, "radii": ACTORS})
            try:
                yield place, drain
            finally:
                drain()
    finally:
        node.unsubscribe(topic)
        if mover is not None:
            mover.critical = False
            if mover.process.poll() is None:
                mover.process.stdin.close()


if __name__ == "__main__":
    pose_service(sys.argv[1])
