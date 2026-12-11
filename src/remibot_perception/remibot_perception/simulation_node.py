"""Publish MuJoCo camera captures and their joint-state snapshot on one simulated clock."""

import math
import time

from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from . import frames, messages
from .sim import Scene, colored_cloud, factory_color
from .timing import PublicationRate, sim_stamp


def camera_frusta(node, optics):
    descriptors = [(frames.COLOR, optics[frames.EXTERNAL], 0.30),
                   (frames.HAND, optics[frames.GRIPPER], 0.13)]
    node.frusta([desc for name, desc in zip(frames.MOUNTS, descriptors) if name in node.enabled])


def nominal_frusta(node, config):
    infos = {}
    factory = factory_color(node.option("factory_intrinsics"))
    for name, item in config["optics"].items():
        w, h = item["width"], item["height"]
        if name == frames.EXTERNAL and factory:
            sx, sy = w / factory["width"], h / factory["height"]
            fx, fy = factory["fx"] * sx, factory["fy"] * sy
            cx, cy = (factory["ppx"] + 0.5) * sx - 0.5, (factory["ppy"] + 0.5) * sy - 0.5
        else:
            fx = fy = h / (2 * math.tan(math.radians(item["fovy_deg"]) / 2))
            cx, cy = (w-1)/2, (h-1)/2
        infos[name] = messages.info(w, h, [[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    camera_frusta(node, infos)


def demo_position(poses, seconds, moving):
    if not moving:
        return poses[0]
    step = seconds / 3
    a = poses[int(step) % len(poses)]
    b = poses[(int(step)+1) % len(poses)]
    t = (1 - math.cos(math.pi * (step % 1))) / 2
    return {name: (1-t)*a[name] + t*b[name] for name in a}


def run(node, config):
    source = Scene(node.option("robot_urdf"), config, factory_color(node.option("factory_intrinsics")), realtime=True)
    try:
        camera_frusta(node, source.optics)
        clock = node.create_publisher(Clock, "/clock", 1)
        joint_pub = node.create_publisher(JointState, "/joint_states", 10)
        fps = node.option("sim_fps")
        if not 0 < fps <= 60:
            raise ValueError("sim_fps must be in (0, 60]")
        poses = config.get("demo_poses") or [{name: 0.0 for name in source.joints}]
        index = 0
        cloud_rate = PublicationRate(node.cloud_period)
        start = time.monotonic()
        while not node.stop.is_set():
            now = time.monotonic()
            elapsed = now - start
            frame = sim_stamp(1_000_000_000 + round(elapsed * 1e9), index)
            joint = demo_position(poses, elapsed, node.option("sim_motion"))
            source.set_joints(joint)
            clock.publish(Clock(clock=frame.msg()))
            joint_msg = JointState(name=source.joints, position=[
                float(source.data.qpos[source.indices[name]]) for name in source.joints])
            joint_msg.header.stamp = frame.msg()
            joint_pub.publish(joint_msg)
            if frames.EXTERNAL in node.enabled:
                rgb = source.render(frames.EXTERNAL)
                depth = source.render(frames.EXTERNAL, "depth")
                info = source.optics[frames.EXTERNAL]
                node.publish_image(frames.EXTERNAL, "color", rgb, "rgb8", info, frames.COLOR, frame)
                node.publish_image(frames.EXTERNAL, "depth", depth, "32FC1", info, frames.DEPTH, frame)
                node.publish_image(frames.EXTERNAL, "aligned_depth", depth, "32FC1", info, frames.COLOR, frame)
                node.pair(0, frame)
                if cloud_rate.ready(frame.stamp_ns):
                    xyz, colors = colored_cloud(depth, rgb, info, node.cloud_stride)
                    node.publish_cloud(xyz, colors, frame)
            if frames.GRIPPER in node.enabled:
                rgb = source.render(frames.GRIPPER)
                node.publish_image(frames.GRIPPER, "color", rgb, "rgb8", source.optics[frames.GRIPPER], frames.HAND, frame)
                node.pair(1, frame)
            index += 1
            node.stop.wait(max(0, now + 1/fps - time.monotonic()))
    finally:
        source.close()
