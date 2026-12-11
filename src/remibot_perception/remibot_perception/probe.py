"""Measure the camera topics and verify TF at the exact image stamps."""

import argparse
from collections import Counter, defaultdict, deque
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from . import frames
from .nodes import SENSOR, image_topic


def stamp_key(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class Probe(Node):
    def __init__(self, mode, external, gripper, check_cloud, infrared, rectified):
        super().__init__("remibot_camera_probe")
        self.mode = mode
        self.external = external
        self.gripper = gripper
        self.expectations = {}
        self.counts = Counter()
        self.bytes = Counter()
        self.delivered = defaultdict(list)
        self.pending = defaultdict(dict)
        self.aligned = {}
        self.cloud_samples = {}
        self.cloud_residuals = []
        self.evidence = {}
        self.errors = Counter()
        self.offsets = []
        self.latest_health = {}
        self.tf_queries = deque(maxlen=150)
        self.transforms = defaultdict(list)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        streams = []
        if external:
            streams.extend([(frames.EXTERNAL, "color", "rgb8", frames.COLOR),
                            (frames.EXTERNAL, "depth", "32FC1", frames.DEPTH),
                            (frames.EXTERNAL, "aligned_depth", "32FC1", frames.COLOR)])
            if infrared:
                streams.extend([(frames.EXTERNAL, "left_ir", "mono8", frames.LEFT_IR),
                                (frames.EXTERNAL, "right_ir", "mono8", frames.RIGHT_IR)])
        if gripper:
            streams.append((frames.GRIPPER, "color", "rgb8", frames.HAND))
            if rectified:
                streams.append((frames.GRIPPER, "rectified", "rgb8", frames.HAND))
        for camera, stream, encoding, frame in streams:
            key = f"{camera}/{stream}"
            self.expectations[key] = (encoding, frame)
            self.create_subscription(Image, image_topic(camera, stream), lambda msg, k=key: self.image(k, msg), SENSOR)
            self.create_subscription(CameraInfo, key + "/camera_info",
                                     lambda msg, k=key: self.info(k, msg), SENSOR)
        self.create_subscription(DiagnosticArray, "camera_diagnostics", self.health, SENSOR)
        self.create_subscription(DiagnosticArray, "camera_sync", self.sync, SENSOR)
        if external and check_cloud:
            self.create_subscription(PointCloud2, f"{frames.EXTERNAL}/points", self.cloud, SENSOR)
        self.check_cloud = check_cloud and external

    def account(self, key, size):
        self.counts[key] += 1
        self.bytes[key] += size
        self.delivered[key].append(time.monotonic())

    def image(self, key, msg):
        encoding, frame = self.expectations[key]
        bpp = {"rgb8": 3, "32FC1": 4, "mono8": 1}[encoding]
        if (msg.encoding != encoding or msg.header.frame_id != frame
                or msg.step != msg.width*bpp or len(msg.data) != msg.step*msg.height):
            self.errors["image_encoding_frame_or_size"] += 1
            return
        self.account(key, len(msg.data))
        self.matches(key, msg, "image")
        if key == frames.EXTERNAL + "/aligned_depth" and self.check_cloud:
            stamp = stamp_key(msg.header)
            self.aligned[stamp] = np.frombuffer(msg.data, dtype=">f4" if msg.is_bigendian else "<f4").reshape(
                msg.height, msg.width)
            if len(self.aligned) > 8:
                del self.aligned[next(iter(self.aligned))]
            self.check_cloud_alignment(stamp)
        if key not in self.evidence:
            self.evidence[key] = {"size": [msg.width, msg.height], "frame": msg.header.frame_id, "encoding": msg.encoding}
            if encoding == "32FC1":
                depth = np.frombuffer(msg.data, dtype=">f4" if msg.is_bigendian else "<f4")
                valid = np.isfinite(depth) & (depth > 0)
                self.evidence[key]["valid_fraction"] = float(valid.mean())
                if valid.any():
                    self.evidence[key]["median_depth_m"] = float(np.median(depth[valid]))
                else:
                    self.errors["no_valid_depth_in_sample"] += 1
        if key in (frames.EXTERNAL+"/color", frames.GRIPPER+"/color") and self.counts[key] % 4 == 1:
            if self.mode == "sim":
                target = "base_link"
            else:
                target = frames.MOUNTS[frames.GRIPPER][1] if frame == frames.HAND else frames.DEPTH
            self.tf_queries.append((target, frame, msg.header.stamp, time.monotonic()))

    def info(self, key, msg):
        self.matches(key, msg, "info")
        self.evidence.setdefault(key + "/camera_info", {"k": list(msg.k), "d": list(msg.d),
                                                       "distortion_model": msg.distortion_model})

    def matches(self, key, msg, side):
        paired = self.pending[key]
        stamp = stamp_key(msg.header)
        matching = paired.pop(stamp, None)
        value = (msg.width, msg.height, msg.header.frame_id)
        if matching is not None and matching[0] != side:
            if matching[1] == value:
                self.counts[key + "/matching_camera_info"] += 1
            else:
                self.errors["camera_info_mismatch"] += 1
        else:
            paired[stamp] = side, value
        if len(paired) > 16:
            del paired[next(iter(paired))]

    def cloud(self, msg):
        key = frames.EXTERNAL + "/points"
        self.account(key, len(msg.data))
        if (msg.header.frame_id != frames.COLOR or msg.point_step != 16 or len(msg.data) != msg.width*16
                or [(field.name, field.offset) for field in msg.fields] != [("x", 0), ("y", 4), ("z", 8), ("rgb", 12)]):
            self.errors["cloud_schema"] += 1
            return
        points = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 4)[:, :3]
        if key not in self.evidence:
            if not len(points) or not np.isfinite(points).all() or np.any(points[:, 2] <= 0):
                self.errors["cloud_coordinates_invalid"] += 1
                return
            self.evidence[key] = {"points": len(points), "sample_xyz_m": points[len(points)//2].tolist(),
                                  "frame": msg.header.frame_id, "min_z_m": float(points[:, 2].min())}
        if len(points):
            stamp = stamp_key(msg.header)
            self.cloud_samples[stamp] = points[::max(1, len(points)//48)].copy(), msg.header
            if len(self.cloud_samples) > 8:
                del self.cloud_samples[next(iter(self.cloud_samples))]
            self.check_cloud_alignment(stamp)

    def check_cloud_alignment(self, stamp):
        key = frames.EXTERNAL + "/aligned_depth/camera_info"
        calib = self.evidence.get(key)
        if stamp not in self.cloud_samples or stamp not in self.aligned or calib is None:
            return
        import cv2

        matrix = np.asarray(calib["k"]).reshape(3, 3)
        distortion = np.asarray(calib["d"])
        points, header = self.cloud_samples.pop(stamp)
        depth = self.aligned.pop(stamp)
        if calib["distortion_model"] == "equidistant":
            pixels, _ = cv2.fisheye.projectPoints(points.astype(np.float64).reshape(-1, 1, 3),
                                                  np.zeros(3), np.zeros(3), matrix, distortion)
        else:
            pixels, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), matrix, distortion)
        x, y = np.rint(pixels.reshape(-1, 2)).astype(int).T
        valid = (x >= 0) & (y >= 0) & (x < depth.shape[1]) & (y < depth.shape[0])
        errors = np.abs(depth[y[valid], x[valid]] - points[valid, 2])
        self.cloud_residuals.extend(errors[np.isfinite(errors)].tolist())
        target = "base_link" if self.mode == "sim" else frames.DEPTH
        try:
            transformed = frames.points_at_time(self.buffer, points[:1], header, target)
            self.evidence[frames.EXTERNAL + "/points"]["sample_transformed_xyz_m"] = transformed[0].tolist()
        except TransformException:
            pass

    def health(self, msg):
        self.latest_health = {entry.name: {v.key: v.value for v in entry.values} for entry in msg.status}

    def sync(self, msg):
        data = {field.key: field.value for field in msg.status[0].values}
        self.offsets.append(float(data["gripper_minus_external_ms"]))

    def measure_tf(self):
        for _ in range(len(self.tf_queries)):
            target, source, stamp, queued = self.tf_queries.popleft()
            try:
                tf = self.buffer.lookup_transform(target, source, Time.from_msg(stamp))
            except TransformException:
                if time.monotonic() - queued < 1:
                    self.tf_queries.append((target, source, stamp, queued))
                continue
            t = tf.transform.translation
            self.transforms[source].append([t.x, t.y, t.z])

    def report(self, seconds):
        rates = {}
        for key, times in self.delivered.items():
            n = len(times)
            rates[key] = {"received": n, "fps": (n-1)/(times[-1]-times[0]) if n > 1 else 0,
                          "payload_MB_s": self.bytes[key]/seconds/1e6}
        checks = {}
        for camera, values in self.transforms.items():
            a = np.asarray(values)
            checks[camera] = {"exact_stamp_lookups": len(a), "position_span_m": np.ptp(a, axis=0).tolist()}
        return {"received": rates, "checks": dict(self.counts), "data": self.evidence,
                "errors": dict(self.errors), "exact_stamp_tf": checks,
                "sync_pairs": len(self.offsets),
                "sync_signed_median_ms": float(np.median(self.offsets)) if self.offsets else None,
                "sync_abs_p95_ms": float(np.percentile(np.abs(self.offsets), 95)) if self.offsets else None,
                "cloud_vs_aligned_z": {"compared_points": len(self.cloud_residuals),
                    "p95_abs_error_m": float(np.percentile(self.cloud_residuals, 95)) if self.cloud_residuals else None},
                "publisher_diagnostics": self.latest_health}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--mode", choices=("physical", "sim"), default="physical")
    parser.add_argument("--external-only", action="store_true")
    parser.add_argument("--gripper-only", action="store_true")
    parser.add_argument("--no-cloud", action="store_true")
    parser.add_argument("--infrared", action="store_true")
    parser.add_argument("--rectified", action="store_true")
    parser.add_argument("--expect-motion", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.external_only and args.gripper_only or args.seconds <= 2:
        parser.error("Choose valid sources and a sample duration greater than two seconds")
    rclpy.init()
    node = Probe(args.mode, not args.gripper_only, not args.external_only, not args.no_cloud,
                 args.infrared, args.rectified)
    try:
        start = time.monotonic()
        while rclpy.ok() and time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.03)
            node.measure_tf()
        report = node.report(time.monotonic()-start)
        text = json.dumps(report, indent=2)
        if args.output:
            args.output.write_text(text+"\n", encoding="utf-8")
        print(text)
        if node.errors or any(node.counts[key+"/matching_camera_info"] == 0 for key in node.expectations):
            return 1
        if node.check_cloud and not node.counts[frames.EXTERNAL+"/points"]:
            return 1
        if node.check_cloud and (not node.cloud_residuals or np.percentile(node.cloud_residuals, 95) > 0.001):
            return 1
        if (node.external and not node.transforms[frames.COLOR]) or (node.gripper and not node.transforms[frames.HAND]):
            return 1
        if node.external and node.gripper and not node.offsets:
            return 1
        if args.mode == "sim" and node.external and max(report["exact_stamp_tf"][frames.COLOR]["position_span_m"]) > 1e-6:
            return 1
        if args.expect_motion and max(report["exact_stamp_tf"][frames.HAND]["position_span_m"]) < 0.01:
            return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
