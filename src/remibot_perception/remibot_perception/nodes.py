"""ROS 2 publication, diagnostics, and exclusive physical or virtual camera sources."""

from collections import Counter, defaultdict, deque
import os
import resource
import signal
import threading
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from . import frames, messages
from .timing import ApproximatePairs


SENSOR = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
IMAGE_NAMES = {"color": "image_raw", "depth": "image", "aligned_depth": "image",
               "left_ir": "image_raw", "right_ir": "image_raw", "rectified": "image_rect"}


def image_topic(camera, stream):
    return f"{camera}/{stream}/{IMAGE_NAMES[stream]}"


def describe(name, values, warning=False):
    return DiagnosticStatus(name=name, level=DiagnosticStatus.WARN if warning else DiagnosticStatus.OK,
                            message="Check stream health" if warning else "OK",
                            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])


class CameraNode(Node):
    def __init__(self):
        super().__init__("remibot_cameras")
        defaults = {
            "mode": "physical", "external": True, "gripper": True, "infrared": False, "external_fps": 30,
            "gripper_device": "", "gripper_intrinsics": "", "factory_intrinsics_output": "",
            "physical_mounts": "", "simulation_mounts": "", "factory_intrinsics": "", "robot_urdf": "",
            "cloud_hz": 5.0, "cloud_stride": 2, "stale_ms": 180.0, "sync_slop_ms": 40.0,
            "sim_fps": 12.0, "sim_motion": False,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.mode = self.option("mode")
        if self.mode not in ("physical", "sim", "frames"):
            raise ValueError("mode must be physical, sim, or frames")
        self.enabled = [name for name, enabled in ((frames.EXTERNAL, self.option("external")),
                                                    (frames.GRIPPER, self.option("gripper"))) if enabled]
        self.stop = threading.Event()
        self.lock = threading.RLock()
        self.failed = None
        self.workers = []
        self.translations = {}
        self.stats = defaultdict(Counter)
        self.window = defaultdict(lambda: deque(maxlen=150))
        self.sequences = {}
        self.last = {}
        self.opened = time.monotonic_ns()
        self.cpu_sample = time.process_time(), time.monotonic()
        self.pairs = ApproximatePairs(self.option("sync_slop_ms"))
        self.offsets = deque(maxlen=150)
        rate = self.option("cloud_hz")
        if rate < 0 or self.option("cloud_stride") < 1 or self.option("stale_ms") <= 0:
            raise ValueError("Invalid cloud rate, cloud stride, or stale threshold")
        self.cloud_period = round(1e9 / rate) if rate else 0
        self.cloud_stride = self.option("cloud_stride")
        self.stale_ns = round(self.option("stale_ms") * 1e6)
        self.image_pubs = {}
        self.infos = {}
        self.timing_pubs = {}
        self.point_pub = None
        self.stamp_pub = None
        self.broadcaster = StaticTransformBroadcaster(self)
        self.marker_pub = self.create_publisher(MarkerArray, "camera_frusta", LATCHED)
        self.marker_array = None
        self.health_pub = self.create_publisher(DiagnosticArray, "camera_diagnostics", SENSOR)
        self.sync_pub = self.create_publisher(DiagnosticArray, "camera_sync", SENSOR)
        self.guard_topics = []

    def option(self, key):
        return self.get_parameter(key).value

    def system_stamp(self):
        return self.get_clock().now().to_msg()

    def static(self, transforms):
        with self.lock:
            self.translations.update({transform.child_frame_id: transform for transform in transforms})
            self.broadcaster.sendTransform(list(self.translations.values()))

    def declare_stream(self, camera, stream):
        key = camera, stream
        self.image_pubs[key] = self.create_publisher(Image, image_topic(*key), SENSOR)
        self.infos[key] = self.create_publisher(CameraInfo, f"{camera}/{stream}/camera_info", SENSOR)
        self.timing_pubs[key] = self.create_publisher(DiagnosticArray, f"{camera}/{stream}/timing", SENSOR)

    def start(self):
        from . import physical

        external, gripper = frames.EXTERNAL in self.enabled, frames.GRIPPER in self.enabled
        if not self.enabled:
            raise ValueError("Enable at least one camera")
        if self.mode == "physical" and self.option("use_sim_time"):
            raise ValueError("Physical sensors require system ROS time")
        if self.mode != "frames":
            self.guard_topics = [self.resolve_topic_name(image_topic(name, "color")) for name in self.enabled]
            if self.mode == "sim":
                self.guard_topics.extend(("/clock", "/joint_states"))
            # Wait briefly for DDS to discover an existing source before creating competing topics.
            until = time.monotonic() + 1
            while time.monotonic() < until:
                self.check_conflicts(allowed=0)
                time.sleep(0.05)
            if external:
                for stream in ("color", "depth", "aligned_depth"):
                    self.declare_stream(frames.EXTERNAL, stream)
                if self.mode == "physical" and self.option("infrared"):
                    for stream in ("left_ir", "right_ir"):
                        self.declare_stream(frames.EXTERNAL, stream)
                if self.cloud_period:
                    self.point_pub = self.create_publisher(PointCloud2, f"{frames.EXTERNAL}/points", SENSOR)
                    self.stamp_pub = self.create_publisher(DiagnosticArray, f"{frames.EXTERNAL}/points/timing", SENSOR)
            if gripper:
                self.declare_stream(frames.GRIPPER, "color")
                if self.mode == "physical" and self.option("gripper_intrinsics"):
                    self.declare_stream(frames.GRIPPER, "rectified")
        if self.mode == "physical":
            measured = self.option("physical_mounts")
            if measured:
                config = frames.load_mounts(measured, "physical_measured")
                self.static(frames.mounting_tf(config, self.system_stamp(), self.enabled))
            else:
                self.get_logger().info("Factory optical TF enabled. Base and gripper mounting TF await measured extrinsics.")
            if external:
                self.spawn(physical.external)
            if gripper:
                self.spawn(physical.gripper)
        else:
            config = frames.load_mounts(self.option("simulation_mounts"), "simulation_only")
            stamp = self.system_stamp()
            transforms = frames.mounting_tf(config, stamp, self.enabled) + frames.optical_tf(stamp, external, gripper)
            if external:
                transforms.append(frames.transform(frames.COLOR, frames.DEPTH, (0, 0, 0), np.eye(3), stamp))
            self.static(transforms)
            if self.mode == "sim":
                from .simulation_node import run
                self.spawn(run, config)
            else:
                from .simulation_node import nominal_frusta
                nominal_frusta(self, config)

    def check_conflicts(self, allowed):
        for topic in self.guard_topics:
            if self.count_publishers(topic) > allowed:
                raise RuntimeError(f"Another source publishes {topic}; use a separate ROS domain")

    def spawn(self, function, *args):
        def work():
            try:
                function(self, *args)
            except Exception as exc:
                if not self.stop.is_set():
                    self.failed = exc
                self.stop.set()

        thread = threading.Thread(target=work, name=function.__name__)
        self.workers.append(thread)
        thread.start()

    def fresh(self, camera, timing):
        if time.monotonic_ns() - timing.capture_steady_ns <= self.stale_ns:
            return True
        self.drop(camera, "stale_frames")
        return False

    def drop(self, camera, key, count=1):
        with self.lock:
            self.stats[camera][key] += count

    def sequence(self, camera, stream, sequence):
        key = camera, stream
        previous = self.sequences.get(key)
        self.sequences[key] = sequence
        if previous is not None:
            missing = (sequence - previous - 1) & 0xFFFFFFFF
            if 0 < missing < 0x80000000:
                self.drop(camera, stream + "_sequence_gaps", missing)

    def timing(self, publisher, hdr, timing, name, extra=None):
        data = {"source_timestamp_ns": timing.raw_ns, "source_domain": timing.domain,
                "source_frame_number": timing.frame_number, "conversion": timing.conversion,
                "age_ms": round((time.monotonic_ns() - timing.capture_steady_ns) / 1e6, 3)}
        data.update(extra or {})
        publisher.publish(DiagnosticArray(header=hdr, status=[describe(name, data)]))

    def publish_image(self, camera, stream, array, encoding, info, frame, stamp, extra=None):
        hdr = messages.header(frame, stamp)
        info.header = hdr
        msg = messages.image(array, encoding, hdr)
        key = camera, stream
        self.image_pubs[key].publish(msg)
        self.infos[key].publish(info)
        self.timing(self.timing_pubs[key], hdr, stamp, f"{camera}/{stream}", extra)
        self.account(camera, stream, len(msg.data), stamp)

    def publish_cloud(self, points, colors, stamp, extra=None):
        hdr = messages.header(frames.COLOR, stamp)
        msg = messages.cloud(points, colors, hdr)
        self.point_pub.publish(msg)
        self.timing(self.stamp_pub, hdr, stamp, "external_camera/points", extra)
        self.account(frames.EXTERNAL, "points", len(msg.data), stamp)

    def account(self, camera, stream, size, timing):
        with self.lock:
            now = time.monotonic_ns()
            self.window[camera, stream].append((now, size, (now-timing.capture_steady_ns)/1e6))
            self.last[camera, stream] = now

    def pair(self, index, input_time):
        if len(self.enabled) != 2:
            return
        with self.lock:
            match = self.pairs.push(index, input_time.stamp_ns)
            if match:
                offset = (match[1] - match[0]) / 1e6
                self.offsets.append(offset)
                self.sync_pub.publish(DiagnosticArray(header=messages.header("", input_time), status=[
                    describe("approximate_color_pair", {"external_stamp_ns": match[0], "gripper_stamp_ns": match[1],
                                                       "gripper_minus_external_ms": offset,
                                                       "sync_slop_ms": self.option("sync_slop_ms")})]))

    def diagnostics(self):
        now = time.monotonic_ns()
        results = []
        with self.lock:
            for camera in self.enabled:
                stale = now - self.last.get((camera, "color"), self.opened) > 1_000_000_000
                results.append(describe(camera, dict(self.stats[camera]), stale))
            for (cam, stream), samples in self.window.items():
                sample = [entry for entry in samples if now - entry[0] <= 4_000_000_000]
                if len(sample) < 2:
                    continue
                elapsed = (sample[-1][0] - sample[0][0]) / 1e9
                results.append(describe(f"{cam}/{stream}", {"fps": round((len(sample)-1)/elapsed, 2),
                    "payload_MB_s": round(sum(item[1] for item in sample[1:])/elapsed/1e6, 2),
                    "capture_to_publish_p95_ms": round(float(np.percentile([item[2] for item in sample], 95)), 2)}))
            if self.offsets:
                results.append(describe("approximate_color_sync", {"pairs_in_window": len(self.offsets),
                    "signed_median_ms": round(float(np.median(self.offsets)), 2),
                    "absolute_p95_ms": round(float(np.percentile(np.abs(self.offsets), 95)), 2),
                    "unpaired_external": self.pairs.unpaired[0], "unpaired_gripper": self.pairs.unpaired[1]}))
        cpu, wall = time.process_time(), time.monotonic()
        cpu_pct = (cpu-self.cpu_sample[0]) / (wall-self.cpu_sample[1]) * 100
        self.cpu_sample = cpu, wall
        results.append(describe("process", {"pid": os.getpid(), "cpu_percent_one_core": round(cpu_pct, 1),
            "peak_rss_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 2)}))
        msg = DiagnosticArray(status=results)
        msg.header.stamp = self.system_stamp()
        self.health_pub.publish(msg)
        if self.marker_array is not None:
            self.marker_pub.publish(self.marker_array)

    def frusta(self, cameras):
        result = MarkerArray()
        for index, (frame, info, distance) in enumerate(cameras):
            marker = Marker(ns="camera_frusta", id=index, type=Marker.LINE_LIST, action=Marker.ADD,
                            frame_locked=True)
            marker.header.frame_id = frame
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.003
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.15, 0.8, 1.0, 1.0
            corners = [Point(x=(u-info.k[2])*distance/info.k[0], y=(v-info.k[5])*distance/info.k[4], z=distance)
                       for u, v in ((0, 0), (info.width-1, 0), (info.width-1, info.height-1), (0, info.height-1))]
            for i, corner in enumerate(corners):
                marker.points.extend((Point(), corner, corner, corners[(i+1) % 4]))
            result.markers.append(marker)
            axes = Marker(ns="camera_optical_axes", id=index, type=Marker.LINE_LIST, action=Marker.ADD,
                          frame_locked=True)
            axes.header.frame_id = frame
            axes.pose.orientation.w = 1.0
            axes.scale.x = 0.006
            axes.color.a = 1.0
            length = min(distance / 3, 0.07)
            for axis, color in zip(np.eye(3), np.eye(3)):
                xyz = tuple(axis * length)
                rgb = tuple(color)
                axes.points.extend((Point(), Point(x=xyz[0], y=xyz[1], z=xyz[2])))
                axes.colors.extend([ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)] * 2)
            result.markers.append(axes)
        self.marker_array = result
        self.marker_pub.publish(result)


def main():
    def interrupt(*_):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    previous = signal.signal(signal.SIGTERM, interrupt)
    node = None
    status = 0
    try:
        node = CameraNode()
        node.start()
        deadline = 0
        while rclpy.ok() and not node.stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() >= deadline:
                node.check_conflicts(allowed=1)
                node.diagnostics()
                deadline = time.monotonic() + 1
        if node.failed:
            raise RuntimeError(str(node.failed)) from node.failed
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, ValueError, OSError, ImportError) as exc:
        if node:
            node.get_logger().error(str(exc))
        else:
            print(exc)
        status = 1
    finally:
        if node:
            node.stop.set()
            for worker in node.workers:
                worker.join()
            node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGTERM, previous)
    return status
