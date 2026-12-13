"""Offline Humble component lifecycle, demand, geometry and transport check."""

from collections import defaultdict
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest

import numpy as np
import rclpy
from composition_interfaces.srv import LoadNode, UnloadNode
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from tf2_msgs.msg import TFMessage


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


class ComponentGraph(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        saved = {k: os.environ.get(k) for k in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS_LOG_DIR")}

        def restore():
            for key, value in saved.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value

        self.addCleanup(restore)
        os.environ["ROS_DOMAIN_ID"] = os.environ.get("REMIBOT_TEST_DOMAIN", "119")
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        os.environ["ROS_LOG_DIR"] = self.temp.name
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        self.node = rclpy.create_node("phase1_graph_test")
        self.addCleanup(self.node.destroy_node)
        self.process = subprocess.Popen(
            ["ros2", "run", "rclcpp_components", "component_container_mt", "--ros-args",
             "-r", "__node:=phase1_test_container"], start_new_session=True,
        )
        self.addCleanup(self.stop)
        self.load = self.node.create_client(LoadNode, "/phase1_test_container/_container/load_node")
        self.unload = self.node.create_client(UnloadNode, "/phase1_test_container/_container/unload_node")
        self.assertTrue(self.load.wait_for_service(timeout_sec=8))
        self.diag = {}
        self.observed = {}
        self.sync = []
        self.transforms = {}
        self.received = defaultdict(dict)
        self.subscribe(DiagnosticArray, "camera_diagnostics", lambda m: self.save_status(m, self.diag))
        self.subscribe(DiagnosticArray, "perception_observer/diagnostics", lambda m: self.save_status(m, self.observed))
        self.subscribe(DiagnosticArray, "camera_sync", self.sync.append)
        self.node.create_subscription(TFMessage, "/tf_static", self.save_tf,
                                      QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def stop(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
                self.fail("Component container did not stop on SIGINT")
        self.assertEqual(self.process.returncode, 0)

    def subscribe(self, kind, topic, callback=None):
        def store(msg):
            rows = self.received[topic]
            rows[stamp(msg.header)] = msg
            if len(rows) > 20:
                del rows[next(iter(rows))]

        return self.node.create_subscription(kind, topic, callback or store, qos_profile_sensor_data)

    def save_tf(self, msg):
        self.transforms.update({t.child_frame_id: t for t in msg.transforms})

    @staticmethod
    def save_status(message, target):
        for item in message.status:
            target[item.name] = {v.key: v.value for v in item.values}

    def await_condition(self, condition, seconds=8):
        end = time.monotonic() + seconds
        while not condition() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(condition())

    def call(self, client, request):
        result = client.call_async(request)
        self.await_condition(result.done)
        response = result.result()
        self.assertTrue(response.success, response.error_message)
        return response

    def component(self, name, ipc=True, **parameters):
        request = LoadNode.Request(package_name="remibot_perception_cpp", plugin_name=f"remibot::{name}")
        request.extra_arguments = [Parameter("use_intra_process_comms", value=ipc).to_parameter_msg()]
        request.parameters = [Parameter(key, value=value).to_parameter_msg() for key, value in parameters.items()]
        return self.call(self.load, request).unique_id

    def stop_component(self, component):
        self.call(self.unload, UnloadNode.Request(unique_id=component))

    def fixture(self):
        # Optical parameters for generated images only.
        file = Path(self.temp.name) / "synthetic_calibration.json"
        file.write_text(json.dumps({
            "schema": 1, "pixel_geometry": "raw", "model": "opencv_fisheye", "rms_px": 0.0,
            "profile": {"width": 1920, "height": 1080, "fourcc": "MJPG", "fps": 30},
            "image_size_px": [1920, 1080], "camera_matrix": [[1000,0,950],[0,1000,540],[0,0,1]],
            "distortion_coefficients": [-0.03,0,0,0],
            "undistorted_output": {"preserve_fov": 0.5, "crop_valid_center": True},
        }))
        return str(file)

    def test_graph(self):
        rgb = "external_camera/color/image_raw"
        aligned = "external_camera/aligned_depth/image"
        cloud = "external_camera/points"
        info = "external_camera/aligned_depth/camera_info"
        raw = "gripper_camera/color/image_raw"
        rect = "gripper_camera/rectified/image_rect"
        ai = "gripper_camera/ai/image_raw"
        ai_info = "gripper_camera/ai/camera_info"
        debug = "gripper_camera/debug/image_raw"
        compressed = "gripper_camera/color/image_raw/compressed"

        ext = self.component("ExternalCamera", source="synthetic", cloud_hz=5.0, cloud_stride=4,
                             cloud_crop=[-0.8,0.8,-0.5,0.5,0.5,1.2], infrared=True, temporal=True)
        grip = self.component("GripperCamera", source="synthetic", gripper_intrinsics=self.fixture(),
                              ai_rectified=True, ai_width=320, ai_height=180, compressed=True, debug_images=True)
        self.component("CameraSync")
        observer = self.component("ImageObserver", topics=[rgb, raw])
        self.subscribe(Image, rgb)
        self.subscribe(Image, raw)
        self.await_condition(lambda: all(int(self.observed.get(t, {}).get("intra_process_received", 0)) > 0
                                         for t in (rgb, raw)) and bool(self.sync))
        self.assertNotIn("external_camera/registration", self.diag)
        self.assertNotIn("external_camera/cloud_generate", self.diag)
        self.assertNotIn("gripper_camera/rectify", self.diag)
        self.assertNotIn("gripper_camera/jpeg_encode", self.diag)
        self.stop_component(observer)
        observer = self.component("ImageObserver", ipc=False, topics=[rgb, raw])
        self.observed.clear()
        self.await_condition(lambda: all(int(self.observed.get(t, {}).get("received", 0)) > 0 for t in (rgb, raw)))
        self.assertTrue(all(int(self.observed[t]["intra_process_received"]) == 0 for t in (rgb, raw)))

        self.subscribe(Image, aligned)
        self.subscribe(CameraInfo, info)
        self.subscribe(PointCloud2, cloud)
        self.subscribe(Image, rect)
        self.subscribe(Image, ai)
        self.subscribe(CameraInfo, ai_info)
        self.subscribe(Image, debug)
        self.subscribe(CompressedImage, compressed)
        self.subscribe(Image, "external_camera/left_ir/image_raw")
        self.await_condition(lambda: all(self.received[t] for t in (cloud, rect, ai, ai_info, debug, compressed))
                             and any(t in self.received[aligned] and t in self.received[info] for t in self.received[cloud]))
        time_key = next(t for t in self.received[cloud] if t in self.received[aligned] and t in self.received[info])
        depth = self.received[aligned][time_key]
        cloud_msg = self.received[cloud][time_key]
        k = self.received[info][time_key].k
        self.assertEqual(depth.header.frame_id, "external_camera_color_optical_frame")
        self.assertEqual(cloud_msg.header.frame_id, depth.header.frame_id)
        raster = np.frombuffer(depth.data, dtype="<f4").reshape(depth.height,depth.width)
        self.assertTrue(np.isnan(raster[0,0]))
        self.assertAlmostEqual(raster[20,20], 0.840, places=5)
        first_x, first_y, z, color_value = struct.unpack_from("<fffI", cloud_msg.data)
        self.assertTrue(0.5 <= z <= 1.2 and abs(first_x) <= 0.8 and abs(first_y) <= 0.5)
        x, y = round(first_x/z*k[0]+k[2]), round(first_y/z*k[4]+k[5])
        self.assertEqual((x % 4, y % 4),(0,0))
        self.assertAlmostEqual(raster[y,x], z, places=6)
        self.assertEqual(color_value, (x//8 << 16) | (y//8 << 8) | ((x+y)//16))
        downsized = next(iter(self.received[ai_info].values()))
        self.assertEqual((downsized.width, downsized.height, downsized.header.frame_id),
                         (320,180,"gripper_camera_optical_frame"))
        self.assertGreater(downsized.k[0], 0)
        self.assertEqual(self.transforms["external_camera_depth_optical_frame"].header.frame_id, depth.header.frame_id)
        self.assertEqual(self.transforms["gripper_camera_optical_frame"].header.frame_id, "gripper_camera_mount")
        self.await_condition(lambda: "gripper_camera/rectify" in self.diag and "external_camera/temporal_filter" in self.diag)
        self.stop_component(observer)
        self.stop_component(grip)
        self.stop_component(ext)
        self.await_condition(lambda: self.node.count_publishers(rgb) == 0 and self.node.count_publishers(raw) == 0)
        ext = self.component("ExternalCamera", source="synthetic", rgb=False, depth=True)
        self.await_condition(lambda: self.node.count_publishers("external_camera/depth/image") == 1)
        self.assertEqual(self.node.count_publishers(rgb), 0)
        self.stop_component(ext)


    def test_native_mjpeg_and_recovery(self):
        ext_topic = "external_camera/color/image_raw"
        raw = "gripper_camera/color/image_raw"
        jpeg = raw+"/compressed"
        info = "gripper_camera/color/camera_info"
        external_stamps, state_events = [], set()

        def external_image(msg):
            external_stamps.append(stamp(msg.header))

        def on_health(msg):
            for status in msg.status:
                if status.name == "gripper_camera":
                    state_events.update(v.value for v in status.values if v.key == "state")

        self.subscribe(Image, ext_topic, external_image)
        self.subscribe(CompressedImage, jpeg)
        self.subscribe(CameraInfo, info)
        self.subscribe(DiagnosticArray, "camera_diagnostics", on_health)
        self.component("CameraSync", health_timeout_ms=400)
        self.subscribe(DiagnosticArray, "perception_health")

        def aggregate_state():
            rows = self.received["perception_health"]
            if not rows:
                return None
            for status in rows[max(rows)].status:
                if status.name == "gripper_camera":
                    return next((v.value for v in status.values if v.key == "state"), None)
            return None
        ext = self.component("ExternalCamera", source="synthetic", depth=False, cloud_hz=0.0)
        grip = self.component("GripperCamera", source="synthetic", compressed=True, health_period_ms=100,
                              source_timeout_ms=1000, retry_initial_ms=100, retry_max_ms=300,
                              retry_attempts=25, recovery_stable_ms=350, warn_age_ms=250, error_age_ms=950,
                              synthetic_faults="init:0:450,invalid:1450:350,stale:2000:320,timestamp:2520:320,"
                                               "disconnect:3100:650,timeout:4750:1500,exception:7400:470,"
                                               "processing_delay:8750:420")
        self.await_condition(lambda: bool(self.received[jpeg]))
        self.assertNotIn("gripper_camera/jpeg_decode", self.diag)
        self.assertNotIn("gripper_camera/jpeg_encode", self.diag)
        self.await_condition(lambda: any(t in self.received[info] for t in self.received[jpeg]))
        matching = next(t for t in self.received[jpeg] if t in self.received[info])
        packet = self.received[jpeg][matching]
        self.assertEqual(bytes(packet.data[:2]), b"\xff\xd8")
        self.assertEqual((self.received[info][matching].width, self.received[info][matching].height), (1920,1080))
        health = lambda: self.diag.get("gripper_camera", {})
        has = lambda key: int(health().get(key,0))
        self.await_condition(lambda: has("successful_reconnections") >= 4 and has("queue_replaced") > 0 and
                             has("invalid_frames") > 0 and has("color_invalid_timestamp") > 0 and
                             has("acquisition_timeouts") > 0 and has("stale_frames") > 0 and
                             health().get("state") == "STREAMING", seconds=13)
        self.assertIn("DISCONNECTED", state_events)
        self.assertIn("DEGRADED", state_events)
        self.assertEqual(health()["queue_capacity"], "1")
        self.assertGreater(len(external_stamps), 100)
        self.assertLess(max(np.diff(external_stamps)), 700_000_000)

        raw_sub = self.subscribe(Image, raw)
        self.await_condition(lambda: bool(self.received[raw]) and "gripper_camera/jpeg_decode" in self.diag)
        self.node.destroy_subscription(raw_sub)
        before = max(self.received[jpeg])
        self.await_condition(lambda: max(self.received[jpeg]) > before)
        self.subscribe(Image, raw)
        self.await_condition(lambda: max(self.received[raw]) > before)
        observed_external = len(external_stamps)
        self.stop_component(grip)
        self.await_condition(lambda: aggregate_state() == "UNAVAILABLE")
        self.assertGreater(len(external_stamps), observed_external)
        grip = self.component("GripperCamera", source="synthetic", compressed=True, health_period_ms=100)
        self.await_condition(lambda: aggregate_state() == "STREAMING")
        self.stop_component(grip)
        self.stop_component(ext)

    def test_retries_stop_at_limit(self):
        health = lambda: self.diag.get("gripper_camera", {})
        grip = self.component("GripperCamera", source="synthetic", synthetic_faults="init:0:10000",
                              retry_initial_ms=80, retry_max_ms=160, retry_attempts=2, health_period_ms=100)
        self.await_condition(lambda: health().get("state") == "ERROR")
        self.assertEqual(health().get("recovery_attempts"), "2")
        self.assertEqual(health().get("initialization_errors"), "3")
        self.assertEqual(health().get("last_valid_stamp_ns"), "0")
        self.stop_component(grip)


if __name__ == "__main__":
    unittest.main()
