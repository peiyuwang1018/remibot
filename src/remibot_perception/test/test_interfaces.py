"""Sensor-independent clock, packing and transform regression checks."""

import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from remibot_perception.frames import OPTICAL, RENDER, load_mounts, quaternion, rotation, sdk_tf
from remibot_perception.messages import cloud, header, info
from remibot_perception.physical import AlignedMetricDepth
from remibot_perception.timing import ApproximatePairs, DeviceClock, PublicationRate, sim_stamp


class InterfaceTest(unittest.TestCase):
    def test_device_clock_and_stale_anchor(self):
        timing = DeviceClock()
        first = timing.convert(700, "v4l2_monotonic", 1, 2000, 1000, 3000)
        self.assertEqual((first.stamp_ns, first.capture_steady_ns), (1700, 700))
        self.assertIsNone(timing.convert(690, "v4l2_monotonic", 2, 2050, 1050, 3050))
        sdk = DeviceClock()
        self.assertEqual(sdk.convert(2800, "global_time", 1, 2000, 1000, 3000).stamp_ns, 1800)
        other = DeviceClock()
        self.assertEqual(other.convert(100, "hardware_clock", 1, 2000, 1000, 3000).stamp_ns, 2000)
        self.assertEqual(other.convert(130, "hardware_clock", 2, 2050, 1050, 3050).stamp_ns, 2030)

    def test_bounded_pairing_and_rate(self):
        matcher = ApproximatePairs(5, capacity=2)
        for stamp in (10_000_000, 20_000_000, 30_000_000):
            self.assertIsNone(matcher.push(0, stamp))
        self.assertEqual(matcher.unpaired, [1, 0])
        self.assertEqual(matcher.push(1, 32_000_000), (30_000_000, 32_000_000))
        rate = PublicationRate(200)
        input_stamps = range(1000, 4000, 83)
        emitted = [t for t in input_stamps if rate.ready(t)]
        self.assertEqual(len(emitted), 15)
        self.assertEqual(emitted[0], 1000)

    def test_raw_info_and_metric_rgb_cloud(self):
        msg = info(1920, 1080)
        self.assertEqual(list(msg.k), [0]*9)
        self.assertEqual(msg.distortion_model, "")
        packet = cloud(np.array([[0.10, -0.02, 0.9]]), np.array([[7, 100, 255]]),
                       header("color_optical", sim_stamp(1_200_000_000, 1)))
        self.assertEqual((packet.width, packet.point_step, packet.header.stamp.nanosec), (1, 16, 200000000))
        np.testing.assert_allclose(np.frombuffer(packet.data, "<f4")[:3], [0.10, -0.02, 0.9])
        self.assertEqual(np.frombuffer(packet.data, "<u4")[-1], 0x0764FF)

    def test_registered_depth_optical_axis_conversion(self):
        axes = rotation((0, 0.2, 0))
        pose = type("Extrinsics", (), {"rotation": axes.ravel(order="F"), "translation": [0.01, 0, 0.02]})
        calibration = type("Calibration", (), {"color_to_depth": pose, "depth_scale": 0.001})
        rgb = info(3, 1, [[2, 0, 1], [0, 2, 0], [0, 0, 1]], [0]*5, "plumb_bob")
        aligned = AlignedMetricDepth(rgb, calibration).convert(np.array([[1000, 0, 950]], np.uint16))
        self.assertTrue(np.isnan(aligned[0, 1]))
        for u, z in ((0, 1.0), (2, 0.95)):
            ray = np.array([(u-1)/2, 0, 1])
            self.assertAlmostEqual(float(aligned[0, u]) * (axes @ ray)[2] + 0.02, z, places=6)

    def test_optical_direction_factory_transform_and_mount_scope(self):
        np.testing.assert_array_equal(OPTICAL[:, 2], [1, 0, 0])
        np.testing.assert_array_equal(RENDER[:, 2], [-1, 0, 0])
        np.testing.assert_allclose(quaternion(rotation((0, 0, math.pi))), [0, 0, 1, 0], atol=1e-8)
        identity_sdk = type("Extrinsics", (), {"rotation": np.eye(3).ravel(), "translation": [0.02, 0, 0]})
        tf = sdk_tf("color", "depth", identity_sdk, sim_stamp(1, 1).msg())
        self.assertEqual(tf.transform.translation.x, -0.02)
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "mount.yaml"
            path.write_text("schema: 1\nscope: simulation_only\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "physical_measured"):
                load_mounts(path, "physical_measured")
