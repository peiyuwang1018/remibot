"""Synthetic metric, SDK filtering, and recording regression tests."""

from datetime import datetime, timezone
import csv
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
import open3d as o3d
import pyrealsense2 as rs
from PIL import Image

from ..camera import Calibration, RgbdFrame, StreamConfig
from ..pointcloud import PointCloud
from .analysis import Comparisons, DepthRun, EvaluationSettings
from .metrics import ROI, fit_plane, frame_metrics, measure_distance, summarize_depth
from .recording import save_depth, save_dimension, save_planes


class SoftwareDepth:
    """SDK software sensor at a known depth; no hardware or physical reference."""

    def __init__(self):
        width, height = 16, 12
        self.device = rs.software_device()
        self.sensor = self.device.add_sensor("synthetic depth")
        self.intrinsics = rs.intrinsics()
        self.intrinsics.width, self.intrinsics.height = width, height
        self.intrinsics.fx = self.intrinsics.fy = 100
        self.intrinsics.ppx, self.intrinsics.ppy = width / 2, height / 2
        self.intrinsics.model = rs.distortion.none
        stream = rs.video_stream()
        stream.type = rs.stream.depth
        stream.index, stream.uid, stream.fps = 0, 1, 30
        stream.width, stream.height, stream.bpp = width, height, 2
        stream.fmt, stream.intrinsics = rs.format.z16, self.intrinsics
        self.profile = self.sensor.add_video_stream(stream).as_video_stream_profile()
        self.sensor.add_read_only_option(rs.option.depth_units, 0.001)
        self.queue = rs.frame_queue(2)
        extrinsics = rs.extrinsics()
        extrinsics.rotation = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        extrinsics.translation = [0, 0, 0]
        self.calibration = Calibration(self.intrinsics, extrinsics, 0.001, self.intrinsics, None, None)
        self.index = 0
        self.config = StreamConfig(width, height, 30, "SYNTHETIC", retain_aligned_depth=True)

    def __enter__(self):
        self.sensor.open(self.profile)
        self.sensor.start(self.queue)
        return self

    def __exit__(self, *_):
        self.sensor.stop()
        self.sensor.close()

    def frame(self, depth=1000):
        width, height = self.config.width, self.config.height
        self.index += 1
        image = np.full((height, width), depth, dtype=np.uint16)
        image[height // 2, width // 2] = 0
        data = rs.software_video_frame()
        data.pixels, data.stride, data.bpp = image, width * 2, 2
        data.timestamp, data.frame_number = self.index * (1000 / 30), self.index
        data.domain, data.profile = rs.timestamp_domain.hardware_clock, self.profile
        data.depth_units = 0.001
        self.sensor.on_video_frame(data)
        sdk_frame = self.queue.wait_for_frame().as_depth_frame()
        rgb = np.full((height, width, 3), [20, 50, 180], dtype=np.uint8)
        return RgbdFrame(rgb, image.copy(), self.calibration, self.index, self.index,
                         data.timestamp, data.timestamp, data.domain, data.domain,
                         image.copy(), datetime.now(timezone.utc), None, None, sdk_frame)


class EvaluationTests(unittest.TestCase):
    def test_depth_statistics_and_invalid_frames(self):
        rows = [frame_metrics([990, 1010, 0, np.nan], 4),
                frame_metrics([1010, 1030, -1, np.inf], 4),
                frame_metrics([0, 0, 0, 0], 4)]
        for row in rows:
            row["processing_ms"] = 2.0
        stats = summarize_depth(rows, 1000)
        self.assertEqual(stats["valid_frames"], 2)
        self.assertAlmostEqual(stats["valid_depth_percent"], 100 / 3)
        for key, expected in {"mean_mm": 1010, "median_mm": 1010, "absolute_bias_mm": 10,
                              "relative_error_percent": 1, "mean_spatial_std_mm": 10,
                              "temporal_std_mm": 10, "rmse_mm": np.sqrt(200), "min_mm": 1000,
                              "max_mm": 1020, "peak_to_peak_mm": 20, "p95_absolute_error_mm": 19}.items():
            self.assertAlmostEqual(stats[key], expected)
        self.assertIsNone(summarize_depth(rows[2:], 1000)["mean_mm"])
        self.assertEqual(summarize_depth(rows[2:], 1000)["valid_depth_percent"], 0)
        point = frame_metrics([1000, 1020], None, raw_point_count=4)
        self.assertIsNone(point["valid_depth_percent"])
        self.assertEqual(point["point_retained_percent"], 50)
        self.assertEqual(ROI.centered(0, 11, 50, 5, (12, 16)), ROI(0, 7, 16, 5))

    def test_plane_residuals_show_excluded_outliers(self):
        grid = np.array([(x / 50, y / 50, 1.0) for x in range(8) for y in range(8)])
        outliers = grid[:8] + [0, 0, .05]
        xyz = np.vstack([grid, outliers])
        cloud = PointCloud(xyz, np.zeros_like(xyz, dtype=np.uint8))
        o3d.utility.random.seed(0)
        fit, mask, distances = fit_plane(cloud, 2)
        np.testing.assert_allclose(fit["equation"], [0, 0, -1, 1], atol=1e-10)
        self.assertEqual(mask.sum(), 64)
        self.assertAlmostEqual(fit["inlier_ratio"], 64 / 72)
        self.assertAlmostEqual(fit["selected"]["mean_mm"], 400 / 72)
        self.assertAlmostEqual(fit["selected"]["rmse_mm"], 50 * np.sqrt(8 / 72))
        self.assertAlmostEqual(fit["selected"]["p95_mm"], 50)
        self.assertAlmostEqual(fit["inliers"]["rmse_mm"], 0)
        np.testing.assert_allclose(distances[~mask], 50)
        with self.assertRaises(ValueError):
            fit_plane(PointCloud(grid[:8], cloud.rgb[:8]), 2)

    def test_dimension(self):
        result = measure_distance([[0, 0, 1], [.03, .04, 1]], [0, 1], 52)
        self.assertAlmostEqual(result["distance_mm"], 50)
        self.assertAlmostEqual(result["signed_error_mm"], -2)
        self.assertAlmostEqual(result["relative_error_percent"], 200 / 52)
        with self.assertRaises(ValueError):
            measure_distance([[0, 0, 1]], [0, 0])

    def test_sdk_filters_and_recordings(self):
        with SoftwareDepth() as camera, tempfile.TemporaryDirectory() as output:
            settings = EvaluationSettings(voxel_mm=30, neighbors=6)
            comparator = Comparisons(settings)
            roi = ROI(0, 0, camera.config.width, camera.config.height)
            run = DepthRun(roi, 1000, 3)
            for _ in range(3):
                raw = camera.frame()
                frames, timings = comparator.depth_frames(raw)
                for name in ("spatial", "temporal"):
                    np.testing.assert_array_equal(frames[name].aligned_depth == 0, raw.aligned_depth == 0)
                run.add(frames, timings, comparator)
            self.assertEqual(run.frame_count, 3)
            for name, row in run.summaries().items():
                self.assertAlmostEqual(row["mean_mm"], 1000, places=3, msg=name)
                self.assertAlmostEqual(row["temporal_std_mm"], 0, places=6, msg=name)
            self.assertLess(run.summaries()["voxel"]["point_retained_percent"], 100)
            first = save_depth(output, raw, camera.config, {"synthetic": True}, run,
                               comparator.metadata(), "synthetic", "completed")
            second = save_depth(output, raw, camera.config, {"synthetic": True}, run,
                                comparator.metadata(), "synthetic", "completed")
            self.assertNotEqual(first, second)
            self.assertTrue(all((second / name).stat().st_size > 0 for name in
                                ("measured_vs_ground_truth.png", "depth_error_vs_distance.png", "temporal_depth.png")))
            np.testing.assert_array_equal(np.load(second / "raw_roi_z16.npy")[0], raw.aligned_depth)
            np.testing.assert_array_equal(np.asarray(Image.open(second / "aligned_depth_z16.png")), raw.aligned_depth)
            with (second / "per_frame.csv").open() as f:
                self.assertEqual(len(list(csv.DictReader(f))), 15)
            metadata = json.loads((second / "metadata.json").read_text())
            self.assertEqual(metadata["ground_truth_mm"], 1000)
            self.assertEqual(metadata["depth_sequence_gaps"], 0)
            self.assertEqual(metadata["camera_configuration"]["serial"], "SYNTHETIC")
            clouds, _ = comparator.planes(frames, timings, roi)
            fits = {name: fit_plane(cloud, 2, clouds["raw"].xyz) for name, cloud in clouds.items()}
            plane_path = save_planes(output, raw, camera.config, {}, roi, 2, comparator.metadata(), frames, clouds, fits, {})
            self.assertTrue((plane_path / "plane_residuals.png").exists())
            self.assertEqual(len(o3d.io.read_point_cloud(str(plane_path / "raw.ply")).points), len(clouds["raw"]))
            self.assertEqual(len(o3d.io.read_point_cloud(str(second / "raw_last_roi.ply")).points), len(clouds["raw"]))
            measurement = measure_distance(clouds["raw"].xyz, [0, 1], 10)
            measure_path = save_dimension(output, raw, camera.config, {}, clouds["raw"], measurement, {"variant": "raw"})
            self.assertAlmostEqual(measurement["distance_mm"], 10, places=4)
            self.assertTrue((measure_path / "selected_cloud.ply").exists())
