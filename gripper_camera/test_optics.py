"""Synthetic optical checks. No camera or physical references are required."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from .calibration import (Checkerboard, calibrate, calibrated_fov, coverage, detect_corners,
                          manual_fov, undistortion_maps, validate_intrinsics)
from .experiments import CalibrationSession, read_json
from .optics import CaptureQuality, brightness
from .settings import (DEFAULT_CONFIG, configured_controls, parse_configuration,
                       read_configuration_file, start_configured)
from .v4l2 import Frame, Profile


SIZE = (1280, 960)
BOARD = Checkerboard(9, 6, 20.0)
MATRIX = np.array([[910.0, 0.0, 632.0], [0.0, 905.0, 476.0], [0.0, 0.0, 1.0]])
DISTORTION = np.array([-0.16, 0.045, 0.0015, -0.002, -0.01])


def synthetic_views():
    rng = np.random.default_rng(42)
    views = []
    center = BOARD.points().mean(axis=0)
    for nominal_x, nominal_y in ((-0.39, -0.28), (0, -0.30), (0.41, -0.28), (-0.42, 0),
                                 (0, 0), (0.39, 0), (-0.4, 0.32), (0, 0.32), (0.41, 0.31)):
        for _ in range(2):
            rotation = rng.uniform((-0.5, -0.5, -0.35), (0.5, 0.5, 0.35))
            distance = rng.uniform(430, 750)
            translation = np.array([nominal_x * distance, nominal_y * distance, distance])
            translation -= cv2.Rodrigues(rotation)[0] @ center
            points, _ = cv2.projectPoints(BOARD.points(), rotation, translation, MATRIX, DISTORTION)
            views.append(points.reshape(-1, 2))
    return views


def checkerboard_image():
    image = np.full((SIZE[1], SIZE[0], 3), 237, np.uint8)
    squares = (BOARD.columns + 1, BOARD.rows + 1)
    target = np.full((squares[1] * 60, squares[0] * 60, 3), 255, np.uint8)
    for row in range(squares[1]):
        for column in range(squares[0]):
            if (row + column) % 2 == 0:
                target[60*row:60*(row+1), 60*column:60*(column+1)] = 0
    origin = np.float32([[0, 0], [target.shape[1], 0], [target.shape[1], target.shape[0]], [0, target.shape[0]]])
    destination = np.float32([[300, 235], [985, 177], [915, 730], [370, 766]])
    transform = cv2.getPerspectiveTransform(origin, destination)
    cv2.warpPerspective(target, transform, SIZE, dst=image, borderMode=cv2.BORDER_TRANSPARENT)
    return image


class OpticalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.views = synthetic_views()
        cls.fit = calibrate(BOARD, SIZE, cls.views)

    def test_synthetic_intrinsics_and_degenerate_pose(self):
        self.assertLess(self.fit["rms_px"], 0.001)
        np.testing.assert_allclose(self.fit["camera_matrix"], MATRIX, atol=0.02)
        np.testing.assert_allclose(self.fit["distortion_coefficients"], DISTORTION, atol=0.0002)
        self.assertEqual(len(self.fit["per_image_rms_px"]), len(self.views))
        self.assertTrue(coverage([self.views[0]] * 10, BOARD, SIZE)["warnings"])
        with self.assertRaises(ValueError):
            calibrate(BOARD, SIZE, [self.views[0]] * 10)
        translated = [(BOARD.points()[:, :2] * 1.0 + [x, y]).astype(np.float32)
                      for x in (100, 450, 900) for y in (100, 400, 700)]
        self.assertTrue(any("tilts" in warning for warning in coverage(translated, BOARD, SIZE)["warnings"]))

    def test_detector_undistortion_and_fov(self):
        points = detect_corners(checkerboard_image(), BOARD)
        self.assertIsNotNone(points)
        self.assertEqual(points.shape, (54, 2))
        self.assertIsNone(detect_corners(np.zeros((400, 400, 3), np.uint8), BOARD))
        model_fov = self.fit["estimated_fov_deg"]
        for axis, expected in calibrated_fov(MATRIX, DISTORTION, SIZE).items():
            self.assertAlmostEqual(model_fov[axis], expected, places=3)
        symmetric = calibrated_fov(np.array([[640.0, 0, 639.5], [0, 480.0, 479.5], [0, 0, 1]]),
                                   np.zeros(5), SIZE)
        for value in symmetric.values():
            self.assertAlmostEqual(value, 90.0)
        fov = manual_fov(500, 1000, 1000)
        self.assertEqual(fov, {"horizontal": 90.0, "vertical": 90.0})
        with self.assertRaises(ValueError):
            manual_fov(0, 1000, 1000)
        maps = undistortion_maps(self.fit, SIZE)
        grid = checkerboard_image()
        corrected = cv2.remap(grid, *maps, cv2.INTER_LINEAR)
        self.assertEqual(corrected.shape, grid.shape)
        self.assertGreater(np.count_nonzero(corrected != grid), 5000)
        matrix = np.asarray(self.fit["camera_matrix"])
        reproj = cv2.undistortPoints(self.views[0].reshape(-1, 1, 2), matrix,
                                     np.array(self.fit["distortion_coefficients"]), P=matrix).reshape(-1, 2)
        expected = cv2.undistortPoints(self.views[0].reshape(-1, 1, 2), MATRIX, DISTORTION, P=MATRIX).reshape(-1, 2)
        np.testing.assert_allclose(reproj, expected, atol=0.002)

    def test_session_resume_review_data_and_exports(self):
        profile = {"width": SIZE[0], "height": SIZE[1], "fourcc": "MJPG", "fps": 30}
        configuration = {"profile": profile, "controls": {"exposure_time_absolute": 100}}
        with TemporaryDirectory() as work:
            session = CalibrationSession.new(Path(work), BOARD, profile)
            frame = checkerboard_image()
            for view in self.views:
                session.add(frame, view, configuration, {}, None)
            target = session.export(self.fit)
            restored = CalibrationSession.open(session.path / "session.json")
            np.testing.assert_allclose(restored.points, self.views)
            np.testing.assert_array_equal(cv2.imread(str(restored.path / restored.views[0]["file"])), frame)
            self.assertEqual(read_json(target / "intrinsics.json")["image_size_px"], list(SIZE))
            self.assertIn("camera_matrix:", (target / "intrinsics.yaml").read_text())
            self.assertTrue((target / "coverage_and_errors.png").stat().st_size)
            for suffix in ("yaml", "json"):
                loaded = read_configuration_file(target / f"intrinsics.{suffix}")
                valid = validate_intrinsics(loaded, profile)
                self.assertEqual(self.fit["estimated_fov_deg"], valid["estimated_fov_deg"])
                with self.assertRaisesRegex(ValueError, "must match"):
                    validate_intrinsics(loaded, {**profile, "width": 640})
                with self.assertRaisesRegex(ValueError, "distortion"):
                    validate_intrinsics({**loaded, "distortion_coefficients": [float("nan")] * 5}, profile)
            removed = restored.path / restored.views[0]["file"]
            restored.remove(0)
            self.assertTrue(removed.exists())
            self.assertIsNone(CalibrationSession.open(session.path / "session.json").result)

    def test_brightness_timing_and_sequence_counts(self):
        pixels = np.repeat(np.array([[0, 5, 128, 255]], np.uint8)[..., None], 3, axis=2)
        metrics = brightness(pixels)
        self.assertEqual(metrics["mean_gray_8bit"], 97.0)
        self.assertEqual(metrics["underexposed_pct"], 50.0)
        self.assertEqual(metrics["overexposed_pct"], 25.0)
        quality = CaptureQuality()
        for index, sequence in enumerate((10, 11, 13)):
            frame = Frame(b"", sequence, 50 + index / 30, 60 + index / 25, 0)
            quality.track_sequence(sequence)
            quality.update(frame, pixels, (0, 0, 4, 1))
        report = quality.report()
        self.assertEqual(report["capture_failures"]["sequence_gaps"], 1)
        self.assertAlmostEqual(report["timing"]["decoded_fps"], 25)
        self.assertAlmostEqual(report["timing"]["mean_ms"], 1000 / 30)

    def test_remibot6_operating_profile_and_readback(self):
        profile, controls = parse_configuration(read_configuration_file(DEFAULT_CONFIG), allow_factory_defaults=True)
        self.assertEqual(profile, Profile(1920, 1080, "MJPG", 30.0))
        self.assertEqual(controls["exposure_time_absolute"], 100)
        self.assertEqual(controls["white_balance_automatic"], 1)
        self.assertNotIn("exposure_time_absolute", configured_controls(controls, {"auto_exposure": 3}))

        class FakeCamera:
            path = "/dev/gripper-rgb"
            profile = None

            def __init__(self):
                self.values = {name: 0 for name in controls}

            def start(self, requested):
                self.profile = requested
                return requested

            def read_profile(self):
                return self.profile

            def controls(self, detailed=False):
                return {name: {"value": value, "default": 7, "minimum": 0, "maximum": 200,
                               "step": 1, "flags": 0} for name, value in self.values.items()}

            def set_control(self, name, value):
                self.values[name] = value
                return value

        camera = FakeCamera()
        verified = start_configured(camera, profile, controls)["verified_controls"]
        for name in ("brightness", "contrast", "saturation", "gamma", "sharpness"):
            self.assertEqual(camera.values[name], 7)
            self.assertEqual(verified[name], 7)
        camera.read_profile = lambda: Profile(1920, 1080, "MJPG", 25)
        with self.assertRaisesRegex(RuntimeError, "read back .*25 FPS"):
            start_configured(camera, profile, controls)


if __name__ == "__main__":
    unittest.main()
