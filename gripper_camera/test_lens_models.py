"""Model comparison, held-out isolation and rectified geometry on synthetic boards."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from .calibration import compare_models, validate_intrinsics
from .camera_model import CameraModel, FISHEYE, PINHOLE, rectification
from .experiments import CalibrationSession, read_json
from .test_optics import BOARD, SIZE, MATRIX, DISTORTION, checkerboard_image, synthetic_views


FISH_MATRIX = np.array([[610.0, 0.0, 637.0], [0.0, 612.0, 475.0], [0.0, 0.0, 1.0]])
FISH_DISTORTION = np.array([-0.10, 0.042, -0.008, 0.0015])


def fisheye_views():
    rng = np.random.default_rng(42)
    views = []
    center = BOARD.points().mean(axis=0)
    # Distribute views over the raw image, including near corners of the wide lens.
    centers = np.array([(x, y) for y in (0.13, 0.49, 0.86) for x in (0.14, 0.48, 0.86)]) * SIZE
    rays = cv2.fisheye.undistortPoints(centers.reshape(-1, 1, 2), FISH_MATRIX, FISH_DISTORTION).reshape(-1, 2)
    for x, y in rays:
        for _ in range(3):
            rotation = rng.uniform((-0.65, -0.6, -0.35), (0.65, 0.6, 0.35))
            distance = rng.uniform(320, 570)
            translation = np.array([x, y, 1]) * distance - cv2.Rodrigues(rotation)[0] @ center
            points, _ = cv2.fisheye.projectPoints(BOARD.points().astype(np.float64).reshape(-1, 1, 3),
                                                  rotation, translation, FISH_MATRIX, FISH_DISTORTION)
            points = points.reshape(-1, 2)
            if np.all((points > 5) & (points < np.array(SIZE) - 5)):
                views.append(points)
    return views


class LensModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.standard_views = synthetic_views()
        cls.fish_views = fisheye_views()
        cls.results = {}
        for model, views in ((PINHOLE, cls.standard_views), (FISHEYE, cls.fish_views)):
            cls.results[model] = compare_models(BOARD, SIZE, views, range(2, len(views), 3))

    def test_correct_models_and_held_out_error_regions(self):
        for model, matrix, distortion in ((PINHOLE, MATRIX, DISTORTION), (FISHEYE, FISH_MATRIX, FISH_DISTORTION)):
            with self.subTest(model=model):
                comparison = self.results[model]
                self.assertEqual(comparison["errors"], {})
                fit = comparison["models"][model]
                other = comparison["models"][FISHEYE if model == PINHOLE else PINHOLE]
                np.testing.assert_allclose(fit["camera_matrix"], matrix, atol=0.01)
                np.testing.assert_allclose(fit["distortion_coefficients"], distortion, atol=0.0002)
                self.assertLess(fit["rms_px"], 0.001)
                summary = fit["evaluation"]["summary"]["held_out"]
                other_summary = other["evaluation"]["summary"]["held_out"]
                self.assertEqual(summary["overall"]["corners"], 27 * len(comparison["held_out_indices"]))
                for region in ("central", "peripheral", "overall"):
                    self.assertGreater(summary[region]["corners"], 0)
                    self.assertEqual(summary[region]["corners"], other_summary[region]["corners"])
                    self.assertLess(summary[region]["rms_px"], 0.001)
                self.assertGreater(other_summary["overall"]["rms_px"], 20 * summary["overall"]["rms_px"])

    def test_held_out_images_do_not_change_either_fit(self):
        comparison = self.results[FISHEYE]
        indices = comparison["held_out_indices"]
        modified = [view.copy() for view in self.fish_views]
        rows, cols = np.indices((BOARD.rows, BOARD.columns))
        modified[indices[0]][((rows + cols).ravel() % 2) != 0] += [2.0, 0]
        changed = compare_models(BOARD, SIZE, modified, indices)
        for model, baseline in comparison["models"].items():
            fitted = changed["models"][model]
            np.testing.assert_array_equal(baseline["camera_matrix"], fitted["camera_matrix"])
            np.testing.assert_array_equal(baseline["distortion_coefficients"], fitted["distortion_coefficients"])
        score = changed["models"][FISHEYE]["evaluation"]["per_image"][indices[0]]
        self.assertAlmostEqual(score["overall"]["rms_px"], 2.0, places=4)

    def test_rectified_geometry_matches_model_and_crop(self):
        for model, comparison in self.results.items():
            with self.subTest(model=model):
                fit = comparison["models"][model]
                original = CameraModel.from_result(fit)
                tight_maps, tight = rectification(fit, SIZE, 0, False)
                wide_maps, wide = rectification(fit, SIZE, 1, False)
                maps, cropped = rectification(fit, SIZE, 1, True)
                self.assertGreaterEqual(wide["retained_source_pct"], tight["retained_source_pct"])
                self.assertLess(wide["camera_matrix"][0][0], tight["camera_matrix"][0][0])
                self.assertGreater(wide["estimated_fov_deg"]["horizontal"],
                                   tight["estimated_fov_deg"]["horizontal"] - 0.25)
                self.assertEqual(cropped["valid_output_pct"], 100)
                self.assertLess(cropped["retained_source_pct"], wide["retained_source_pct"])
                self.assertEqual(cropped["source_model"], model)
                self.assertEqual(cropped["model"], PINHOLE)
                x, y, w, h = cropped["crop_xywh_px"]
                rectified = CameraModel.from_result(cropped)
                np.testing.assert_allclose(np.asarray(wide["camera_matrix"])[:2, 2] - [x, y], rectified.matrix[:2, 2])
                pixels = np.array([[w // 3, h // 3], [w * 2 // 3, h * 2 // 3]])
                expected = original.project(rectified.rays(pixels))
                map_x, map_y = cv2.convertMaps(*maps, cv2.CV_32FC1)
                measured = np.array([[map_x[v, u], map_y[v, u]] for u, v in pixels])
                np.testing.assert_allclose(expected, measured, atol=0.024)
                self.assertEqual(cv2.remap(checkerboard_image(), *maps, cv2.INTER_LINEAR).shape, (h, w, 3))
                self.assertEqual(tight_maps[0].shape[:2], wide_maps[0].shape[:2])

    def test_compare_session_export_and_resume(self):
        comparison = self.results[FISHEYE]
        profile = {"width": SIZE[0], "height": SIZE[1], "fourcc": "MJPG", "fps": 30}
        configuration = {"profile": profile}
        with TemporaryDirectory() as work:
            session = CalibrationSession.new(Path(work), BOARD, profile)
            original = checkerboard_image()
            for view in self.fish_views:
                session.add(original, view, configuration, {}, None)
            for index in comparison["held_out_indices"]:
                session.mark_held_out(index, True)
            session.save_comparison(comparison)
            fit = comparison["models"][FISHEYE]
            _, preview = rectification(fit, SIZE, 0.8, True)
            output = session.export(fit, preview)
            export = validate_intrinsics(read_json(output / "intrinsics.json"), profile)
            self.assertEqual(export["model"], FISHEYE)
            self.assertEqual(export["distortion_order"], ["k1", "k2", "k3", "k4"])
            self.assertEqual(export["undistorted_output"]["pixel_geometry"], "rectified")
            self.assertEqual(read_json(output / "model_comparison.json")["selected_model"], FISHEYE)
            resumed = CalibrationSession.open(session.path / "session.json")
            self.assertEqual(resumed.comparison, comparison)
            self.assertEqual([i for i, view in enumerate(resumed.views) if view.get("held_out")],
                             comparison["held_out_indices"])
            np.testing.assert_array_equal(cv2.imread(str(session.path / session.views[0]["file"])), original)
            resumed.mark_held_out(0, True)
            self.assertIsNone(resumed.comparison)


if __name__ == "__main__":
    unittest.main()
