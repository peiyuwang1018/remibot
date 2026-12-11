"""Checkerboard detection, model fitting and held-out evaluation."""

from dataclasses import dataclass
import math

import cv2
import numpy as np

from .camera_model import CameraModel, FISHEYE, PINHOLE, DISTORTION_ORDER


REFINE_STOP = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 35, 0.001)
FIT_STOP = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 60, 1e-10)
MIN_VIEWS = 8


@dataclass(frozen=True)
class Checkerboard:
    columns: int
    rows: int
    square_mm: float

    def __post_init__(self):
        if (type(self.columns) is not int or type(self.rows) is not int
                or not 3 <= self.columns <= 30 or not 3 <= self.rows <= 30
                or not math.isfinite(self.square_mm) or not 0 < self.square_mm <= 1000):
            raise ValueError("Board dimensions must be 3-30 inner corners per axis and square size 0-1000 mm")

    @property
    def shape(self):
        return self.columns, self.rows

    def points(self):
        points = np.zeros((self.columns * self.rows, 3), np.float32)
        points[:, :2] = np.mgrid[:self.columns, :self.rows].T.reshape(-1, 2) * self.square_mm
        return points


def detect_corners(image, board):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    scale = min(1.0, 960 / max(width, height))
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
    found, points = cv2.findChessboardCorners(
        small, board.shape, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
    if not found:
        return None
    points = (points + 0.5) * np.array([width / small.shape[1], height / small.shape[0]], np.float32) - 0.5
    # Size the refinement window to keep it inside one local checkerboard corner.
    grid = points.reshape(board.rows, board.columns, 2)
    spacing = min(np.linalg.norm(np.diff(grid, axis=0), axis=-1).min(),
                  np.linalg.norm(np.diff(grid, axis=1), axis=-1).min())
    window = max(2, min(11, int(spacing / 4)))
    return cv2.cornerSubPix(gray, points, (window, window), (-1, -1), REFINE_STOP).reshape(-1, 2)


def _zhang_row(left, right):
    x, y, z = left
    a, b, c = right
    return np.array([x*a, x*b + y*a, y*b, z*a + x*c, z*b + y*c, z*c])


def coverage(points, board, size):
    if not points:
        return {"views": 0, "cells_occupied": 0, "center_span_xy": [0.0, 0.0],
                "pose_condition": 0.0, "warnings": [f"Capture at least {MIN_VIEWS} views"]}
    normalized = np.asarray(points, np.float32) / np.array(size)
    center_span = np.ptp(normalized.mean(axis=1), axis=0)
    cells = np.clip((normalized.reshape(-1, 2) * 4).astype(int), 0, 3)
    occupied = len(np.unique(cells, axis=0))
    model = board.points()[:, :2] / (max(board.shape) * board.square_mm)
    camera_scale = max(size)
    constraints = []
    for view in points:
        homography, _ = cv2.findHomography(model, (view - np.array(size) / 2) / camera_scale)
        if homography is None:
            continue
        a, b, _ = homography.T
        for row in (_zhang_row(a, b), _zhang_row(a, a) - _zhang_row(b, b)):
            norm = np.linalg.norm(row)
            if norm:
                constraints.append(row / norm)
    singular = np.linalg.svd(constraints, compute_uv=False) if len(constraints) >= 5 else []
    conditioning = float(singular[4] / singular[0]) if len(singular) >= 5 else 0.0
    warnings = []
    if len(points) < MIN_VIEWS:
        warnings.append(f"Capture at least {MIN_VIEWS} views")
    if occupied < 8 or min(center_span) < 0.15:
        warnings.append("Spread the target across the image, including edges")
    if conditioning < 0.005:
        warnings.append("Capture more distinct tilts about both axes")
    return {"views": len(points), "cells_occupied": occupied, "center_span_xy": center_span.tolist(),
            "pose_condition": conditioning, "warnings": warnings}


def calibrated_fov(matrix, distortion, size, model=PINHOLE):
    return CameraModel(model, matrix, distortion).raw_fov(size)


def manual_fov(distance_mm, width_mm, height_mm):
    if not all(math.isfinite(value) and value > 0 for value in (distance_mm, width_mm, height_mm)):
        raise ValueError("Enter positive measured distance, width and height in millimeters")
    return {"horizontal": math.degrees(2 * math.atan2(width_mm / 2, distance_mm)),
            "vertical": math.degrees(2 * math.atan2(height_mm / 2, distance_mm))}


def _fit_model(board, size, views, model, checks):
    points = board.points()
    image_points = [np.ascontiguousarray(view, dtype=np.float64).reshape(-1, 1, 2) for view in views]
    if model == FISHEYE:
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW | cv2.fisheye.CALIB_CHECK_COND
        rms, matrix, distortion, rotations, translations = cv2.fisheye.calibrate(
            [points.astype(np.float64).reshape(-1, 1, 3)] * len(views), image_points,
            tuple(size), None, None, flags=flags, criteria=FIT_STOP)
    else:
        rms, matrix, distortion, rotations, translations = cv2.calibrateCamera(
            [points] * len(views), [view.astype(np.float32) for view in image_points],
            tuple(size), None, None, criteria=FIT_STOP)
    result = {
        "model": model, "pixel_geometry": "raw", "camera_matrix": matrix.tolist(),
        "distortion_coefficients": distortion.ravel().tolist(),
        "distortion_order": list(DISTORTION_ORDER[model]), "coverage": checks,
    }
    camera = CameraModel.from_result(result)
    residuals = [np.linalg.norm(view.reshape(-1, 2) - camera.project(points, rvec, tvec), axis=1)
                 for view, rvec, tvec in zip(image_points, rotations, translations)]
    if not np.isfinite(rms) or not np.isfinite(residuals).all():
        raise ValueError("Calibration produced non-finite reprojection errors")
    result["rms_px"] = _rms(np.concatenate(residuals))
    result["corner_residuals_px"] = [errors.tolist() for errors in residuals]
    result["per_image_rms_px"] = [_rms(errors) for errors in residuals]
    result["estimated_fov_deg"] = camera.raw_fov(size)
    return result


def calibrate(board, size, views, model=PINHOLE):
    checks = coverage(views, board, size)
    if checks["warnings"]:
        raise ValueError(". ".join(checks["warnings"]))
    if model not in DISTORTION_ORDER:
        raise ValueError("Unknown camera model")
    return _fit_model(board, size, views, model, checks)


def split_views(count, marked=()):
    held_out = sorted(set(marked)) or list(range(4, count, 5))
    if (not held_out or held_out[0] < 0 or held_out[-1] >= count
            or count - len(held_out) < MIN_VIEWS):
        raise ValueError(f"Capture at least {MIN_VIEWS} training views and one separate held-out view")
    validation = set(held_out)
    return [i for i in range(count) if i not in validation], held_out


def _rms(errors):
    return float(np.sqrt(np.mean(np.square(errors)))) if len(errors) else None


def _region_mask(points, size):
    width, height = size
    normalized = (points + 0.5) / (width, height) * 2 - 1
    return np.linalg.norm(normalized, axis=1) >= 0.75


def _score(errors, peripheral):
    def region(values):
        return {"rms_px": _rms(values), "corners": len(values)}

    return {"overall": region(errors), "central": region(errors[~peripheral]),
            "peripheral": region(errors[peripheral])}


def _held_out_errors(camera, object_points, image_points, pose_mask):
    # Both models estimate pose on the same interleaved corners in normalized ray space.
    rays = camera.rays(image_points[pose_mask])
    if not np.isfinite(rays).all():
        raise ValueError("Cannot invert all pose corners with this camera model")
    pose_points = np.ascontiguousarray(object_points[pose_mask], np.float64)
    xy = np.ascontiguousarray(rays[:, :2])
    ok, rotation, translation = cv2.solvePnP(pose_points, xy, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    rotated = object_points @ cv2.Rodrigues(rotation)[0].T + translation.ravel() if ok else None
    if not ok or not np.isfinite(rotated).all() or np.any(rotated[:, 2] <= 0):
        raise ValueError("Could not estimate a valid checkerboard pose")
    evaluation = ~pose_mask
    fitted = camera.project(object_points[evaluation], rotation, translation)
    errors = np.linalg.norm(image_points[evaluation] - fitted, axis=1)
    if not np.isfinite(errors).all():
        raise ValueError("Held-out projection produced invalid errors")
    return errors


def _evaluate(fit, views, board, size, training, held_out):
    camera = CameraModel.from_result(fit)
    row, col = np.indices((board.rows, board.columns))
    pose_mask = ((row + col).ravel() % 2) == 0
    object_points = board.points()
    errors_by_split = {"training": [], "held_out": []}
    masks_by_split = {"training": [], "held_out": []}
    records = [None] * len(views)
    fit["training_corner_residuals_px"] = fit.pop("corner_residuals_px")
    train_errors = dict(zip(training, fit["training_corner_residuals_px"]))
    for index, view in enumerate(views):
        view = np.asarray(view, np.float64).reshape(-1, 2)
        split = "training" if index in train_errors else "held_out"
        try:
            if split == "training":
                errors = np.asarray(train_errors[index])
            else:
                errors = _held_out_errors(camera, object_points, view, pose_mask)
                view = view[~pose_mask]
            mask = _region_mask(view, size)
            records[index] = {"split": split, **_score(errors, mask)}
            errors_by_split[split].append(errors)
            masks_by_split[split].append(mask)
        except (ValueError, cv2.error) as exc:
            records[index] = {"split": split, "error": str(exc)}
    summary = {}
    for split, indices in (("training", training), ("held_out", held_out)):
        parts = errors_by_split[split]
        summary[split] = (_score(np.concatenate(parts), np.concatenate(masks_by_split[split]))
                          if len(parts) == len(indices) else None)
    fit["training_per_image_rms_px"] = fit["per_image_rms_px"]
    fit["per_image_rms_px"] = [view.get("overall", {}).get("rms_px") for view in records]
    fit["evaluation"] = {"summary": summary, "per_image": records}


def compare_models(board, size, views, marked=()):
    training, held_out = split_views(len(views), marked)
    training_views = [views[i] for i in training]
    checks = coverage(training_views, board, size)
    if checks["warnings"]:
        raise ValueError("Training views: " + ". ".join(checks["warnings"]))
    comparison = {"training_indices": training, "held_out_indices": held_out, "models": {}, "errors": {}}
    for model in DISTORTION_ORDER:
        try:
            fit = _fit_model(board, size, training_views, model, checks)
            _evaluate(fit, views, board, size, training, held_out)
            comparison["models"][model] = fit
        except (ValueError, cv2.error) as exc:
            comparison["errors"][model] = str(exc)
    return comparison


def undistortion_maps(result, size):
    model = CameraModel.from_result(result)
    return model.maps(size, model.matrix)


def image_geometry(profile):
    return profile["width"], profile["height"], profile["fourcc"]


def validate_intrinsics(data, capture_profile):
    """Validate a separately exported fit before using it on a live stream."""
    try:
        if data.get("schema") != 1 or data.get("pixel_geometry", "raw") != "raw":
            raise ValueError("Expected raw gripper camera intrinsics exported by the checkerboard tool")
        width, height, fourcc = image_geometry(data["profile"])
        if (type(width) is not int or type(height) is not int or min(width, height) <= 0
                or fourcc not in ("MJPG", "YUYV") or tuple(data["image_size_px"]) != (width, height)):
            raise ValueError("Calibration image size or pixel format is invalid")
        if image_geometry(data["profile"]) != image_geometry(capture_profile):
            raise ValueError("Calibration resolution and pixel format must match the negotiated stream")
        camera = CameraModel.from_result(data)
        rms = data["rms_px"]
        if not math.isfinite(rms) or rms < 0:
            raise ValueError("Calibration reprojection RMS is invalid")
    except (AttributeError, KeyError, TypeError) as exc:
        raise ValueError("Incomplete gripper camera intrinsics file") from exc
    return {**data, "camera_matrix": camera.matrix.tolist(), "distortion_coefficients": camera.distortion.tolist(),
            "estimated_fov_deg": camera.raw_fov((width, height))}
