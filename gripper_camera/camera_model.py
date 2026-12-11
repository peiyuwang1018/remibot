"""Model-aware geometry for raw and rectified gripper camera pixels."""

from dataclasses import dataclass

import cv2
import numpy as np


PINHOLE = "opencv_pinhole_radial_tangential"
FISHEYE = "opencv_fisheye"
MODEL_LABELS = {PINHOLE: "Standard", FISHEYE: "Fisheye"}
DISTORTION_ORDER = {PINHOLE: ("k1", "k2", "p1", "p2", "k3"), FISHEYE: ("k1", "k2", "k3", "k4")}
INVERSE_STOP = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 80, 1e-10)


@dataclass(frozen=True)
class CameraModel:
    model: str
    matrix: np.ndarray
    distortion: np.ndarray

    @classmethod
    def from_result(cls, result):
        model = result["model"]
        matrix = np.asarray(result["camera_matrix"], np.float64)
        distortion = np.asarray(result["distortion_coefficients"], np.float64)
        if (model not in DISTORTION_ORDER or matrix.shape != (3, 3)
                or distortion.shape != (len(DISTORTION_ORDER[model]),)
                or not np.isfinite(matrix).all() or not np.isfinite(distortion).all()
                or min(matrix[0, 0], matrix[1, 1]) <= 0 or not np.allclose(matrix[2], [0, 0, 1])
                or matrix[0, 1] != 0 or matrix[1, 0] != 0):
            raise ValueError("Calibration model, camera matrix or distortion coefficients are invalid")
        order = result.get("distortion_order", DISTORTION_ORDER[model])
        if tuple(order) != DISTORTION_ORDER[model]:
            raise ValueError("Distortion coefficient order does not match the calibration model")
        return cls(model, matrix, distortion)

    def project(self, points, rotation=None, translation=None):
        """Project XYZ to this model's pixel grid. Pose maps object XYZ to optical XYZ."""
        points = np.ascontiguousarray(points, dtype=np.float64).reshape(-1, 1, 3)
        rotation = np.zeros(3) if rotation is None else rotation
        translation = np.zeros(3) if translation is None else translation
        method = cv2.fisheye.projectPoints if self.model == FISHEYE else cv2.projectPoints
        pixels, _ = method(points, rotation, translation, self.matrix, self.distortion)
        return pixels.reshape(-1, 2)

    def normalized_pixels(self, pixels):
        """Return optical ray coordinates (x/z, y/z) for distorted input pixels."""
        pixels = np.ascontiguousarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
        if self.model == FISHEYE:
            points = cv2.fisheye.undistortPoints(pixels, self.matrix, self.distortion, criteria=INVERSE_STOP)
        else:
            points = cv2.undistortPointsIter(pixels, self.matrix, self.distortion, None, None, INVERSE_STOP)
        return points.reshape(-1, 2)

    def rays(self, pixels):
        pixels = np.asarray(pixels, np.float64).reshape(-1, 2)
        normalized = self.normalized_pixels(pixels)
        rays = np.column_stack((normalized, np.ones(len(normalized))))
        roundtrip = self.project(rays)
        valid = np.isfinite(rays).all(axis=1) & (np.linalg.norm(roundtrip - pixels, axis=1) <= 1)
        rays[~valid] = np.nan
        return rays

    def maps(self, size, output_matrix, map_type=cv2.CV_16SC2):
        method = cv2.fisheye.initUndistortRectifyMap if self.model == FISHEYE else cv2.initUndistortRectifyMap
        return method(self.matrix, self.distortion, np.eye(3), output_matrix, tuple(size), map_type)

    def output_matrix(self, size, preserve):
        if self.model == FISHEYE:
            return cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
                self.matrix, self.distortion, tuple(size), np.eye(3), balance=preserve)
        matrix, _ = cv2.getOptimalNewCameraMatrix(self.matrix, self.distortion, tuple(size), preserve, tuple(size))
        return matrix

    def raw_fov(self, size):
        width, height = size
        cx = np.clip(self.matrix[0, 2], 0, width - 1)
        cy = np.clip(self.matrix[1, 2], 0, height - 1)
        pixels = np.array([[-0.5, cy], [width - 0.5, cy], [cx, -0.5], [cx, height - 0.5]])
        return _angles(self.rays(pixels))


def _angles(rays):
    if not np.isfinite(rays).all():
        return None
    directions = rays / np.linalg.norm(rays, axis=1, keepdims=True)
    horizontal = np.degrees(np.arccos(np.clip(directions[0] @ directions[1], -1, 1)))
    vertical = np.degrees(np.arccos(np.clip(directions[2] @ directions[3], -1, 1)))
    return {"horizontal": float(horizontal), "vertical": float(vertical)}


def _centered_crop(valid):
    """Find the largest valid centered rectangle at approximately the output aspect ratio."""
    height, width = valid.shape
    invalid_counts = cv2.integral((~valid).astype(np.uint8))
    low, high = 0, width
    while low < high:
        w = (low + high + 1) // 2
        h = max(1, round(w * height / width))
        x, y = (width - w) // 2, (height - h) // 2
        bad = (invalid_counts[y+h, x+w] - invalid_counts[y, x+w]
               - invalid_counts[y+h, x] + invalid_counts[y, x])
        if bad:
            high = w - 1
        else:
            low = w
    if low == 0:
        raise ValueError("No centered valid crop for this calibration")
    h = max(1, round(low * height / width))
    return (width - low) // 2, (height - h) // 2, low, h


def _valid_center_fov(valid, rectified):
    height, width = valid.shape
    cx = int(np.clip(round(rectified.matrix[0, 2]), 0, width - 1))
    cy = int(np.clip(round(rectified.matrix[1, 2]), 0, height - 1))
    if not valid[cy, cx]:
        return None
    bad_x = np.flatnonzero(~valid[cy])
    bad_y = np.flatnonzero(~valid[:, cx])
    left = max(bad_x[bad_x < cx], default=-1) + 0.5
    right = min(bad_x[bad_x > cx], default=width) - 0.5
    top = max(bad_y[bad_y < cy], default=-1) + 0.5
    bottom = min(bad_y[bad_y > cy], default=height) - 0.5
    return _angles(rectified.rays(np.array([[left, cy], [right, cy], [cx, top], [cx, bottom]])))


def _source_retention(model, output_matrix, size, roi):
    # Uniform samples in raw pixel space measure source coverage, independently of zoom.
    width, height = size
    x, y, w, h = roi
    grid = np.column_stack([axis.ravel() for axis in np.meshgrid(
        (np.arange(120) + 0.5) * width / 120 - 0.5, (np.arange(120) + 0.5) * height / 120 - 0.5)])
    rays = model.rays(grid)
    projected = (rays @ output_matrix.T)[:, :2]
    retained = ((projected >= [x - 0.5, y - 0.5]) & (projected < [x + w - 0.5, y + h - 0.5])).all(axis=1)
    return float(100 * retained.mean())


def rectification(result, size, preserve, crop):
    """Return remap arrays and geometry for the exact pixels emitted by remap."""
    if not 0 <= preserve <= 1:
        raise ValueError("FOV preservation must be between 0 and 1")
    model = CameraModel.from_result(result)
    matrix = model.output_matrix(size, preserve)
    if not np.isfinite(matrix).all() or min(matrix[0, 0], matrix[1, 1]) <= 0:
        raise ValueError("This fit cannot produce a finite rectified view")
    width, height = size
    map_x, map_y = model.maps(size, matrix, cv2.CV_32FC1)
    valid = (map_x >= 0) & (map_x <= width - 1) & (map_y >= 0) & (map_y <= height - 1)
    if not valid.any():
        raise ValueError("This fit produces no valid rectified image area")
    x, y, w, h = _centered_crop(valid) if crop else (0, 0, width, height)
    region = np.s_[y:y+h, x:x+w]
    adjusted = matrix.copy()
    adjusted[0, 2] -= x
    adjusted[1, 2] -= y
    rectified = CameraModel(PINHOLE, adjusted, np.zeros(5))
    metadata = {
        "pixel_geometry": "rectified", "model": PINHOLE, "source_model": model.model,
        "camera_matrix": adjusted.tolist(), "distortion_coefficients": [0.0] * 5,
        "distortion_order": list(DISTORTION_ORDER[PINHOLE]), "image_size_px": [w, h],
        "crop_xywh_px": [x, y, w, h], "preserve_fov": preserve, "crop_valid_center": crop,
        "valid_output_pct": float(100 * valid[region].mean()),
        "retained_source_pct": _source_retention(model, matrix, size, (x, y, w, h)),
        "estimated_fov_deg": _valid_center_fov(valid[region], rectified),
    }
    return cv2.convertMaps(map_x[region], map_y[region], cv2.CV_16SC2), metadata
