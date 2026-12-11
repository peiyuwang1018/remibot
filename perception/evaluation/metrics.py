"""Statistics for paired ROI samples, plane residuals, and picked dimensions."""

from dataclasses import dataclass
import math

import numpy as np

from ..cloud_filters import as_open3d
from ..pointcloud import PointCloud


@dataclass(frozen=True)
class ROI:
    x: int
    y: int
    width: int
    height: int

    @classmethod
    def centered(cls, u, v, width, height, shape):
        rows, columns = shape
        width, height = min(width, columns), min(height, rows)
        x = max(0, min(u - width // 2, columns - width))
        y = max(0, min(v - height // 2, rows - height))
        return cls(x, y, width, height)

    def pixels(self, image):
        return image[self.y:self.y + self.height, self.x:self.x + self.width]

    def contains(self, indices, image_width):
        v, u = np.divmod(indices, image_width)
        return (u >= self.x) & (u < self.x + self.width) & (v >= self.y) & (v < self.y + self.height)


def positive(value, name):
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def frame_metrics(depth_mm, total_pixels, raw_point_count=None):
    valid = np.asarray(depth_mm, dtype=np.float64)
    valid = valid[np.isfinite(valid) & (valid > 0)]
    count = int(valid.size)
    return {
        "valid_samples": count,
        "total_pixels": total_pixels,
        "valid_depth_percent": 100 * count / total_pixels if total_pixels else None,
        "raw_point_count": raw_point_count,
        "point_retained_percent": 100 * count / raw_point_count if raw_point_count else None,
        "frame_mean_mm": float(valid.mean()) if count else None,
        "frame_median_mm": float(np.median(valid)) if count else None,
        "spatial_std_mm": float(valid.std()) if count else None,
    }


def _distribution(values):
    return {"mean_mm": float(np.mean(values)), "rmse_mm": float(np.sqrt(np.mean(np.square(values)))),
            "p95_mm": float(np.percentile(np.abs(values), 95))}


def summarize_depth(rows, truth_mm):
    positive(truth_mm, "Ground truth")
    means = np.array([row["frame_mean_mm"] for row in rows if row["frame_mean_mm"] is not None])
    spatial = [row["spatial_std_mm"] for row in rows if row["spatial_std_mm"] is not None]
    pixels = sum(row["total_pixels"] or 0 for row in rows)
    points = sum(row["raw_point_count"] or 0 for row in rows)
    samples = sum(row["valid_samples"] for row in rows)
    latencies = [row["processing_ms"] for row in rows]
    result = {"observed_frames": len(rows), "valid_frames": int(means.size),
              "valid_samples": samples, "filtered_frames": sum(bool(row.get("filter_applied")) for row in rows),
              "valid_depth_percent": 100 * samples / pixels if pixels else None,
              "point_retained_percent": 100 * samples / points if points else None,
              "mean_spatial_std_mm": float(np.mean(spatial)) if spatial else None,
              "mean_processing_ms": float(np.mean(latencies)) if latencies else None,
              "p95_processing_ms": float(np.percentile(latencies, 95)) if latencies else None}
    for key in ("mean_mm", "median_mm", "signed_bias_mm", "absolute_bias_mm", "relative_error_percent",
                "temporal_std_mm", "rmse_mm", "min_mm", "max_mm", "peak_to_peak_mm", "p95_absolute_error_mm"):
        result[key] = None
    if means.size:
        errors = _distribution(means - truth_mm)
        bias = errors["mean_mm"]
        result.update(mean_mm=float(means.mean()), median_mm=float(np.median(means)),
                      signed_bias_mm=bias, absolute_bias_mm=abs(bias), relative_error_percent=100 * abs(bias) / truth_mm,
                      temporal_std_mm=float(means.std()), rmse_mm=errors["rmse_mm"], min_mm=float(means.min()),
                      max_mm=float(means.max()), peak_to_peak_mm=float(np.ptp(means)),
                      p95_absolute_error_mm=errors["p95_mm"])
    return result


def residuals_mm(xyz, equation):
    coefficients = np.asarray(equation)
    return 1000 * np.abs(np.asarray(xyz) @ coefficients[:3] + coefficients[3])


def fit_plane(cloud: PointCloud, threshold_mm, raw_reference=None):
    positive(threshold_mm, "Plane threshold")
    xyz = cloud.xyz
    if (len(xyz) < 3 or not np.isfinite(xyz).all()
            or np.linalg.matrix_rank(xyz - xyz.mean(axis=0)) < 2):
        raise ValueError("Plane fitting needs at least three finite, noncollinear points")
    equation, indices = as_open3d(cloud).segment_plane(distance_threshold=threshold_mm / 1000,
                                                      ransac_n=3, num_iterations=500)
    normal_length = np.linalg.norm(equation[:3])
    if len(indices) < 3 or not np.isfinite(normal_length) or normal_length <= 0:
        raise ValueError("RANSAC did not find a valid plane")
    equation = np.asarray(equation) / normal_length
    if equation[3] < 0:
        equation *= -1
    distances = residuals_mm(xyz, equation)
    mask = distances <= threshold_mm
    inliers = int(np.count_nonzero(mask))
    if inliers < 3:
        raise ValueError("The final plane does not have three inliers within the threshold")
    summary = {"equation": equation.tolist(), "normal": equation[:3].tolist(),
               "point_count": len(xyz), "inlier_count": inliers,
               "inlier_ratio": inliers / len(xyz), "selected": _distribution(distances),
               "inliers": _distribution(distances[mask])}
    if raw_reference is not None and len(raw_reference):
        summary["raw_roi_reference"] = _distribution(residuals_mm(raw_reference, equation))
    return summary, mask, distances


def measure_distance(points, indices, truth_mm=None):
    if len(indices) != 2 or indices[0] == indices[1] or any(i < 0 or i >= len(points) for i in indices):
        raise ValueError("Select two distinct points from the frozen cloud")
    endpoints = np.asarray(points)[list(indices)]
    if endpoints.shape != (2, 3) or not np.isfinite(endpoints).all():
        raise ValueError("Both selected points must have finite XYZ coordinates")
    if truth_mm is not None:
        positive(truth_mm, "Ground-truth length")
    distance = 1000 * math.dist(*endpoints)
    error = distance - truth_mm if truth_mm is not None else None
    return {"indices": list(indices), "endpoints_xyz_m": endpoints.tolist(), "distance_mm": distance,
            "ground_truth_mm": truth_mm, "signed_error_mm": error,
            "absolute_error_mm": abs(error) if error is not None else None,
            "relative_error_percent": 100 * abs(error) / truth_mm if error is not None else None}
