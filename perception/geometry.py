"""Metric samples and deprojection in the color optical frame."""

from dataclasses import dataclass
import math

import numpy as np
import pyrealsense2 as rs

from .camera import RgbdFrame


@dataclass(frozen=True)
class PixelMeasurement:
    u: int
    v: int
    depth_m: float
    xyz_m: tuple[float, float, float]


def measure_pixel(frame: RgbdFrame, u: int, v: int) -> PixelMeasurement | None:
    """Return None for out-of-bounds pixels and missing depth samples."""
    height, width = frame.aligned_depth.shape
    if not (0 <= u < width and 0 <= v < height):
        return None
    depth_m = int(frame.aligned_depth[v, u]) * frame.calibration.depth_scale
    if not math.isfinite(depth_m) or depth_m <= 0:
        return None

    calibration = frame.calibration
    rgb_ray = rs.rs2_deproject_pixel_to_point(calibration.color_intrinsics, [u, v], 1.0)
    rgb_to_depth = calibration.color_to_depth
    ray_in_depth = rs.rs2_transform_point_to_point(rgb_to_depth, rgb_ray)
    # Alignment copies the source depth Z. Intersect the RGB ray with that depth plane.
    offset_z = rgb_to_depth.translation[2]
    direction_z = ray_in_depth[2] - offset_z
    if abs(direction_z) < 1e-8:
        return None
    rgb_z = (depth_m - offset_z) / direction_z
    xyz_m = tuple(component * rgb_z for component in rgb_ray)
    if rgb_z <= 0 or not all(math.isfinite(component) for component in xyz_m):
        return None
    return PixelMeasurement(u, v, depth_m, xyz_m)


def depth_fill_rate(depth):
    """Percentage of stored pixels with nonzero depth, independent of accuracy."""
    return 100.0 * np.count_nonzero(depth) / depth.size
