"""Full-frame RGB-D projection in the RGB optical frame (+X right, +Y down, +Z forward)."""

from dataclasses import dataclass

import numpy as np
import pyrealsense2 as rs

from .camera import RgbdFrame


@dataclass(frozen=True)
class PointCloud:
    xyz: np.ndarray
    rgb: np.ndarray

    def __len__(self):
        return len(self.xyz)


@dataclass(frozen=True)
class ProjectionRejections:
    missing_depth: int = 0
    nonfinite: int = 0
    invalid_geometry: int = 0


@dataclass(frozen=True)
class ProjectedCloud:
    points: PointCloud
    depth_m: np.ndarray
    pixel_indices: np.ndarray
    rejections: ProjectionRejections = ProjectionRejections()


class CloudProjector:
    """Use SDK distortion-aware deprojection and preserve RGB pixel correspondence."""

    def __init__(self):
        self._projector = rs.pointcloud()

    def project(self, frame: RgbdFrame) -> ProjectedCloud:
        if frame.sdk_aligned_depth is None:
            raise ValueError("Point cloud projection needs retain_aligned_depth=True")
        sdk_points = self._projector.calculate(frame.sdk_aligned_depth)
        vertices = np.asanyarray(sdk_points.get_vertices()).view(np.float32).reshape(-1, 3)
        pixels = np.flatnonzero(frame.aligned_depth)
        rays = vertices[pixels]
        depth = frame.aligned_depth.ravel()[pixels].astype(np.float32) * frame.calibration.depth_scale

        # Alignment copies native depth Z. Correct the SDK vertices along each RGB ray
        # until their transformed native Z equals the original depth measurement.
        extrinsics = frame.calibration.color_to_depth
        rz = np.asarray(extrinsics.rotation[2::3], dtype=np.float32)
        with np.errstate(over="ignore", invalid="ignore"):
            native_z = rays[:, 0] * rz[0] + rays[:, 1] * rz[1] + rays[:, 2] * rz[2]
        target_z = depth - extrinsics.translation[2]
        finite = np.isfinite(rays).all(axis=1) & np.isfinite(native_z) & np.isfinite(target_z)
        valid = finite & (rays[:, 2] > 0) & (native_z > 1e-8) & (target_z > 0)
        rejected_geometry = int(np.count_nonzero(finite & ~valid))
        rejected_nonfinite = int(np.count_nonzero(~finite))
        missing_depth = frame.aligned_depth.size - len(pixels)
        pixels, depth = pixels[valid], depth[valid]
        with np.errstate(over="ignore", invalid="ignore"):
            xyz = rays[valid] * (target_z[valid] / native_z[valid])[:, None]
        finite_xyz = np.isfinite(xyz).all(axis=1)
        pixels = pixels[finite_xyz]
        colors = frame.rgb.reshape(-1, 3)[pixels]
        rejections = ProjectionRejections(missing_depth, rejected_nonfinite + int(np.count_nonzero(~finite_xyz)),
                                           rejected_geometry)
        return ProjectedCloud(PointCloud(xyz[finite_xyz], colors), depth[finite_xyz], pixels, rejections)
