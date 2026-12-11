"""Camera-frame workspace and optional CPU point cloud filters."""

from dataclasses import dataclass
import math
from time import perf_counter

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .pointcloud import PointCloud, ProjectedCloud


@dataclass(frozen=True)
class FilterSettings:
    # Bounding box order is xmin, xmax, ymin, ymax, zmin, zmax, all in meters.
    crop: tuple[float, ...] | None = None
    depth_min: float | None = None
    depth_max: float | None = None
    voxel: float = 0.0
    statistical: tuple[int, float] | None = None
    radius: tuple[int, float] | None = None

    def __post_init__(self):
        if self.crop is not None and (len(self.crop) != 6 or not all(map(math.isfinite, self.crop))
                                      or any(lo >= hi for lo, hi in zip(self.crop[::2], self.crop[1::2]))):
            raise ValueError("Crop needs six finite bounds with min < max for each axis")
        for value in (self.depth_min, self.depth_max, self.voxel):
            if value is not None and (not math.isfinite(value) or value < 0):
                raise ValueError("Depth limits and voxel size must be finite and nonnegative")
        if self.depth_min is not None and self.depth_max is not None and self.depth_min >= self.depth_max:
            raise ValueError("Minimum depth must be less than maximum depth")
        for parameters in (self.statistical, self.radius):
            if parameters is not None:
                neighbors, scale = parameters
                if not isinstance(neighbors, int) or neighbors < 1 or not math.isfinite(scale) or scale <= 0:
                    raise ValueError("Outlier filters need a positive integer neighbor count and positive scale")


def as_open3d(points: PointCloud):
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points.xyz)
    cloud.colors = o3d.utility.Vector3dVector(points.rgb.astype(np.float64) / 255.0)
    return cloud


def filter_cloud(raw: ProjectedCloud, settings: FilterSettings):
    cloud = raw.points
    timings = {}
    if settings.crop is not None or settings.depth_min is not None or settings.depth_max is not None:
        start = perf_counter()
        selected = np.ones(len(cloud), dtype=bool)
        if settings.crop is not None:
            bounds = np.asarray(settings.crop).reshape(3, 2)
            selected &= np.all((cloud.xyz >= bounds[:, 0]) & (cloud.xyz <= bounds[:, 1]), axis=1)
        if settings.depth_min is not None:
            selected &= raw.depth_m >= settings.depth_min
        if settings.depth_max is not None:
            selected &= raw.depth_m <= settings.depth_max
        cloud = PointCloud(cloud.xyz[selected], cloud.rgb[selected])
        timings["crop_and_range"] = (perf_counter() - start) * 1000
    if settings.voxel and len(cloud):
        start = perf_counter()
        cloud = _voxel_average(cloud, settings.voxel)
        timings["voxel"] = (perf_counter() - start) * 1000
    if settings.statistical and len(cloud) > settings.statistical[0]:
        start = perf_counter()
        neighbors, ratio = settings.statistical
        means = _mean_neighbor_distance(cloud.xyz, neighbors)
        selected = means <= means.mean() + ratio * means.std(ddof=1)
        cloud = PointCloud(cloud.xyz[selected], cloud.rgb[selected])
        timings["statistical"] = (perf_counter() - start) * 1000
    if settings.radius and len(cloud):
        start = perf_counter()
        neighbors, radius = settings.radius
        # Query only the last required neighbor; the query includes the point itself.
        if neighbors >= len(cloud):
            selected = np.zeros(len(cloud), dtype=bool)
        else:
            distances, _ = cKDTree(cloud.xyz).query(cloud.xyz, k=[neighbors + 1], distance_upper_bound=radius)
            selected = np.isfinite(distances[:, 0])
        cloud = PointCloud(cloud.xyz[selected], cloud.rgb[selected])
        timings["radius"] = (perf_counter() - start) * 1000
    return cloud, timings


def _mean_neighbor_distance(xyz, neighbors):
    tree = cKDTree(xyz)
    means = np.empty(len(xyz))
    # Batch dense neighbor queries to keep the temporary distance and index arrays bounded.
    batch = max(1, 1_000_000 // (neighbors + 1))
    for first in range(0, len(xyz), batch):
        last = first + batch
        distances, _ = tree.query(xyz[first:last], k=neighbors + 1)
        means[first:last] = distances[:, 1:].mean(axis=1)
    return means


def _voxel_average(cloud, voxel):
    with np.errstate(over="ignore"):
        cells = np.floor(cloud.xyz.astype(np.float64) / voxel)
    if not np.all(np.isfinite(cells)):
        raise ValueError("Voxel size is too small for these point coordinates")
    order = np.lexsort((cells[:, 2], cells[:, 1], cells[:, 0]))
    cells = cells[order]
    starts = np.concatenate(([0], np.flatnonzero(np.any(cells[1:] != cells[:-1], axis=1)) + 1))
    counts = np.diff(np.append(starts, len(order)))[:, None]
    xyz = np.add.reduceat(cloud.xyz[order], starts, axis=0, dtype=np.float64) / counts
    rgb = np.add.reduceat(cloud.rgb[order], starts, axis=0) / counts
    return PointCloud(xyz.astype(np.float32), np.rint(rgb).astype(np.uint8))
