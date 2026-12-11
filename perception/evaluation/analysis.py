"""Apply independent depth and cloud comparison variants on the same RGB ROI."""

from dataclasses import asdict, dataclass, replace
from time import perf_counter

import numpy as np
import pyrealsense2 as rs

from ..cloud_filters import FilterSettings, filter_cloud
from ..pointcloud import CloudProjector, PointCloud, ProjectedCloud
from .metrics import ROI, frame_metrics, summarize_depth


@dataclass(frozen=True)
class EvaluationSettings:
    voxel_mm: float = 5.0
    neighbors: int = 20
    std_ratio: float = 2.0
    temporal_warmup_frames: int = 15

    def cloud_filters(self):
        return {"voxel": FilterSettings(voxel=self.voxel_mm / 1000),
                "statistical": FilterSettings(statistical=(self.neighbors, self.std_ratio))}


class Comparisons:
    def __init__(self, settings):
        self.settings = settings
        self.cloud_filters = settings.cloud_filters()
        self.spatial = rs.spatial_filter()
        self.temporal = rs.temporal_filter()
        self.depth_filters = {"spatial": self.spatial, "temporal": self.temporal}
        for block in self.depth_filters.values():
            block.set_option(rs.option.holes_fill, 0)
        self.projector = CloudProjector()

    def metadata(self):
        names = (rs.option.filter_magnitude, rs.option.filter_smooth_alpha,
                 rs.option.filter_smooth_delta, rs.option.holes_fill)
        return {"settings": asdict(self.settings), "filters_on_aligned_z16": {
            name: {str(option): block.get_option(option) for option in names if option in block.get_supported_options()}
            for name, block in self.depth_filters.items()
        }}

    def depth_frames(self, raw):
        outputs = {"raw": raw}
        timings = {"raw": 0.0}
        for name, block in self.depth_filters.items():
            start = perf_counter()
            filtered = block.process(raw.sdk_aligned_depth).as_depth_frame()
            image = np.array(filtered.get_data(), copy=True)
            if image.shape != raw.aligned_depth.shape or image.dtype != np.uint16:
                raise RuntimeError(f"{name} changed the aligned depth grid or format")
            image[raw.aligned_depth == 0] = 0
            outputs[name] = replace(raw, aligned_depth=image, sdk_aligned_depth=filtered)
            timings[name] = (perf_counter() - start) * 1000
        return outputs, timings

    def project_roi(self, frame, roi: ROI):
        full = self.projector.project(frame)
        inside = roi.contains(full.pixel_indices, frame.rgb.shape[1])
        return ProjectedCloud(PointCloud(full.points.xyz[inside], full.points.rgb[inside]),
                              full.depth_m[inside], full.pixel_indices[inside])

    def planes(self, frames, timings, roi):
        clouds, elapsed = {}, {}
        for name, frame in frames.items():
            start = perf_counter()
            projected = self.project_roi(frame, roi)
            clouds[name] = projected.points
            elapsed[name] = timings[name] + (perf_counter() - start) * 1000
            if name == "raw":
                raw, raw_ms = projected, elapsed[name]
        for name, settings in self.cloud_filters.items():
            start = perf_counter()
            clouds[name], _ = filter_cloud(raw, settings)
            elapsed[name] = raw_ms + (perf_counter() - start) * 1000
        return clouds, elapsed


class DepthRun:
    def __init__(self, roi, truth_mm, target_frames):
        self.roi = roi
        self.truth_mm = truth_mm
        self.target_frames = target_frames
        self.frame_count = 0
        self.rows = {}
        self.samples = {}
        self.latest_clouds = {}
        self.start_ms = None

    def add(self, frames, timings, comparisons):
        raw = frames["raw"]
        if self.start_ms is None:
            self.start_ms = raw.depth_timestamp_ms
        captured = {}
        for name, frame in frames.items():
            z16 = self.roi.pixels(frame.aligned_depth).copy()
            metric = frame_metrics(z16 * frame.calibration.depth_scale * 1000, z16.size)
            captured[name] = (z16, timings[name], metric, name != "raw")
        start = perf_counter()
        roi_cloud = comparisons.project_roi(raw, self.roi)
        projection_ms = (perf_counter() - start) * 1000
        extrinsics = raw.calibration.color_to_depth
        row_z = np.asarray(extrinsics.rotation[2::3])
        clouds = {"raw": roi_cloud.points}
        for name, settings in comparisons.cloud_filters.items():
            start = perf_counter()
            cloud, _ = filter_cloud(roi_cloud, settings)
            depth_mm = 1000 * (cloud.xyz @ row_z + extrinsics.translation[2])
            applied = name == "voxel" or len(roi_cloud.points) > comparisons.settings.neighbors
            metric = frame_metrics(depth_mm, None, raw_point_count=len(roi_cloud.points))
            captured[name] = (depth_mm, projection_ms + (perf_counter() - start) * 1000, metric, applied)
            clouds[name] = cloud
        for name, (samples, timing, statistics, applied) in captured.items():
            self.samples.setdefault(name, []).append(samples)
            self._append(name, raw, timing, statistics, applied)
        self.latest_clouds = clouds
        self.frame_count += 1

    def _append(self, name, frame, timing, statistics, filter_applied):
        self.rows.setdefault(name, []).append({"frame": self.frame_count + 1,
                                               "depth_frame_number": frame.depth_frame_number,
                                               "depth_timestamp_ms": frame.depth_timestamp_ms,
                                               "elapsed_s": (frame.depth_timestamp_ms - self.start_ms) / 1000,
                                               "processing_ms": timing, "filter_applied": filter_applied, **statistics})

    def summaries(self):
        return {name: summarize_depth(rows, self.truth_mm) for name, rows in self.rows.items()}
