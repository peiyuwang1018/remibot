"""Per-frame metric diagnostics for point cloud framing and filtering."""

from dataclasses import asdict

import numpy as np


def _xyz_summary(points):
    if not len(points):
        return None
    low, high = points.min(axis=0), points.max(axis=0)
    percentiles = (1, 50, 95, 99)
    return {"min_xyz": low.tolist(), "max_xyz": high.tolist(), "box_size_xyz": (high - low).tolist(),
            **{f"p{p}_xyz": value.tolist() for p, value in
               zip(percentiles, np.percentile(points, percentiles, axis=0))}}


def describe_cloud(result):
    raw = result.raw
    depth = raw.depth_m
    return {"coordinate_frame": "rgb_optical_frame", "units": "m",
            "valid_raw_points": len(raw.points), "filtered_points": len(result.filtered),
            "depth_sample_range_m": [float(depth.min()), float(depth.max())] if len(depth) else None,
            "filter_settings": asdict(result.settings),
            "projection_rejections": asdict(raw.rejections),
            "reference_range_m": [0.2, 3.0],
            "below_0.2_m": int(np.count_nonzero(depth < 0.2)),
            "above_3_m": int(np.count_nonzero(depth > 3.0)),
            "raw_xyz_m": _xyz_summary(raw.points.xyz),
            "filtered_xyz_m": _xyz_summary(result.filtered.xyz)}
