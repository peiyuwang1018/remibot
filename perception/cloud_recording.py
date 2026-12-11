"""Save one point cloud with its original RGB-D sample and calibration."""

from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile

import numpy as np
import open3d as o3d
from PIL import Image

from .camera import intrinsics_metadata
from .cloud_filters import as_open3d


def save_cloud(root, result, raw=False):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    saved_at = datetime.now(timezone.utc)
    target = root / saved_at.strftime("%Y%m%dT%H%M%S.%fZ")
    frame = result.frame
    cloud = result.raw.points if raw else result.filtered
    if not len(cloud):
        raise ValueError("The displayed cloud is empty; select Raw or adjust the filters")
    calibration = frame.calibration
    metadata = {
        "saved_at": saved_at.isoformat(),
        "captured_at": frame.captured_at.isoformat(),
        "frame_numbers": frame.frame_numbers(),
        "coordinate_frame": "rgb_optical_frame",
        "axes": {"x": "right", "y": "down", "z": "forward"},
        "units": "m",
        "depth_scale_m_per_unit": calibration.depth_scale,
        "intrinsics": {"rgb_and_aligned_depth": intrinsics_metadata(calibration.color_intrinsics),
                       "native_depth": intrinsics_metadata(calibration.native_depth_intrinsics)},
        "rgb_to_native_depth_extrinsics": {
            "rotation_column_major": list(calibration.color_to_depth.rotation),
            "translation_m": list(calibration.color_to_depth.translation),
        },
        "view": "raw" if raw else "filtered",
        "filtering": asdict(result.settings),
        "point_count": len(cloud),
        "raw_point_count": len(result.raw.points),
        "filtered_point_count": len(result.filtered),
    }
    with tempfile.TemporaryDirectory(prefix=".cloud-", dir=root) as scratch:
        directory = Path(scratch)
        if not o3d.io.write_point_cloud(str(directory / "cloud.ply"), as_open3d(cloud)):
            raise OSError("Could not write cloud.ply")
        Image.fromarray(frame.rgb).save(directory / "rgb.png")
        np.save(directory / "native_depth_z16.npy", frame.raw_depth, allow_pickle=False)
        np.save(directory / "aligned_depth_z16.npy", frame.aligned_depth, allow_pickle=False)
        (directory / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        directory.rename(target)
    return target
