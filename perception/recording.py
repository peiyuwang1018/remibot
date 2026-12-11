"""Save one displayed frameset and its calibration as an experiment."""

from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile

import numpy as np
from PySide6.QtGui import QImage

from .camera import intrinsics_metadata
from .geometry import depth_fill_rate


def to_qimage(array):
    height, width = array.shape[:2]
    fmt = QImage.Format.Format_Grayscale8 if array.ndim == 2 else QImage.Format.Format_RGB888
    return QImage(array.data, width, height, array.strides[0], fmt).copy()


def save_experiment(root, frame, colorized_depth, emitter_settings, max_depth_m):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc)
    target = root / stamp.strftime("%Y%m%dT%H%M%S.%fZ")
    images = {"rgb": frame.rgb, "aligned_depth_color": colorized_depth}
    infrared = {"left_ir": frame.left_ir, "right_ir": frame.right_ir}
    for name, ir in infrared.items():
        if ir is not None:
            images[name] = ir.image
    calibration = frame.calibration
    metadata = {
        "saved_at": stamp.isoformat(),
        "captured_at": frame.captured_at.isoformat(),
        "frame_numbers": frame.frame_numbers(),
        "sdk_timestamps": {
            "rgb": {"ms": frame.rgb_timestamp_ms, "domain": str(frame.rgb_timestamp_domain)},
            "depth": {"ms": frame.depth_timestamp_ms, "domain": str(frame.depth_timestamp_domain)},
            **{name: {"ms": ir.timestamp_ms, "domain": str(ir.timestamp_domain)}
               for name, ir in infrared.items() if ir is not None},
        },
        "intrinsics": {
            "rgb_and_aligned_depth": intrinsics_metadata(calibration.color_intrinsics),
            "native_depth": intrinsics_metadata(calibration.native_depth_intrinsics),
            "left_ir": intrinsics_metadata(calibration.left_ir_intrinsics),
            "right_ir": intrinsics_metadata(calibration.right_ir_intrinsics),
        },
        "rgb_to_native_depth_extrinsics": {
            "rotation_column_major": list(calibration.color_to_depth.rotation),
            "translation_m": list(calibration.color_to_depth.translation),
        },
        "depth_scale_m_per_unit": calibration.depth_scale,
        "aligned_depth_fill_percent": depth_fill_rate(frame.aligned_depth),
        "native_depth_fill_percent": depth_fill_rate(frame.raw_depth),
        "display_max_depth_m": max_depth_m,
        "emitter_settings_at_save": emitter_settings,
    }
    with tempfile.TemporaryDirectory(prefix=".capture-", dir=root) as scratch:
        directory = Path(scratch)
        for name, array in images.items():
            if not to_qimage(array).save(str(directory / f"{name}.png")):
                raise OSError(f"Failed to write {name}.png")
        np.save(directory / "native_depth_z16.npy", frame.raw_depth, allow_pickle=False)
        np.save(directory / "aligned_depth_z16.npy", frame.aligned_depth, allow_pickle=False)
        (directory / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        directory.rename(target)
    return target
