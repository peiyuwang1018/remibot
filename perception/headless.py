"""Bounded hardware validation without Qt or an X server."""

import math
import time

import numpy as np
import pyrealsense2 as rs

from .geometry import depth_fill_rate, measure_pixel


def run_headless(camera, seconds: float):
    first = camera.read()
    start = previous_time = time.monotonic()
    previous_ids = first.frame_numbers()
    counts = dict.fromkeys(previous_ids, 0)
    fill_sum = 0.0
    framesets = 0
    longest_gap = 0.0
    sample = None
    elapsed = 0.0
    while elapsed < seconds:
        frame = camera.read()
        now = time.monotonic()
        elapsed = now - start
        longest_gap = max(longest_gap, now - previous_time)
        previous_time = now
        ids = frame.frame_numbers()
        for name, new in ids.items():
            if new < previous_ids[name]:
                raise RuntimeError(f"{name} camera frame counter regressed during capture")
            counts[name] += new > previous_ids[name]
        previous_ids = ids
        fill_sum += depth_fill_rate(frame.aligned_depth)
        framesets += 1
        if sample is None:
            valid_pixels = np.flatnonzero(frame.aligned_depth)
            if valid_pixels.size:
                v, u = divmod(int(valid_pixels[valid_pixels.size // 2]), frame.aligned_depth.shape[1])
                sample = measure_pixel(frame, u, v)
    if sample is None:
        raise RuntimeError("No valid aligned depth sample during capture")

    calibration = camera.calibration
    projected = rs.rs2_project_point_to_pixel(calibration.color_intrinsics, list(sample.xyz_m))
    back_in_depth = rs.rs2_transform_point_to_point(calibration.color_to_depth, list(sample.xyz_m))
    if (math.dist(projected, (sample.u, sample.v)) > 0.1
            or not math.isclose(back_in_depth[2], sample.depth_m, abs_tol=1e-5)):
        raise RuntimeError("3D sample failed the RGB reprojection or metric depth check")
    if not all(counts.values()) or longest_gap > 1:
        raise RuntimeError("Continuous capture check failed")

    print(f"RGB and aligned depth {frame.aligned_depth.shape[1]}x{frame.aligned_depth.shape[0]}")
    print(f"RGB intrinsics {calibration.color_intrinsics}")
    print(f"Depth scale {calibration.depth_scale:.9f} m/unit")
    print(f"Pixel ({sample.u}, {sample.v}) depth {sample.depth_m:.4f} m, RGB XYZ {sample.xyz_m}")
    for label, ir in (("Left IR", frame.left_ir), ("Right IR", frame.right_ir)):
        if ir is not None:
            print(f"{label} {ir.image.shape[1]}x{ir.image.shape[0]} native Y8")
    print(f"Captured {elapsed:.3f}s, max frameset gap {longest_gap:.3f}s")
    for name, count in counts.items():
        print(f"{name}: {count / elapsed:.2f} FPS ({count} unique frames)")
    print(f"Mean aligned depth fill {fill_sum / framesets:.2f}% (nonzero pixels)")
