"""Run the RGB optical point cloud viewer or a bounded headless capture."""

import argparse
import json
import math
import os
from pathlib import Path
import resource
import sys
from time import perf_counter, process_time


def _positive(value):
    value = float(value)
    if value <= 0 or not math.isfinite(value):
        raise argparse.ArgumentTypeError("expected a finite positive value")
    return value


def _neighbors(value):
    neighbors, scale = value
    return int(neighbors), float(scale)


def run_headless(pipeline, seconds, output_dir, capture, diagnostics=False):
    import numpy as np

    from .cloud_recording import save_cloud
    from .geometry import measure_pixel

    latest = pipeline.latest(timeout=10)
    if latest is None:
        raise RuntimeError("Timed out waiting for the first point cloud")
    start, cpu_start = perf_counter(), process_time()
    initial_count = pipeline.counts()[1]
    while perf_counter() - start < seconds:
        result = pipeline.latest(timeout=2)
        if result is None:
            raise RuntimeError("Point cloud delivery stopped")
        latest = result
    elapsed = perf_counter() - start
    summary = pipeline.summary()
    raw = latest.raw
    frame = latest.frame
    pixels = raw.pixel_indices
    if not len(pixels):
        raise RuntimeError("The camera did not return any valid depth points")
    if not np.array_equal(raw.points.rgb, frame.rgb.reshape(-1, 3)[pixels]):
        raise RuntimeError("Cloud colors do not match the RGB image at their source pixels")
    width = frame.rgb.shape[1]
    errors = []
    for index in np.linspace(0, len(pixels) - 1, min(len(pixels), 64), dtype=int):
        v, u = divmod(int(pixels[index]), width)
        sample = measure_pixel(frame, u, v)
        if sample is None:
            raise RuntimeError("Cloud includes a pixel with invalid depth")
        error = math.dist(sample.xyz_m, raw.points.xyz[index])
        if error > max(1e-5, sample.xyz_m[2] * 1e-5):
            raise RuntimeError(f"Cloud and single-pixel XYZ differ at ({u}, {v}) by {error:g} m")
        errors.append(error)
    summary.update({"seconds": elapsed, "cloud_fps": (summary["cloud_frames"] - initial_count) / elapsed,
                    "processing_cpu_percent": (process_time() - cpu_start) / elapsed * 100,
                    "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
                    "raw_points": len(raw.points), "filtered_points": len(latest.filtered),
                    "pixel_checks": len(errors), "max_pixel_error_m": max(errors),
                    "latest_stage_ms": latest.stage_ms})
    if summary["max_camera_gap_s"] > 1:
        raise RuntimeError("Camera delivery was not continuous")
    if diagnostics:
        from .cloud_diagnostics import describe_cloud

        summary["diagnostics"] = describe_cloud(latest)
    if capture:
        summary["recording"] = str(save_cloud(output_dir, latest))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--serial")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=_positive, help="stop after this duration (headless defaults to 60)")
    parser.add_argument("--crop", type=float, nargs=6, metavar=("XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"))
    parser.add_argument("--depth-min", type=float, help="minimum native depth in meters (viewer default 0.2)")
    parser.add_argument("--depth-max", type=float, help="maximum native depth in meters (viewer default 3.0)")
    parser.add_argument("--voxel", type=float, default=0, help="voxel size in meters")
    parser.add_argument("--statistical", nargs=2, metavar=("NEIGHBORS", "STD_RATIO"))
    parser.add_argument("--radius", nargs=2, metavar=("NEIGHBORS", "METERS"))
    parser.add_argument("--point-size", type=_positive, default=3)
    parser.add_argument("--output-dir", type=Path, default=Path("cloud_experiments"))
    parser.add_argument("--diagnostics", action="store_true", help="report geometry statistics in headless mode")
    parser.add_argument("--capture", action="store_true", help="export the final cloud in headless mode")
    args = parser.parse_args()
    if not 1 <= args.point_size <= 25:
        parser.error("--point-size must be between 1 and 25")
    if args.diagnostics and not args.headless:
        parser.error("--diagnostics requires --headless")
    if args.capture and not args.headless:
        parser.error("use --capture with --headless, or use the Capture button in the viewer")

    os.environ.setdefault("OMP_NUM_THREADS", "2")
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    try:
        from .camera import StreamConfig
        from .cloud_filters import FilterSettings
        from .cloud_pipeline import CloudPipeline

        depth_min, depth_max = args.depth_min, args.depth_max
        if not args.headless:
            depth_min = 0.2 if depth_min is None else depth_min
            depth_max = 3.0 if depth_max is None else depth_max
        settings = FilterSettings(tuple(args.crop) if args.crop is not None else None,
                                  depth_min, depth_max, args.voxel,
                                  _neighbors(args.statistical) if args.statistical else None,
                                  _neighbors(args.radius) if args.radius else None)
        config = StreamConfig(args.width, args.height, args.fps, args.serial)
        with CloudPipeline(config, settings) as pipeline:
            if args.headless:
                summary = run_headless(pipeline, args.seconds or 60, args.output_dir, args.capture, args.diagnostics)
            else:
                from .cloud_viewer import run_viewer

                summary = run_viewer(pipeline, args.output_dir, args.point_size, args.seconds)
        pipeline.check()
        print(json.dumps(summary, indent=2))
        return 0
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        print(f"Point cloud failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
