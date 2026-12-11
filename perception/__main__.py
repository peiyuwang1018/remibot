"""Run the live viewer or a bounded RGB-D hardware check."""

import argparse
import math
from pathlib import Path
import sys

from .camera import RealSenseCamera, StreamConfig
from .headless import run_headless


def positive_float(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("expected a finite positive number")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--serial", help="select a RealSense by its SDK serial number")
    parser.add_argument("--headless", action="store_true", help="capture and validate without a display")
    parser.add_argument("--seconds", type=positive_float, default=5, help="headless capture duration")
    parser.add_argument("--max-depth-m", type=positive_float, default=3, help="viewer depth color range")
    parser.add_argument("--depth-width", type=int, help="native depth and IR width")
    parser.add_argument("--depth-height", type=int, help="native depth and IR height")
    parser.add_argument("--rgbd-only", action="store_true", help="use the original two-stream mode")
    parser.add_argument("--output-dir", type=Path, default=Path("experiments"), help="screenshot output directory")
    args = parser.parse_args()
    if (args.depth_width is None) != (args.depth_height is None):
        parser.error("--depth-width and --depth-height must be given together")
    try:
        depth_size = None if args.depth_width is None else (args.depth_width, args.depth_height)
        config = StreamConfig(args.width, args.height, args.fps, args.serial,
                              stereo=not args.rgbd_only, depth_size=depth_size)
        with RealSenseCamera(config) as camera:
            if args.headless:
                run_headless(camera, args.seconds)
                return 0
            from .viewer import run_viewer

            return run_viewer(camera, args.max_depth_m, args.output_dir)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, ImportError) as exc:
        print(f"RGB-D capture failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
