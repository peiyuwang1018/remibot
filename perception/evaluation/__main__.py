"""Open the interactive depth and plane evaluation tool."""

import argparse
import os
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--serial")
    parser.add_argument("--output-dir", type=Path, default=Path("depth_experiments"))
    args = parser.parse_args()
    os.environ.setdefault("OMP_NUM_THREADS", "2")
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    try:
        from ..camera import RealSenseCamera, StreamConfig
        from .viewer import run_evaluation

        with RealSenseCamera(StreamConfig(args.width, args.height, args.fps, args.serial,
                                          retain_aligned_depth=True)) as camera:
            return run_evaluation(camera, args.output_dir)
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        print(f"Depth evaluation failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
