"""Inspect, benchmark, or view the Microdia gripper camera."""

import argparse
import json
import math
from pathlib import Path
import sys

from .benchmark import PROFILES, run_d435, run_dual, run_microdia
from .settings import DEFAULT_CONFIG, configured_controls, parse_configuration, read_configuration_file
from .v4l2 import Camera, find_device


def positive(value):
    number = float(value)
    if number <= 0 or not math.isfinite(number):
        raise argparse.ArgumentTypeError("expected a finite positive duration")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("run", "device", "controls", "bench", "d435", "dual", "viewer", "debug"))
    parser.add_argument("--device", help="stable Linux path or mapped container device")
    parser.add_argument("--profile", choices=PROFILES, help="override the operating or benchmark stream profile")
    parser.add_argument("--config", type=Path, help="operating YAML for run, debug or viewer")
    parser.add_argument("--calibration", type=Path, help="separate intrinsics YAML or JSON for run or debug")
    parser.add_argument("--seconds", type=positive, help="defaults to 30 (solo) or 60 (dual)")
    parser.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="temporary V4L2 setting")
    parser.add_argument("--output", type=Path, help="JSON report path or viewer experiment directory")
    args = parser.parse_args()
    visual = args.mode in ("run", "debug", "viewer")
    if args.config is not None and not visual:
        parser.error("--config applies to run, debug, and viewer")
    if args.calibration is not None and args.mode not in ("run", "debug"):
        parser.error("--calibration applies to run and debug")
    try:
        if args.mode == "d435":
            result = run_d435(args.seconds or 60)
        else:
            device = find_device(args.device)
            if args.mode == "device":
                print(device)
                return 0
            controls = {name: int(value) for name, value in (pair.split("=", 1) for pair in args.set)}
            if args.mode == "controls":
                with Camera(device) as camera:
                    before = camera.controls()
                    tested = {name: camera.set_control(name, value) for name, value in controls.items()}
                with Camera(device) as camera:
                    result = {"before": before, "tested_readback": tested, "after": camera.controls()}
            elif visual:
                operating_profile, operating_controls = parse_configuration(
                    read_configuration_file(args.config or DEFAULT_CONFIG), allow_factory_defaults=True)
                profile = PROFILES[args.profile] if args.profile else operating_profile
                controls = configured_controls(operating_controls, controls)
                output = args.output or Path("gripper_experiments")
                if args.mode == "viewer":
                    from .viewer import run_viewer

                    return run_viewer(device, profile, controls, output, exact_profile=args.profile is None)
                from .debug_viewer import run_debug_viewer

                return run_debug_viewer(device, profile, controls, output, args.calibration,
                                        exact_profile=args.profile is None)
            else:
                benchmark = run_dual if args.mode == "dual" else run_microdia
                profile = PROFILES[args.profile or "1080p30-mjpg"]
                result = benchmark(device, profile, args.seconds or (60 if args.mode == "dual" else 30), controls)
        report = json.dumps(result, indent=2)
        if args.output is not None:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(report + "\n", encoding="utf-8")
        print(report)
        return 0
    except KeyboardInterrupt:
        return 130
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as exc:
        print(f"Camera test failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
