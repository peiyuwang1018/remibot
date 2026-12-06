"""The arm the console and the state manager work with: joint names and limits.

The joint table lives in the workspace's scripts/motor_config*.yaml and is read by
scripts/arm_config.py (REMIBOT_ARM=5dof|6dof, REMIBOT_MOTOR_CONFIG=<file>). The
installed console package does not contain those files, so this module looks for
scripts/arm_config.py in, in order:

    $REMIBOT_WS/scripts, the source tree this file sits in, ~/kitchen_arm_ws/scripts

and falls back to the five-axis table below when none is found (mock runs on a
laptop without the workspace). The launch file sets REMIBOT_ARM and
REMIBOT_MOTOR_CONFIG, so every node it starts sees the same arm.
"""

from __future__ import annotations

import importlib.util
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

FIVE_AXIS_LIMITS = (
    (-math.pi, math.pi),
    (0.0, 2.618),
    (0.0, 2.182),
    (-1.833, 1.222),
    (-2.0 * math.pi, 2.0 * math.pi),
)


@dataclass(frozen=True)
class ArmInfo:
    name: str
    joints: tuple          # ROS names, joint1..jointN
    limits: tuple          # (low, high) per joint, joint side, rad
    source: str            # file it came from, or "built-in"
    tip_link: str = "link5"
    poses: dict | None = None
    urdf: str | None = None  # source-tree URDF of this arm, if the workspace was found

    @property
    def size(self) -> int:
        return len(self.joints)

    @property
    def labels(self) -> tuple:
        return tuple(f"J{i + 1}" for i in range(self.size))


def _candidate_script_dirs() -> list:
    dirs = []
    if os.environ.get("REMIBOT_WS"):
        dirs.append(Path(os.environ["REMIBOT_WS"]).expanduser() / "scripts")
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "scripts" / "arm_config.py").exists():
            dirs.append(parent / "scripts")
            break
    dirs.append(Path("~/kitchen_arm_ws/scripts").expanduser())
    return dirs


def _load_arm_config_module():
    for folder in _candidate_script_dirs():
        path = folder / "arm_config.py"
        if path.exists():
            spec = importlib.util.spec_from_file_location("remibot_arm_config", path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = module
            spec.loader.exec_module(module)
            return module
    return None


def load_arm() -> ArmInfo:
    module = _load_arm_config_module()
    if module is None:
        if (os.environ.get("REMIBOT_ARM") or "5dof").strip().lower() != "5dof":
            raise RuntimeError("REMIBOT_ARM is set but scripts/arm_config.py was not found; set REMIBOT_WS to the workspace")
        joints = tuple(f"joint{i + 1}" for i in range(5))
        return ArmInfo("5dof", joints, FIVE_AXIS_LIMITS, "built-in")
    arm = module.load()
    try:
        poses = arm.poses()
    except Exception:  # noqa: BLE001 - poses are optional for the console
        poses = None
    return ArmInfo(arm.name, arm.joints, arm.limit_list, str(arm.path), arm.tip_link, poses,
                   str(arm.urdf) if arm.urdf else None)


ARM = load_arm()
