#!/usr/bin/env python3
"""Which arm is connected: joint names, drives, transmissions, limits and poses.

Every script and the console read the arm from one YAML file instead of keeping
their own joint lists:

    REMIBOT_ARM=5dof   scripts/motor_config.yaml        (default)
    REMIBOT_ARM=6dof   scripts/motor_config_6dof.yaml
    REMIBOT_MOTOR_CONFIG=/path/to/file.yaml             overrides both

The launch file sets REMIBOT_ARM from its ``arm`` argument, so nodes started by
it agree on the arm.  This module needs only PyYAML: no ROS, no numpy.

    python3 scripts/arm_config.py          print the selected arm
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path

import yaml

SCRIPTS = Path(__file__).resolve().parent
REPO = SCRIPTS.parent
ARM_FILES = {"5dof": "motor_config.yaml", "6dof": "motor_config_6dof.yaml"}
DEFAULT_ARM = "5dof"


class ArmConfigError(ValueError):
    """The arm configuration is missing, inconsistent or unknown."""


@dataclass(frozen=True)
class Motor:
    joint: str
    id: int
    gear_ratio: float
    direction: int
    limits: tuple

    def to_joint(self, q_motor: float) -> float:
        return self.direction * self.gear_ratio * q_motor

    def to_motor(self, q_joint: float) -> float:
        return self.direction * q_joint / self.gear_ratio


@dataclass(frozen=True)
class Arm:
    name: str
    path: Path
    motors: tuple  # Motor, in joint order
    urdf: Path | None
    moveit_package: str
    poses_path: Path | None
    tip_link: str = "link5"

    @property
    def joints(self) -> tuple:
        return tuple(m.joint for m in self.motors)

    @property
    def ids(self) -> tuple:
        return tuple(m.id for m in self.motors)

    @property
    def limits(self) -> dict:
        return {m.joint: m.limits for m in self.motors}

    @property
    def limit_list(self) -> tuple:
        return tuple(m.limits for m in self.motors)

    @property
    def size(self) -> int:
        return len(self.motors)

    def motor(self, joint: str) -> Motor:
        for m in self.motors:
            if m.joint == joint:
                return m
        raise KeyError(joint)

    def zeros(self) -> tuple:
        return (0.0,) * self.size

    def poses(self) -> dict:
        """Named joint poses (home, prep, ...) from the bringup poses file, as tuples."""
        if self.poses_path is None or not self.poses_path.exists():
            return {"home": self.zeros()}
        data = yaml.safe_load(self.poses_path.read_text(encoding="utf-8")) or {}
        out = {}
        for name, entry in (data.get("poses") or {}).items():
            values = entry.get("joints") if isinstance(entry, dict) else entry
            values = tuple(float(v) for v in values)
            if len(values) != self.size:
                raise ArmConfigError(f"{self.poses_path}: pose {name} has {len(values)} values, the {self.name} arm has {self.size} joints")
            out[name] = values
        out.setdefault("home", self.zeros())
        return out


def arm_name(environ=None) -> str:
    environ = os.environ if environ is None else environ
    name = (environ.get("REMIBOT_ARM") or DEFAULT_ARM).strip().lower()
    if name not in ARM_FILES:
        raise ArmConfigError(f"REMIBOT_ARM={name!r}; expected one of {sorted(ARM_FILES)}")
    return name


def config_path(environ=None) -> Path:
    environ = os.environ if environ is None else environ
    override = environ.get("REMIBOT_MOTOR_CONFIG")
    if override:
        return Path(override).expanduser()
    return SCRIPTS / ARM_FILES[arm_name(environ)]


def _repo_path(value) -> Path | None:
    if not value:
        return None
    path = Path(str(value)).expanduser()
    return path if path.is_absolute() else REPO / path


def load(path=None, environ=None) -> Arm:
    path = Path(path) if path is not None else config_path(environ)
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except FileNotFoundError as exc:
        raise ArmConfigError(f"arm configuration not found: {path}") from exc
    raw = data.get("motors")
    if not isinstance(raw, dict) or not raw:
        raise ArmConfigError(f"{path}: needs a 'motors' mapping")
    motors, ids = [], set()
    for index, (joint, entry) in enumerate(raw.items()):
        if joint != f"joint{index + 1}":
            raise ArmConfigError(f"{path}: motors must be joint1..jointN in order, found {joint} at position {index + 1}")
        limits = entry.get("limits", (-math.inf, math.inf))
        lo, hi = (float(limits[0]), float(limits[1]))
        if not lo < hi:
            raise ArmConfigError(f"{path}: {joint} limits must be [low, high]")
        direction = int(entry.get("direction", 1))
        if direction not in (-1, 1):
            raise ArmConfigError(f"{path}: {joint} direction must be 1 or -1")
        gear = float(entry.get("gear_ratio", 1.0))
        if gear <= 0:
            raise ArmConfigError(f"{path}: {joint} gear_ratio must be positive")
        motor_id = int(entry["id"])
        if motor_id in ids:
            raise ArmConfigError(f"{path}: drive id {motor_id} is used twice")
        ids.add(motor_id)
        motors.append(Motor(joint, motor_id, gear, direction, (lo, hi)))
    return Arm(
        name=str(data.get("arm") or path.stem),
        path=path,
        motors=tuple(motors),
        urdf=_repo_path(data.get("urdf")),
        moveit_package=str(data.get("moveit_package") or "kitchen_arm_moveit_config"),
        poses_path=_repo_path(data.get("poses")),
        tip_link=str(data.get("tip_link") or f"link{len(motors)}"),
    )


if __name__ == "__main__":
    arm = load()
    print(f"arm {arm.name} from {arm.path}")
    print(f"urdf {arm.urdf}  moveit {arm.moveit_package}  tip {arm.tip_link}  poses {arm.poses_path}")
    for m in arm.motors:
        print(f"  {m.joint}: id {m.id}  gear {m.gear_ratio}  direction {m.direction:+d}  limits [{m.limits[0]:+.4f}, {m.limits[1]:+.4f}]")
    for name, pose in arm.poses().items():
        print(f"  pose {name}: {pose}")
