#!/usr/bin/env python3
"""Offline joint-side gravity model for the Remibot arm.

This module has no ROS, CAN or numpy dependency.  It reads link masses,
centre-of-mass offsets, joint origins and axes from a URDF and returns the
static holding torque each joint must supply against gravity, keyed by joint
name, in N*m on the joint (output) side.

Conventions
-----------
* Joint angles are in rad in the URDF joint frame.  The hardware baseline
  zeroes every MD20 at the URDF zero pose (motor_init.py) and converts
  feedback with ``q_joint = direction * gear_ratio * q_act``.
* ``holding_torque`` is ``dV/dq``: the torque the actuator must apply so that
  the arm stays still.  A positive value pushes the joint in its positive
  URDF direction.
* Gravity is ``g * [0, 0, -1]`` in a world frame; ``base_rpy`` describes the
  base_link orientation in that world frame.
* Actuator-side torque follows from virtual work with the external
  transmission in motor_config.yaml:
  ``q_act = direction * q_joint / gear_ratio``  =>
  ``tau_act = direction * gear_ratio * tau_joint``.
  Transmission friction and efficiency are ignored.

The model only estimates; nothing here sends commands to hardware.
"""

from __future__ import annotations

import argparse
import hashlib
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Mapping, Sequence


DEFAULT_GRAVITY = 9.81
REPO_ROOT = Path(__file__).resolve().parents[1]

def _selected_arm():
    """URDF and motor config of the arm chosen by REMIBOT_ARM (scripts/arm_config.py)."""
    import sys

    sys.path.insert(0, str(REPO_ROOT / "scripts"))
    try:
        import arm_config

        arm = arm_config.load()
        return arm.urdf, arm.path
    except Exception:  # noqa: BLE001 - fall back to the five-axis files
        return None, None


_ARM_URDF, _ARM_CONFIG = _selected_arm()
DEFAULT_URDF = _ARM_URDF or REPO_ROOT / "src" / "kitchen_arm.SLDASM" / "urdf" / "kitchen_arm.urdf"
DEFAULT_MOTOR_CONFIG = _ARM_CONFIG or REPO_ROOT / "scripts" / "motor_config.yaml"
MOVABLE_TYPES = {"revolute", "continuous"}


class GravityInputError(ValueError):
    """Raised for missing, duplicated or non-finite joint inputs."""


# --- small 3D helpers (row-major 3x3 tuples) ---------------------------------

Vec = tuple
Mat = tuple


def _add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a: Vec, s: float) -> Vec:
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec, b: Vec) -> Vec:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _matvec(m: Mat, v: Vec) -> Vec:
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


def _matmul(a: Mat, b: Mat) -> Mat:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _transpose(m: Mat) -> Mat:
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def rpy_matrix(roll: float, pitch: float, yaw: float) -> Mat:
    """URDF fixed-axis rpy: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def axis_angle_matrix(axis: Vec, angle: float) -> Mat:
    norm = math.sqrt(_dot(axis, axis))
    if norm == 0.0:
        raise ValueError("joint axis must be non-zero")
    x, y, z = (axis[0] / norm, axis[1] / norm, axis[2] / norm)
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


IDENTITY: Mat = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


# --- model description --------------------------------------------------------


@dataclass(frozen=True)
class JointSpec:
    name: str
    joint_type: str
    parent: str
    child: str
    origin_xyz: Vec
    origin_rpy: Vec
    axis: Vec


@dataclass
class PointMass:
    mass: float
    com: Vec  # in the owning link frame


@dataclass
class ChainModel:
    root: str
    joints: list  # JointSpec in topological order
    masses: dict = field(default_factory=dict)  # link -> list[PointMass]

    @property
    def movable_joints(self) -> list:
        return [j.name for j in self.joints if j.joint_type in MOVABLE_TYPES]


def _floats(text: str | None, default: Vec) -> Vec:
    if text is None:
        return default
    values = tuple(float(v) for v in text.split())
    if len(values) != 3:
        raise ValueError(f"expected three numbers, got {text!r}")
    return values


def parse_urdf(path: Path | str) -> ChainModel:
    """Parse links' mass/COM and joint kinematics from a URDF file."""
    root_el = ET.parse(str(path)).getroot()
    masses: dict = {}
    links = []
    for link in root_el.findall("link"):
        name = link.get("name")
        links.append(name)
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass_el = inertial.find("mass")
        if mass_el is None:
            continue
        origin = inertial.find("origin")
        com = _floats(origin.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0))
        masses.setdefault(name, []).append(PointMass(float(mass_el.get("value")), com))

    specs = []
    for joint in root_el.findall("joint"):
        joint_type = joint.get("type")
        if joint_type == "prismatic":
            # Gripper fingers: held at their zero opening. Their stroke moves a few
            # tens of grams by a few cm; the model ignores that shift.
            joint_type = "fixed"
        if joint_type not in MOVABLE_TYPES | {"fixed"}:
            raise ValueError(f"unsupported joint type {joint_type!r} for {joint.get('name')}")
        origin = joint.find("origin")
        axis = joint.find("axis")
        specs.append(
            JointSpec(
                name=joint.get("name"),
                joint_type=joint_type,
                parent=joint.find("parent").get("link"),
                child=joint.find("child").get("link"),
                origin_xyz=_floats(origin.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0)),
                origin_rpy=_floats(origin.get("rpy") if origin is not None else None, (0.0, 0.0, 0.0)),
                axis=_floats(axis.get("xyz") if axis is not None else None, (1.0, 0.0, 0.0)),
            )
        )

    children = {spec.child for spec in specs}
    roots = [name for name in links if name not in children]
    if len(roots) != 1:
        raise ValueError(f"URDF must have exactly one root link, found {roots}")

    ordered = []
    frontier = [roots[0]]
    by_parent: dict = {}
    for spec in specs:
        by_parent.setdefault(spec.parent, []).append(spec)
    while frontier:
        link = frontier.pop(0)
        for spec in by_parent.get(link, []):
            ordered.append(spec)
            frontier.append(spec.child)
    return ChainModel(root=roots[0], joints=ordered, masses=masses)


# --- gravity model ------------------------------------------------------------


@dataclass(frozen=True)
class GravityResult:
    valid: bool
    torques: dict  # joint name -> N*m, empty when invalid
    reason: str = ""


class GravityModel:
    """Static gravity torque for a serial/tree URDF chain."""

    def __init__(
        self,
        chain: ChainModel,
        gravity: float = DEFAULT_GRAVITY,
        base_rpy: Vec = (0.0, 0.0, 0.0),
        source: str = "",
    ):
        self.chain = chain
        self.gravity = float(gravity)
        self.base_rpy = tuple(float(v) for v in base_rpy)
        self.source = source
        world_from_base = rpy_matrix(*self.base_rpy)
        # Gravity acceleration expressed in base_link.
        self.g_base: Vec = _matvec(_transpose(world_from_base), (0.0, 0.0, -self.gravity))
        self.joint_names = chain.movable_joints
        self._descendants = self._compute_descendants()

    @classmethod
    def from_urdf(
        cls,
        path: Path | str = DEFAULT_URDF,
        gravity: float = DEFAULT_GRAVITY,
        base_rpy: Vec = (0.0, 0.0, 0.0),
        payloads: Iterable[tuple] = (),
    ) -> "GravityModel":
        chain = parse_urdf(path)
        for link, mass, com in payloads:
            add_point_mass(chain, link, mass, com)
        return cls(chain, gravity=gravity, base_rpy=base_rpy, source=str(path))

    def _compute_descendants(self) -> dict:
        subtree: dict = {}
        for spec in reversed(self.chain.joints):
            links = {spec.child}
            for other in self.chain.joints:
                if other.parent == spec.child:
                    links |= subtree[other.name]
            subtree[spec.name] = links
        return subtree

    def total_mass(self) -> float:
        return sum(p.mass for items in self.chain.masses.values() for p in items)

    # Forward kinematics -------------------------------------------------------

    def _frames(self, q: Mapping[str, float]):
        """Return link poses and joint (origin, axis) in base_link."""
        link_pose = {self.chain.root: ((0.0, 0.0, 0.0), IDENTITY)}
        joint_frames = {}
        for spec in self.chain.joints:
            p_parent, r_parent = link_pose[spec.parent]
            p_joint = _add(p_parent, _matvec(r_parent, spec.origin_xyz))
            r_joint = _matmul(r_parent, rpy_matrix(*spec.origin_rpy))
            if spec.joint_type in MOVABLE_TYPES:
                axis_world = _matvec(r_joint, spec.axis)
                norm = math.sqrt(_dot(axis_world, axis_world))
                axis_world = _scale(axis_world, 1.0 / norm)
                joint_frames[spec.name] = (p_joint, axis_world)
                r_child = _matmul(r_joint, axis_angle_matrix(spec.axis, q[spec.name]))
            else:
                r_child = r_joint
            link_pose[spec.child] = (p_joint, r_child)
        return link_pose, joint_frames

    def _mass_points(self, link_pose) -> list:
        points = []
        for link, items in self.chain.masses.items():
            if link not in link_pose:
                continue
            p_link, r_link = link_pose[link]
            for item in items:
                points.append((link, item.mass, _add(p_link, _matvec(r_link, item.com))))
        return points

    # Input validation ---------------------------------------------------------

    def _validated(self, names: Sequence[str], positions: Sequence[float]) -> dict:
        if len(names) != len(positions):
            raise GravityInputError(
                f"{len(names)} names but {len(positions)} positions"
            )
        seen = {}
        duplicates = []
        for name, value in zip(names, positions):
            if name in seen:
                duplicates.append(name)
            seen[name] = value
        if duplicates:
            raise GravityInputError(f"duplicate joint names: {sorted(set(duplicates))}")
        missing = [name for name in self.joint_names if name not in seen]
        if missing:
            raise GravityInputError(f"missing joints: {missing}")
        bad = []
        q = {}
        for name in self.joint_names:
            try:
                value = float(seen[name])
            except (TypeError, ValueError):
                bad.append(name)
                continue
            if not math.isfinite(value):
                bad.append(name)
                continue
            q[name] = value
        if bad:
            raise GravityInputError(f"non-finite joint positions: {bad}")
        return q

    # Public API ---------------------------------------------------------------

    def potential_energy(self, joint_positions: Mapping[str, float]) -> float:
        names = list(joint_positions)
        q = self._validated(names, [joint_positions[n] for n in names])
        link_pose, _ = self._frames(q)
        return -sum(m * _dot(self.g_base, c) for _, m, c in self._mass_points(link_pose))

    def holding_torque(self, joint_positions: Mapping[str, float]) -> dict:
        """Joint-side holding torque in N*m, keyed by joint name."""
        names = list(joint_positions)
        return self.holding_torque_from_lists(names, [joint_positions[n] for n in names])

    def holding_torque_from_lists(
        self, names: Sequence[str], positions: Sequence[float]
    ) -> dict:
        q = self._validated(list(names), list(positions))
        link_pose, joint_frames = self._frames(q)
        points = self._mass_points(link_pose)
        torques = {}
        for name in self.joint_names:
            origin, axis = joint_frames[name]
            subtree = self._descendants[name]
            tau = 0.0
            for link, mass, com in points:
                if link in subtree:
                    tau -= mass * _dot(_cross(axis, _sub(com, origin)), self.g_base)
            torques[name] = tau
        return torques

    def evaluate(self, names: Sequence[str], positions: Sequence[float]) -> GravityResult:
        """Non-raising variant for replay: invalid samples carry a reason."""
        try:
            return GravityResult(True, self.holding_torque_from_lists(names, positions))
        except GravityInputError as error:
            return GravityResult(False, {}, str(error))

    def describe(self) -> dict:
        return {
            "urdf": self.source,
            "urdf_sha256": file_sha256(self.source) if self.source else "",
            "gravity_m_s2": self.gravity,
            "base_rpy_rad": list(self.base_rpy),
            "joints": list(self.joint_names),
            "total_mass_kg": round(self.total_mass(), 6),
        }


def add_point_mass(chain: ChainModel, link: str, mass: float, com: Vec) -> None:
    known = {chain.root} | {spec.child for spec in chain.joints}
    if link not in known:
        raise ValueError(f"payload link {link!r} not in URDF; known: {sorted(known)}")
    if not (math.isfinite(mass) and mass >= 0.0):
        raise ValueError(f"payload mass must be finite and >= 0, got {mass}")
    chain.masses.setdefault(link, []).append(PointMass(float(mass), tuple(float(v) for v in com)))


def parse_payload(text: str) -> tuple:
    """Parse ``link:mass:x,y,z`` (com in the link frame, metres)."""
    try:
        link, mass, xyz = text.split(":")
        com = tuple(float(v) for v in xyz.split(","))
        if len(com) != 3:
            raise ValueError
        return link, float(mass), com
    except ValueError as error:
        raise argparse.ArgumentTypeError(
            f"payload must look like link5:0.20:0.05,0,0, got {text!r}"
        ) from error


def file_sha256(path: Path | str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        digest.update(handle.read())
    return digest.hexdigest()


# --- transmission mapping -----------------------------------------------------


def load_transmissions(config_path: Path | str = DEFAULT_MOTOR_CONFIG) -> dict:
    """Return joint -> {id, direction, gear_ratio} from motor_config.yaml."""
    import yaml  # local import keeps the model usable without PyYAML

    with open(config_path, encoding="utf-8") as handle:
        motors = yaml.safe_load(handle)["motors"]
    result = {}
    for joint, motor in motors.items():
        direction = float(motor.get("direction", 1.0))
        gear_ratio = float(motor.get("gear_ratio", 1.0))
        if direction not in (-1.0, 1.0) or gear_ratio <= 0.0:
            raise ValueError(f"{joint}: direction must be +/-1 and gear_ratio > 0")
        result[joint] = {"id": int(motor["id"]), "direction": direction, "gear_ratio": gear_ratio}
    return result


def joint_to_actuator_torque(tau_joint: float, direction: float, gear_ratio: float) -> float:
    """Virtual work: tau_act * dq_act = tau_joint * dq_joint."""
    return direction * gear_ratio * tau_joint


def actuator_to_joint_torque(tau_act: float, direction: float, gear_ratio: float) -> float:
    return direction * tau_act / gear_ratio


# --- CLI ----------------------------------------------------------------------


def _parse_q(text: str) -> dict:
    q = {}
    for item in text.split(","):
        name, value = item.split("=")
        q[name.strip()] = float(value)
    return q


def _load_named_poses(path: Path, joint_names: Sequence[str]) -> dict:
    import yaml

    with open(path, encoding="utf-8") as handle:
        poses = yaml.safe_load(handle)["poses"]
    result = {}
    for name, pose in poses.items():
        values = list(pose["joints"])
        if len(values) != len(joint_names):
            raise ValueError(f"pose {name}: expected {len(joint_names)} values")
        result[name] = dict(zip(joint_names, values))
    return result


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--motor-config", type=Path, default=DEFAULT_MOTOR_CONFIG)
    parser.add_argument("--gravity", type=float, default=DEFAULT_GRAVITY)
    parser.add_argument("--base-rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                        metavar=("ROLL", "PITCH", "YAW"))
    parser.add_argument("--payload", type=parse_payload, action="append", default=[],
                        help="extra point mass link:mass_kg:x,y,z (repeatable)")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--q", type=_parse_q, help="joint1=0,joint2=1.2,...")
    group.add_argument("--poses", type=Path, help="poses.yaml with a 'poses' map")
    args = parser.parse_args(argv)

    model = GravityModel.from_urdf(args.urdf, args.gravity, tuple(args.base_rpy), args.payload)
    transmissions = load_transmissions(args.motor_config)
    poses = {"q": args.q} if args.q else _load_named_poses(args.poses, model.joint_names)

    info = model.describe()
    print(f"# urdf={info['urdf']} sha256={info['urdf_sha256'][:12]} "
          f"mass={info['total_mass_kg']:.4f}kg g={model.gravity} base_rpy={list(model.base_rpy)}")
    for payload in args.payload:
        print(f"# payload={payload}")
    print("pose,joint,q_rad,tau_joint_Nm,tau_actuator_Nm")
    for pose_name, q in poses.items():
        torques = model.holding_torque(q)
        for joint in model.joint_names:
            tr = transmissions.get(joint, {"direction": 1.0, "gear_ratio": 1.0})
            tau_act = joint_to_actuator_torque(torques[joint], tr["direction"], tr["gear_ratio"])
            print(f"{pose_name},{joint},{q[joint]:.4f},{torques[joint]:+.4f},{tau_act:+.4f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
