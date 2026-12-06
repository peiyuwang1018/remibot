"""Forward kinematics and the geometric Jacobian of a serial URDF chain (numpy only).

Used by the Cartesian jog (cartesian_jog.py). The chain runs from the URDF root to a tip
link (link5 on the five-axis arm, tcp on the six-axis arm); every revolute joint on the
way is a variable, in the order of the arm's joint names, and fixed joints only move
frames. Angles in rad, lengths in m, everything expressed in base_link.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis rpy: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])


def rotation_log(rotation: np.ndarray) -> np.ndarray:
    """Rotation vector (axis * angle) of a rotation matrix."""
    cos = max(-1.0, min(1.0, (float(np.trace(rotation)) - 1.0) / 2.0))
    angle = math.acos(cos)
    vee = np.array([rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                    rotation[1, 0] - rotation[0, 1]])
    if angle < 1e-9:
        return 0.5 * vee
    if math.pi - angle < 1e-6:
        # Near 180 deg: the axis is the column of R + I with the largest norm.
        m = rotation + np.eye(3)
        axis = m[:, int(np.argmax(np.linalg.norm(m, axis=0)))]
        return axis / np.linalg.norm(axis) * angle
    return vee * (angle / (2.0 * math.sin(angle)))


@dataclass(frozen=True)
class _Step:
    origin_xyz: np.ndarray
    origin_rot: np.ndarray
    axis: np.ndarray | None          # unit axis of a revolute joint, None for fixed
    index: int                       # position in the joint vector, -1 for fixed


class Chain:
    """base_link -> tip link of a URDF, with the listed revolute joints as variables."""

    def __init__(self, steps: Sequence[_Step], joint_names: Sequence[str], tip: str):
        self.steps = list(steps)
        self.joint_names = tuple(joint_names)
        self.tip = tip

    @classmethod
    def from_urdf(cls, urdf: Path | str, joint_names: Sequence[str], tip: str) -> "Chain":
        root = ET.parse(str(urdf)).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        path = []
        link = tip
        while link in by_child:
            joint = by_child[link]
            path.append(joint)
            link = joint.find("parent").get("link")
        if not path:
            raise ValueError(f"{urdf}: no joints lead to {tip}")
        path.reverse()
        names = list(joint_names)
        steps, seen = [], []
        for joint in path:
            origin = joint.find("origin")
            xyz = np.array([float(v) for v in (origin.get("xyz") if origin is not None else "0 0 0").split()])
            rpy = [float(v) for v in (origin.get("rpy") if origin is not None and origin.get("rpy") else "0 0 0").split()]
            kind = joint.get("type")
            if kind in ("revolute", "continuous"):
                name = joint.get("name")
                if name not in names:
                    raise ValueError(f"{urdf}: joint {name} on the way to {tip} is not in {names}")
                axis_el = joint.find("axis")
                axis = np.array([float(v) for v in (axis_el.get("xyz") if axis_el is not None else "1 0 0").split()])
                steps.append(_Step(xyz, rpy_matrix(*rpy), axis / np.linalg.norm(axis), names.index(name)))
                seen.append(name)
            elif kind == "fixed":
                steps.append(_Step(xyz, rpy_matrix(*rpy), None, -1))
            else:
                raise ValueError(f"{urdf}: joint {joint.get('name')} of type {kind} on the way to {tip}")
        if sorted(seen) != sorted(names):
            raise ValueError(f"{urdf}: the chain to {tip} moves {seen}, expected {names}")
        return cls(steps, names, tip)

    @property
    def size(self) -> int:
        return len(self.joint_names)

    def forward(self, q: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
        """(position (3,), rotation (3, 3)) of the tip in base_link."""
        p, r = np.zeros(3), np.eye(3)
        for step in self.steps:
            p = p + r @ step.origin_xyz
            r = r @ step.origin_rot
            if step.axis is not None:
                r = r @ axis_angle(step.axis, float(q[step.index]))
        return p, r

    def jacobian(self, q: Sequence[float]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(J (6, n), tip position, tip rotation). Rows: linear then angular velocity in base_link."""
        p, r = np.zeros(3), np.eye(3)
        axes, origins = {}, {}
        for step in self.steps:
            p = p + r @ step.origin_xyz
            r = r @ step.origin_rot
            if step.axis is not None:
                axes[step.index] = r @ step.axis
                origins[step.index] = p.copy()
                r = r @ axis_angle(step.axis, float(q[step.index]))
        jac = np.zeros((6, self.size))
        for k, z in axes.items():
            jac[:3, k] = np.cross(z, p - origins[k])
            jac[3:, k] = z
        return jac, p, r
