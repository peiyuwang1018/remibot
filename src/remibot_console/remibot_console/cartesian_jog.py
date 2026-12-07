"""Joystick jog of the tool centre point in six degrees of freedom (MANUAL mode).

The joystick commands a twist of the tool: three translations in base_link (forward/back
on the left stick, left/right and up/down on the D-pad, as the operator sees the arm) and
three rotations about the tool's own axes (yaw on the left stick, pitch and roll on the
right stick). Every tick:

1. the twist moves a desired tool pose (position and orientation);
2. one damped least-squares step of closed-loop inverse kinematics moves the joint
   target towards that pose. The damping grows near singular poses (arm stretched out,
   wrist axes lined up), so the arm slows down there instead of swinging;
3. the step is scaled to the joint speed limits, joints at a limit are locked and the
   rest re-solved, and the target may not run more than max_lead ahead of the measured
   joints (as in the joint jog);
4. when the arm cannot follow (limit, singularity, lead), the desired pose is pulled
   back to where the target actually is, so nothing winds up and jumps later.

On the five-axis arm the tool has only five degrees of freedom: position is followed
first (rotation errors weigh 0.1 m/rad), so a commanded rotation that the arm cannot
make leaves the position where it is.

Pure numpy; the state manager owns timing, feedback freshness and publishing.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np

from .kinematics import Chain, axis_angle, rotation_log

LINEAR_SPEED = 0.05        # m/s at full stick (the D-pad moves at 0.6 of it, see TOOL_JOG_INPUTS)
ANGULAR_SPEED = 0.5        # rad/s at full stick
DEADZONE = 0.15
ROTATION_WEIGHT = 0.1      # m per rad: position errors count ten times more than rotation errors
DAMPING_MAX = 0.01         # weighted (m): damping of the least-squares step at a singular pose
SINGULAR_BELOW = 0.015     # smallest weighted singular value where the damping starts (about 0.03-0.05 in
                           # the working poses; on six axes 0 at J5 = 90 deg, outside its +-52.5 deg stops)
FOLLOW_POSITION = 0.005    # m: farther than this from the desired pose, the desired pose is pulled back
FOLLOW_ROTATION = 0.05     # rad
LIMIT_MARGIN = 1e-3        # rad kept from a joint limit
MAX_DT = 0.1               # s, longer gaps are treated as this
SEED_TOLERANCE = 0.2       # rad: continue from the last command when it is this close to the arm
FLOOR_Z = -0.02            # m in base_link: lowest tool height (the table is 55 mm below base_link)


def _deadzone(value: float) -> float:
    value = float(value)
    if abs(value) < DEADZONE:
        return 0.0
    return math.copysign((abs(value) - DEADZONE) / (1.0 - DEADZONE), value)


# Which input moves the tool how. Each motion: (kind, input, sign, speed fraction).
#   kind "axis" reads a stick or D-pad axis (sticks get a dead zone, the D-pad is -1/0/+1);
#   sign flips the direction; fraction scales LINEAR_SPEED or ANGULAR_SPEED.
# Change a binding here and in the handbook's _data/joystick.yml. Input names are the
# constants in kitchen_qt/joy_mapping.py.
TOOL_JOG_INPUTS = {
    "x":     ("axis", "AXIS_LEFT_UD", +1, 1.0),    # left stick up: forward (+x of base_link)
    "y":     ("axis", "AXIS_DPAD_H", +1, 0.6),     # D-pad left (+1): left (+y), 3 cm/s
    "z":     ("axis", "AXIS_DPAD_V", +1, 0.6),     # D-pad up (+1): up (+z), 3 cm/s
    "roll":  ("axis", "AXIS_RIGHT_LR", -1, 1.0),   # right stick right: clockwise seen from behind the gripper
    "pitch": ("axis", "AXIS_RIGHT_UD", -1, 1.0),   # right stick up: lift the tip (negative about the tool's y)
    "yaw":   ("axis", "AXIS_LEFT_LR", +1, 1.0),    # left stick left: turn left (about the tool's z)
}
STICK_AXES = {"AXIS_LEFT_LR", "AXIS_LEFT_UD", "AXIS_RIGHT_LR", "AXIS_RIGHT_UD"}


class CartesianJog:
    """Integrate stick deflection into joint targets that move the tool in Cartesian space.

    Layout (TOOL_JOG_INPUTS above; PS4-style names from kitchen_qt.joy_mapping):
      left stick up/down      forward / back (base_link x)
      left stick left/right   yaw left / right (about the tool's z)
      D-pad up/down           up / down (base_link z)
      D-pad left/right        left / right (base_link y)
      right stick up/down     pitch the tool's tip up / down
      right stick left/right  roll about the tool's pointing axis
      L2 / R2                 open / close the gripper (gripper_jog.py, published separately)
    """

    def __init__(self, chain: Chain, limits: Sequence[tuple], joint_speed: Sequence[float],
                 max_lead: float, floor_z: float = FLOOR_Z) -> None:
        if len(limits) != chain.size or len(joint_speed) != chain.size:
            raise ValueError("one limit and one speed per joint")
        self.chain = chain
        self.limits = [(float(lo), float(hi)) for lo, hi in limits]
        self.joint_speed = np.array([float(v) for v in joint_speed])
        self.max_lead = float(max_lead)
        self.floor_z = float(floor_z)
        self.weights = np.array([1.0, 1.0, 1.0] + [ROTATION_WEIGHT] * 3)
        self.status = ""               # why the last step was held back, for the log
        self.reset()

    def reset(self) -> None:
        self.target: Optional[np.ndarray] = None
        self.desired: Optional[tuple] = None   # (position, rotation)
        self.last_step_at: Optional[float] = None

    # --- input ------------------------------------------------------------------

    def twist(self, axes: Sequence[float], buttons: Sequence[int] = ()) -> np.ndarray:
        """(vx, vy, vz) in base_link, m/s, then (wx, wy, wz) about the tool axes, rad/s."""
        from kitchen_qt import joy_mapping

        def value(name: str) -> float:
            index = getattr(joy_mapping, name)
            if index >= len(axes):
                return 0.0
            raw = float(axes[index])
            return _deadzone(raw) if name in STICK_AXES else float(round(raw))

        def motion(key: str) -> float:
            _kind, name, sign, fraction = TOOL_JOG_INPUTS[key]
            return sign * fraction * value(name)

        linear = np.array([motion("x"), motion("y"), motion("z")]) * LINEAR_SPEED
        angular = np.array([motion("roll"), motion("pitch"), motion("yaw")]) * ANGULAR_SPEED
        return np.concatenate([linear, angular])

    # --- solver -----------------------------------------------------------------

    def _solve(self, jac: np.ndarray, error: np.ndarray, free: np.ndarray) -> np.ndarray:
        """Damped least-squares joint step for the weighted pose error, free joints only."""
        step = np.zeros(self.chain.size)
        if not free.any():
            return step
        a = (self.weights[:, None] * jac)[:, free]
        u, s, vt = np.linalg.svd(a, full_matrices=False)
        smallest = s[-1] if len(s) else 0.0
        damping2 = 0.0
        if smallest < SINGULAR_BELOW:
            damping2 = (1.0 - (smallest / SINGULAR_BELOW) ** 2) * DAMPING_MAX ** 2
            self.status = "near a singular pose: slowed down"
        gain = s / (s ** 2 + damping2)
        step[free] = vt.T @ (gain * (u.T @ (self.weights * error)))
        return step

    def step(
        self,
        axes: Sequence[float],
        measured: Sequence[float],
        now: float,
        last_command: Optional[Sequence[float]] = None,
        buttons: Sequence[int] = (),
    ) -> Optional[tuple]:
        """Next joint target, or None while the sticks are centred."""
        twist = self.twist(axes, buttons)
        if not twist.any():
            self.reset()
            return None
        self.status = ""
        measured = np.array([float(v) for v in measured])
        if self.target is None:
            seed = measured
            if last_command is not None and len(last_command) == len(measured) and np.all(
                    np.abs(np.asarray(last_command, dtype=float) - measured) <= SEED_TOLERANCE):
                seed = np.array([float(v) for v in last_command])
            self.target = seed.copy()
            self.desired = self.chain.forward(self.target)
            self.last_step_at = float(now)
        dt = min(MAX_DT, max(0.0, float(now) - float(self.last_step_at)))
        self.last_step_at = float(now)
        if dt <= 0.0:
            return tuple(self.target)

        # 1. Move the desired pose.
        position, rotation = self.desired
        new_position = position + twist[:3] * dt
        if twist[2] < 0.0 and new_position[2] < self.floor_z:
            new_position[2] = max(self.floor_z, min(position[2], new_position[2]))
            self.status = "tool at the lowest height"
        angular_base = rotation @ twist[3:]
        speed = float(np.linalg.norm(angular_base))
        new_rotation = rotation if speed == 0.0 else axis_angle(angular_base / speed, speed * dt) @ rotation
        self.desired = (new_position, new_rotation)

        # 2. One damped least-squares step towards it, joints at a limit locked.
        jac, p, r = self.chain.jacobian(self.target)
        error = np.concatenate([new_position - p, rotation_log(new_rotation @ r.T)])
        free = np.ones(self.chain.size, dtype=bool)
        for _ in range(self.chain.size):
            step = self._solve(jac, error, free)
            # 3. Joint speed limits: scale the whole step, keeping its direction.
            ratio = float(np.max(np.abs(step) / (self.joint_speed * dt)))
            if ratio > 1.0:
                step /= ratio
                self.status = self.status or "joint speed limit"
            candidate = self.target + step
            blocked = [k for k, (lo, hi) in enumerate(self.limits)
                       if free[k] and ((candidate[k] > hi - LIMIT_MARGIN and step[k] > 0)
                                       or (candidate[k] < lo + LIMIT_MARGIN and step[k] < 0))]
            if not blocked:
                break
            free[blocked] = False
            self.status = "joint limit: " + ", ".join(self.chain.joint_names[k] for k in blocked)
        else:
            step = np.zeros(self.chain.size)
        target = self.target + step
        for k, (lo, hi) in enumerate(self.limits):
            target[k] = min(max(target[k], lo), hi)
            # Lead, as in the joint jog: never further than max_lead ahead of the measured
            # joint in the direction of motion (a target already further stays put).
            previous = self.target[k]
            if step[k] > 0.0:
                target[k] = min(target[k], max(previous, measured[k] + self.max_lead))
            elif step[k] < 0.0:
                target[k] = max(target[k], min(previous, measured[k] - self.max_lead))
        if not np.allclose(target, self.target + step):
            self.status = self.status or "waiting for the arm to follow"
        self.target = target

        # 4. Anti wind-up: keep the desired pose near what the target reaches.
        p_new, r_new = self.chain.forward(self.target)
        if (np.linalg.norm(self.desired[0] - p_new) > FOLLOW_POSITION
                or np.linalg.norm(rotation_log(self.desired[1] @ r_new.T)) > FOLLOW_ROTATION):
            self.desired = (p_new, r_new)
        return tuple(float(v) for v in self.target)
