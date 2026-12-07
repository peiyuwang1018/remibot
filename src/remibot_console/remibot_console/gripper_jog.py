"""Gripper opening and closing on the L2/R2 triggers during the tool jog (MANUAL mode).

The gripper is the prismatic joint finger_left (finger_right mimics it). Holding a
trigger moves its target at up to GRIPPER_SPEED, proportional to how far the trigger is
pressed; the target stays inside the joint's URDF limits. The state manager publishes the
target on /arm/gripper_target (std_msgs/Float64, metres). In the mock profile
scripts/mock_drives.py forwards it to MoveIt's gripper_controller; on the arm nothing
drives the gripper yet.

Pure Python; the state manager owns timing and publishing.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional, Sequence

GRIPPER_JOINT = "finger_left"
GRIPPER_SPEED = 0.02      # m/s of finger_left at a fully pressed trigger (40 mm stroke in 2 s)
MAX_DT = 0.1              # s, longer gaps are treated as this
# Which trigger does what. Names are the constants in kitchen_qt/joy_mapping.py; change a
# binding here and in the handbook's _data/joystick.yml.
GRIPPER_INPUTS = {
    "open": ("AXIS_L2", "BTN_L2"),
    "close": ("AXIS_R2", "BTN_R2"),
}


def joint_limits(urdf: str | Path, joint: str = GRIPPER_JOINT) -> Optional[tuple[float, float]]:
    """(lower, upper) of a joint in the URDF, or None if the URDF has no such joint."""
    root = ET.parse(str(urdf)).getroot()
    for element in root.iter("joint"):
        if element.get("name") == joint:
            limit = element.find("limit")
            if limit is None:
                return None
            return float(limit.get("lower", 0.0)), float(limit.get("upper", 0.0))
    return None


class GripperJog:
    """Integrate trigger depth into a finger_left target. Larger values open the gripper."""

    def __init__(self, lower: float, upper: float, speed: float = GRIPPER_SPEED) -> None:
        if not lower < upper:
            raise ValueError("lower must be below upper")
        self.lower = float(lower)
        self.upper = float(upper)
        self.speed = float(speed)
        self.target: Optional[float] = None
        self.last_step_at: Optional[float] = None
        self._seen_at_rest: dict[str, bool] = {}

    def reset(self) -> None:
        """End a press; the target is kept so the gripper holds its opening."""
        self.last_step_at = None

    def _trigger(self, axes: Sequence[float], buttons: Sequence[int], names: tuple) -> float:
        """Trigger depth 0..1 from its axis; its button (if the controller reports one)
        counts as fully pressed, which also covers a trigger whose axis was never at rest."""
        from kitchen_qt import joy_mapping

        name, button_name = names
        button = getattr(joy_mapping, button_name, None)
        if button is not None and button < len(buttons) and buttons[button]:
            return 1.0
        index = getattr(joy_mapping, name)
        if index >= len(axes):
            return 0.0
        value = float(axes[index])
        # joy_node reports 0.0 for a trigger until it is first touched; only trust the
        # trigger after it has been seen at its +1.0 rest position (as in the joint jog).
        if value > 0.9:
            self._seen_at_rest[name] = True
        if not self._seen_at_rest.get(name):
            return 0.0
        depth = max(0.0, min(1.0, (1.0 - value) / 2.0))
        return 0.0 if depth < 0.1 else depth

    def velocity(self, axes: Sequence[float], buttons: Sequence[int] = ()) -> float:
        """m/s of finger_left, positive opens."""
        return (self._trigger(axes, buttons, GRIPPER_INPUTS["open"])
                - self._trigger(axes, buttons, GRIPPER_INPUTS["close"])) * self.speed

    def step(self, axes: Sequence[float], now: float,
             measured: Optional[float] = None, buttons: Sequence[int] = ()) -> Optional[float]:
        """Next finger_left target, or None while neither trigger is pressed."""
        velocity = self.velocity(axes, buttons)
        if velocity == 0.0:
            self.reset()
            return None
        if self.last_step_at is None:
            # A new press starts from the measured opening (something else may have
            # moved the fingers), else from the last target, else fully open.
            if measured is not None:
                self.target = max(self.lower, min(self.upper, float(measured)))
            elif self.target is None:
                self.target = self.upper
            self.last_step_at = float(now)
            return self.target
        dt = min(MAX_DT, max(0.0, float(now) - self.last_step_at))
        self.last_step_at = float(now)
        self.target = max(self.lower, min(self.upper, self.target + velocity * dt))
        return self.target

    def opening(self, value: Optional[float] = None) -> Optional[float]:
        """0 closed .. 1 open, for display."""
        value = self.target if value is None else value
        if value is None:
            return None
        return (value - self.lower) / (self.upper - self.lower)
