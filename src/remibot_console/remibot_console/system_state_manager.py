"""Authoritative demo state machine and ROS 2 hardware orchestration node.

The five-axis baseline has no lift column.  Layer 2 is therefore:

    BOOT -> WAITING_MANUAL_INIT -> CALIBRATING -> STOWED <-> READY

STOWED means the arm is at the URDF home pose with Layer 3 disabled.  READY
enables the Layer 3 demo states.  Leaving READY routes through
MOVING_TO_HOME so the arm is back at home before Layer 3 is disabled.

ESTOP recovery depends on whether the drive calibration survived:

* drives kept answering (planning failure, joystick ESTOP, ...): resetting
  ESTOP plans the arm back home through MOVING_TO_HOME -> STOWED;
* drive feedback was lost (power cut, CAN dropout, drive reboot): the encoder
  zero is gone, so reset returns to BOOT -> WAITING_MANUAL_INIT and the
  operator aligns the arm to the home markers; CALIBRATING then disables,
  re-zeroes, holds and re-enables the drives before STOWED.

Teaching (drag by hand, scripts/teach_controller.py) branches off STOWED:

    STOWED -> TEACH_ENTERING -> TEACHING -> TEACH_EXITING -> STOWED

The teach controller switches the drives to IMPEDANCE and back to POSITION_PID
only at home (a drive mode change resets the target to 0 = home). ESTOP while
teaching holds the arm with a stiff spring; reset then exits teaching to STOWED.
Recordings are replayed from READY/PREP_POSE (layer 3 REPLAYING).

In MANUAL mode the sticks jog the joints directly through /arm/joint_targets
while the arm rests in a stable Layer 3 pose.
"""

from __future__ import annotations

import json
import math
import subprocess
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

import yaml

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration as DurationMsg

from remibot_console import teach_recording
from remibot_console.arm import ARM
from remibot_console.cartesian_jog import CartesianJog
from remibot_console.gripper_jog import GRIPPER_JOINT, GripperJog, joint_limits
from remibot_console.kinematics import Chain


LAYER2_STABLE_STATES = {"WAITING_MANUAL_INIT", "STOWED", "READY", "TEACHING"}
LAYER2_TRANSITIONAL_STATES = {"CALIBRATING", "MOVING_TO_HOME", "TEACH_ENTERING", "TEACH_EXITING"}
LAYER3_STABLE_STATES = {"IDLE", "PREP_POSE", "OVER_POT"}
MODE_TOGGLE_LAYER2_STATES = {"STOWED", "READY"}
MODE_TOGGLE_READY_LAYER3_STATES = {
    "IDLE",
    "PREP_POSE",
    "OVER_POT",
    "HOLDING_TOOL",
}
REQUIRED_POSE_KEYS = ("home", "prep", "over_pot")
UNSUPPORTED_DEMO_STATES = {
    "HOLDING_TOOL",
    "APPROACHING_TOOL_1",
    "APPROACHING_TOOL_2",
    "APPROACHING_TOOL_3",
    "DOCKING",
    "UNDOCKING",
}


@dataclass(frozen=True)
class Effect:
    """Side effect requested by the pure state machine core."""

    name: str
    data: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class TransitionResult:
    accepted: bool
    reason: str
    effects: tuple[Effect, ...] = ()


@dataclass(frozen=True)
class PoseConfiguration:
    poses: Mapping[str, tuple[float, ...]]
    descriptions: Mapping[str, str]


class PoseConfigurationError(ValueError):
    """Raised when the hardware pose file is absent or unsafe."""


def _joint_vector(value: Any, key: str) -> tuple[float, ...]:
    if not isinstance(value, list) or len(value) != ARM.size:
        raise PoseConfigurationError(f"poses.{key}.joints must contain exactly {ARM.size} values")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise PoseConfigurationError(f"poses.{key}.joints must contain only numeric values")
    joints = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in joints):
        raise PoseConfigurationError(f"poses.{key}.joints must be finite")
    return joints


def load_pose_configuration(path: str | Path) -> PoseConfiguration:
    """Load and validate the named arm poses in poses.yaml."""

    pose_path = Path(path).expanduser()
    if not pose_path.is_file():
        raise PoseConfigurationError(f"pose configuration not found: {pose_path}")
    try:
        document = yaml.safe_load(pose_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise PoseConfigurationError(f"cannot read pose configuration: {exc}") from exc
    if not isinstance(document, dict):
        raise PoseConfigurationError("pose configuration root must be a mapping")

    pose_nodes = document.get("poses")
    if not isinstance(pose_nodes, dict):
        raise PoseConfigurationError("pose configuration requires a poses mapping")

    poses: dict[str, tuple[float, ...]] = {}
    descriptions: dict[str, str] = {}
    for key in REQUIRED_POSE_KEYS:
        node = pose_nodes.get(key)
        if not isinstance(node, dict):
            raise PoseConfigurationError(f"poses.{key} must be a mapping")
        poses[key] = _joint_vector(node.get("joints"), key)
        description = node.get("description")
        if not isinstance(description, str) or not description.strip():
            raise PoseConfigurationError(f"poses.{key}.description must be a non-empty string")
        descriptions[key] = description.strip()
    return PoseConfiguration(poses=poses, descriptions=descriptions)


# Layer 2 states in which Shut Down stops the stack at once (nothing left mid-task).
SHUTDOWN_ANYTIME = frozenset({"BOOT", "WAITING_MANUAL_INIT", "EMERGENCY_STOP"})


class DemoStateMachine:
    """Pure, table-driven Layer 2/Layer 3 state machine."""

    # The table defines which user requests are legal. Completion callbacks
    # below advance transitional states only after the hardware reports done.
    LAYER2_REQUEST_TABLE: Mapping[tuple[str, str], str] = {
        ("WAITING_MANUAL_INIT", "CALIBRATING"): "CALIBRATE",
        ("STOWED", "READY"): "ENTER_WORKING",
        ("READY", "STOWED"): "STOW",
        ("STOWED", "TEACHING"): "START_TEACH",
        ("TEACHING", "STOWED"): "STOP_TEACH",
    }
    LAYER3_REQUEST_TABLE: Mapping[tuple[str, str], tuple[str, str]] = {
        ("IDLE", "PREP_POSE"): ("MOVE_POSE", "prep"),
        ("PREP_POSE", "IDLE"): ("MOVE_POSE", "home"),
        ("PREP_POSE", "OVER_POT"): ("MOVE_POSE", "over_pot"),
        ("OVER_POT", "PREP_POSE"): ("MOVE_POSE", "prep"),
        ("OVER_POT", "IDLE"): ("MOVE_POSE", "home"),
    }
    # After a MANUAL jog the arm is no longer at the pose its Layer 3 state names;
    # requesting that same state moves it back there.
    LAYER3_POSE_KEYS: Mapping[str, str] = {"IDLE": "home", "PREP_POSE": "prep", "OVER_POT": "over_pot"}

    def __init__(self) -> None:
        self.layer2_state = "BOOT"
        self.layer3_state: Optional[str] = None
        self.current_tool = 0
        self.mode = "AUTO"
        self.next_action = ""
        self.estop_reason = ""
        self._motors_ready_once = False
        self._pending_layer3_source: Optional[str] = None
        self._pending_layer3_target: Optional[str] = None
        # True once the MANUAL jog moved the arm away from the pose layer3_state names;
        # cleared when a pose move arrives or Layer 2 leaves READY.
        self.off_pose = False
        self._stir_stop_requested = False
        self._stir_direction = "CW"
        self._stow_after_stir = False
        # True once a calibration completed and no drive feedback was lost since.
        self.calibration_valid = False
        # True after drive feedback loss: the drives rebooted or dropped off the
        # bus, so CALIBRATING must re-zero and re-enable them.
        self.drive_reinit_required = False
        # True from the start of teaching until the teach controller reports the
        # drives back in POSITION_PID at home (or a fault).
        self.teach_active = False
        self.teach_recording = False
        # Shut Down from READY first stows; the stack stops once home is reached.
        self._shutdown_after_stow = False
        self.shutting_down = False

    def snapshot(self) -> dict[str, Any]:
        return {
            "layer2_state": self.layer2_state,
            "layer3_state": self.layer3_state,
            "current_tool": self.current_tool,
            "mode": self.mode,
            "next_action": self.next_action,
            "estop_latched": self.layer2_state == "EMERGENCY_STOP",
            "estop_reason": self.estop_reason,
            "calibration_valid": self.calibration_valid,
            "drive_reinit_required": self.drive_reinit_required,
            "teach_active": self.teach_active,
            "teach_recording": self.teach_recording,
            "shutting_down": self.shutting_down,
            "off_pose": self.off_pose,
            "limited_demo": True,
        }

    def _accept(self, reason: str, *effects: Effect) -> TransitionResult:
        return TransitionResult(True, reason, tuple(effects))

    def _reject(self, reason: str) -> TransitionResult:
        return TransitionResult(False, reason)

    def _set_layer2(self, state: str) -> None:
        self.layer2_state = state
        self.off_pose = False
        if state == "READY":
            if self.layer3_state not in LAYER3_STABLE_STATES | {"STIRRING"}:
                self.layer3_state = "IDLE"
        else:
            self.layer3_state = None
            self._pending_layer3_source = None
            self._pending_layer3_target = None
            self._stir_stop_requested = False

    def on_motors_ready(self, ready: bool) -> TransitionResult:
        if ready:
            self._motors_ready_once = True
            if self.layer2_state == "BOOT":
                self._set_layer2("WAITING_MANUAL_INIT")
                return self._accept("motors ready; waiting for manual initialization")
            return self._reject("motors-ready update does not change the current state")
        if self._motors_ready_once and self.layer2_state not in {"BOOT", "EMERGENCY_STOP"}:
            return self.request_estop("motors_ready became false")
        return self._reject("motors are not ready")

    def request_transition(
        self,
        target: str,
        *,
        stir_direction: str = "CW",
        name: str = "",
    ) -> TransitionResult:
        target = str(target).strip().upper()
        if target == "EMERGENCY_STOP":
            return self.request_estop("transition request")
        if target == "RESET_ESTOP":
            return self.reset_estop()
        if target == "TOGGLE_MODE":
            return self.toggle_mode()
        if target in {"TEACH_RECORD_START", "TEACH_RECORD_STOP"}:
            if self.layer2_state != "TEACHING":
                return self._reject("recording is available only while TEACHING")
            start = target == "TEACH_RECORD_START"
            return self._accept(
                "recording requested" if start else "recording stop requested",
                Effect("TEACH_RECORD", {"start": start}),
            )
        if self.shutting_down:
            return self._reject("the stack is shutting down")
        if target == "REPLAYING":
            return self._request_replay(name)
        if target == "SHUTDOWN":
            return self._request_shutdown()
        if target in UNSUPPORTED_DEMO_STATES or target.startswith("APPROACHING_TOOL_"):
            return self._reject(f"{target} is not available in the limited demo (tool is fixed to NONE)")
        if self.layer2_state == "EMERGENCY_STOP":
            return self._reject("reset ESTOP before requesting another transition")

        if self.layer2_state == "READY" and target == "STOWED":
            if self._pending_layer3_target is not None:
                return self._reject("finish the active Layer 3 pose motion before stowing")
            if self.layer3_state == "STIRRING":
                self._stir_stop_requested = True
                self._stow_after_stir = True
                return self._accept(
                    "stow queued; current stirring rotation remains atomic"
                )

        layer2_action = self.LAYER2_REQUEST_TABLE.get((self.layer2_state, target))
        if layer2_action is not None:
            return self._start_layer2_action(layer2_action)

        if self.layer2_state != "READY":
            return self._reject(
                f"transition {self.layer2_state} -> {target} is not in the Layer 2 transition table"
            )
        if self._pending_layer3_target is not None:
            return self._reject(
                f"arm is still moving toward {self._pending_layer3_target}"
            )

        if self.layer3_state == "STIRRING" and target == "OVER_POT":
            self._stir_stop_requested = True
            return self._accept("stir stop queued; current rotation remains atomic")

        layer3_action = self.LAYER3_REQUEST_TABLE.get((self.layer3_state or "", target))
        if layer3_action is None and self.off_pose and target == self.layer3_state:
            layer3_action = ("MOVE_POSE", self.LAYER3_POSE_KEYS[target])
        if layer3_action is not None:
            action, pose_key = layer3_action
            if action == "MOVE_POSE":
                if target == "OVER_POT" and self.mode != "AUTO":
                    return self._reject("OVER_POT transition requires AUTO operation mode")
                self._pending_layer3_source = self.layer3_state
                self._pending_layer3_target = target
                return self._accept(
                    f"moving {self.layer3_state} -> {target}",
                    Effect("MOVE_JOINT_POSE", {"pose": pose_key}),
                )

        if self.layer3_state == "OVER_POT" and target == "STIRRING":
            if self.mode != "AUTO":
                return self._reject("stirring requires AUTO operation mode")
            if self.off_pose:
                return self._reject("the arm was jogged away from OVER_POT; move back to OVER_POT first")
            if self.current_tool not in {0, 1}:
                return self._reject("stirring requires no tool or the spoon")
            direction = stir_direction.strip().upper()
            if direction not in {"CW", "CCW"}:
                return self._reject("stir direction must be CW or CCW")
            self.layer3_state = "STIRRING"
            self._stir_direction = direction
            self._stir_stop_requested = False
            self._stow_after_stir = False
            return self._accept(
                f"started atomic {direction} stirring rotations",
                Effect("START_STIR_ROTATION", {"direction": direction}),
            )

        return self._reject(
            f"transition {self.layer3_state} -> {target} is not in the limited Layer 3 table"
        )

    def _request_shutdown(self) -> TransitionResult:
        """Stop the whole stack, only with the arm at home, on its way there, or
        with nothing left to control.

        STOWED: stop now. READY at IDLE or PREP_POSE: stow first (MoveIt to
        home), then stop. BOOT and WAITING_MANUAL_INIT: the drives are not under
        control yet, stop now. EMERGENCY_STOP: stop now; the console asks the
        operator to support the arm first, since the drives are released when
        the stack stops. Anything else (teaching, stirring, a pose motion in
        progress) is refused so the arm is never left mid-task.
        """
        if self.layer2_state in SHUTDOWN_ANYTIME:
            self.shutting_down = True
            self.next_action = "SHUTDOWN"
            why = ("ESTOP: stopping the stack; the drives are released"
                   if self.layer2_state == "EMERGENCY_STOP" else "drives not initialised; stopping the stack")
            return self._accept(why, Effect("SHUTDOWN"))
        if self.layer2_state == "STOWED":
            self.shutting_down = True
            self.next_action = "SHUTDOWN"
            return self._accept("arm at home; stopping the stack", Effect("SHUTDOWN"))
        if self.layer2_state == "READY":
            if self._pending_layer3_target is not None:
                return self._reject(f"arm is still moving toward {self._pending_layer3_target}")
            if self.layer3_state not in {"IDLE", "PREP_POSE"}:
                return self._reject("shut down from STOWED, or from READY at IDLE or PREP_POSE")
            self._shutdown_after_stow = True
            result = self._start_layer2_action("STOW")
            self.next_action = "TO_STOWED_THEN_SHUTDOWN"
            return self._accept("shutting down: stowing first, then stopping the stack", *result.effects)
        return self._reject("shut down from STOWED, MANUAL INIT or ESTOP, or from READY at IDLE or PREP_POSE")

    def _request_replay(self, name: str) -> TransitionResult:
        if self.layer2_state != "READY":
            return self._reject("replay requires READY")
        if self._pending_layer3_target is not None:
            return self._reject(f"arm is still moving toward {self._pending_layer3_target}")
        if self.layer3_state != "PREP_POSE":
            return self._reject("replay starts from PREP_POSE")
        if self.off_pose:
            return self._reject("the arm was jogged away from PREP_POSE; move back to PREP_POSE first")
        if self.mode != "AUTO":
            return self._reject("replay requires AUTO operation mode")
        self._pending_layer3_source = "PREP_POSE"
        self._pending_layer3_target = "PREP_POSE"
        self.layer3_state = "REPLAYING"
        label = name.strip() or "latest"
        return self._accept(f"replaying {label}", Effect("REPLAY", {"name": name.strip()}))

    def on_replay_complete(self, success: bool, detail: str = "") -> TransitionResult:
        if self.layer3_state != "REPLAYING":
            return self._reject("replay completion ignored outside REPLAYING")
        self._pending_layer3_source = None
        self._pending_layer3_target = None
        if not success:
            return self.request_estop(f"replay failed: {detail}" if detail else "replay failed")
        self.layer3_state = "PREP_POSE"
        return self._accept("replay finished; back at PREP_POSE")

    def on_replay_refused(self, detail: str) -> TransitionResult:
        """The recording could not be replayed before any motion started."""
        if self.layer3_state != "REPLAYING":
            return self._reject("replay refusal ignored outside REPLAYING")
        self._pending_layer3_source = None
        self._pending_layer3_target = None
        self.layer3_state = "PREP_POSE"
        return self._accept(f"replay not started: {detail}")

    def on_teach_event(self, event: str, detail: str = "") -> TransitionResult:
        """Completion reports from the teach controller (/remibot/teach/status)."""
        if event == "recorded":
            return self._accept(detail or "teaching recording saved")
        if event == "entered":
            if self.layer2_state != "TEACH_ENTERING":
                return self._reject("teach entry report ignored outside TEACH_ENTERING")
            self._set_layer2("TEACHING")
            return self._accept("teaching: drag the arm by hand")
        if event == "exited":
            was_active = self.teach_active
            self.teach_active = False
            self.teach_recording = False
            if self.layer2_state in {"TEACH_ENTERING", "TEACHING", "TEACH_EXITING"}:
                self.next_action = ""
                self._set_layer2("STOWED")
                return self._accept(
                    f"teaching ended at home; entered STOWED{': ' + detail if detail else ''}"
                )
            if was_active:
                return self._accept("teach controller back in POSITION_PID at home")
            return self._reject("teach exit report ignored")
        if event == "fault":
            # Drives disabled or feedback lost: their zero cannot be trusted.
            self.teach_active = False
            self.teach_recording = False
            self.calibration_valid = False
            self.drive_reinit_required = True
            if self.layer2_state == "EMERGENCY_STOP":
                return self._accept(f"teach controller fault while ESTOP is latched: {detail}")
            return self.request_estop(f"teaching fault: {detail}")
        if event == "fault_hold":
            self.teach_recording = False
            if self.layer2_state == "EMERGENCY_STOP":
                return self._accept(f"teach controller holding: {detail}")
            return self.request_estop(f"teaching halted: {detail}")
        return self._reject(f"unknown teach event {event!r}")

    def on_teach_refused(self, detail: str) -> TransitionResult:
        """The teach controller refused to start; nothing moved."""
        if self.layer2_state != "TEACH_ENTERING":
            return self._reject("teach refusal ignored outside TEACH_ENTERING")
        self.teach_active = False
        self._set_layer2("STOWED")
        return self._accept(f"teaching not started: {detail}")

    def on_teach_recording(self, recording: bool) -> None:
        self.teach_recording = bool(recording) and self.teach_active

    def _start_layer2_action(self, action: str) -> TransitionResult:
        if action == "START_TEACH":
            if self.mode != "AUTO":
                return self._reject("teaching starts in AUTO operation mode")
            self.teach_active = True
            self.next_action = "TO_TEACHING"
            self._set_layer2("TEACH_ENTERING")
            return self._accept(
                "entering teaching: switching to IMPEDANCE at home, then moving to prep",
                Effect("TEACH_ENTER"),
            )
        if action == "STOP_TEACH":
            self.next_action = "TO_STOWED"
            self._set_layer2("TEACH_EXITING")
            return self._accept(
                "leaving teaching: returning home and switching back to POSITION_PID",
                Effect("TEACH_EXIT"),
            )
        if action == "CALIBRATE":
            self._set_layer2("CALIBRATING")
            if self.drive_reinit_required:
                return self._accept(
                    "calibration started: re-zeroing and re-enabling the drives at home",
                    Effect("START_CALIBRATION", {"reinit": True}),
                )
            return self._accept(
                "calibration started", Effect("START_CALIBRATION", {"reinit": False})
            )
        if action == "ENTER_WORKING":
            # STOWED is only entered with the arm at home (manual init at the
            # URDF zero pose, or a completed MOVING_TO_HOME), so no motion.
            self.next_action = ""
            self._set_layer2("READY")
            return self._accept("arm is at home; entering READY")
        if action == "STOW":
            self.next_action = "TO_STOWED"
            self._set_layer2("MOVING_TO_HOME")
            return self._accept(
                "stowing: moving arm home",
                Effect("MOVE_JOINT_POSE", {"pose": "home"}),
            )
        return self._reject(f"unimplemented Layer 2 action: {action}")

    def on_calibration_complete(self, success: bool, detail: str = "") -> TransitionResult:
        if self.layer2_state != "CALIBRATING":
            return self._reject("calibration completion ignored outside CALIBRATING")
        if not success:
            reason = "encoder calibration failed"
            return self.request_estop(f"{reason}: {detail}" if detail else reason)
        self.calibration_valid = True
        self.drive_reinit_required = False
        self.next_action = ""
        self._set_layer2("STOWED")
        return self._accept("encoders zeroed at home; entered STOWED")

    def on_arm_motion_complete(self, success: bool) -> TransitionResult:
        if self._pending_layer3_target is not None:
            source = self._pending_layer3_source
            target = self._pending_layer3_target
            self._pending_layer3_source = None
            self._pending_layer3_target = None
            if not success:
                return self.request_estop(f"MoveIt failed during {source} -> {target}")
            self.layer3_state = target
            self.off_pose = False
            return self._accept(f"arrived at {target}")

        if self.layer2_state == "MOVING_TO_HOME":
            if not success:
                return self.request_estop("MoveIt failed while moving home to stow")
            self.next_action = ""
            self._set_layer2("STOWED")
            if self._shutdown_after_stow:
                self._shutdown_after_stow = False
                self.shutting_down = True
                self.next_action = "SHUTDOWN"
                return self._accept("home reached; stopping the stack", Effect("SHUTDOWN"))
            return self._accept("home reached; entered STOWED")

        return self._reject("arm completion ignored because no arm transition is active")

    def on_stir_rotation_complete(self, success: bool) -> TransitionResult:
        if self.layer2_state != "READY" or self.layer3_state != "STIRRING":
            return self._reject("stir completion ignored outside STIRRING")
        if not success:
            return self.request_estop("stirring trajectory failed")
        stop_result = self.complete_stir_boundary_if_stop_requested()
        if stop_result is not None:
            return stop_result
        return self._accept(
            "rotation completed; starting the next atomic rotation",
            Effect("START_STIR_ROTATION", {"direction": self._stir_direction}),
        )

    def complete_stir_boundary_if_stop_requested(
        self,
    ) -> Optional[TransitionResult]:
        """Consume a stop/stow request while no stirring rotation is active."""
        if (
            self.layer2_state != "READY"
            or self.layer3_state != "STIRRING"
            or not self._stir_stop_requested
        ):
            return None
        self._stir_stop_requested = False
        if self._stow_after_stir:
            self._stow_after_stir = False
            return self._start_layer2_action("STOW")
        self.layer3_state = "OVER_POT"
        return self._accept("stirring stopped at completed rotation boundary")

    def on_drive_feedback_lost(self, detail: str) -> TransitionResult:
        """Drives stopped answering: their encoder zero can no longer be trusted."""
        if self.layer2_state == "BOOT":
            return self._reject("drive feedback loss ignored during BOOT")
        self.calibration_valid = False
        self.drive_reinit_required = True
        if self.layer2_state == "EMERGENCY_STOP":
            return self._accept(
                f"drive feedback lost while ESTOP is latched ({detail}); "
                "reset will require re-initialisation at the home markers"
            )
        if self.layer2_state == "WAITING_MANUAL_INIT":
            return self._accept(
                f"drive feedback lost ({detail}); CALIBRATING will re-initialise the drives"
            )
        return self.request_estop(f"drive feedback lost: {detail}")

    def on_manual_jog(self) -> bool:
        """The MANUAL jog sent a target: the arm leaves the named pose. True if newly off it."""
        if self.off_pose or self.layer2_state != "READY" or self.layer3_state not in LAYER3_STABLE_STATES:
            return False
        self.off_pose = True
        return True

    def toggle_mode(self) -> TransitionResult:
        if self._pending_layer3_target is not None:
            return self._reject("operation mode cannot change during a pose motion")
        stable = self.layer2_state in MODE_TOGGLE_LAYER2_STATES and (
            self.layer2_state != "READY"
            or self.layer3_state in MODE_TOGGLE_READY_LAYER3_STATES
        )
        if not stable:
            return self._reject("operation mode can change only in a stable state")
        self.mode = "MANUAL" if self.mode == "AUTO" else "AUTO"
        return self._accept(f"operation mode changed to {self.mode}")

    def request_estop(self, reason: str) -> TransitionResult:
        if self.layer2_state == "EMERGENCY_STOP":
            return self._reject("ESTOP is already latched")
        self.estop_reason = str(reason).strip() or "unspecified ESTOP request"
        self.next_action = ""
        self.current_tool = 0
        self._stow_after_stir = False
        self._shutdown_after_stow = False
        self._set_layer2("EMERGENCY_STOP")
        if self.teach_active:
            self.teach_recording = False
            return self._accept(
                f"ESTOP latched: {self.estop_reason}; teaching arm held by a stiff spring",
                Effect("STOP_ALL"),
                Effect("TEACH_HOLD"),
            )
        return self._accept(
            f"ESTOP latched: {self.estop_reason}",
            Effect("STOP_ALL"),
        )

    def reset_estop(self) -> TransitionResult:
        if self.layer2_state != "EMERGENCY_STOP":
            return self._reject("ESTOP reset is valid only while ESTOP is latched")
        self.estop_reason = ""
        self.mode = "AUTO"
        self._stow_after_stir = False
        if self.teach_active and self.calibration_valid and not self.drive_reinit_required:
            # The drives are in IMPEDANCE under the teach controller: it brings
            # the arm home and switches back to POSITION_PID there.
            self.next_action = "TO_STOWED"
            self._set_layer2("TEACH_EXITING")
            return self._accept(
                "ESTOP reset; leaving teaching: returning home in IMPEDANCE",
                Effect("TEACH_EXIT"),
            )
        if self.calibration_valid and not self.drive_reinit_required:
            # The drives never lost power or feedback, so their zero is still
            # valid: plan back home and continue from STOWED.
            self.next_action = "TO_STOWED"
            self._set_layer2("MOVING_TO_HOME")
            return self._accept(
                "ESTOP reset; drives are still calibrated, moving home",
                Effect("MOVE_JOINT_POSE", {"pose": "home"}),
            )
        self.next_action = ""
        self._set_layer2("BOOT")
        return self._accept("ESTOP reset; returning to BOOT", Effect("RECHECK_MOTORS"))


@dataclass(frozen=True)
class JoystickCommand:
    kind: str
    target: str = ""
    stir_direction: str = "CW"


class JoystickEdgeMapper:
    """Map rising button edges to state-machine requests."""

    def __init__(self) -> None:
        self._previous_buttons: list[int] = []
        self._previous_dpad = (0, 0)

    @staticmethod
    def _pressed(buttons: Sequence[int], index: int) -> bool:
        return index < len(buttons) and bool(buttons[index])

    def map(
        self,
        axes: Sequence[float],
        buttons: Sequence[int],
        snapshot: Mapping[str, Any],
    ) -> tuple[Optional[JoystickCommand], Optional[tuple[int, int]]]:
        from kitchen_qt.joy_mapping import (
            AXIS_DPAD_H,
            AXIS_DPAD_V,
            BTN_CIRCLE,
            BTN_CROSS,
            BTN_L1,
            BTN_OPTIONS,
            BTN_R1,
            BTN_SHARE,
            BTN_SQUARE,
            BTN_TRIANGLE,
        )

        def rising(index: int) -> bool:
            previous = index < len(self._previous_buttons) and bool(self._previous_buttons[index])
            return self._pressed(buttons, index) and not previous

        dpad = (
            int(round(axes[AXIS_DPAD_H])) if AXIS_DPAD_H < len(axes) else 0,
            int(round(axes[AXIS_DPAD_V])) if AXIS_DPAD_V < len(axes) else 0,
        )
        dpad_edge = dpad if dpad != (0, 0) and dpad != self._previous_dpad else None
        rising_edges = {
            index: rising(index)
            for index in (
                BTN_OPTIONS,
                BTN_CIRCLE,
                BTN_CROSS,
                BTN_TRIANGLE,
                BTN_SQUARE,
                BTN_L1,
                BTN_R1,
                BTN_SHARE,
            )
        }
        command: Optional[JoystickCommand] = None
        if rising_edges[BTN_OPTIONS]:
            command = JoystickCommand("ESTOP")
        elif rising_edges[BTN_CIRCLE]:
            command = JoystickCommand("TOGGLE_MODE")
        elif snapshot.get("layer2_state") == "STOWED" and rising_edges[BTN_SHARE]:
            command = JoystickCommand("TRANSITION", "TEACHING")
        elif snapshot.get("layer2_state") == "TEACHING":
            if rising_edges[BTN_SHARE]:
                command = JoystickCommand("TRANSITION", "STOWED")
            elif rising_edges[BTN_L1]:
                command = JoystickCommand(
                    "TRANSITION",
                    "TEACH_RECORD_STOP" if snapshot.get("teach_recording") else "TEACH_RECORD_START",
                )
        elif snapshot.get("layer2_state") == "READY":
            layer3 = snapshot.get("layer3_state")
            off_pose = bool(snapshot.get("off_pose"))   # jogged away: the same pose is a target again
            if rising_edges[BTN_CROSS] and (layer3 in {"PREP_POSE", "OVER_POT"} or (off_pose and layer3 == "IDLE")):
                command = JoystickCommand("TRANSITION", "IDLE")
            elif rising_edges[BTN_TRIANGLE] and (layer3 in {"IDLE", "OVER_POT"} or (off_pose and layer3 == "PREP_POSE")):
                command = JoystickCommand("TRANSITION", "PREP_POSE")
            elif (
                rising_edges[BTN_SQUARE]
                and (layer3 in {"PREP_POSE", "STIRRING"} or (off_pose and layer3 == "OVER_POT"))
                and (layer3 == "STIRRING" or snapshot.get("mode") == "AUTO")
            ):
                command = JoystickCommand("TRANSITION", "OVER_POT")
            elif (
                rising_edges[BTN_SHARE]
                and layer3 == "PREP_POSE"
                and snapshot.get("mode") == "AUTO"
            ):
                command = JoystickCommand("TRANSITION", "REPLAYING")
            elif (
                rising_edges[BTN_L1]
                and layer3 == "OVER_POT"
                and snapshot.get("mode") == "AUTO"
            ):
                command = JoystickCommand("TRANSITION", "STIRRING", "CW")
            elif (
                rising_edges[BTN_R1]
                and layer3 == "OVER_POT"
                and snapshot.get("mode") == "AUTO"
            ):
                command = JoystickCommand("TRANSITION", "STIRRING", "CCW")

        self._previous_buttons = [int(value) for value in buttons]
        self._previous_dpad = dpad
        return command, dpad_edge


class JoystickHeartbeat:
    """Monotonic-clock heartbeat that arms only outside BOOT and ESTOP."""

    def __init__(self, timeout_sec: float = 3.0) -> None:
        self.timeout_sec = float(timeout_sec)
        self.last_message_at: Optional[float] = None
        self.active_since: Optional[float] = None

    def observe(self, now: float) -> None:
        self.last_message_at = float(now)

    def expired(self, now: float, layer2_state: str) -> bool:
        now = float(now)
        if layer2_state in {"BOOT", "EMERGENCY_STOP"}:
            self.active_since = None
            return False
        if self.active_since is None:
            self.active_since = now
            return False
        reference = self.active_since
        if self.last_message_at is not None and self.last_message_at >= self.active_since:
            reference = self.last_message_at
        return now - reference > self.timeout_sec


DEFAULT_DRIVE_IDS = (11, 12, 13, 14, 15)
DRIVE_FEEDBACK_TIMEOUT_SEC = 0.3


def drive_id_from_name(name: Any) -> Optional[int]:
    digits = "".join(character for character in str(name) if character.isdigit())
    return int(digits) if digits else None


class DriveFeedbackMonitor:
    """Track which drives still answer on /md/joint_states.

    md_node reports a drive that did not answer either as an exact all-zero
    frame or by leaving it out of the message; both count as silence.  A drive
    is lost once it has been silent for longer than ``timeout_sec``.
    """

    def __init__(
        self,
        drive_ids: Sequence[int] = DEFAULT_DRIVE_IDS,
        timeout_sec: float = DRIVE_FEEDBACK_TIMEOUT_SEC,
        now: float = 0.0,
    ) -> None:
        self.drive_ids = tuple(int(value) for value in drive_ids)
        self.timeout_sec = float(timeout_sec)
        self.started_at = float(now)
        self.last_good: dict[int, float] = {}
        self.positions: dict[int, float] = {}

    def observe(
        self,
        names: Sequence[Any],
        positions: Sequence[float],
        velocities: Sequence[float],
        efforts: Sequence[float],
        now: float,
    ) -> None:
        for index, name in enumerate(names):
            drive_id = drive_id_from_name(name)
            if drive_id is None or index >= len(positions):
                continue
            position = float(positions[index])
            velocity = float(velocities[index]) if index < len(velocities) else 0.0
            effort = float(efforts[index]) if index < len(efforts) else 0.0
            if position == 0.0 and velocity == 0.0 and effort == 0.0:
                continue
            if not all(math.isfinite(value) for value in (position, velocity, effort)):
                continue
            self.last_good[drive_id] = float(now)
            self.positions[drive_id] = position

    def lost(self, now: float) -> tuple[int, ...]:
        now = float(now)
        return tuple(
            drive_id
            for drive_id in self.drive_ids
            if now - self.last_good.get(drive_id, self.started_at) > self.timeout_sec
        )

    def fresh_positions(self, now: float, max_age_sec: float) -> Optional[tuple[float, ...]]:
        """Actuator positions of every drive, or None if any is older than max_age_sec."""
        now = float(now)
        values = []
        for drive_id in self.drive_ids:
            seen = self.last_good.get(drive_id)
            if seen is None or now - seen > max_age_sec:
                return None
            values.append(self.positions[drive_id])
        return tuple(values)


MANUAL_JOG_LIMITS = tuple(ARM.limits)
# rad/s at full stick; the tool roll (last joint) turns faster.
MANUAL_JOG_SPEED = (0.4,) * (ARM.size - 1) + (0.8,)
MANUAL_JOG_DEADZONE = 0.15
MANUAL_JOG_MAX_LEAD = 0.15  # rad the target may run ahead of the measured joint
MANUAL_JOG_MAX_DT = 0.1
MANUAL_JOG_SEED_TOLERANCE = 0.2
MANUAL_JOG_JOY_TIMEOUT_SEC = 0.5
MANUAL_JOG_LAYER3_STATES = {"IDLE", "PREP_POSE", "OVER_POT"}


class ManualJog:
    """Integrate stick deflection into joint-space targets for MANUAL mode.

    Left stick: joint1 (left/right) and joint2 (up/down); right stick: tool roll
    (left/right; joint5 on five axes, joint6 on six) and joint3 (up/down); L2/R2
    triggers: joint4. Six axes only: the back paddles (left -, right +) move joint5.  The target is
    clamped to the joint limits and may not run more than MANUAL_JOG_MAX_LEAD
    ahead of the measured joint, so a blocked joint does not wind up a jump.
    """

    def __init__(self) -> None:
        self.target: Optional[list[float]] = None
        self.last_step_at: Optional[float] = None
        self._trigger_seen_at_rest = [False, False]

    def reset(self) -> None:
        self.target = None
        self.last_step_at = None

    @staticmethod
    def _deadzone(value: float) -> float:
        value = max(-1.0, min(1.0, float(value)))
        if abs(value) <= MANUAL_JOG_DEADZONE:
            return 0.0
        scaled = (abs(value) - MANUAL_JOG_DEADZONE) / (1.0 - MANUAL_JOG_DEADZONE)
        return math.copysign(scaled, value)

    def _trigger(self, axes: Sequence[float], slot: int, index: int) -> float:
        if index >= len(axes):
            return 0.0
        value = float(axes[index])
        # joy_node reports 0.0 for a trigger until it is first touched; only
        # trust the trigger after it has been seen at its +1.0 rest position.
        if value > 0.9:
            self._trigger_seen_at_rest[slot] = True
        if not self._trigger_seen_at_rest[slot]:
            return 0.0
        return max(0.0, min(1.0, (1.0 - value) / 2.0))

    def stick_velocities(self, axes: Sequence[float], buttons: Sequence[int] = ()) -> tuple[float, ...]:
        from kitchen_qt.joy_mapping import (
            BTN_BACK_L,
            BTN_BACK_R,
            AXIS_L2,
            AXIS_LEFT_LR,
            AXIS_LEFT_UD,
            AXIS_R2,
            AXIS_RIGHT_LR,
            AXIS_RIGHT_UD,
        )

        def axis(index: int) -> float:
            return self._deadzone(axes[index]) if index < len(axes) else 0.0

        trigger = self._deadzone(
            self._trigger(axes, 0, AXIS_L2) - self._trigger(axes, 1, AXIS_R2)
        )
        def held(index: int) -> float:
            return 1.0 if index < len(buttons) and buttons[index] else 0.0

        wrist = (held(BTN_BACK_R) - held(BTN_BACK_L),) if ARM.size == 6 else ()
        deflection = (
            axis(AXIS_LEFT_LR),
            axis(AXIS_LEFT_UD),
            axis(AXIS_RIGHT_UD),
            trigger,
            *wrist,
            axis(AXIS_RIGHT_LR),
        )
        return tuple(value * speed for value, speed in zip(deflection, MANUAL_JOG_SPEED))

    def step(
        self,
        axes: Sequence[float],
        measured: Sequence[float],
        now: float,
        last_command: Optional[Sequence[float]] = None,
        buttons: Sequence[int] = (),
    ) -> Optional[tuple[float, ...]]:
        """Return the next joint target, or None while the sticks are centred."""
        velocities = self.stick_velocities(axes, buttons)
        if not any(velocities):
            self.reset()
            return None
        measured = [float(value) for value in measured]
        if self.target is None:
            seed = measured
            if last_command is not None and len(last_command) == len(measured) and all(
                abs(float(command) - actual) <= MANUAL_JOG_SEED_TOLERANCE
                for command, actual in zip(last_command, measured)
            ):
                # Continue from the held command so gravity sag does not
                # become a downward step when jogging starts.
                seed = [float(value) for value in last_command]
            self.target = list(seed)
            self.last_step_at = float(now)
        dt = min(MANUAL_JOG_MAX_DT, max(0.0, float(now) - float(self.last_step_at)))
        self.last_step_at = float(now)
        for index, velocity in enumerate(velocities):
            if velocity == 0.0:
                continue
            previous = self.target[index]
            candidate = previous + velocity * dt
            if velocity > 0.0:
                candidate = min(candidate, max(previous, measured[index] + MANUAL_JOG_MAX_LEAD))
            else:
                candidate = max(candidate, min(previous, measured[index] - MANUAL_JOG_MAX_LEAD))
            lower, upper = MANUAL_JOG_LIMITS[index]
            self.target[index] = max(lower, min(upper, candidate))
        return tuple(self.target)


class TransitionReplayCache:
    """Bounded request-id cache that makes transition commands idempotent."""

    def __init__(self, max_entries: int = 128) -> None:
        self.max_entries = int(max_entries)
        self._entries: OrderedDict[
            str, tuple[tuple[str, str], TransitionResult]
        ] = OrderedDict()

    def lookup(
        self,
        request_id: str,
        fingerprint: tuple[str, ...],
    ) -> Optional[TransitionResult]:
        if not request_id or request_id not in self._entries:
            return None
        stored_fingerprint, result = self._entries[request_id]
        self._entries.move_to_end(request_id)
        if stored_fingerprint != fingerprint:
            raise ValueError("request_id was reused with a different transition payload")
        return result

    def remember(
        self,
        request_id: str,
        fingerprint: tuple[str, ...],
        result: TransitionResult,
    ) -> None:
        if not request_id:
            return
        self._entries[request_id] = (fingerprint, result)
        self._entries.move_to_end(request_id)
        while len(self._entries) > self.max_entries:
            self._entries.popitem(last=False)


class TransitionDebouncer:
    """Suppress distinct requests with the same payload inside a short window."""

    def __init__(self, window_sec: float = 0.25) -> None:
        self.window_sec = float(window_sec)
        self._last_seen: dict[tuple[str, str], float] = {}

    def accept(self, fingerprint: tuple[str, ...], now: float) -> bool:
        now = float(now)
        previous = self._last_seen.get(fingerprint)
        self._last_seen[fingerprint] = now
        return previous is None or now - previous >= self.window_sec


JOINT_NAMES = ARM.joints  # joint1..joint5, or joint1..joint6 on the six-axis arm
# Replay of taught trajectories (POSITION_PID through the trajectory bridge).
REPLAY_LIMITS = teach_recording.REPLAY_LIMITS
REPLAY_MAX_SPEED = teach_recording.REPLAY_MAX_SPEED
REPLAY_DT_SEC = teach_recording.REPLAY_DT_SEC
REPLAY_LEAD_IN_SEC = 0.5
# Published as the operation phase while a replay runs, so the console can follow it.
REPLAY_PHASES = {
    "turn J1 at prep": "REPLAY_TURN_J1",
    "approach the recording start": "REPLAY_APPROACH",
    "retract to prep at the final J1": "REPLAY_RETRACT",
    "back to prep": "REPLAY_TO_PREP",
}
JOINT_STATE_MAX_AGE_SEC = 0.5
STIR_CENTER = (-0.088, -0.240, 0.220)
STIR_ORIENTATION = (0.0, 0.7071, 0.0, 0.7071)
STIR_RADIUS = 0.050
STIR_STEPS = 36
STIR_EEF_STEP = 0.005
STIR_ROTATION_DURATION_SEC = 2.0
STIR_CARTESIAN_RETRY_DELAY_SEC = 0.2
STIR_CARTESIAN_MAX_ATTEMPTS = 2
STIR_IK_TIMEOUT_SEC = 3.0
STIR_START_MOVE_TIMEOUT_SEC = 20.0
STIR_START_FEEDBACK_TIMEOUT_SEC = 1.0
STIR_INTER_ROTATION_SETTLE_SEC = 2.0


def joint_state_is_complete_and_fresh(
    message: Optional[JointState],
    received_at: Optional[float],
    now: float,
) -> bool:
    if message is None or received_at is None:
        return False
    if now - received_at > JOINT_STATE_MAX_AGE_SEC:
        return False
    indexes = {name: index for index, name in enumerate(message.name)}
    return all(
        name in indexes and indexes[name] < len(message.position)
        for name in JOINT_NAMES
    )


def joint_state_is_newer_complete_and_fresh(
    message: Optional[JointState],
    received_at: Optional[float],
    now: float,
    sequence: int,
    minimum_sequence: int,
) -> bool:
    return sequence > minimum_sequence and joint_state_is_complete_and_fresh(
        message, received_at, now
    )


def inter_rotation_feedback_ready(
    message: Optional[JointState],
    received_at: Optional[float],
    now: float,
    sequence: int,
    minimum_sequence: int,
    ready_at: float,
) -> bool:
    """Require both the fixed settle interval and post-completion feedback."""
    return now >= ready_at and joint_state_is_newer_complete_and_fresh(
        message,
        received_at,
        now,
        sequence,
        minimum_sequence,
    )


def cartesian_attempt_can_retry(attempt: int) -> bool:
    return attempt < STIR_CARTESIAN_MAX_ATTEMPTS


def ordered_planning_joint_state(message: JointState) -> JointState:
    """Copy the arm joints into deterministic MoveIt group order."""
    indexes = {name: index for index, name in enumerate(message.name)}
    result = JointState()
    result.header = message.header
    result.name = list(JOINT_NAMES)
    result.position = [float(message.position[indexes[name]]) for name in JOINT_NAMES]
    if all(indexes[name] < len(message.velocity) for name in JOINT_NAMES):
        result.velocity = [
            float(message.velocity[indexes[name]]) for name in JOINT_NAMES
        ]
    return result


def ordered_joint_positions(message: JointState) -> tuple[float, ...]:
    """Extract the arm positions from an IK result in planning order."""
    indexes = {name: index for index, name in enumerate(message.name)}
    missing = [name for name in JOINT_NAMES if name not in indexes]
    if missing:
        raise ValueError(f"IK solution missing joints: {missing}")
    return tuple(float(message.position[indexes[name]]) for name in JOINT_NAMES)


STOP_SCRIPT_NAME = "stop_kitchen_arm.sh"


def find_stop_script(poses_file: str | Path, home: Optional[Path] = None) -> Optional[Path]:
    """Locate scripts/stop_kitchen_arm.sh of the workspace that started us.

    start_kitchen_arm.sh passes poses_file from the source tree
    (<ws>/src/remibot_bringup/config/poses.yaml), so the workspace is an
    ancestor of it; ~/kitchen_arm_ws is the fallback.
    """
    candidates = []
    if str(poses_file).strip():
        candidates += [parent / "scripts" / STOP_SCRIPT_NAME for parent in Path(poses_file).resolve().parents]
    candidates.append((home or Path.home()) / "kitchen_arm_ws" / "scripts" / STOP_SCRIPT_NAME)
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return None


@dataclass
class _PendingEffect:
    effect: Effect
    deadline: float


class SystemStateManager(Node):
    """ROS 2 adapter that executes state-machine effects against hardware."""

    def __init__(self) -> None:
        super().__init__("system_state_manager")
        self.declare_parameter("poses_file", "")
        self.declare_parameter("joystick_timeout_sec", 3.0)
        self.declare_parameter("dependency_timeout_sec", 30.0)
        self.declare_parameter("calibration_settle_sec", 0.25)
        self.declare_parameter("drive_ids", list(DEFAULT_DRIVE_IDS))
        self.declare_parameter("stop_script", "")
        # Mock profile: MoveIt's fake hardware stands in for the drives and
        # scripts/mock_drives.py for motor_init and the teach controller. There is
        # no /md/joint_states to watch and nothing to re-initialise.
        self.declare_parameter("simulated_drives", False)

        poses_file = str(self.get_parameter("poses_file").value).strip()
        if not poses_file:
            try:
                from ament_index_python.packages import get_package_share_directory

                poses_file = str(
                    Path(get_package_share_directory("remibot_bringup"))
                    / "config"
                    / "poses.yaml"
                )
            except Exception as exc:
                raise PoseConfigurationError(
                    "poses_file is empty and remibot_bringup cannot be resolved"
                ) from exc
        self.pose_config = load_pose_configuration(poses_file)
        stop_script = str(self.get_parameter("stop_script").value).strip()
        self._stop_script = Path(stop_script) if stop_script else find_stop_script(poses_file)
        self._shutdown_timer = None
        self.machine = DemoStateMachine()
        self._dependency_timeout_sec = float(
            self.get_parameter("dependency_timeout_sec").value
        )
        self._calibration_settle_sec = float(
            self.get_parameter("calibration_settle_sec").value
        )
        self._joy_mapper = JoystickEdgeMapper()
        self._transition_replay_cache = TransitionReplayCache()
        self._transition_debouncer = TransitionDebouncer()
        self._joy_heartbeat = JoystickHeartbeat(
            float(self.get_parameter("joystick_timeout_sec").value)
        )
        self._joint_state: Optional[JointState] = None
        self._joint_state_received_at: Optional[float] = None
        self._joint_state_sequence = 0
        self._over_pot_arrival_joint_sequence = -1
        self._motors_ready = False
        self._pending_effects: list[_PendingEffect] = []
        self._active_move_goal = None
        self._move_cancel_in_flight = False
        self._active_stir_goal = None
        self._cartesian_request_in_flight = False
        self._stir_phase = ""
        self._stir_start_ready = False
        self._stir_ik_in_flight = False
        self._stir_start_goal_in_flight = False
        self._stir_start_timer = None
        self._stir_feedback_timer = None
        self._stir_feedback_deadline = 0.0
        self._inter_rotation_waiting = False
        self._inter_rotation_feedback_sequence = -1
        self._inter_rotation_ready_at = 0.0
        self._stir_cartesian_attempt = 0
        self._stir_cartesian_direction = "CW"
        self._stir_request_joint_sequence = -1
        self._stir_retry_timer = None
        self._calibration_timer = None
        self._drive_ids = tuple(int(value) for value in self.get_parameter("drive_ids").value)
        self._simulated_drives = bool(self.get_parameter("simulated_drives").value)
        self._drive_monitor = DriveFeedbackMonitor(self._drive_ids, now=time.monotonic())
        self._drive_loss_reported = False
        self._reinit: Optional[dict[str, Any]] = None
        self._reinit_timer = None
        self._md_clients: Optional[dict[str, Any]] = None
        self._md_motion_pub = None
        self._manual_jog = ManualJog()
        # MANUAL jog frame: "JOINT" (one stick axis per joint) or "TOOL" (the tool centre
        # point in six degrees of freedom), switched with the PS button.
        self._jog_frame = "JOINT"
        self._jog_frame_button_was_down = False
        self._jog_status_logged = ""
        self._gripper_jog: Optional[GripperJog] = None
        self._cartesian_jog = self._make_cartesian_jog()
        self._latest_joy_axes: Sequence[float] = ()
        self._latest_joy_buttons: Sequence[int] = ()
        self._latest_joy_at: Optional[float] = None
        self._last_joint_target: Optional[tuple[float, ...]] = None
        self._manual_jog_was_active = False
        self._teach_event_seq: Optional[int] = None
        self._teach_status: dict[str, Any] = {}
        self._replay: Optional[dict[str, Any]] = None
        self._active_replay_goal = None

        transient_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(
            String, "/remibot/system_state", transient_qos
        )
        # A standard String command/result pair keeps the ament_python package
        # free of fake parameter-service semantics. Request JSON fields are:
        # request_id, transition, and optional direction.
        self.transition_sub = self.create_subscription(
            String,
            "/remibot/transition_cmd",
            self._on_transition_command,
            10,
        )
        self.transition_result_pub = self.create_publisher(
            String, "/remibot/transition_result", 10
        )

        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10
        )
        self.motors_ready_sub = self.create_subscription(
            Bool, "/arm/motors_ready", self._on_motors_ready, transient_qos
        )
        self.joy_sub = self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.md_state_sub = self.create_subscription(
            JointState, "/md/joint_states", self._on_md_joint_state, 50
        )
        self.joint_target_sub = self.create_subscription(
            JointState, "/arm/joint_targets", self._on_joint_target, 10
        )
        self.joint_target_pub = self.create_publisher(JointState, "/arm/joint_targets", 10)
        # Tool jog, L2/R2: finger_left target in metres (mock_drives forwards it).
        self.gripper_target_pub = self.create_publisher(Float64, "/arm/gripper_target", 10)

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/arm_controller/follow_joint_trajectory",
        )
        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.teach_clients = {
            name: self.create_client(Trigger, f"/remibot/teach/{name}")
            for name in ("enter", "exit", "hold", "record_start", "record_stop")
        }
        self.teach_status_sub = self.create_subscription(
            String, "/remibot/teach/status", self._on_teach_status, transient_qos
        )

        self.heartbeat_timer = self.create_timer(0.1, self._check_joy_heartbeat)
        self.drive_feedback_timer = self.create_timer(0.1, self._check_drive_feedback)
        self.manual_jog_timer = self.create_timer(0.05, self._manual_jog_tick)
        self.effect_retry_timer = self.create_timer(0.25, self._retry_pending_effects)
        self.state_republish_timer = self.create_timer(0.5, self._publish_state)
        self._publish_state()
        self.get_logger().info(
            "System state manager started; transition interface is "
            "/remibot/transition_cmd -> /remibot/transition_result"
            + (" (simulated drives: MoveIt fake hardware)" if self._simulated_drives else "")
        )

    def _publish_state(self) -> None:
        payload = self.machine.snapshot()
        payload["stir_phase"] = self._stir_phase
        if self._replay is not None:
            # REPLAY_RUN starts the trajectory REPLAY_LEAD_IN_SEC after the goal is sent
            payload["replay_name"] = self._replay["name"]
            payload["replay_lead_in"] = REPLAY_LEAD_IN_SEC
        # Preserve the exact public field requested by the design prompt.
        payload["estop"] = payload.pop("estop_latched")
        payload["simulated_drives"] = self._simulated_drives
        payload["manual_jog"] = self._jog_frame
        message = String()
        message.data = json.dumps(payload, separators=(",", ":"), sort_keys=True)
        self.state_pub.publish(message)

    def _apply_result(self, result: TransitionResult, *, internal: bool = False) -> None:
        # rclpy fixes the severity of each logging call site on first use, so
        # INFO and WARN must come from separate lines (one shared `log(...)`
        # call raised "Logger severity cannot be changed between calls").
        if result.accepted:
            self.get_logger().info(result.reason)
        elif not internal:
            self.get_logger().warning(result.reason)
        if result.accepted:
            self._publish_state()
            for effect in result.effects:
                if not self._execute_effect(effect):
                    self._defer_effect(effect)

    def _on_transition_command(self, message: String) -> None:
        request_id = ""
        direction = "CW"
        name = ""
        replayed = False
        try:
            decoded = json.loads(message.data)
            if isinstance(decoded, str):
                target = decoded
            elif isinstance(decoded, dict):
                target = decoded.get("transition", decoded.get("target", ""))
                request_id = str(decoded.get("request_id", ""))
                direction = str(decoded.get("direction", "CW"))
                name = str(decoded.get("name", ""))
            else:
                raise ValueError("command JSON must be a string or object")
            if not isinstance(target, str) or not target.strip():
                raise ValueError("transition is required")
            normalized_target = target.strip().upper()
            normalized_direction = direction.strip().upper()
            fingerprint = (normalized_target, normalized_direction, name.strip())
            cached = self._transition_replay_cache.lookup(request_id, fingerprint)
            if cached is not None:
                result = cached
                replayed = True
            else:
                if not self._transition_debouncer.accept(
                    fingerprint,
                    time.monotonic(),
                ):
                    result = TransitionResult(
                        False,
                        "duplicate transition suppressed by 250 ms debounce",
                    )
                else:
                    result = self.machine.request_transition(
                        normalized_target,
                        stir_direction=normalized_direction,
                        name=name,
                    )
                self._transition_replay_cache.remember(
                    request_id,
                    fingerprint,
                    result,
                )
        except (json.JSONDecodeError, ValueError) as exc:
            result = TransitionResult(False, f"invalid transition command: {exc}")
        if replayed:
            self.get_logger().info(
                f"Replaying cached transition result for request_id={request_id}"
            )
        else:
            self._apply_result(result)
        reply = String()
        reply.data = json.dumps(
            {
                "request_id": request_id,
                "accepted": result.accepted,
                "reason": result.reason,
            },
            separators=(",", ":"),
            sort_keys=True,
        )
        self.transition_result_pub.publish(reply)

    def _on_joint_state(self, message: JointState) -> None:
        self._joint_state = message
        self._joint_state_received_at = time.monotonic()
        self._joint_state_sequence += 1

    def _on_motors_ready(self, message: Bool) -> None:
        self._motors_ready = bool(message.data)
        self._apply_result(self.machine.on_motors_ready(self._motors_ready), internal=True)

    def _on_md_joint_state(self, message: JointState) -> None:
        self._drive_monitor.observe(
            message.name,
            message.position,
            message.velocity,
            message.effort,
            time.monotonic(),
        )

    def _on_joint_target(self, message: JointState) -> None:
        indexes = {name: index for index, name in enumerate(message.name)}
        if all(name in indexes and indexes[name] < len(message.position) for name in JOINT_NAMES):
            self._last_joint_target = tuple(
                float(message.position[indexes[name]]) for name in JOINT_NAMES
            )

    def _check_drive_feedback(self) -> None:
        if self._reinit is not None or self._simulated_drives:
            return
        lost = self._drive_monitor.lost(time.monotonic())
        if not lost:
            self._drive_loss_reported = False
            return
        if self._drive_loss_reported or self.machine.layer2_state == "BOOT":
            return
        self._drive_loss_reported = True
        self._manual_jog.reset()
        if self._cartesian_jog is not None:
            self._cartesian_jog.reset()
        detail = (
            f"drive IDs {list(lost)} silent for more than "
            f"{DRIVE_FEEDBACK_TIMEOUT_SEC:.1f}s (power cut, CAN dropout or drive reboot)"
        )
        self.get_logger().error(f"Drive feedback lost: {detail}")
        self._apply_result(self.machine.on_drive_feedback_lost(detail), internal=True)

    def _manual_jog_allowed(self) -> bool:
        snapshot = self.machine.snapshot()
        return (
            snapshot["mode"] == "MANUAL"
            and snapshot["layer2_state"] == "READY"
            and snapshot["layer3_state"] in MANUAL_JOG_LAYER3_STATES
            and self.machine._pending_layer3_target is None
            and self._active_move_goal is None
            and self._active_stir_goal is None
            # Mock profile: no drives publish /md/joint_states, so the monitor would
            # report all of them lost and block the jog (fake hardware answers instead).
            and (self._simulated_drives or not self._drive_monitor.lost(time.monotonic()))
        )

    def _make_cartesian_jog(self) -> Optional[CartesianJog]:
        try:
            from kitchen_qt.config import find_urdf

            urdf = ARM.urdf if ARM.urdf and Path(ARM.urdf).exists() else find_urdf()
            if not urdf:
                raise FileNotFoundError("no URDF found for the arm")
            chain = Chain.from_urdf(urdf, JOINT_NAMES, ARM.tip_link)
        except Exception as exc:  # noqa: BLE001 - the joint jog works without it
            self.get_logger().warning(f"Tool jog unavailable: {exc}")
            return None
        self.get_logger().info(f"Tool jog ready: {Path(urdf).name}, tip {ARM.tip_link}")
        try:
            limits = joint_limits(urdf, GRIPPER_JOINT)
        except Exception:  # noqa: BLE001
            limits = None
        if limits is not None:
            self._gripper_jog = GripperJog(*limits)
            self.get_logger().info(
                f"Gripper on L2 (open) / R2 (close) in the tool jog: {GRIPPER_JOINT} "
                f"{limits[0]:+.4f}..{limits[1]:+.4f} m")
        return CartesianJog(chain, MANUAL_JOG_LIMITS, MANUAL_JOG_SPEED, MANUAL_JOG_MAX_LEAD)

    def _toggle_jog_frame(self) -> None:
        if self.machine.snapshot()["mode"] != "MANUAL":
            return
        if self._cartesian_jog is None:
            self.get_logger().warning("Tool jog unavailable (no URDF); staying with the joint jog")
            return
        self._jog_frame = "TOOL" if self._jog_frame == "JOINT" else "JOINT"
        self._manual_jog.reset()
        self._cartesian_jog.reset()
        if self._gripper_jog is not None:
            self._gripper_jog.reset()
        self.get_logger().info(
            "Manual jog: tool (sticks move the gripper)" if self._jog_frame == "TOOL"
            else "Manual jog: joints (one stick axis per joint)")
        self._publish_state()

    def _manual_jog_tick(self) -> None:
        now = time.monotonic()
        joy_fresh = (
            self._latest_joy_at is not None
            and now - self._latest_joy_at <= MANUAL_JOG_JOY_TIMEOUT_SEC
        )
        if (
            not joy_fresh
            or not self._manual_jog_allowed()
            or not joint_state_is_complete_and_fresh(
                self._joint_state, self._joint_state_received_at, now
            )
        ):
            self._manual_jog.reset()
            if self._cartesian_jog is not None:
                self._cartesian_jog.reset()
            self._manual_jog_was_active = False
            return
        measured = ordered_planning_joint_state(self._joint_state).position
        if self._jog_frame == "TOOL":
            self._gripper_tick(now)
        jog = self._cartesian_jog if self._jog_frame == "TOOL" and self._cartesian_jog else self._manual_jog
        target = jog.step(
            self._latest_joy_axes, measured, now, self._last_joint_target,
            self._latest_joy_buttons,
        )
        status = getattr(jog, "status", "")
        if status and status != self._jog_status_logged:
            self.get_logger().info(f"Tool jog: {status}")
        self._jog_status_logged = status
        if target is None:
            if self._manual_jog_was_active:
                self.get_logger().info("Manual jog stopped; drives hold the last target")
            self._manual_jog_was_active = False
            return
        if not self._manual_jog_was_active:
            self.get_logger().info("Manual jog started")
        self._manual_jog_was_active = True
        if self.machine.on_manual_jog():
            self.get_logger().info(
                f"Jogged away from {self.machine.layer3_state}; request it again to move back")
            self._publish_state()
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINT_NAMES)
        message.position = [float(value) for value in target]
        self.joint_target_pub.publish(message)

    def _gripper_tick(self, now: float) -> None:
        if self._gripper_jog is None:
            return
        measured = None
        if self._joint_state is not None and GRIPPER_JOINT in self._joint_state.name:
            index = list(self._joint_state.name).index(GRIPPER_JOINT)
            if index < len(self._joint_state.position):
                measured = float(self._joint_state.position[index])
        target = self._gripper_jog.step(self._latest_joy_axes, now, measured, self._latest_joy_buttons)
        if target is None:
            self._gripper_was_moving = False
            return
        if not getattr(self, "_gripper_was_moving", False):
            self.get_logger().info(f"Gripper jog: {GRIPPER_JOINT} from {target:+.4f} m")
        self._gripper_was_moving = True
        self.gripper_target_pub.publish(Float64(data=float(target)))

    def _on_joy(self, message: Joy) -> None:
        self._joy_heartbeat.observe(time.monotonic())
        self._latest_joy_axes = tuple(float(value) for value in message.axes)
        self._latest_joy_buttons = tuple(int(value) for value in message.buttons)
        from kitchen_qt.joy_mapping import BTN_JOG_FRAME

        frame_down = BTN_JOG_FRAME < len(message.buttons) and bool(message.buttons[BTN_JOG_FRAME])
        if frame_down and not self._jog_frame_button_was_down:
            self._toggle_jog_frame()
        self._jog_frame_button_was_down = frame_down
        self._latest_joy_at = time.monotonic()
        command, dpad = self._joy_mapper.map(
            message.axes,
            message.buttons,
            self.machine.snapshot(),
        )
        if dpad is not None:
            self.get_logger().debug(
                f"D-pad {dpad} ignored: tool docking is deferred to Iteration 3b-full"
            )
        if command is None:
            return
        debounce_target = (
            command.target
            if command.kind == "TRANSITION"
            else command.kind
        )
        if not self._transition_debouncer.accept(
            (debounce_target, command.stir_direction),
            time.monotonic(),
        ):
            self.get_logger().debug(
                f"Suppressed duplicate joystick command: {debounce_target}"
            )
            return
        if command.kind == "ESTOP":
            result = self.machine.request_estop("joystick Options button")
        elif command.kind == "TOGGLE_MODE":
            result = self.machine.toggle_mode()
        else:
            result = self.machine.request_transition(
                command.target,
                stir_direction=command.stir_direction,
            )
        self._apply_result(result)

    def _check_joy_heartbeat(self) -> None:
        if self._joy_heartbeat.expired(time.monotonic(), self.machine.layer2_state):
            self._apply_result(
                self.machine.request_estop("joystick heartbeat timeout (no /joy for >3.0s)"),
                internal=True,
            )

    def _execute_effect(self, effect: Effect) -> bool:
        if effect.name == "START_CALIBRATION":
            if effect.data.get("reinit") and not self._simulated_drives:
                return self._start_drive_reinit()
            if self._calibration_timer is not None:
                self._calibration_timer.cancel()
            self._calibration_timer = self.create_timer(
                self._calibration_settle_sec,
                self._finish_calibration_once,
            )
            return True
        if effect.name == "MOVE_JOINT_POSE":
            pose_key = str(effect.data["pose"])
            return self._send_joint_pose_goal(pose_key)
        if effect.name == "START_STIR_ROTATION":
            return self._start_stir_rotation(str(effect.data.get("direction", "CW")))
        if effect.name == "TEACH_ENTER":
            return self._call_teach("enter", self._on_teach_enter_response)
        if effect.name == "TEACH_EXIT":
            return self._call_teach("exit", self._on_teach_exit_response)
        if effect.name == "TEACH_HOLD":
            return self._call_teach("hold", self._on_teach_simple_response)
        if effect.name == "TEACH_RECORD":
            name = "record_start" if effect.data.get("start") else "record_stop"
            return self._call_teach(name, self._on_teach_simple_response)
        if effect.name == "REPLAY":
            return self._start_replay(str(effect.data.get("name", "")))
        if effect.name == "STOP_ALL":
            self._pending_effects.clear()
            self._cancel_replay("ESTOP")
            self._cancel_stir_retry_timer()
            self._cancel_stir_start_timer()
            self._cancel_stir_feedback_timer()
            self._stir_ik_in_flight = False
            self._stir_start_goal_in_flight = False
            self._stir_start_ready = False
            self._clear_inter_rotation_wait()
            self._cartesian_request_in_flight = False
            self._manual_jog.reset()
            if self._cartesian_jog is not None:
                self._cartesian_jog.reset()
            self._abort_drive_reinit()
            self._request_active_move_cancel("ESTOP")
            # A stirring FollowJointTrajectory rotation is intentionally not
            # cancelled mid-circle; ESTOP prevents the next rotation instead.
            return True
        if effect.name == "SHUTDOWN":
            return self._start_shutdown()
        if effect.name == "RECHECK_MOTORS":
            self._release_teach_controller()
            if self._motors_ready:
                self._apply_result(self.machine.on_motors_ready(True), internal=True)
            return True
        self.get_logger().error(f"Unknown state-machine effect: {effect.name}")
        return True

    # --- shutdown -----------------------------------------------------------

    def _start_shutdown(self) -> bool:
        script = self._stop_script
        if script is None or not script.is_file():
            self.get_logger().error(
                f"Shut Down: {STOP_SCRIPT_NAME} not found (set the stop_script parameter); "
                "the stack keeps running"
            )
            self.machine.shutting_down = False
            self.machine.next_action = ""
            self._publish_state()
            return True
        self.get_logger().warning(f"Shut Down from {self.machine.layer2_state}: running {script} in 1 s")
        # Give the GUI one state update before everything stops.
        self._shutdown_timer = self.create_timer(1.0, self._run_stop_script)
        return True

    def _run_stop_script(self) -> None:
        if self._shutdown_timer is not None:
            self._shutdown_timer.cancel()
            self._shutdown_timer = None
        log = open("/tmp/remibot_shutdown.log", "w")
        # Own session: tmux kill-session and the script's pkill must not take it down.
        subprocess.Popen(
            ["bash", str(self._stop_script)],
            stdout=log,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )

    # --- teaching -----------------------------------------------------------

    def _call_teach(self, name: str, on_response) -> bool:
        client = self.teach_clients[name]
        if not client.service_is_ready():
            return False
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda fut: on_response(name, fut))
        return True

    @staticmethod
    def _trigger_result(future) -> tuple[bool, str]:
        try:
            response = future.result()
            return bool(response.success), str(response.message)
        except Exception as exc:  # noqa: BLE001
            return False, f"service call failed: {exc}"

    def _release_teach_controller(self) -> bool:
        """Ask a teach controller that still holds the arm after a lost drive to stop
        publishing, so re-initialisation owns the drives. True while it is still active."""
        if not self._teach_status.get("active", False) or self._teach_status.get("phase") != "LOST":
            return False
        self._call_teach("exit", self._on_teach_simple_response)
        return True

    def _on_teach_enter_response(self, name: str, future) -> None:
        ok, message = self._trigger_result(future)
        if not ok:
            self._apply_result(self.machine.on_teach_refused(message), internal=True)

    def _on_teach_exit_response(self, name: str, future) -> None:
        ok, message = self._trigger_result(future)
        if ok:
            return
        if not self._teach_status.get("active", True):
            # Already back in POSITION_PID at home (e.g. after a refused entry).
            self._apply_result(self.machine.on_teach_event("exited", message), internal=True)
            return
        if "wait" in message:
            retry = {"timer": None}

            def again():
                retry["timer"].cancel()
                self._call_teach("exit", self._on_teach_exit_response)
            retry["timer"] = self.create_timer(0.5, again)
            return
        self._apply_result(
            self.machine.request_estop(f"teach controller refused to exit: {message}"),
            internal=True,
        )

    def _on_teach_simple_response(self, name: str, future) -> None:
        ok, message = self._trigger_result(future)
        if ok:
            self.get_logger().info(f"teach {name}: {message}")
        else:
            self.get_logger().warning(f"teach {name} refused: {message}")

    def _on_teach_status(self, message: String) -> None:
        try:
            status = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if not isinstance(status, dict):
            return
        self._teach_status = status
        recording = bool(status.get("recording", False))
        if recording != self.machine.teach_recording:
            self.machine.on_teach_recording(recording)
            self._publish_state()
        seq = int(status.get("event_seq", 0))
        if self._teach_event_seq is None:
            # First (latched) message: remember where the event counter stands.
            self._teach_event_seq = seq
            return
        if seq <= self._teach_event_seq:
            return
        self._teach_event_seq = seq
        event = str(status.get("event", ""))
        if event in {"entered", "exited", "fault", "fault_hold"}:
            # Targets sent before teaching no longer describe where the arm is.
            self._last_joint_target = None
        self._apply_result(
            self.machine.on_teach_event(event, str(status.get("detail", ""))),
            internal=True,
        )

    # --- replay of taught trajectories ----------------------------------------

    def _start_replay(self, name: str) -> bool:
        if (
            not self.move_client.server_is_ready()
            or not self.trajectory_client.server_is_ready()
            or self._active_move_goal is not None
            or self._active_stir_goal is not None
        ):
            return False
        try:
            path = teach_recording.resolve_recording(name)
            recording = teach_recording.load_recording(path)
            plan = teach_recording.plan_replay(
                recording, REPLAY_LIMITS, REPLAY_MAX_SPEED, dt=REPLAY_DT_SEC
            )
        except teach_recording.RecordingError as exc:
            self._apply_result(self.machine.on_replay_refused(str(exc)), internal=True)
            return True
        prep = tuple(self.pose_config.poses["prep"])
        start, end = tuple(plan[0][1]), tuple(plan[-1][1])

        def prep_at(j1: float) -> tuple[float, ...]:
            return (float(j1),) + prep[1:]

        self._replay = {
            "name": recording.name,
            "steps": [
                ("move", prep_at(start[0]), "turn J1 at prep"),
                ("move", start, "approach the recording start"),
                ("trajectory", plan, f"replay {recording.name}"),
                ("move", prep_at(end[0]), "retract to prep at the final J1"),
                ("move", prep, "back to prep"),
            ],
        }
        self.get_logger().info(
            f"Replaying {recording.name}: {len(plan)} points over {plan[-1][0]:.1f} s"
        )
        self._replay_next_step()
        return True

    def _replay_next_step(self) -> None:
        if self._replay is None:
            return
        if self.machine.layer3_state != "REPLAYING":
            self._replay = None
            self._set_stir_phase("")
            return
        if not self._replay["steps"]:
            name = self._replay["name"]
            self._replay = None
            self._set_stir_phase("")
            self._apply_result(self.machine.on_replay_complete(True, name), internal=True)
            return
        kind, payload, label = self._replay["steps"].pop(0)
        self._replay["label"] = label
        self.get_logger().info(f"Replay step: {label}")
        self._set_stir_phase("REPLAY_RUN" if kind == "trajectory" else REPLAY_PHASES.get(label, "REPLAY"))
        if kind == "move":
            self._send_replay_move(payload)
        else:
            self._send_replay_trajectory(payload)

    def _replay_failed(self, detail: str) -> None:
        if self._replay is None:
            return
        label = self._replay.get("label", "")
        self._replay = None
        self._set_stir_phase("")
        self._apply_result(
            self.machine.on_replay_complete(False, f"{label}: {detail}"), internal=True
        )

    def _send_replay_move(self, positions: Sequence[float]) -> None:
        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        constraints = Constraints()
        for joint, position in zip(JOINT_NAMES, positions):
            constraint = JointConstraint()
            constraint.joint_name = joint
            constraint.position = float(position)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints = [constraints]
        goal = MoveGroup.Goal()
        goal.request = request

        def on_response(future):
            try:
                handle = future.result()
            except Exception as exc:  # noqa: BLE001
                self._replay_failed(f"MoveIt goal error: {exc}")
                return
            if not handle.accepted:
                self._replay_failed("MoveIt rejected the joint goal")
                return
            self._active_move_goal = handle
            if self.machine.layer2_state == "EMERGENCY_STOP":
                self._request_active_move_cancel("replay goal accepted after ESTOP")
            handle.get_result_async().add_done_callback(on_result)

        def on_result(future):
            self._active_move_goal = None
            self._move_cancel_in_flight = False
            try:
                code = int(future.result().result.error_code.val)
            except Exception as exc:  # noqa: BLE001
                self._replay_failed(f"MoveIt result error: {exc}")
                return
            if code != 1:
                self._replay_failed(f"MoveIt error_code={code}")
                return
            self._replay_next_step()

        self.move_client.send_goal_async(goal).add_done_callback(on_response)

    def _send_replay_trajectory(self, plan: Sequence) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        for t, positions in plan:
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in positions]
            stamp = float(t) + REPLAY_LEAD_IN_SEC
            point.time_from_start = DurationMsg(
                sec=int(stamp), nanosec=int(round((stamp % 1.0) * 1e9)) % 1_000_000_000
            )
            goal.trajectory.points.append(point)

        def on_response(future):
            try:
                handle = future.result()
            except Exception as exc:  # noqa: BLE001
                self._replay_failed(f"trajectory goal error: {exc}")
                return
            if not handle.accepted:
                self._replay_failed("trajectory bridge rejected the replay")
                return
            self._active_replay_goal = handle
            if self.machine.layer2_state == "EMERGENCY_STOP":
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(on_result)

        def on_result(future):
            self._active_replay_goal = None
            try:
                wrapped = future.result()
                code = int(wrapped.result.error_code)
                status = int(wrapped.status)
            except Exception as exc:  # noqa: BLE001
                self._replay_failed(f"trajectory result error: {exc}")
                return
            if status != 4 or code != 0:   # GoalStatus.STATUS_SUCCEEDED
                self._replay_failed(f"trajectory status={status} error_code={code}")
                return
            self._replay_next_step()

        self.trajectory_client.send_goal_async(goal).add_done_callback(on_response)

    def _cancel_replay(self, context: str) -> None:
        self._replay = None
        self._set_stir_phase("")
        if self._active_replay_goal is not None:
            self.get_logger().warning(f"Cancelling replay trajectory: {context}")
            self._active_replay_goal.cancel_goal_async()
            self._active_replay_goal = None

    def _defer_effect(self, effect: Effect) -> None:
        if any(
            pending.effect.name == effect.name
            and dict(pending.effect.data) == dict(effect.data)
            for pending in self._pending_effects
        ):
            return
        self._pending_effects.append(
            _PendingEffect(effect, time.monotonic() + self._dependency_timeout_sec)
        )
        self.get_logger().warning(
            f"Dependency not ready for {effect.name}; retrying for "
            f"{self._dependency_timeout_sec:.1f}s"
        )

    def _retry_pending_effects(self) -> None:
        if not self._pending_effects:
            return
        now = time.monotonic()
        pending_items = self._pending_effects
        self._pending_effects = []
        for pending in pending_items:
            if self.machine.layer2_state == "EMERGENCY_STOP":
                return
            if now > pending.deadline:
                self._apply_result(
                    self.machine.request_estop(
                        f"dependency timeout while executing {pending.effect.name}"
                    ),
                    internal=True,
                )
                return
            if not self._execute_effect(pending.effect):
                self._pending_effects.append(pending)

    def _finish_calibration_once(self) -> None:
        if self._calibration_timer is not None:
            self._calibration_timer.cancel()
            self._calibration_timer = None
        # motor_init publishes motors_ready only after encoder initialization;
        # CALIBRATING records the operator acknowledgement of that completed work.
        self._apply_result(
            self.machine.on_calibration_complete(
                self._motors_ready,
                "" if self._motors_ready else "motor_init has not reported motors_ready",
            ),
            internal=True,
        )

    # ── drive re-initialisation (CALIBRATING after feedback loss) ──────────

    REINIT_SETTLE_SEC = 2.0
    REINIT_SETTLE_MOVE_LIMIT = 0.01
    REINIT_SERVICE_TIMEOUT_SEC = 5.0
    REINIT_VERIFY_SEC = 2.0
    REINIT_VERIFY_TOLERANCE = 0.05

    def _start_drive_reinit(self) -> bool:
        if self._reinit is not None:
            return True
        if self._release_teach_controller():
            # Still publishing hold commands after a lost drive; retried every 0.25 s.
            return False
        try:
            from candle_ros2.msg import MotionCmd
            from candle_ros2.srv import Generic, SetMode
        except ImportError as exc:
            self._finish_drive_reinit(
                False,
                f"candle_ros2 is not importable ({exc}); start the state manager "
                "with motor_test_ws sourced",
            )
            return True
        if self._md_clients is None:
            self._md_clients = {
                "disable": self.create_client(Generic, "/md/disable"),
                "zero": self.create_client(Generic, "/md/zero"),
                "set_mode": self.create_client(SetMode, "/md/set_mode"),
                "enable": self.create_client(Generic, "/md/enable"),
                "Generic": Generic,
                "SetMode": SetMode,
            }
            self._md_motion_pub = self.create_publisher(MotionCmd, "/md/motion_command", 10)
            self._md_motion_type = MotionCmd
        now = time.monotonic()
        self._reinit = {
            "stage": "SETTLE",
            "stage_started": now,
            "baseline": None,
            "future": None,
        }
        self.get_logger().warning(
            "Drive re-initialisation: keep the arm still at the home markers for "
            f"{self.REINIT_SETTLE_SEC:.0f}s"
        )
        self._reinit_timer = self.create_timer(0.1, self._drive_reinit_tick)
        return True

    def _abort_drive_reinit(self) -> None:
        if self._reinit_timer is not None:
            self._reinit_timer.cancel()
            self._reinit_timer = None
        self._reinit = None

    def _finish_drive_reinit(self, success: bool, detail: str = "") -> None:
        self._abort_drive_reinit()
        # Feedback paused during the sequence; start the loss detector afresh.
        self._drive_monitor = DriveFeedbackMonitor(self._drive_ids, now=time.monotonic())
        self._drive_loss_reported = False
        if success:
            self._last_joint_target = None
            self.get_logger().info("Drive re-initialisation complete: zeroed at home and enabled")
        else:
            self.get_logger().error(f"Drive re-initialisation failed: {detail}")
        self._apply_result(
            self.machine.on_calibration_complete(success, detail),
            internal=True,
        )

    def _reinit_enter(self, stage: str) -> None:
        assert self._reinit is not None
        self._reinit["stage"] = stage
        self._reinit["stage_started"] = time.monotonic()
        self._reinit["future"] = None
        self.get_logger().info(f"Drive re-initialisation: {stage}")

    def _reinit_call(self, name: str, request) -> Optional[bool]:
        """Drive one service call; True/False when finished, None while pending."""
        assert self._reinit is not None and self._md_clients is not None
        elapsed = time.monotonic() - self._reinit["stage_started"]
        future = self._reinit["future"]
        if future is None:
            client = self._md_clients[name]
            if not client.service_is_ready():
                if elapsed > self.REINIT_SERVICE_TIMEOUT_SEC:
                    self._finish_drive_reinit(False, f"/md/{name} service not available")
                    return False
                return None
            self._reinit["future"] = client.call_async(request)
            return None
        if not future.done():
            if elapsed > self.REINIT_SERVICE_TIMEOUT_SEC:
                self._finish_drive_reinit(False, f"/md/{name} did not answer")
                return False
            return None
        try:
            success = list(future.result().success)
        except Exception as exc:  # noqa: BLE001 - report any service error
            self._finish_drive_reinit(False, f"/md/{name} error: {exc}")
            return False
        if len(success) != len(self._drive_ids) or not all(success):
            self._finish_drive_reinit(False, f"/md/{name} success={success}")
            return False
        return True

    def _send_hold_zero(self) -> None:
        message = self._md_motion_type()
        message.device_ids = list(self._drive_ids)
        message.target_position = [0.0] * len(self._drive_ids)
        message.target_velocity = [0.0] * len(self._drive_ids)
        message.target_torque = [0.0] * len(self._drive_ids)
        self._md_motion_pub.publish(message)

    def _drive_reinit_tick(self) -> None:
        if self._reinit is None:
            return
        if self.machine.layer2_state != "CALIBRATING":
            self._abort_drive_reinit()
            return
        now = time.monotonic()
        stage = self._reinit["stage"]
        elapsed = now - self._reinit["stage_started"]
        clients = self._md_clients
        assert clients is not None
        ids = list(self._drive_ids)

        if stage == "SETTLE":
            positions = self._drive_monitor.fresh_positions(now, 0.3)
            if positions is None:
                if elapsed > self.REINIT_SETTLE_SEC + 3.0:
                    lost = list(self._drive_monitor.lost(now))
                    self._finish_drive_reinit(False, f"drives {lost} are not answering")
                return
            if self._reinit["baseline"] is None:
                self._reinit["baseline"] = positions
                self._reinit["stage_started"] = now
                return
            moved = [
                (drive_id, abs(current - base))
                for drive_id, current, base in zip(ids, positions, self._reinit["baseline"])
                if abs(current - base) > self.REINIT_SETTLE_MOVE_LIMIT
            ]
            if moved:
                drive_id, distance = moved[0]
                self._finish_drive_reinit(
                    False,
                    f"drive {drive_id} moved {distance:.3f} rad during the settle check; "
                    "rest the arm at the home markers and retry",
                )
                return
            if elapsed >= self.REINIT_SETTLE_SEC:
                self._reinit_enter("DISABLE")
            return
        if stage == "DISABLE":
            done = self._reinit_call("disable", clients["Generic"].Request(device_ids=ids))
            if done:
                self._reinit_enter("ZERO")
            return
        if stage == "ZERO":
            done = self._reinit_call("zero", clients["Generic"].Request(device_ids=ids))
            if done:
                self._reinit_enter("SET_MODE")
            return
        if stage == "SET_MODE":
            request = clients["SetMode"].Request(
                device_ids=ids, mode=["POSITION_PID"] * len(ids)
            )
            done = self._reinit_call("set_mode", request)
            if done:
                self._reinit_enter("HOLD")
            return
        if stage == "HOLD":
            # After zeroing, the home pose is 0 on every drive: make 0 the
            # target before enabling so no drive jumps to a stale target.
            self._send_hold_zero()
            if elapsed >= 0.3:
                self._reinit_enter("ENABLE")
            return
        if stage == "ENABLE":
            self._send_hold_zero()
            done = self._reinit_call("enable", clients["Generic"].Request(device_ids=ids))
            if done:
                self._reinit_enter("VERIFY")
            return
        if stage == "VERIFY":
            positions = self._drive_monitor.fresh_positions(now, 0.3)
            if positions is not None and self._drive_monitor.last_good and min(
                self._drive_monitor.last_good.get(drive_id, 0.0) for drive_id in ids
            ) > self._reinit["stage_started"] and all(
                abs(value) <= self.REINIT_VERIFY_TOLERANCE for value in positions
            ):
                self._finish_drive_reinit(True)
                return
            if elapsed > self.REINIT_VERIFY_SEC:
                detail = (
                    "no fresh feedback from every drive after enable"
                    if positions is None
                    else f"positions after zero are not near 0: {[round(v, 3) for v in positions]}"
                )
                self._finish_drive_reinit(False, detail)

    def _send_joint_pose_goal(self, pose_key: str) -> bool:
        if (
            not self.move_client.server_is_ready()
            or self._active_move_goal is not None
            or self._active_stir_goal is not None
        ):
            # An atomic stir rotation is never cancelled; wait for it to end.
            return False
        positions = self.pose_config.poses.get(pose_key)
        if positions is None:
            self._apply_result(
                self.machine.request_estop(f"unknown configured pose: {pose_key}"),
                internal=True,
            )
            return True

        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.5
        request.max_acceleration_scaling_factor = 0.5
        constraints = Constraints()
        for name, position in zip(JOINT_NAMES, positions):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(position)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints = [constraints]
        goal = MoveGroup.Goal()
        goal.request = request
        future = self.move_client.send_goal_async(goal)
        future.add_done_callback(self._on_move_goal_response)
        self.get_logger().info(
            f"Sent MoveIt joint goal {pose_key}: {[round(v, 4) for v in positions]}"
        )
        return True

    def _on_move_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._finish_arm_motion(False, f"MoveIt goal error: {exc}")
            return
        if not goal_handle.accepted:
            self._finish_arm_motion(False, "MoveIt rejected joint goal")
            return
        if self.machine.layer2_state == "EMERGENCY_STOP":
            self._active_move_goal = goal_handle
            goal_handle.get_result_async().add_done_callback(self._on_move_goal_result)
            self._request_active_move_cancel("goal accepted after ESTOP")
            return
        self._active_move_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_move_goal_result)

    def _on_move_goal_result(self, future) -> None:
        try:
            wrapped = future.result()
            error_code = int(wrapped.result.error_code.val)
            success = error_code == 1
            detail = f"MoveIt error_code={error_code}"
        except Exception as exc:
            success = False
            detail = f"MoveIt result error: {exc}"
        self._active_move_goal = None
        self._move_cancel_in_flight = False
        self._finish_arm_motion(success, detail)

    def _finish_arm_motion(self, success: bool, detail: str) -> None:
        if not success:
            self.get_logger().error(detail)
        previous_layer3 = self.machine.layer3_state
        result = self.machine.on_arm_motion_complete(success)
        if (
            success
            and result.accepted
            and previous_layer3 != "OVER_POT"
            and self.machine.layer3_state == "OVER_POT"
        ):
            self._over_pot_arrival_joint_sequence = self._joint_state_sequence
            self._stir_start_ready = False
            self._set_stir_phase("")
        self._apply_result(result, internal=True)

    @staticmethod
    def _make_stir_pose(angle: float) -> Pose:
        pose = Pose()
        pose.position.x = STIR_CENTER[0] + STIR_RADIUS * math.cos(angle)
        pose.position.y = STIR_CENTER[1] + STIR_RADIUS * math.sin(angle)
        pose.position.z = STIR_CENTER[2]
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ) = STIR_ORIENTATION
        return pose

    def _set_stir_phase(self, phase: str) -> None:
        if phase == self._stir_phase:
            return
        self._stir_phase = phase
        self.get_logger().info(f"Operation phase: {phase or 'IDLE'}")
        self._publish_state()

    def _cancel_stir_start_timer(self) -> None:
        if self._stir_start_timer is not None:
            self._stir_start_timer.cancel()
            self._stir_start_timer = None

    def _cancel_stir_feedback_timer(self) -> None:
        if self._stir_feedback_timer is not None:
            self._stir_feedback_timer.cancel()
            self._stir_feedback_timer = None

    def _arm_stir_start_timeout(self, timeout_sec: float, stage: str) -> None:
        self._cancel_stir_start_timer()
        self._stir_start_timer = self.create_timer(
            timeout_sec,
            lambda: self._on_stir_start_timeout(stage),
        )

    def _on_stir_start_timeout(self, stage: str) -> None:
        self._cancel_stir_start_timer()
        if self.machine.layer3_state != "STIRRING":
            return
        if stage == "IK" and not self._stir_ik_in_flight:
            return
        if stage == "MOVE" and not self._stir_start_goal_in_flight:
            return
        self._stir_ik_in_flight = False
        self._stir_start_goal_in_flight = False
        self._request_active_move_cancel(f"stir-start {stage.lower()} timeout")
        self._fail_stir_start(f"{stage.lower()} timeout")

    def _request_active_move_cancel(self, context: str) -> bool:
        if self._active_move_goal is None or self._move_cancel_in_flight:
            return False
        self._move_cancel_in_flight = True
        self.get_logger().warning(f"Cancelling active MoveGroup goal: {context}")
        self._active_move_goal.cancel_goal_async().add_done_callback(
            lambda future: self._on_active_move_cancel_response(future, context)
        )
        return True

    def _on_active_move_cancel_response(self, future, context: str) -> None:
        self._move_cancel_in_flight = False
        try:
            response = future.result()
            accepted = bool(response.goals_canceling)
        except Exception as exc:
            self.get_logger().error(
                f"MoveGroup cancel response error ({context}): {exc}"
            )
            return
        if accepted:
            self.get_logger().warning(f"MoveGroup cancel accepted: {context}")
        else:
            self.get_logger().error(f"MoveGroup cancel rejected: {context}")

    def _fail_stir_start(self, reason: str) -> None:
        self._cancel_stir_start_timer()
        self._cancel_stir_feedback_timer()
        self._stir_ik_in_flight = False
        self._stir_start_goal_in_flight = False
        self._stir_start_ready = False
        self._set_stir_phase("STIR_START_FAILED")
        self.get_logger().error(f"Failed to reach stirring start pose: {reason}")
        self._finish_stir_rotation(False)

    def _start_stir_rotation(self, direction: str) -> bool:
        if self._inter_rotation_waiting:
            stop_result = self.machine.complete_stir_boundary_if_stop_requested()
            if stop_result is not None:
                self._clear_inter_rotation_wait()
                self._stir_start_ready = False
                self._apply_result(stop_result, internal=True)
                self._set_stir_phase("")
                return True
            now = time.monotonic()
            if not inter_rotation_feedback_ready(
                self._joint_state,
                self._joint_state_received_at,
                now,
                self._joint_state_sequence,
                self._inter_rotation_feedback_sequence,
                self._inter_rotation_ready_at,
            ):
                if now >= self._inter_rotation_ready_at:
                    self._clear_inter_rotation_wait()
                    self._fail_stir_start(
                        "no fresh joint feedback during 2.0s inter-rotation settle"
                    )
                    return True
                self._set_stir_phase("WAITING_FOR_ROTATION_SETTLE")
                return False
            self._clear_inter_rotation_wait()
        if (
            not self.cartesian_client.service_is_ready()
            or not self.trajectory_client.server_is_ready()
            or self._active_stir_goal is not None
            or self._cartesian_request_in_flight
        ):
            return False
        if not self._joint_state_ready_after(
            self._over_pot_arrival_joint_sequence
        ):
            return False
        self._stir_cartesian_attempt = 0
        self._stir_cartesian_direction = direction
        if not self._stir_start_ready:
            if (
                not self.ik_client.service_is_ready()
                or not self.move_client.server_is_ready()
                or self._active_move_goal is not None
            ):
                self._set_stir_phase("WAITING_FOR_STIR_START_DEPENDENCIES")
                return False
            return self._request_stir_start_ik()
        self._set_stir_phase("PLANNING_STIR_PATH")
        return self._request_stir_cartesian_path(direction)

    def _clear_inter_rotation_wait(self) -> None:
        self._inter_rotation_waiting = False
        self._inter_rotation_feedback_sequence = -1
        self._inter_rotation_ready_at = 0.0

    def _request_stir_start_ik(self) -> bool:
        if self._stir_ik_in_flight or self._stir_start_goal_in_flight:
            return False
        request = GetPositionIK.Request()
        request.ik_request.group_name = "arm"
        target = PoseStamped()
        target.header.frame_id = "base_link"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose = self._make_stir_pose(0.0)
        request.ik_request.pose_stamped = target
        request.ik_request.timeout.sec = 1
        self._stir_ik_in_flight = True
        self._set_stir_phase("COMPUTING_STIR_START_IK")
        self._arm_stir_start_timeout(STIR_IK_TIMEOUT_SEC, "IK")
        self.ik_client.call_async(request).add_done_callback(
            self._on_stir_start_ik
        )
        return True

    def _on_stir_start_ik(self, future) -> None:
        if not self._stir_ik_in_flight:
            return
        self._stir_ik_in_flight = False
        self._cancel_stir_start_timer()
        if self.machine.layer3_state != "STIRRING":
            return
        try:
            response = future.result()
            if response is None or int(response.error_code.val) != 1:
                code = "none" if response is None else int(response.error_code.val)
                self._fail_stir_start(f"IK failed with error_code={code}")
                return
            positions = ordered_joint_positions(response.solution.joint_state)
        except Exception as exc:
            self._fail_stir_start(f"IK response error: {exc}")
            return
        self._send_stir_start_goal(positions)

    def _send_stir_start_goal(self, positions: Sequence[float]) -> None:
        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.5
        request.max_acceleration_scaling_factor = 0.5
        constraints = Constraints()
        for name, position in zip(JOINT_NAMES, positions):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(position)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints = [constraints]
        goal = MoveGroup.Goal()
        goal.request = request
        self._stir_start_goal_in_flight = True
        self._set_stir_phase("MOVING_TO_STIR_START")
        self._arm_stir_start_timeout(STIR_START_MOVE_TIMEOUT_SEC, "MOVE")
        self.move_client.send_goal_async(goal).add_done_callback(
            self._on_stir_start_goal_response
        )

    def _on_stir_start_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            if self._stir_start_goal_in_flight:
                self._fail_stir_start(f"MoveGroup goal error: {exc}")
            return
        if not self._stir_start_goal_in_flight:
            if goal_handle.accepted:
                self._active_move_goal = goal_handle
                goal_handle.get_result_async().add_done_callback(
                    self._on_stir_start_goal_result
                )
                self._request_active_move_cancel("late stir-start goal")
            return
        if not goal_handle.accepted:
            self._fail_stir_start("MoveGroup rejected the stir-start goal")
            return
        self._active_move_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(
            self._on_stir_start_goal_result
        )

    def _on_stir_start_goal_result(self, future) -> None:
        if not self._stir_start_goal_in_flight:
            self._active_move_goal = None
            self._move_cancel_in_flight = False
            return
        self._stir_start_goal_in_flight = False
        self._active_move_goal = None
        self._cancel_stir_start_timer()
        try:
            wrapped = future.result()
            error_code = int(wrapped.result.error_code.val)
        except Exception as exc:
            self._fail_stir_start(f"MoveGroup result error: {exc}")
            return
        if error_code != 1:
            self._fail_stir_start(f"MoveGroup failed with error_code={error_code}")
            return
        self._stir_request_joint_sequence = self._joint_state_sequence
        self._stir_feedback_deadline = (
            time.monotonic() + STIR_START_FEEDBACK_TIMEOUT_SEC
        )
        self._set_stir_phase("WAITING_FOR_STIR_START_FEEDBACK")
        self._cancel_stir_feedback_timer()
        self._stir_feedback_timer = self.create_timer(
            0.05,
            self._wait_for_stir_start_feedback,
        )

    def _wait_for_stir_start_feedback(self) -> None:
        if self.machine.layer3_state != "STIRRING":
            self._cancel_stir_feedback_timer()
            return
        if self._joint_state_ready_after(self._stir_request_joint_sequence):
            self._cancel_stir_feedback_timer()
            self._stir_start_ready = True
            self._set_stir_phase("PLANNING_STIR_PATH")
            if not self._request_stir_cartesian_path(
                self._stir_cartesian_direction
            ):
                self._fail_stir_start("fresh feedback could not seed Cartesian path")
            return
        if time.monotonic() >= self._stir_feedback_deadline:
            self._fail_stir_start("fresh joint feedback timeout")

    def _joint_state_ready_after(self, minimum_sequence: int) -> bool:
        return joint_state_is_newer_complete_and_fresh(
            self._joint_state,
            self._joint_state_received_at,
            time.monotonic(),
            self._joint_state_sequence,
            minimum_sequence,
        )

    def _request_stir_cartesian_path(self, direction: str) -> bool:
        if not self._joint_state_ready_after(self._stir_request_joint_sequence):
            return False
        self._set_stir_phase("PLANNING_STIR_PATH")
        start_joint_state = ordered_planning_joint_state(self._joint_state)

        sign = -1.0 if direction == "CW" else 1.0
        request = GetCartesianPath.Request()
        request.header.frame_id = "base_link"
        request.header.stamp = self.get_clock().now().to_msg()
        request.group_name = "arm"
        request.link_name = ARM.tip_link  # link5 on five axes; tcp on six (stir poses are five-axis values)
        request.waypoints = [
            self._make_stir_pose(sign * 2.0 * math.pi * index / STIR_STEPS)
            for index in range(STIR_STEPS + 1)
        ]
        request.max_step = STIR_EEF_STEP
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        request.start_state.joint_state = start_joint_state
        request.start_state.is_diff = False
        self._stir_cartesian_attempt += 1
        self._stir_request_joint_sequence = self._joint_state_sequence
        self._cartesian_request_in_flight = True
        self.cartesian_client.call_async(request).add_done_callback(
            self._on_cartesian_path
        )
        return True

    def _on_cartesian_path(self, future) -> None:
        self._cartesian_request_in_flight = False
        if self.machine.layer3_state != "STIRRING":
            return
        try:
            response = future.result()
        except Exception as exc:
            self._retry_or_fail_cartesian(f"service error: {exc}")
            return
        if response is None or float(response.fraction) < 0.9:
            fraction = 0.0 if response is None else float(response.fraction)
            self._retry_or_fail_cartesian(
                f"path only {fraction * 100.0:.1f}% complete"
            )
            return
        trajectory = response.solution.joint_trajectory
        self._scale_trajectory_duration(trajectory, STIR_ROTATION_DURATION_SEC)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        self._set_stir_phase("EXECUTING_STIR_ROTATION")
        self.trajectory_client.send_goal_async(goal).add_done_callback(
            self._on_stir_goal_response
        )

    def _retry_or_fail_cartesian(self, reason: str) -> None:
        if not cartesian_attempt_can_retry(self._stir_cartesian_attempt):
            self.get_logger().error(
                f"Cartesian stirring failed after {self._stir_cartesian_attempt} "
                f"attempts: {reason}"
            )
            self._finish_stir_rotation(False)
            return
        self.get_logger().warning(
            f"Cartesian stirring attempt {self._stir_cartesian_attempt} failed "
            f"({reason}); retrying once after "
            f"{STIR_CARTESIAN_RETRY_DELAY_SEC:.1f}s"
        )
        self._set_stir_phase("WAITING_FOR_CARTESIAN_RETRY")
        self._cancel_stir_retry_timer()
        self._stir_retry_timer = self.create_timer(
            STIR_CARTESIAN_RETRY_DELAY_SEC,
            self._retry_stir_cartesian_once,
        )

    def _retry_stir_cartesian_once(self) -> None:
        self._cancel_stir_retry_timer()
        if self.machine.layer3_state != "STIRRING":
            return
        if not self._request_stir_cartesian_path(self._stir_cartesian_direction):
            self.get_logger().error(
                "Cartesian stirring retry has no newer complete joint state"
            )
            self._finish_stir_rotation(False)

    def _cancel_stir_retry_timer(self) -> None:
        if self._stir_retry_timer is not None:
            self._stir_retry_timer.cancel()
            self._stir_retry_timer = None

    @staticmethod
    def _scale_trajectory_duration(trajectory, target_duration_sec: float) -> None:
        if not trajectory.points:
            return
        last = trajectory.points[-1].time_from_start
        original_ns = int(last.sec) * 1_000_000_000 + int(last.nanosec)
        target_ns = max(1, int(target_duration_sec * 1_000_000_000))
        if original_ns <= 0:
            denominator = max(1, len(trajectory.points) - 1)
            for index, point in enumerate(trajectory.points):
                scaled_ns = target_ns * index // denominator
                point.time_from_start.sec = scaled_ns // 1_000_000_000
                point.time_from_start.nanosec = scaled_ns % 1_000_000_000
            return
        for point in trajectory.points:
            duration = point.time_from_start
            current_ns = int(duration.sec) * 1_000_000_000 + int(duration.nanosec)
            scaled_ns = current_ns * target_ns // original_ns
            duration.sec = scaled_ns // 1_000_000_000
            duration.nanosec = scaled_ns % 1_000_000_000

    def _on_stir_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Stir trajectory goal error: {exc}")
            self._finish_stir_rotation(False)
            return
        if not goal_handle.accepted:
            self.get_logger().error("Stir trajectory controller rejected the rotation")
            self._finish_stir_rotation(False)
            return
        self._active_stir_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_stir_goal_result)

    def _on_stir_goal_result(self, future) -> None:
        try:
            wrapped = future.result()
            error_code = int(wrapped.result.error_code)
            success = error_code == FollowJointTrajectory.Result.SUCCESSFUL
        except Exception as exc:
            self.get_logger().error(f"Stir trajectory result error: {exc}")
            success = False
        self._active_stir_goal = None
        self._finish_stir_rotation(success)

    def _finish_stir_rotation(self, success: bool) -> None:
        self._cancel_stir_retry_timer()
        self._cartesian_request_in_flight = False
        result = self.machine.on_stir_rotation_complete(success)
        continues_stirring = (
            success
            and self.machine.layer3_state == "STIRRING"
            and any(effect.name == "START_STIR_ROTATION" for effect in result.effects)
        )
        if continues_stirring:
            self._stir_start_ready = False
            self._inter_rotation_waiting = True
            self._inter_rotation_feedback_sequence = self._joint_state_sequence
            self._inter_rotation_ready_at = (
                time.monotonic() + STIR_INTER_ROTATION_SETTLE_SEC
            )
            self._set_stir_phase("WAITING_FOR_ROTATION_SETTLE")
        self._apply_result(result, internal=True)
        if self.machine.layer3_state != "STIRRING":
            self._clear_inter_rotation_wait()
            self._stir_start_ready = False
            if success:
                self._set_stir_phase("")

    def destroy_node(self) -> bool:
        if self._calibration_timer is not None:
            self._calibration_timer.cancel()
        self._cancel_stir_retry_timer()
        self._cancel_stir_start_timer()
        self._cancel_stir_feedback_timer()
        self._abort_drive_reinit()
        if rclpy.ok():
            if self._active_move_goal is not None:
                self._active_move_goal.cancel_goal_async()
        return super().destroy_node()


def main(args: Optional[Iterable[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[SystemStateManager] = None
    try:
        node = SystemStateManager()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
