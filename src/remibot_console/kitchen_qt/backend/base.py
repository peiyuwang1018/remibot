"""Qt backend interface."""

from __future__ import annotations

from abc import abstractmethod
from dataclasses import dataclass
from typing import Any, Callable

from PySide6.QtCore import QObject, Signal


class ArmBackend(QObject):
    state_changed = Signal()
    visualization_frame = Signal(object)
    # (action, accepted, message) for /remibot/recording/{start,end}_segment.
    segment_service_result = Signal(str, bool, str)

    name = "base"

    def request_segment(self, action: str) -> None:
        """Ask the data recorder to start or end a segment.

        Results arrive on ``segment_service_result``. Backends without a
        recorder report that the service is unavailable.
        """
        self.segment_service_result.emit(
            action, False, f"recording service unavailable in {self.name} backend"
        )

    @abstractmethod
    def start(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def stop(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def set_estop(self, enabled: bool) -> None:
        raise NotImplementedError

    @abstractmethod
    def request_mode(self, mode: str) -> None:
        raise NotImplementedError

    @abstractmethod
    def request_control_authority(self, source: str) -> None:
        raise NotImplementedError

    @abstractmethod
    def start_homing(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def enter_teaching(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def exit_teaching(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def set_recording(self, enabled: bool) -> None:
        raise NotImplementedError

    @abstractmethod
    def send_joint_target(self, joint: str, target_rad: float) -> None:
        raise NotImplementedError

    @abstractmethod
    def preview_joint_targets(self, targets_rad: dict[str, float]) -> None:
        raise NotImplementedError

    @abstractmethod
    def execute_joint_targets(self, targets_rad: dict[str, float]) -> None:
        raise NotImplementedError

    @abstractmethod
    def write_pid(self, joint: str, kp: float, ki: float, kd: float) -> dict[str, Any]:
        raise NotImplementedError

    @abstractmethod
    def run_step_test(self, joint: str, amplitude: float) -> None:
        raise NotImplementedError

    @abstractmethod
    def identify_tool(self, tool: str) -> None:
        raise NotImplementedError


@dataclass(frozen=True)
class SystemStateSnapshot:
    layer2_state: str
    layer3_state: str | None
    current_tool: int
    mode: str
    emergency_stop: bool
    operation_phase: str = ""
    estop_reason: str = ""
    calibration_valid: bool = False
    drive_reinit_required: bool = False
    teach_recording: bool = False
    shutting_down: bool = False
    replay_name: str = ""          # recording being replayed (READY.REPLAYING)
    replay_lead_in: float = 0.0    # s from REPLAY_RUN to the first trajectory point
    simulated: bool = False        # no drives: mock profile (MoveIt fake hardware) or --backend mock
    manual_jog: str = "JOINT"      # MANUAL jog frame: JOINT (per joint) or TOOL (the gripper in 6 DOF)
    off_pose: bool = False         # jogged away from the pose layer3_state names; request it to go back


StateCallback = Callable[[SystemStateSnapshot], None]
RequestResultCallback = Callable[[bool, str], None]


class StateBackend(QObject):
    """State-machine interface shared by mock and future ROS2 drivers."""

    @abstractmethod
    def request_transition(self, target_state: str, name: str = "") -> tuple[bool, str]:
        """name: optional argument of the transition, e.g. the recording for REPLAYING."""
        raise NotImplementedError

    @abstractmethod
    def request_estop(self) -> tuple[bool, str]:
        raise NotImplementedError

    @abstractmethod
    def reset_from_estop(self) -> tuple[bool, str]:
        raise NotImplementedError

    @abstractmethod
    def toggle_mode(self) -> tuple[bool, str]:
        raise NotImplementedError

    @abstractmethod
    def subscribe_state(self, callback: StateCallback) -> None:
        raise NotImplementedError

    @abstractmethod
    def state_snapshot(self) -> SystemStateSnapshot:
        raise NotImplementedError

    def preview_trajectory(self, joint_names, times, positions) -> tuple[bool, str]:
        """Show a joint trajectory in RViz without moving the arm (times in s from 0,
        positions in rad, one row per time). Only the ROS backend can do this."""
        return False, "RViz preview needs the ROS state backend (--backend ros2_state)"

    def subscribe_request_result(self, callback: RequestResultCallback) -> None:
        """Subscribe to asynchronous results; synchronous backends may ignore it."""
