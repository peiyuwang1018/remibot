"""ROS2 state-machine adapter for the hardware operator-console profile."""

from __future__ import annotations

import json
import time
import uuid
from dataclasses import dataclass
from threading import Lock, Thread
from typing import Callable, Optional

from PySide6.QtCore import QTimer, Signal

from .base import (
    RequestResultCallback,
    StateBackend,
    StateCallback,
    SystemStateSnapshot,
)


@dataclass(frozen=True)
class PendingTransition:
    request_id: str
    target: str
    direction: str
    deadline: float


class TransitionRequestTracker:
    """Generate request IDs and match results without blocking the Qt thread."""

    def __init__(
        self,
        timeout_sec: float = 5.0,
        *,
        id_factory: Callable[[], str] | None = None,
        max_pending: int = 64,
    ) -> None:
        if timeout_sec <= 0.0:
            raise ValueError("timeout_sec must be positive")
        self.timeout_sec = float(timeout_sec)
        self.id_factory = id_factory or (lambda: uuid.uuid4().hex)
        self.max_pending = int(max_pending)
        self._pending: dict[str, PendingTransition] = {}

    def issue(self, target: str, direction: str, now: float) -> PendingTransition:
        if len(self._pending) >= self.max_pending:
            raise RuntimeError("too many transition requests are awaiting results")
        for _attempt in range(4):
            request_id = str(self.id_factory())
            if request_id and request_id not in self._pending:
                break
        else:
            raise RuntimeError("could not generate a unique transition request_id")
        pending = PendingTransition(
            request_id=request_id,
            target=target,
            direction=direction,
            deadline=float(now) + self.timeout_sec,
        )
        self._pending[request_id] = pending
        return pending

    def resolve(self, request_id: str) -> Optional[PendingTransition]:
        return self._pending.pop(request_id, None)

    def cancel(self, request_id: str) -> None:
        self._pending.pop(request_id, None)

    def expire(self, now: float) -> list[PendingTransition]:
        expired = [
            pending
            for pending in self._pending.values()
            if float(now) >= pending.deadline
        ]
        for pending in expired:
            self._pending.pop(pending.request_id, None)
        return expired

    def clear(self) -> list[PendingTransition]:
        pending = list(self._pending.values())
        self._pending.clear()
        return pending

    def __len__(self) -> int:
        return len(self._pending)


PREVIEW_TOPIC = "/display_planned_path"   # MotionPlanning display, "Planned Path" in moveit.rviz
PREVIEW_MODEL = "kitchen_arm"
PREVIEW_MAX_POINTS = 6000


class Ros2StateDriver(StateBackend):
    """Bridge system-state JSON topics into the synchronous-looking GUI API."""

    name = "ros2_state"
    _snapshot_received = Signal(object)
    _request_completed = Signal(bool, str)

    def __init__(
        self,
        *,
        request_timeout_sec: float = 5.0,
        monotonic_fn: Callable[[], float] = time.monotonic,
    ) -> None:
        super().__init__()
        self.available = False
        self._monotonic = monotonic_fn
        self._tracker = TransitionRequestTracker(request_timeout_sec)
        self._tracker_lock = Lock()
        self._callbacks: list[StateCallback] = []
        self._result_callbacks: list[RequestResultCallback] = []
        self._snapshot = SystemStateSnapshot("BOOT", None, 0, "AUTO", False)
        self._snapshot_received.connect(self._deliver_snapshot)
        self._request_completed.connect(self._deliver_request_result)

        self._timeout_timer = QTimer(self)
        self._timeout_timer.setInterval(100)
        self._timeout_timer.timeout.connect(self._check_request_timeouts)

        self.rclpy = None
        self.node = None
        self.executor = None
        self.executor_thread: Optional[Thread] = None
        self.command_pub = None
        self._String = None
        self._owns_rclpy = False
        self.preview_pub = None
        self._preview_msgs = None
        self._preview_error = "RViz preview not started"

    @property
    def pending_request_count(self) -> int:
        with self._tracker_lock:
            return len(self._tracker)

    def start(self) -> None:
        if self.available:
            return
        try:
            import rclpy
            from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String
        except ImportError as exc:
            self._request_completed.emit(False, f"ROS2 state backend unavailable: {exc}")
            return

        self.rclpy = rclpy
        self._ExternalShutdownException = ExternalShutdownException
        self._String = String
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_rclpy = True
        self.node = rclpy.create_node("remibot_console_state_backend")
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.command_pub = self.node.create_publisher(
            String, "/remibot/transition_cmd", 10
        )
        self.state_sub = self.node.create_subscription(
            String,
            "/remibot/system_state",
            self._on_state_message,
            state_qos,
        )
        self.result_sub = self.node.create_subscription(
            String,
            "/remibot/transition_result",
            self._on_result_message,
            10,
        )
        self._start_preview()
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.node)
        self.executor_thread = Thread(target=self._spin, daemon=True)
        self.available = True
        self.executor_thread.start()
        self._timeout_timer.start()

    def _start_preview(self) -> None:
        try:
            from builtin_interfaces.msg import Duration
            from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
            from trajectory_msgs.msg import JointTrajectoryPoint
        except ImportError as exc:
            self._preview_error = f"RViz preview unavailable: {exc}"
            return
        self._preview_msgs = (DisplayTrajectory, RobotTrajectory, JointTrajectoryPoint, Duration)
        self.preview_pub = self.node.create_publisher(DisplayTrajectory, PREVIEW_TOPIC, 1)

    def preview_trajectory(self, joint_names, times, positions) -> tuple[bool, str]:
        if not self.available or self.preview_pub is None or self._preview_msgs is None:
            return False, self._preview_error if self.available else "ROS2 is not connected"
        if len(times) < 2 or len(times) != len(positions):
            return False, "nothing to preview"
        if len(times) > PREVIEW_MAX_POINTS:
            return False, f"too long to preview ({len(times)} points, at most {PREVIEW_MAX_POINTS})"
        DisplayTrajectory, RobotTrajectory, JointTrajectoryPoint, Duration = self._preview_msgs
        names = [str(n) for n in joint_names]
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.header.frame_id = "base_link"
        trajectory.joint_trajectory.joint_names = names
        points = []
        t0 = float(times[0])
        for t, q in zip(times, positions):
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in q]
            ns = int(round((float(t) - t0) * 1e9))
            point.time_from_start = Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)
            points.append(point)
        trajectory.joint_trajectory.points = points
        message = DisplayTrajectory()
        message.model_id = PREVIEW_MODEL
        message.trajectory = [trajectory]
        message.trajectory_start.joint_state.name = names
        message.trajectory_start.joint_state.position = [float(v) for v in positions[0]]
        self.preview_pub.publish(message)
        duration = float(times[-1]) - t0
        return True, f"sent {duration:.1f} s to RViz ({PREVIEW_TOPIC}); the arm does not move"

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except self._ExternalShutdownException:
            pass
        except Exception as exc:
            self._request_completed.emit(False, f"ROS2 state executor stopped: {exc}")

    def stop(self) -> None:
        self._timeout_timer.stop()
        self.available = False
        with self._tracker_lock:
            pending = self._tracker.clear()
        for request in pending:
            self._request_completed.emit(
                False,
                f"{request.target}: backend stopped before a result was received",
            )
        if self.executor is not None:
            try:
                self.executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass
        if self.executor_thread is not None:
            self.executor_thread.join(timeout=1.5)
        if self.node is not None:
            try:
                self.node.destroy_node()
            except Exception:
                pass
        if self._owns_rclpy and self.rclpy is not None and self.rclpy.ok():
            self.rclpy.shutdown()
        self.node = None
        self.executor = None
        self.executor_thread = None
        self.command_pub = None
        self.preview_pub = None

    def state_snapshot(self) -> SystemStateSnapshot:
        return self._snapshot

    def subscribe_state(self, callback: StateCallback) -> None:
        if callback not in self._callbacks:
            self._callbacks.append(callback)
        callback(self._snapshot)

    def subscribe_request_result(self, callback: RequestResultCallback) -> None:
        if callback not in self._result_callbacks:
            self._result_callbacks.append(callback)

    def request_transition(self, target_state: str, name: str = "") -> tuple[bool, str]:
        return self._send_request(target_state, name=name)

    def request_estop(self) -> tuple[bool, str]:
        return self._send_request("EMERGENCY_STOP")

    def reset_from_estop(self) -> tuple[bool, str]:
        return self._send_request("RESET_ESTOP")

    def toggle_mode(self) -> tuple[bool, str]:
        return self._send_request("TOGGLE_MODE")

    def _send_request(
        self,
        target_state: str,
        *,
        direction: str = "CW",
        name: str = "",
    ) -> tuple[bool, str]:
        target = str(target_state).strip().upper()
        direction = str(direction).strip().upper()
        if not target:
            return False, "Target state is empty"
        if not self.available or self.command_pub is None or self._String is None:
            return False, "ROS2 state manager is not connected"
        with self._tracker_lock:
            try:
                pending = self._tracker.issue(target, direction, self._monotonic())
            except RuntimeError as exc:
                return False, str(exc)
        command = {
            "request_id": pending.request_id,
            "transition": target,
            "direction": direction,
        }
        if str(name).strip():
            command["name"] = str(name).strip()
        message = self._String()
        message.data = json.dumps(
            command,
            separators=(",", ":"),
            sort_keys=True,
        )
        try:
            self.command_pub.publish(message)
        except Exception as exc:
            with self._tracker_lock:
                self._tracker.cancel(pending.request_id)
            return False, f"Failed to publish transition request: {exc}"
        return True, (
            f"Request sent for {target}; awaiting state manager "
            f"({pending.request_id[:8]})"
        )

    def _on_state_message(self, message) -> None:
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError("state payload is not an object")
            layer2 = payload["layer2_state"]
            layer3 = payload.get("layer3_state")
            current_tool = payload["current_tool"]
            mode = payload["mode"]
            estop = payload["estop"]
            operation_phase = payload.get("stir_phase", "")
            estop_reason = payload.get("estop_reason", "")
            calibration_valid = payload.get("calibration_valid", False)
            drive_reinit_required = payload.get("drive_reinit_required", False)
            teach_recording = bool(payload.get("teach_recording", False))
            shutting_down = bool(payload.get("shutting_down", False))
            replay_name = payload.get("replay_name", "")
            replay_lead_in = float(payload.get("replay_lead_in", 0.0) or 0.0)
            simulated = bool(payload.get("simulated_drives", False))
            manual_jog = payload.get("manual_jog", "JOINT")
            if manual_jog not in {"JOINT", "TOOL"}:
                raise ValueError("manual_jog must be JOINT or TOOL")
            off_pose = bool(payload.get("off_pose", False))
            if not isinstance(replay_name, str):
                raise ValueError("replay_name must be a string")
            if not isinstance(layer2, str) or not layer2:
                raise ValueError("layer2_state must be a non-empty string")
            if layer3 is not None and not isinstance(layer3, str):
                raise ValueError("layer3_state must be a string or null")
            if isinstance(current_tool, bool) or not isinstance(current_tool, int):
                raise ValueError("current_tool must be an integer")
            if mode not in {"AUTO", "MANUAL"}:
                raise ValueError("mode must be AUTO or MANUAL")
            if not isinstance(estop, bool):
                raise ValueError("estop must be boolean")
            if not isinstance(operation_phase, str):
                raise ValueError("stir_phase must be a string")
            if not isinstance(estop_reason, str):
                raise ValueError("estop_reason must be a string")
            if not isinstance(calibration_valid, bool) or not isinstance(
                drive_reinit_required, bool
            ):
                raise ValueError("calibration flags must be boolean")
            snapshot = SystemStateSnapshot(
                layer2_state=layer2,
                layer3_state=layer3,
                current_tool=current_tool,
                mode=mode,
                emergency_stop=estop,
                operation_phase=operation_phase,
                estop_reason=estop_reason,
                calibration_valid=calibration_valid,
                drive_reinit_required=drive_reinit_required,
                teach_recording=teach_recording,
                shutting_down=shutting_down,
                replay_name=replay_name,
                replay_lead_in=replay_lead_in,
                simulated=simulated,
                manual_jog=manual_jog,
                off_pose=off_pose,
            )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            if self.node is not None:
                self.node.get_logger().warning(
                    f"Ignoring malformed /remibot/system_state: {exc}"
                )
            return
        self._snapshot_received.emit(snapshot)

    def _on_result_message(self, message) -> None:
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError("result payload is not an object")
            request_id = payload["request_id"]
            accepted = payload["accepted"]
            reason = payload["reason"]
            if not isinstance(request_id, str) or not request_id:
                raise ValueError("request_id must be a non-empty string")
            if not isinstance(accepted, bool) or not isinstance(reason, str):
                raise ValueError("accepted/reason have invalid types")
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            if self.node is not None:
                self.node.get_logger().warning(
                    f"Ignoring malformed /remibot/transition_result: {exc}"
                )
            return
        with self._tracker_lock:
            pending = self._tracker.resolve(request_id)
        if pending is None:
            if self.node is not None:
                self.node.get_logger().debug(
                    f"Ignoring transition result not owned by this GUI: {request_id}"
                )
            return
        self._request_completed.emit(accepted, reason)

    def _check_request_timeouts(self) -> None:
        with self._tracker_lock:
            expired = self._tracker.expire(self._monotonic())
        for pending in expired:
            self._request_completed.emit(
                False,
                f"{pending.target}: Request timed out; please retry "
                "(\u8bf7\u6c42\u8d85\u65f6\uff0c\u8bf7\u91cd\u8bd5)",
            )

    def _deliver_snapshot(self, snapshot: SystemStateSnapshot) -> None:
        self._snapshot = snapshot
        for callback in tuple(self._callbacks):
            callback(snapshot)

    def _deliver_request_result(self, accepted: bool, reason: str) -> None:
        for callback in tuple(self._result_callbacks):
            callback(accepted, reason)
