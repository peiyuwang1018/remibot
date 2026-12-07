#!/usr/bin/env python3
"""Simulated drives for the mock profile: the console runs on MoveIt's fake hardware.

Started by `start_kitchen_arm.sh mock` (and the bringup launch with profile:=mock)
in place of motor_init, the joint mapper and the teach controller. Nothing here
talks to a CANdle; the arm that moves is the one in RViz.

What it stands in for:
  motor_init         publishes /arm/motors_ready = true (latched) once /joint_states arrives,
                     so Initialize works as on the arm.
  joint mapper       forwards /arm/joint_targets (MANUAL-mode joystick jog from the state
                     manager) to /arm_controller/joint_trajectory as short one-point moves,
                     and /arm/gripper_target (tool jog, L2/R2) to /gripper_controller
                     (six axes; the five-axis MoveIt config has no gripper).
  teach controller   the same services and status topic as scripts/teach_controller.py:
                     enter (from home) drives home -> prep -> teach pose on the fake
                     controller; DRAG lasts until exit; while recording, /joint_states is
                     sampled at 100 Hz into ~/remibot_teach/<name>.json (same format,
                     torques left empty). There is no hand to drag with: move the arm with
                     the MotionPlanning panel in RViz (drag the marker, Plan & Execute)
                     and the recording follows it. Exit returns home by the same route as
                     on the arm (J2..J5 to prep at the current J1, J1 to 0, home).

Interfaces (identical to the real nodes):
  services  /remibot/teach/{enter,exit,hold,record_start,record_stop}  std_srvs/Trigger
  topics    /remibot/teach/status (String, JSON, latched), /arm/teach_active (Bool, latched),
            /arm/motors_ready (Bool, latched)
"""

from __future__ import annotations

import json
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(SCRIPTS.parent / "src" / "remibot_console"))

import gravity_hold_test as gh  # noqa: E402
import impedance_test as it  # noqa: E402
import teach_controller as tc  # noqa: E402
from remibot_console import teach_recording as tr  # noqa: E402

JOINTS = gh.JOINTS
N = gh.N  # number of arm joints (5 or 6)
RATE_HZ = tc.RATE_HZ
FEEDBACK_TIMEOUT = 0.5      # s without /joint_states before "no fresh feedback"
ROUTE_DT = 0.05             # s between points of a positioning trajectory
JOG_LOOKAHEAD = 0.1         # s: time_from_start of a forwarded jog target
GRIPPER_JOINT = "finger_left"   # the gripper controller's only joint (finger_right mimics it)


def route_points(segments: list, dt: float = ROUTE_DT) -> list:
    """(time_from_start, q) points through teach_controller Segments, smooth-blended."""
    points = []
    t0 = 0.0
    for seg in segments:
        steps = max(1, int(math.ceil(seg.duration / dt)))
        for k in range(1, steps + 1):
            t = seg.duration * k / steps
            points.append((round(t0 + t, 4), tuple(gh.blend(seg.start, seg.goal, t, seg.duration))))
        t0 += seg.duration
    return points


@dataclass
class MockTeachCore:
    """Teaching state machine on a simulated arm. No ROS; the node runs the routes."""

    teach_pose: tuple = tuple(gh.PREP)
    teach_dir: Path = tr.TEACH_DIR
    phase: str = "IDLE"
    active: bool = False
    recording: bool = False
    detail: str = ""
    last_file: str = ""
    event: str = ""
    event_seq: int = 0
    samples: list = field(default_factory=list)
    events: list = field(default_factory=list)

    def _emit(self, event: str, detail: str = "") -> None:
        self.event = event
        self.event_seq += 1
        if detail:
            self.detail = detail

    def _go(self, phase: str, now: float, detail: str = "") -> None:
        if self.recording and phase != self.phase:
            self.events.append((now, phase, detail))
        self.phase = phase
        if detail:
            self.detail = detail

    def status(self) -> dict:
        return {"phase": self.phase, "active": self.active, "recording": self.recording,
                "samples": len(self.samples), "last_file": self.last_file, "detail": self.detail,
                "event": self.event, "event_seq": self.event_seq, "lost": [], "simulated": True}

    # --- requests: (accepted, message, route or None) ------------------------------

    def request_enter(self, q, fresh: bool, now: float) -> tuple:
        if self.phase != "IDLE":
            return False, f"teaching is {self.phase}, not idle", None
        if not fresh:
            return False, "no fresh /joint_states from the fake hardware", None
        far = [j for j, v in zip(JOINTS, q) if abs(v) > tc.HOME_TOL]
        if far:
            return False, f"the arm must be at home to enter teaching ({', '.join(far)} away from 0)", None
        self.active = True
        self.detail = ""
        self._go("ENTER_MOVE", now, "moving to the teach pose")
        return True, "entering teaching (simulated)", tc.entry_route(self.teach_pose)

    def request_exit(self, q, now: float) -> tuple:
        if self.phase == "IDLE":
            return False, "teaching is IDLE", None
        if self.phase == "EXIT_MOVE":
            return True, "already exiting", None
        if self.phase == "ENTER_MOVE":
            return False, "wait until the arm has reached the teach pose", None
        self._stop_recording(now)
        self._go("EXIT_MOVE", now, "returning home")
        return True, "exiting teaching", tc.exit_route(tuple(q))

    def request_hold(self, q, now: float) -> tuple:
        if not self.active or self.phase == "EXIT_MOVE":
            return False, f"nothing to hold in {self.phase}", None
        self._stop_recording(now)
        self._go("HOLD", now, "held where it is; exit to return home")
        return True, "holding", None

    def request_record(self, start: bool, now: float) -> tuple:
        if start:
            if self.phase != "DRAG":
                return False, "recording needs the arm in drag", None
            if self.recording:
                return True, "already recording", None
            self.recording = True
            self.samples = []
            self.events = []
            return True, "recording", None
        if not self.recording:
            return False, "not recording", None
        ok, message = self._stop_recording(now)
        return ok, message, None

    def _stop_recording(self, now: float) -> tuple:
        if not self.recording:
            return True, "not recording"
        self.recording = False
        if len(self.samples) < 2:
            self.samples = []
            return False, "recording too short, nothing saved"
        try:
            path = tr.save_recording(
                self.samples, self.teach_dir, rate_hz=RATE_HZ, events=self.events,
                meta={"source": "mock_drives", "simulated": True, "teach_pose": list(self.teach_pose)})
        except (tr.RecordingError, OSError) as exc:
            return False, f"saving failed: {exc}"
        self.last_file = path.name
        self._emit("recorded", f"saved {path.name} ({len(self.samples)} samples)")
        self.samples = []
        return True, f"saved {path.name}"

    # --- reports from the node ---------------------------------------------------

    def route_done(self, now: float) -> None:
        if self.phase == "ENTER_MOVE":
            self._go("DRAG", now, "drag: move the arm in RViz (MotionPlanning: Plan & Execute)")
            self._emit("entered")
        elif self.phase == "EXIT_MOVE":
            self.active = False
            self._go("IDLE", now, "back at home")
            self._emit("exited")

    def route_failed(self, now: float, why: str) -> None:
        if self.phase not in {"ENTER_MOVE", "EXIT_MOVE"}:
            return
        self._go("HOLD", now, f"positioning move failed ({why}); exit to retry")
        self._emit("fault_hold")

    def sample(self, now: float, q, dq) -> None:
        if self.recording and self.phase == "DRAG":
            self.samples.append((now, tuple(q), tuple(dq), None))


def main() -> None:
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float64, String
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    try:
        teach_pose = tuple(it.load_config()["teach_pose"])
    except Exception:  # noqa: BLE001 - a missing yaml must not stop the mock
        teach_pose = tuple(gh.PREP)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def duration(seconds: float) -> Duration:
        return Duration(seconds=float(seconds)).to_msg()

    class MockDrives(Node):
        def __init__(self):
            super().__init__("mock_drives")
            self.core = MockTeachCore(teach_pose=teach_pose)
            self.q = [math.nan] * N
            self.dq = [0.0] * N
            self.seen = 0.0
            self._prev = None
            self._goal = None
            self._ready_sent = False
            self.ready_pub = self.create_publisher(Bool, "/arm/motors_ready", latched)
            self.active_pub = self.create_publisher(Bool, "/arm/teach_active", latched)
            self.status_pub = self.create_publisher(String, "/remibot/teach/status", latched)
            self.jog_pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
            self.trajectory = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
            self.create_subscription(JointState, "/joint_states", self.on_state, 50)
            self.create_subscription(JointState, "/arm/joint_targets", self.on_target, 10)
            self.gripper_pub = self.create_publisher(
                JointTrajectory, "/gripper_controller/joint_trajectory", 10)
            self.create_subscription(Float64, "/arm/gripper_target", self.on_gripper_target, 10)
            for name, handler in (("enter", self.srv_enter), ("exit", self.srv_exit), ("hold", self.srv_hold),
                                  ("record_start", self.srv_record_start), ("record_stop", self.srv_record_stop)):
                self.create_service(Trigger, f"/remibot/teach/{name}", handler)
            self.create_timer(1.0 / RATE_HZ, self.tick)
            self.create_timer(0.2, self.publish_status)
            self.active_pub.publish(Bool(data=False))
            self.publish_status()
            self.get_logger().info("mock drives: MoveIt fake hardware stands in for the arm; no CANdle is used")

        # --- feedback ---------------------------------------------------------------

        def on_state(self, msg):
            index = {name: i for i, name in enumerate(msg.name)}
            if not all(j in index for j in JOINTS):
                return
            now = time.monotonic()
            q = [float(msg.position[index[j]]) for j in JOINTS]
            vel = list(msg.velocity) if len(msg.velocity) == len(msg.name) else None
            if vel is not None and any(abs(v) > 1e-9 for v in vel):
                dq = [float(vel[index[j]]) for j in JOINTS]
            elif self._prev is not None and now - self._prev[0] > 1e-3:
                dq = [(a - b) / (now - self._prev[0]) for a, b in zip(q, self._prev[1])]
            else:
                dq = [0.0] * N
            self._prev = (now, q)
            self.q, self.dq, self.seen = q, dq, now
            if not self._ready_sent:
                self._ready_sent = True
                self.ready_pub.publish(Bool(data=True))
                self.get_logger().info("fake hardware answers: /arm/motors_ready = true")

        def fresh(self) -> bool:
            return time.monotonic() - self.seen <= FEEDBACK_TIMEOUT and all(math.isfinite(v) for v in self.q)

        def on_target(self, msg):
            if self.core.active:
                return
            index = {name: i for i, name in enumerate(msg.name)}
            if not all(j in index and index[j] < len(msg.position) for j in JOINTS):
                return
            traj = JointTrajectory()
            traj.joint_names = list(JOINTS)
            traj.points = [JointTrajectoryPoint(
                positions=[float(msg.position[index[j]]) for j in JOINTS],
                time_from_start=duration(JOG_LOOKAHEAD))]
            self.jog_pub.publish(traj)

        def on_gripper_target(self, msg):
            traj = JointTrajectory()
            traj.joint_names = [GRIPPER_JOINT]
            traj.points = [JointTrajectoryPoint(
                positions=[float(msg.data)], time_from_start=duration(JOG_LOOKAHEAD))]
            self.gripper_pub.publish(traj)

        # --- services ---------------------------------------------------------------

        def respond(self, response, result):
            ok, message, route = result
            response.success, response.message = bool(ok), str(message)
            if ok:
                self.get_logger().info(f"teach request: {message}")
            else:
                self.get_logger().warning(f"teach request refused: {message}")
            if route:
                self.run_route(route)
            self.publish_status()
            return response

        def srv_enter(self, _req, res):
            return self.respond(res, self.core.request_enter(self.q, self.fresh(), time.monotonic()))

        def srv_exit(self, _req, res):
            return self.respond(res, self.core.request_exit(self.q, time.monotonic()))

        def srv_hold(self, _req, res):
            result = self.core.request_hold(self.q, time.monotonic())
            if result[0]:
                self.cancel_route()
            return self.respond(res, result)

        def srv_record_start(self, _req, res):
            return self.respond(res, self.core.request_record(True, time.monotonic()))

        def srv_record_stop(self, _req, res):
            return self.respond(res, self.core.request_record(False, time.monotonic()))

        # --- positioning on the fake controller ---------------------------------------

        def run_route(self, segments):
            points = route_points(segments)
            if not points:
                self.core.route_done(time.monotonic())
                return
            if not self.trajectory.server_is_ready():
                self.core.route_failed(time.monotonic(), "arm_controller action server not ready")
                return
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(JOINTS)
            goal.trajectory.points = [
                JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=duration(t))
                for t, q in points
            ]
            phase = self.core.phase
            future = self.trajectory.send_goal_async(goal)

            def on_goal(fut):
                handle = fut.result()
                if handle is None or not handle.accepted:
                    self.core.route_failed(time.monotonic(), "trajectory rejected")
                    self.publish_status()
                    return
                self._goal = handle
                handle.get_result_async().add_done_callback(on_result)

            def on_result(fut):
                self._goal = None
                if self.core.phase != phase:
                    return   # held or exited meanwhile
                try:
                    code = fut.result().result.error_code
                except Exception:  # noqa: BLE001
                    code = -1
                if code == 0:
                    self.core.route_done(time.monotonic())
                else:
                    self.core.route_failed(time.monotonic(), f"error code {code}")
                self.publish_status()
            future.add_done_callback(on_goal)

        def cancel_route(self):
            if self._goal is not None:
                self._goal.cancel_goal_async()
                self._goal = None

        # --- loop -----------------------------------------------------------------------

        def tick(self):
            if self.fresh():
                self.core.sample(time.monotonic(), self.q, self.dq)
            active = self.core.active
            if getattr(self, "_last_active", None) != active:
                self._last_active = active
                self.active_pub.publish(Bool(data=active))
                self.publish_status()

        def publish_status(self):
            self.status_pub.publish(String(data=json.dumps(self.core.status(), sort_keys=True)))

    rclpy.init()
    node = MockDrives()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
