#!/usr/bin/env python3
"""One-command single-joint position test on the MD20 bench.

Usage (run through joint_step_test.sh, which sources ROS):
    ./scripts/joint_step_test.sh joint2 0.4 --min 0 --max 0.6

What it does, in order:
  1. Clears latched warnings, reads the drive's position/velocity PID registers (and those of a
     comparison drive) with candletool, before md_node takes the CANdle.
  2. Starts md_node, registers the drive, sets POSITION_PID, enables it.
  3. Ramps the target from the current angle to the goal, holds, ramps back
     to the start angle, then disables, so the arm is lowered, not dropped.
  4. Prints position/effort live, writes a CSV and a short verdict.

Angles and torques are joint side (URDF), converted with motor_config.yaml:
    q_motor = direction * q_joint / gear_ratio
    tau_joint = direction * tau_motor / gear_ratio
Only the tested drive is enabled; the other joints stay passive.

Safety: the goal must lie inside --min/--max. The test aborts (target set to
the measured angle, then disable) on leaving the range, on lost feedback, on a
sustained stall above --abort-effort, or on Ctrl-C. Disabling releases the
joint, so keep the link supported.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import arm_config  # noqa: E402

MOTOR_CONFIG = arm_config.config_path()  # REMIBOT_ARM=5dof|6dof
OUT_DIR = Path("~/joint_tests").expanduser()
MD_NODE_CMD = ["ros2", "launch", "candle_ros2", "md_node_launch.py"]
PID_REGISTERS = (
    "motorPosPidKp",
    "motorPosPidKi",
    "motorPosPidKd",
    "motorPosPidWindup",
    "maxVelocity",
    "motorVelPidKp",
    "motorVelPidKi",
    "motorVelPidKd",
    "motorVelPidWindup",
    "maxTorque",
)
RATE_HZ = 100.0
PRINT_PERIOD = 0.25
SETTLE_SEC = 0.5
FEEDBACK_TIMEOUT = 0.3
RANGE_MARGIN = 0.05
REACHED_TOL = 0.03


# --- pure helpers (tested offline) --------------------------------------------


@dataclass(frozen=True)
class Profile:
    start: float
    goal: float
    speed: float
    hold: float

    @property
    def ramp(self) -> float:
        return abs(self.goal - self.start) / self.speed if self.speed > 0 else 0.0

    @property
    def total(self) -> float:
        return 2 * SETTLE_SEC + 2 * self.ramp + self.hold

    def at(self, t: float) -> tuple[str, float]:
        """Phase name and joint-side target at time t since enable."""
        if t < SETTLE_SEC:
            return "settle", self.start
        t -= SETTLE_SEC
        if t < self.ramp:
            return "ramp_up", self.start + (self.goal - self.start) * t / self.ramp
        t -= self.ramp
        if t < self.hold:
            return "hold", self.goal
        t -= self.hold
        if t < self.ramp:
            return "ramp_down", self.goal + (self.start - self.goal) * t / self.ramp
        t -= self.ramp
        if t < SETTLE_SEC:
            return "settle_end", self.start
        return "done", self.start


def verdict(goal: float, hold_pos: float | None, hold_effort: float | None) -> str:
    if hold_pos is None or hold_effort is None:
        return "NO HOLD DATA: the test ended before the hold phase (see abort reason)."
    error = goal - hold_pos
    if abs(error) <= REACHED_TOL:
        return f"REACHED: hold error {error:+.3f} rad, hold effort {hold_effort:+.2f} N·m."
    if abs(hold_effort) >= 2.0:
        return (
            f"STALLED WITH TORQUE: error {error:+.3f} rad while pushing {hold_effort:+.2f} N·m. "
            "Mechanical resistance/jam, or gains too low to overcome load."
        )
    if abs(hold_effort) <= 0.5:
        return (
            f"NOT PUSHING: error {error:+.3f} rad but effort only {hold_effort:+.2f} N·m. "
            "The drive is not acting on the target: check PID registers / mode."
        )
    return f"PARTIAL: error {error:+.3f} rad, effort {hold_effort:+.2f} N·m."


def motor_id_from_name(name: str) -> int | None:
    match = re.fullmatch(r"(?:joint\s*)?(\d+)", str(name).strip(), re.IGNORECASE)
    return int(match.group(1)) if match else None


def load_joint(joint: str) -> dict:
    motors = yaml.safe_load(MOTOR_CONFIG.read_text(encoding="utf-8"))["motors"]
    if joint not in motors:
        raise SystemExit(f"unknown joint {joint}; known: {sorted(motors)}")
    m = motors[joint]
    return {"id": int(m["id"]), "d": float(m.get("direction", 1)), "g": float(m.get("gear_ratio", 1.0))}


# --- candletool / md_node processes ---------------------------------------------


def read_registers(motor_id: int) -> dict:
    values = {}
    for reg in PID_REGISTERS:
        try:
            done = subprocess.run(
                ["candletool", "md", "-i", str(motor_id), "register", "read", reg],
                capture_output=True, text=True, timeout=10,
            )
            lines = [line.strip() for line in (done.stdout + done.stderr).splitlines() if line.strip()]
            values[reg] = lines[-1] if lines else "(no output)"
        except (OSError, subprocess.TimeoutExpired) as exc:
            values[reg] = f"(failed: {exc})"
    return values


def kill_leftovers() -> None:
    for pattern in ("md_node_launch", "candle_container"):
        subprocess.run(["pkill", "-9", "-f", pattern], check=False)
    time.sleep(1.0)


def start_md_node(log_path: Path) -> subprocess.Popen:
    log = open(log_path, "w", encoding="utf-8")
    return subprocess.Popen(MD_NODE_CMD, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop_md_node(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 5.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            continue


# --- ROS part -------------------------------------------------------------------


def run_ros_test(args, joint: dict, profile_goal: float, csv_path: Path) -> dict:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from candle_ros2.msg import MotionCmd
    from candle_ros2.srv import AddDevices, Generic, SetMode

    motor_id, d, g = joint["id"], joint["d"], joint["g"]

    class Tester(Node):
        def __init__(self):
            super().__init__("joint_step_test")
            self.sample = None  # (q_joint, dq_joint, tau_joint, tau_motor, monotonic)
            self.create_subscription(JointState, "/md/joint_states", self.on_state, 50)
            self.pub = self.create_publisher(MotionCmd, "/md/motion_command", 10)
            self.add = self.create_client(AddDevices, "/md/add_mds")
            self.mode = self.create_client(SetMode, "/md/set_mode")
            self.enable = self.create_client(Generic, "/md/enable")
            self.disable = self.create_client(Generic, "/md/disable")

        def on_state(self, msg):
            for i, name in enumerate(msg.name):
                if motor_id_from_name(name) != motor_id:
                    continue
                pos = msg.position[i] if i < len(msg.position) else math.nan
                vel = msg.velocity[i] if i < len(msg.velocity) else math.nan
                eff = msg.effort[i] if i < len(msg.effort) else math.nan
                self.sample = (d * g * pos, d * g * vel, d * eff / g, eff, time.monotonic())
                return

        def call(self, client, request, label, timeout=15.0):
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError(f"{label}: service not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                raise RuntimeError(f"{label}: no response")
            success = list(getattr(future.result(), "success", [True]))
            if not all(success):
                raise RuntimeError(f"{label}: success={success}")
            print(f"  {label}: OK")

        def send(self, q_joint):
            cmd = MotionCmd()
            cmd.device_ids = [motor_id]
            cmd.target_position = [float(d * q_joint / g)]
            cmd.target_velocity = [0.0]
            cmd.target_torque = [0.0]
            self.pub.publish(cmd)

    try:  # keep Ctrl-C for our own abort handling instead of rclpy shutting down
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = Tester()
    result = {"abort": "", "hold_pos": None, "hold_effort": None, "max_abs_effort": 0.0,
              "start": None, "max_pos": None}
    enabled = False
    rows = []
    try:
        node.call(node.add, AddDevices.Request(device_ids=[motor_id]), "add_mds")
        node.call(node.mode, SetMode.Request(device_ids=[motor_id], mode=["POSITION_PID"]), "set_mode POSITION_PID")

        deadline = time.monotonic() + 3.0
        while node.sample is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.sample is None:
            raise RuntimeError(f"no /md/joint_states for ID {motor_id}")
        start = node.sample[0]
        result["start"] = result["max_pos"] = start
        lo, hi = args.min - RANGE_MARGIN, args.max + RANGE_MARGIN
        if not lo <= start <= hi:
            raise RuntimeError(f"start angle {start:+.3f} is outside [{args.min}, {args.max}]")

        profile = Profile(start=start, goal=profile_goal, speed=args.speed, hold=args.hold)
        print(f"  start {start:+.3f} rad -> goal {profile_goal:+.3f} rad, "
              f"ramp {profile.ramp:.1f}s, hold {args.hold:.1f}s, total {profile.total:.1f}s")
        node.send(start)  # first target equals the measured angle
        node.call(node.enable, Generic.Request(device_ids=[motor_id]), "enable")
        enabled = True

        t0 = time.monotonic()
        next_send = t0
        next_print = t0
        stall_since = None
        hold_samples = []
        print(f"\n  {'t':>5} {'phase':<10} {'target':>8} {'q':>8} {'dq':>7} {'tau_j':>7} {'tau_m':>7}")
        while True:
            rclpy.spin_once(node, timeout_sec=0.002)
            now = time.monotonic()
            if now < next_send:
                continue
            next_send += 1.0 / RATE_HZ
            t = now - t0
            phase, target = profile.at(t)
            if phase == "done":
                break
            sample = node.sample
            if sample is None or now - sample[4] > FEEDBACK_TIMEOUT:
                result["abort"] = "feedback lost"
                break
            q, dq, tau_j, tau_m, _ = sample
            if not lo <= q <= hi:
                result["abort"] = f"left safe range at {q:+.3f} rad"
                break
            result["max_abs_effort"] = max(result["max_abs_effort"], abs(tau_j))
            result["max_pos"] = max(result["max_pos"], q) if profile_goal >= start else min(result["max_pos"], q)
            if abs(tau_m) > args.abort_effort and abs(dq) < 0.02:
                stall_since = stall_since or now
                if now - stall_since > 1.0:
                    result["abort"] = f"stall: |tau_motor| > {args.abort_effort} N·m for 1 s"
                    break
            else:
                stall_since = None
            node.send(target)
            rows.append((round(t, 3), phase, target, q, dq, tau_j, tau_m))
            if phase == "hold" and t >= SETTLE_SEC + profile.ramp + max(0.0, args.hold - 1.0):
                hold_samples.append((q, tau_j))
            if now >= next_print:
                next_print += PRINT_PERIOD
                print(f"  {t:5.2f} {phase:<10} {target:+8.3f} {q:+8.3f} {dq:+7.3f} {tau_j:+7.2f} {tau_m:+7.2f}")
        if hold_samples:
            result["hold_pos"] = sum(s[0] for s in hold_samples) / len(hold_samples)
            result["hold_effort"] = sum(s[1] for s in hold_samples) / len(hold_samples)
        if result["abort"]:
            print(f"\n  ABORT: {result['abort']} — holding measured angle, then disabling")
            if node.sample is not None:
                for _ in range(20):
                    node.send(node.sample[0])
                    rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        result["abort"] = "Ctrl-C"
        print("\n  Ctrl-C — disabling")
    except RuntimeError as exc:
        result["abort"] = str(exc)
        print(f"\n  ERROR: {exc}")
    finally:
        if enabled:
            try:
                node.call(node.disable, Generic.Request(device_ids=[motor_id]), "disable", timeout=3.0)
            except Exception as exc:  # md_node shutdown will still stop the drive via watchdog
                print(f"  disable failed ({exc}); md_node shutdown follows")
        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(["t_s", "phase", "target_joint_rad", "q_joint_rad", "dq_joint_rad_s",
                             "tau_joint_Nm", "tau_motor_Nm"])
            writer.writerows(rows)
        node.destroy_node()
        rclpy.shutdown()
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description="Single-joint POSITION_PID step test")
    parser.add_argument("joint", help="joint name from motor_config.yaml, e.g. joint2")
    parser.add_argument("goal", type=float, help="joint-side goal angle in rad")
    parser.add_argument("--min", type=float, required=True, help="joint-side safe minimum (rad)")
    parser.add_argument("--max", type=float, required=True, help="joint-side safe maximum (rad)")
    parser.add_argument("--hold", type=float, default=3.0, help="seconds at the goal (default 3)")
    parser.add_argument("--speed", type=float, default=0.3, help="ramp speed rad/s (default 0.3)")
    parser.add_argument("--abort-effort", type=float, default=10.0,
                        help="abort if |motor torque| exceeds this while not moving for 1 s (default 10 N·m)")
    parser.add_argument("--compare-id", type=int, default=None,
                        help="also read PID registers of this drive (default: next joint's ID)")
    args = parser.parse_args()

    if not args.min <= args.goal <= args.max:
        print(f"goal {args.goal} is outside [{args.min}, {args.max}]; nothing sent")
        return 1
    joint = load_joint(args.joint)
    compare_id = args.compare_id if args.compare_id is not None else joint["id"] + 1

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S")
    base = OUT_DIR / f"{stamp}_{args.joint}_{args.goal:+.2f}"
    csv_path, report_path, log_path = (base.with_suffix(".csv"), base.with_suffix(".txt"),
                                       base.with_name(base.name + "_md_node.log"))

    print(f"=== {args.joint}: ID {joint['id']}, direction {joint['d']:+g}, gear_ratio {joint['g']:g}")
    kill_leftovers()
    print(f"=== clearing warnings/errors on ID {joint['id']} (e.g. a CAN watchdog warning from the last run)")
    subprocess.run(["candletool", "md", "-i", str(joint["id"]), "clear"], check=False)
    print("=== PID registers (read before md_node starts)")
    ours = read_registers(joint["id"])
    other = read_registers(compare_id)
    report = [f"{args.joint} step test {stamp}", f"goal {args.goal} rad, range [{args.min}, {args.max}]", "",
              f"{'register':<20} {'ID ' + str(joint['id']):<28} {'ID ' + str(compare_id)}"]
    for reg in PID_REGISTERS:
        line = f"{reg:<20} {ours[reg][-26:]:<28} {other[reg][-26:]}"
        report.append(line)
        print("  " + line)

    print("=== starting md_node")
    proc = start_md_node(log_path)
    try:
        result = run_ros_test(args, joint, args.goal, csv_path)
    finally:
        stop_md_node(proc)
        kill_leftovers()

    print(f"=== drive status after the test (ID {joint['id']})")
    try:
        done = subprocess.run(["candletool", "md", "-i", str(joint["id"]), "info"],
                              capture_output=True, text=True, timeout=10)
        lines = (done.stdout + done.stderr).splitlines()
        status = [line for line in lines if "status" in line or "error:" in line]
    except (OSError, subprocess.TimeoutExpired) as exc:
        status = [f"(candletool info failed: {exc})"]
    for line in status:
        print("  " + line.strip())

    summary = verdict(args.goal, result["hold_pos"], result["hold_effort"])
    report += ["", f"start angle: {result['start']}", f"furthest angle: {result['max_pos']}",
               f"max |joint effort|: {result['max_abs_effort']:.2f} N·m",
               f"abort: {result['abort'] or 'none'}", f"verdict: {summary}",
               *[f"after: {line.strip()}" for line in status],
               f"csv: {csv_path}", f"md_node log: {log_path}"]
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n=== RESULT")
    for line in report[-(8 + len(status)):]:
        print("  " + line)
    print(f"  report: {report_path}")
    return 0 if not result["abort"] else 2


if __name__ == "__main__":
    sys.exit(main())
