#!/usr/bin/env python3
"""Measure the holding torque of the five-axis arm and compare it with the URDF model.

Usage (through gravity_hold_test.sh, which sources ROS):
    ./scripts/gravity_hold_test.sh                 # default poses
    ./scripts/gravity_hold_test.sh --dry-run       # print the route and model torques only

Before starting: power on with the arm resting on the home markers, nothing in the
work area, one hand on the supply OUTPUT key. Do not run the full console at the
same time; this script starts its own md_node.

What it does:
  1. Clears drive warnings, starts md_node, registers drives 11..15.
  2. Checks that the arm is still for 2 s, asks for confirmation, then zeroes all
     drives at home (same as motor_init), sets POSITION_PID, holds 0 and enables.
  3. Moves slowly along the route in gravity_hold_poses.yaml. Each hold pose is
     approached twice: once from above and once from below (joint2..joint4 offset
     by +/- approach_offset). After settling it records the measured torque.
  4. Returns home the same way, asks for confirmation and disables.
  5. Prints a table per pose and joint: model torque, measured torque from both
     sides, their mean (gravity estimate) and half difference (friction band),
     and a per-joint scale factor measured/model.

Angles and torques are joint side, converted with motor_config.yaml:
    q_motor = direction * q_joint / gear_ratio,  tau_joint = direction * tau_motor / gear_ratio

Safety: aborts on lost feedback, a tracking error above --max-error for 1 s, or a
stall above --abort-effort. On abort the arm is held where it is; you then choose
to return home slowly (Enter) or to disable (Ctrl-C, support the arm first).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "scripts"
sys.path.insert(0, str(SCRIPTS))

import arm_config  # noqa: E402
import gravity_model as gm  # noqa: E402

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
MOTOR_CONFIG = ARM.path
POSES_FILE = SCRIPTS / ("gravity_hold_poses.yaml" if ARM.size == 5 else f"gravity_hold_poses_{ARM.name}.yaml")
OUT_DIR = Path("~/joint_tests").expanduser()
MD_NODE_CMD = ["ros2", "launch", "candle_ros2", "md_node_launch.py"]
JOINTS = ARM.joints
N = len(JOINTS)
OFFSET_JOINTS = (1, 2, 3)  # joint2..joint4 carry most of the gravity load
LIMITS = ARM.limit_list
_POSES = ARM.poses()
HOME = _POSES["home"]
PREP = _POSES["prep"]
RATE_HZ = 100.0
FEEDBACK_TIMEOUT = 0.3
SETTLE_STILL_SEC = 2.0
SETTLE_STILL_LIMIT = 0.01
HOLD_SETTLE_SEC = 2.0
HOLD_RECORD_SEC = 3.0
MIN_MOVE_SEC = 1.0


# --- pure helpers (tested offline) --------------------------------------------


@dataclass(frozen=True)
class Step:
    kind: str  # "move" or "hold"
    target: tuple
    label: str
    side: str = ""  # "+" approached from above, "-" from below (hold steps only)


def clamp_pose(pose, limits=LIMITS) -> tuple:
    return tuple(min(max(v, lo), hi) for v, (lo, hi) in zip(pose, limits))


def offset_pose(pose, delta: float, limits=LIMITS) -> tuple:
    shifted = list(pose)
    for index in OFFSET_JOINTS:
        shifted[index] += delta
    return clamp_pose(shifted, limits)


def with_joint1(pose, joint1: float) -> tuple:
    return (float(joint1),) + tuple(pose[1:])


def build_plan(hold_poses: dict, route_joint1: float, delta: float) -> list:
    """Route from home through every hold pose (both approach sides) and back."""
    steps = [
        Step("move", PREP, "prep"),
        Step("move", with_joint1(PREP, route_joint1), "prep_turned"),
    ]
    for name, pose in hold_poses.items():
        pose = clamp_pose(pose)
        steps.append(Step("move", offset_pose(pose, +delta), f"{name} from above"))
        steps.append(Step("move", pose, name))
        steps.append(Step("hold", pose, name, "+"))
        steps.append(Step("move", offset_pose(pose, -delta), f"{name} from below"))
        steps.append(Step("move", pose, name))
        steps.append(Step("hold", pose, name, "-"))
    steps += return_route(route_joint1)
    return steps


def return_route(joint1: float) -> list:
    return [
        Step("move", with_joint1(PREP, joint1), "retract"),
        Step("move", PREP, "prep"),
        Step("move", HOME, "home"),
    ]


def move_duration(start, goal, max_speed: float) -> float:
    """Cosine profile peaks at pi/2 * distance / duration; keep that under max_speed."""
    distance = max(abs(g - s) for s, g in zip(start, goal))
    return max(MIN_MOVE_SEC, math.pi / 2.0 * distance / max_speed)


def blend(start, goal, t: float, duration: float) -> tuple:
    if duration <= 0 or t >= duration:
        return tuple(goal)
    s = 0.5 - 0.5 * math.cos(math.pi * max(t, 0.0) / duration)
    return tuple(a + (b - a) * s for a, b in zip(start, goal))


def load_motors(path: Path = MOTOR_CONFIG) -> list:
    motors = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["motors"]
    return [
        {"id": int(motors[j]["id"]), "d": float(motors[j].get("direction", 1)),
         "g": float(motors[j].get("gear_ratio", 1.0))}
        for j in JOINTS
    ]


def load_poses(path: Path = POSES_FILE) -> tuple:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    poses = {name: tuple(float(v) for v in values) for name, values in data["hold_poses"].items()}
    for name, pose in poses.items():
        if len(pose) != len(JOINTS):
            raise ValueError(f"pose {name} needs {len(JOINTS)} values")
        if clamp_pose(pose) != pose:
            raise ValueError(f"pose {name} is outside the joint limits")
    return poses, float(data["route_joint1"]), float(data["approach_offset"])


@dataclass
class HoldResult:
    pose: str
    side: str
    q: tuple
    tau: tuple


@dataclass
class JointRow:
    pose: str
    joint: str
    model: float
    above: float
    below: float
    mean: float = field(init=False)
    band: float = field(init=False)

    def __post_init__(self):
        self.mean = 0.5 * (self.above + self.below)
        self.band = 0.5 * abs(self.above - self.below)


def judge(model: float, mean: float) -> str:
    tolerance = max(0.3, 0.2 * abs(model))
    if abs(model) < 1e-3:
        return "no gravity load" if abs(mean) < 0.3 else "no gravity load, torque held"
    if abs(model) < 0.2 and abs(mean) < 0.3:
        return "ok (small)"
    if model * mean < 0 and abs(model) >= 0.2 and abs(mean) >= 0.2:
        return "SIGN"
    if abs(mean - model) <= tolerance:
        return "ok"
    ratio = mean / model if abs(model) > 1e-6 else math.inf
    return f"off x{ratio:.2f}"


def summarize(holds: list, model: gm.GravityModel) -> tuple:
    """Rows per pose and joint, plus per-joint scale (least squares) and mean friction band."""
    by_pose: dict = {}
    for hold in holds:
        by_pose.setdefault(hold.pose, {})[hold.side] = hold
    rows = []
    for pose, sides in by_pose.items():
        if "+" not in sides or "-" not in sides:
            continue
        q_mean = [0.5 * (a + b) for a, b in zip(sides["+"].q, sides["-"].q)]
        model_tau = model.holding_torque_from_lists(list(JOINTS), q_mean)
        for index, joint in enumerate(JOINTS):
            rows.append(JointRow(pose, joint, model_tau[joint], sides["+"].tau[index], sides["-"].tau[index]))
    per_joint = {}
    for joint in JOINTS:
        mine = [row for row in rows if row.joint == joint]
        if not mine:
            continue
        denom = sum(row.model ** 2 for row in mine)
        scale = sum(row.mean * row.model for row in mine) / denom if denom > 1e-9 else math.nan
        band = sum(row.band for row in mine) / len(mine)
        per_joint[joint] = (scale, band, max(abs(row.model) for row in mine))
    return rows, per_joint


def format_report(rows: list, per_joint: dict) -> list:
    lines = [f"{'pose':<12} {'joint':<7} {'model':>7} {'above':>7} {'below':>7} "
             f"{'mean':>7} {'band':>6}  verdict"]
    for row in rows:
        lines.append(f"{row.pose:<12} {row.joint:<7} {row.model:+7.2f} {row.above:+7.2f} "
                     f"{row.below:+7.2f} {row.mean:+7.2f} {row.band:6.2f}  {judge(row.model, row.mean)}")
    lines += ["", "per joint: scale = measured/model (least squares over poses), band = friction estimate"]
    for joint, (scale, band, load) in per_joint.items():
        if math.isnan(scale) or load < 0.3:
            lines.append(f"  {joint}: gravity load below 0.3 N·m in these poses, scale not judged; "
                         f"band {band:.2f} N·m")
            continue
        note = "model matches" if 0.8 <= scale <= 1.2 else "model needs correction"
        lines.append(f"  {joint}: scale {scale:+.2f}, band {band:.2f} N·m  {note}")
    return lines


# --- processes ------------------------------------------------------------------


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


def register_drives(add, ids, attempts: int = 10, pause=lambda: None) -> int:
    """Register drives with md_node, asking again only for the ones that failed.

    `add(device_ids)` returns one success flag per id. Registration is a one-shot
    query with a short timeout, so single drives miss it at random; requesting all
    five again until they succeed together fails far more often than collecting
    them. Returns the number of attempts used.
    """
    missing = list(ids)
    for attempt in range(1, attempts + 1):
        success = list(add(missing))
        missing = [i for i, ok in zip(missing, success) if not ok]
        print(f"  add_mds attempt {attempt}: " + ("all registered" if not missing else f"missing {missing}"))
        if not missing:
            return attempt
        pause()
    raise Abort(f"drives {missing} not registered after {attempts} attempts; check them with can_watch.sh")


class Abort(RuntimeError):
    pass


def run_on_hardware(args, motors: list, plan: list, route_joint1: float, csv_path: Path) -> tuple:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from candle_ros2.msg import MotionCmd
    from candle_ros2.srv import AddDevices, Generic, SetMode

    ids = [m["id"] for m in motors]
    index_of = {m["id"]: i for i, m in enumerate(motors)}

    class Tester(Node):
        def __init__(self):
            super().__init__("gravity_hold_test")
            self.q = [math.nan] * N
            self.tau = [math.nan] * N
            self.seen = [0.0] * N
            self.create_subscription(JointState, "/md/joint_states", self.on_state, 50)
            self.pub = self.create_publisher(MotionCmd, "/md/motion_command", 10)
            self.clients_ = {
                "add": self.create_client(AddDevices, "/md/add_mds"),
                "zero": self.create_client(Generic, "/md/zero"),
                "mode": self.create_client(SetMode, "/md/set_mode"),
                "enable": self.create_client(Generic, "/md/enable"),
                "disable": self.create_client(Generic, "/md/disable"),
            }

        def on_state(self, msg):
            now = time.monotonic()
            for i, name in enumerate(msg.name):
                digits = "".join(c for c in str(name) if c.isdigit())
                if not digits or int(digits) not in index_of:
                    continue
                k = index_of[int(digits)]
                pos = msg.position[i] if i < len(msg.position) else 0.0
                vel = msg.velocity[i] if i < len(msg.velocity) else 0.0
                eff = msg.effort[i] if i < len(msg.effort) else math.nan
                if pos == 0.0 and vel == 0.0 and (eff == 0.0 or math.isnan(eff)):
                    continue  # drive did not answer
                m = motors[k]
                self.q[k] = m["d"] * m["g"] * pos
                self.tau[k] = m["d"] * eff / m["g"]
                self.seen[k] = now

        def fresh(self) -> bool:
            now = time.monotonic()
            return all(now - seen <= FEEDBACK_TIMEOUT for seen in self.seen)

        def add(self, request, timeout=15.0):
            client = self.clients_["add"]
            if not client.wait_for_service(timeout_sec=timeout):
                raise Abort("add_mds: service not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                return [False] * len(request.device_ids)
            return list(getattr(future.result(), "success", [True] * len(request.device_ids)))

        def call(self, name, request, label, timeout=15.0):
            client = self.clients_[name]
            if not client.wait_for_service(timeout_sec=timeout):
                raise Abort(f"{label}: service not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                raise Abort(f"{label}: no response")
            success = list(getattr(future.result(), "success", [True]))
            if not all(success):
                raise Abort(f"{label}: success={success}")
            print(f"  {label}: OK")

        def send(self, q_joint):
            cmd = MotionCmd()
            cmd.device_ids = list(ids)
            cmd.target_position = [float(m["d"] * q / m["g"]) for m, q in zip(motors, q_joint)]
            cmd.target_velocity = [0.0] * N
            cmd.target_torque = [0.0] * N
            self.pub.publish(cmd)

        def spin_for(self, seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)

    try:  # keep Ctrl-C for our own abort handling instead of rclpy shutting down
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = Tester()
    holds: list = []
    rows: list = []
    enabled = False
    abort = ""
    t0 = time.monotonic()

    def follow(start, goal, label, phase):
        """Command a smooth move and watch tracking; returns the reached target."""
        duration = move_duration(start, goal, args.speed)
        begin = time.monotonic()
        next_send = begin
        error_since = None
        stall_since = None
        while True:
            rclpy.spin_once(node, timeout_sec=0.002)
            now = time.monotonic()
            if now < next_send:
                continue
            next_send += 1.0 / RATE_HZ
            t = now - begin
            target = blend(start, goal, t, duration)
            if not node.fresh():
                raise Abort("feedback lost (a drive stopped answering)")
            error = max(abs(a - b) for a, b in zip(target, node.q))
            if error > args.max_error:
                error_since = error_since or now
                if now - error_since > 1.0:
                    raise Abort(f"tracking error {error:.2f} rad for 1 s during '{label}'")
            else:
                error_since = None
            if max(abs(v) for v in node.tau) > args.abort_effort and error > 0.05:
                stall_since = stall_since or now
                if now - stall_since > 1.0:
                    raise Abort(f"stall: torque above {args.abort_effort} N·m for 1 s during '{label}'")
            else:
                stall_since = None
            node.send(target)
            rows.append([round(now - t0, 3), phase, label, *target, *node.q, *node.tau])
            if t >= duration:
                return tuple(goal)

    def hold(pose, label, side):
        record = []
        begin = time.monotonic()
        while time.monotonic() - begin < HOLD_SETTLE_SEC + HOLD_RECORD_SEC:
            rclpy.spin_once(node, timeout_sec=0.01)
            if not node.fresh():
                raise Abort("feedback lost during a hold")
            node.send(pose)
            now = time.monotonic()
            rows.append([round(now - t0, 3), "hold" + side, label, *pose, *node.q, *node.tau])
            if now - begin >= HOLD_SETTLE_SEC:
                record.append((tuple(node.q), tuple(node.tau)))
        q = tuple(sum(s[0][k] for s in record) / len(record) for k in range(N))
        tau = tuple(sum(s[1][k] for s in record) / len(record) for k in range(N))
        holds.append(HoldResult(label, side, q, tau))
        print(f"  hold {label:<12} from {'above' if side == '+' else 'below'}: "
              + "  ".join(f"{j[-1]}:{t:+5.2f}" for j, t in zip(JOINTS, tau)) + "  N·m")

    try:
        register_drives(lambda wanted: node.add(AddDevices.Request(device_ids=wanted)), ids,
                        pause=lambda: node.spin_for(0.5))
        deadline = time.monotonic() + 5.0
        while not node.fresh() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.fresh():
            missing = [ids[k] for k in range(N) if time.monotonic() - node.seen[k] > FEEDBACK_TIMEOUT]
            raise Abort(f"drives {missing} do not answer; check power and CAN first (can_watch.sh)")

        print(f"=== checking that the arm is still for {SETTLE_STILL_SEC:.0f} s")
        baseline = list(node.q)
        node.spin_for(SETTLE_STILL_SEC)
        moved = max(abs(a - b) for a, b in zip(node.q, baseline))
        if moved > SETTLE_STILL_LIMIT:
            raise Abort(f"the arm moved {moved:.3f} rad while it should rest; support it and retry")
        input("\n  The arm must rest on the HOME markers. Path clear, hand on the supply?\n"
              "  Press Enter to zero at home and enable (Ctrl-C to cancel) ")
        node.call("zero", Generic.Request(device_ids=ids), "zero at home")
        node.call("mode", SetMode.Request(device_ids=ids, mode=["POSITION_PID"] * N), "set_mode POSITION_PID")
        for _ in range(30):
            node.send(HOME)
            node.spin_for(0.01)
        node.call("enable", Generic.Request(device_ids=ids), "enable")
        enabled = True
        node.spin_for(0.5)
        if max(abs(v) for v in node.q) > 0.05:
            raise Abort(f"after zeroing the joints read {[round(v, 3) for v in node.q]}, not 0")

        current = HOME
        for step in plan:
            if step.kind == "move":
                print(f"  -> {step.label}")
                current = follow(current, step.target, step.label, "move")
            else:
                hold(step.target, step.label, step.side)
    except KeyboardInterrupt:
        abort = "Ctrl-C"
    except Abort as exc:
        abort = str(exc)

    if abort and enabled:
        print(f"\n  ABORT: {abort}")
        held = tuple(node.q) if node.fresh() else None
        if held is not None:
            for _ in range(20):
                node.send(held)
                node.spin_for(0.01)
            try:
                input("  The arm is held where it is. Press Enter to return home slowly,\n"
                      "  or Ctrl-C to disable now (support the arm first!) ")
                current = held
                for step in return_route(held[0]):
                    print(f"  -> {step.label}")
                    current = follow(current, step.target, step.label, "return")
            except (KeyboardInterrupt, Abort) as exc:
                print(f"  not returning ({exc or 'Ctrl-C'})")
    if enabled:
        try:
            input("\n  Press Enter to disable the drives (the arm may settle slightly) ")
        except KeyboardInterrupt:
            pass
        try:
            node.call("disable", Generic.Request(device_ids=ids), "disable", timeout=3.0)
        except Exception as exc:  # md_node shutdown still stops the drives via watchdog
            print(f"  disable failed ({exc}); stopping md_node")
    elif abort:
        print(f"\n  STOPPED before enabling: {abort}")

    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t_s", "phase", "label"] + [f"target_{j}" for j in JOINTS]
                        + [f"q_{j}" for j in JOINTS] + [f"tau_{j}_Nm" for j in JOINTS])
        writer.writerows(rows)
    node.destroy_node()
    rclpy.shutdown()
    return holds, abort


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Holding-torque test against the URDF gravity model")
    parser.add_argument("--poses", type=Path, default=POSES_FILE, help="pose file (default scripts/gravity_hold_poses.yaml)")
    parser.add_argument("--speed", type=float, default=0.2, help="peak joint speed rad/s (default 0.2)")
    parser.add_argument("--max-error", type=float, default=0.3, help="abort if tracking error exceeds this for 1 s (rad)")
    parser.add_argument("--abort-effort", type=float, default=10.0, help="abort on a stall above this joint torque (N·m)")
    parser.add_argument("--dry-run", action="store_true", help="print route and model torques, no hardware")
    args = parser.parse_args(argv)

    hold_poses, route_joint1, delta = load_poses(args.poses)
    plan = build_plan(hold_poses, route_joint1, delta)
    model = gm.GravityModel.from_urdf()
    motors = load_motors()

    print("=== route (joint side, rad)")
    for step in plan:
        if step.kind == "move":
            print(f"  move {step.label:<22} " + " ".join(f"{v:+.3f}" for v in step.target))
    print("=== model holding torque at the hold poses (N·m)")
    for name, pose in hold_poses.items():
        tau = model.holding_torque_from_lists(list(JOINTS), list(pose))
        print(f"  {name:<12} " + "  ".join(f"{j}:{tau[j]:+.2f}" for j in JOINTS))
    if args.dry_run:
        return 0

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S")
    base = OUT_DIR / f"{stamp}_gravity_hold"
    csv_path, report_path, log_path = (base.with_suffix(".csv"), base.with_suffix(".txt"),
                                       base.with_name(base.name + "_md_node.log"))
    kill_leftovers()
    print("=== clearing latched drive warnings")
    for m in motors:
        subprocess.run(["candletool", "md", "-i", str(m["id"]), "clear"], check=False,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print("=== starting md_node")
    proc = start_md_node(log_path)
    try:
        holds, abort = run_on_hardware(args, motors, plan, route_joint1, csv_path)
    finally:
        stop_md_node(proc)
        kill_leftovers()

    rows, per_joint = summarize(holds, model)
    report = [f"gravity hold test {stamp}", f"poses: {args.poses}", f"abort: {abort or 'none'}", ""]
    report += format_report(rows, per_joint) if rows else ["no complete hold pair recorded"]
    report += ["", f"csv: {csv_path}", f"md_node log: {log_path}"]
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n=== RESULT")
    for line in report:
        print("  " + line)
    print(f"  report: {report_path}")
    return 0 if not abort else 2


if __name__ == "__main__":
    sys.exit(main())
