#!/usr/bin/env python3
"""First impedance test: gravity feedforward check, then drag teaching.

Usage (through impedance_test.sh, which sources ROS):
    bash scripts/impedance_test.sh --dry-run      # gains, model torques at the pose; no hardware
    bash scripts/impedance_test.sh                # stage A, then stage B after a prompt
    bash scripts/impedance_test.sh --hold-only    # stage A only

Before starting: arm on the home markers, console stopped (bash scripts/stop_kitchen_arm.sh),
hand on the supply OUTPUT key. The script starts its own md_node.

Sequence
  0. Zero at home, choose IMPEDANCE while still disabled, enable, then move
     home -> prep -> J1 turned (the pose in scripts/impedance_test.yaml) with the
     stiff spring and gravity feedforward. The mode is never changed again while
     enabled: a mode change resets the drives' target to 0 (2 Dec, J1 swung back
     from 1.85 rad), which is harmless only at home. Stiffness changes are gain
     writes with the target at the current angle.
  A. Enter: stiff spring at the pose.
     tau = K (q_t - q) - D v + tau_ff. Five seconds with tau_ff = g_hat(q), five with
     tau_ff ramped to 0, five with it back on. Without feedforward the spring sags by
     g/K; with it the remaining error times K is the model error in N·m.
  B. Enter with a hand on the arm: K = 0, tau_ff = g_hat(q) + alpha F_c tanh(v / eps),
     some damping. The arm should float and follow the hand. Leaving the box around
     the pose or moving faster than max_speed catches the arm (stiff hold where it is).
     Enter (or the time limit) ends the stage.
  End: stiff spring, back to the pose, home, Enter to disable.

Safety as in the bench tests: lost feedback, tracking error above --max-error for 1 s,
or a stall above --abort-effort aborts; the stiff spring then holds the arm where it is.
"""

from __future__ import annotations

import argparse
import csv
import math
import select
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import yaml

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))

import gravity_hold_test as gh  # noqa: E402
import gravity_model as gm  # noqa: E402

CONFIG_FILE = SCRIPTS / ("impedance_test.yaml" if gh.N == 5 else f"impedance_test_{gh.ARM.name}.yaml")
JOINTS = gh.JOINTS
N = gh.N  # number of arm joints (5 or 6)
RATE_HZ = 100.0
# 2 Dec, first hardware run: after /md/set_mode the drives' target position reset
# to 0, and a target equal to the one sent before the switch was not applied
# again. J2..J4 (dithering) recovered within 40 ms; J1 (constant target) swung
# from 1.85 to 0 rad. The mode is therefore chosen once, at home and disabled.
# As a second line of defence every command alternates by JITTER, so no two
# consecutive targets are equal, and enabling happens under a low torque ceiling
# that is raised only after the arm has held home for SWITCH_WATCH.
JITTER = 2e-5                 # rad, actuator side, alternating sign
SWITCH_MARGIN = 0.6           # N·m above |feedforward| allowed right after enabling
SWITCH_WATCH = 0.5            # s
SWITCH_TOL = 0.03             # rad a joint may move during the watch


# --- pure helpers (tested offline) --------------------------------------------


FIRMWARE_MARGIN = 0.95      # set_hardware_limits.py: MARGIN_RATIO
FIRMWARE_ZERO_AVOID = 0.01  # set_hardware_limits.py: ZERO_AVOID_MARGIN
FIRMWARE_CLEARANCE = 0.03   # rad a drag catch point keeps from the firmware limit


def firmware_limits(motors: list | None = None) -> list:
    """Joint-side position limits that set_hardware_limits.py writes into the drives.

    Same rule as that script: the software band (gravity_hold_test.LIMITS) converted
    to the motor side, shrunk to 95 % about its centre, a lower bound >= 0 pushed to
    -0.01 (and an upper bound <= 0 to +0.01), converted back. On 3 Dec J3 reached
    +2.127, exactly its limit here, and went limp: drag must stay inside these.
    """
    motors = motors or gh.load_motors()
    out = []
    for (jlo, jhi), m in zip(gh.LIMITS, motors):
        a, b = sorted((m["d"] * jlo * m["g"], m["d"] * jhi * m["g"]))
        centre, half = (a + b) / 2, (b - a) / 2 * FIRMWARE_MARGIN
        lo, hi = centre - half, centre + half
        lo = -FIRMWARE_ZERO_AVOID if lo >= 0 else lo
        hi = FIRMWARE_ZERO_AVOID if hi <= 0 else hi
        out.append(tuple(sorted((lo / (m["d"] * m["g"]), hi / (m["d"] * m["g"])))))
    return out


def load_config(path: Path = CONFIG_FILE) -> dict:
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    pose = tuple(float(v) for v in cfg["pose"])
    if len(pose) != N:
        raise ValueError(f"pose needs {N} values")
    if gh.clamp_pose(pose) != pose:
        raise ValueError("pose is outside the joint limits")
    teach_pose = tuple(float(v) for v in cfg.get("teach_pose", gh.PREP))
    if len(teach_pose) != N or gh.clamp_pose(teach_pose) != teach_pose:
        raise ValueError("teach_pose is outside the joint limits")

    def five(values, name, minimum=0.0):
        """One value per joint (five or six, by the arm)."""
        values = [float(v) for v in values]
        if len(values) != N or any(v < minimum for v in values):
            raise ValueError(f"{name} needs {N} values >= {minimum}")
        return values

    out = {
        "pose": pose,
        "teach_pose": teach_pose,
        "payloads": [(str(p[0]), float(p[1]), tuple(float(v) for v in p[2])) for p in cfg.get("payloads") or []],
        "friction": five(cfg["friction"], "friction"),
        "gravity_scale": five(cfg.get("gravity_scale", [1.0] * N), "gravity_scale", 0.5),
        "eps": float(cfg["friction_eps"]),
        "deadband": float(cfg.get("friction_deadband", 0.0)),
        "max_torque": five(cfg["max_torque"], "max_torque", 0.1),
    }
    hold, drag = cfg["hold"], cfg["drag"]
    out["hold"] = {"K": five(hold["stiffness"], "hold.stiffness"), "D": five(hold["damping"], "hold.damping"),
                   "dither": five(hold["dither"], "hold.dither"), "hz": float(hold["dither_hz"]),
                   "phase": float(hold["phase_seconds"]), "ramp": float(hold["ramp_seconds"])}
    period = 1.0 / out["hold"]["hz"]
    if out["hold"]["phase"] < 4.0 or abs(round(4.0 / period) * period - 4.0) > 1e-6:
        raise ValueError("phase_seconds must be at least 4 s and the last 4 s whole dither periods")
    out["drag"] = {"K": five(drag["stiffness"], "drag.stiffness"), "D": five(drag["damping"], "drag.damping"),
                   "alpha": float(drag["friction_fraction"]), "seconds": float(drag["seconds"]),
                   "range": [(float(lo), float(hi)) for lo, hi in drag["range"]],
                   "max_speed": (five(drag["max_speed"], "drag.max_speed", 0.05)
                                 if isinstance(drag["max_speed"], list) else [float(drag["max_speed"])] * N),
                   "wall": float(drag.get("wall_stiffness", 0.0)), "margin": float(drag.get("wall_margin", 0.0)),
                   "dither": five(drag.get("dither_torque", [0.0] * N), "drag.dither_torque"),
                   "dither_hz": float(drag.get("dither_hz", 25.0)),
                   "j4_lower_vs_j3": sorted((float(a), float(b)) for a, b in drag.get("j4_lower_vs_j3") or [])}
    if max(out["drag"]["dither"]) > 0.5:
        raise ValueError("drag.dither_torque above 0.5 N·m is not a dither any more")
    if out["drag"]["dither_hz"] * 2 > RATE_HZ:
        raise ValueError(f"dither_hz must stay below {RATE_HZ / 2} Hz (command rate {RATE_HZ} Hz)")
    if len(out["drag"]["range"]) != N:
        raise ValueError(f"drag.range needs {N} [low, high] pairs")
    for k, (lo, hi) in enumerate(out["drag"]["range"]):
        limit_lo, limit_hi = gh.LIMITS[k]
        if not (limit_lo <= lo < hi <= limit_hi and lo <= pose[k] <= hi):
            raise ValueError(f"drag.range of {JOINTS[k]} must contain the pose and lie inside {gh.LIMITS[k]}")
    if outside_range(teach_pose, drag_ranges(teach_pose, out["drag"])) >= 0:
        raise ValueError("teach_pose must lie inside the drag ranges")
    for k, ((lo, hi), (flo, fhi)) in enumerate(zip(out["drag"]["range"], firmware_limits())):
        margin = out["drag"]["margin"]
        if lo - margin < flo + FIRMWARE_CLEARANCE or hi + margin > fhi - FIRMWARE_CLEARANCE:
            raise ValueError(f"drag.range of {JOINTS[k]} plus wall_margin must stay {FIRMWARE_CLEARANCE} rad inside "
                             f"the drive's firmware limits {flo:+.3f}..{fhi:+.3f}")
    table = out["drag"]["j4_lower_vs_j3"]
    if table:
        if len({a for a, _ in table}) != len(table):
            raise ValueError("drag.j4_lower_vs_j3 needs distinct J3 values")
        if any(b2 > b1 for (_, b1), (_, b2) in zip(table, table[1:])):
            raise ValueError("drag.j4_lower_vs_j3: the J4 lower bound may only fall as J3 opens")
        if any(not gh.LIMITS[3][0] <= b < out["drag"]["range"][3][1] for _, b in table):
            raise ValueError("drag.j4_lower_vs_j3 bounds must lie inside J4's range")
        if outside_range(pose, drag_ranges(pose, out["drag"])) >= 0:
            raise ValueError("the pose violates drag.j4_lower_vs_j3")
    if not 0.0 <= out["drag"]["alpha"] <= 1.0:
        raise ValueError("friction_fraction must lie in 0..1; above 1 the arm accelerates by itself")
    if out["eps"] <= 0:
        raise ValueError("friction_eps must be positive")
    return out


def actuator_gains(motors: list, K, D, max_torque) -> tuple:
    """Joint-side K, D, torque limit -> actuator-side kp, kd, max_output.

    q_joint = d g q_act and tau_joint = d tau_act / g, so K_act = K g^2 and |tau_act| = g |tau|.
    """
    kp = [k * m["g"] ** 2 for k, m in zip(K, motors)]
    kd = [c * m["g"] ** 2 for c, m in zip(D, motors)]
    limit = [t * m["g"] for t, m in zip(max_torque, motors)]
    return kp, kd, limit


def to_actuator(motors: list, q=None, tau=None) -> list:
    if q is not None:
        return [m["d"] * v / m["g"] for m, v in zip(motors, q)]
    return [m["d"] * m["g"] * v for m, v in zip(motors, tau)]


def switch_limits(tau_ff, max_torque, margin: float = SWITCH_MARGIN) -> list:
    """Torque ceiling during a mode switch: the feedforward plus a margin, never above max."""
    return [min(m, abs(t) + margin) for t, m in zip(tau_ff, max_torque)]


def read_max_torque(ids) -> list:
    """maxTorque register of each drive (actuator side), None where unreadable. Run before md_node."""
    values = []
    for motor_id in ids:
        value = None
        for _ in range(3):
            out = subprocess.run(["candletool", "md", "-i", str(motor_id), "register", "read", "maxTorque"],
                                 capture_output=True, text=True, check=False)
            for line in (out.stdout + out.stderr).splitlines():
                if "has a value of" in line:
                    try:
                        value = float(line.split("has a value of")[-1])
                    except ValueError:
                        pass
            if value is not None:
                break
            time.sleep(0.5)
        values.append(value)
    return values


def friction_ff(v, friction, eps: float, alpha: float, deadband: float = 0.0) -> list:
    """alpha F_c tanh(v / eps), with |v| below the deadband treated as rest.

    At rest the measured velocity is noise (std about 0.007 rad/s, peaks 0.02 on
    2 Dec); without the deadband that noise flipped J2's compensation by ±0.35 N·m.
    """
    out = []
    for x, f in zip(v, friction):
        x = math.copysign(max(0.0, abs(x) - deadband), x)
        out.append(alpha * f * math.tanh(x / eps))
    return out


def clamp(values, limits) -> list:
    return [max(-l, min(l, v)) for v, l in zip(values, limits)]


def wall_torque(q, ranges, stiffness: float) -> list:
    """Soft virtual wall: pushes a joint back towards its range once it is past an end."""
    out = []
    for a, (lo, hi) in zip(q, ranges):
        out.append(stiffness * (lo - a) if a < lo else stiffness * (hi - a) if a > hi else 0.0)
    return out


def drag_ranges(q, drag: dict) -> list:
    """Drag ranges at the configuration q.

    J4's lower bound follows J3 (drag.j4_lower_vs_j3, linear between the listed
    points, constant beyond them): with the forearm folded onto the upper arm the
    wrist reaches the upper arm sooner. J3 is clamped to its own range first, so
    the bound never opens up because J3 is already past its wall.
    """
    ranges = list(drag["range"])
    table = drag.get("j4_lower_vs_j3") or []
    if table:
        lo3, hi3 = ranges[2]
        j3 = min(hi3, max(lo3, q[2]))
        if j3 <= table[0][0]:
            bound = table[0][1]
        elif j3 >= table[-1][0]:
            bound = table[-1][1]
        else:
            for (a0, b0), (a1, b1) in zip(table, table[1:]):
                if a0 <= j3 <= a1:
                    bound = b0 + (b1 - b0) * (j3 - a0) / (a1 - a0)
                    break
        lo4, hi4 = ranges[3]
        ranges[3] = (max(lo4, bound), hi4)
    return ranges


def widen(ranges, margin: float) -> list:
    return [(lo - margin, hi + margin) for lo, hi in ranges]


def outside_range(q, ranges) -> int:
    """Index of the first joint outside its [low, high] range, or -1."""
    for k, (a, (lo, hi)) in enumerate(zip(q, ranges)):
        if not lo <= a <= hi:
            return k
    return -1


def ramp(t: float, start: float, duration: float, rising: bool) -> float:
    s = min(1.0, max(0.0, (t - start) / duration)) if duration > 0 else 1.0
    return s if rising else 1.0 - s


def dither_target(pose, amplitude, hz: float, t: float) -> tuple:
    s = math.sin(2 * math.pi * hz * t)
    return tuple(p + a * s for p, a in zip(pose, amplitude))


def enter_pressed() -> bool:
    """True once a line arrived on stdin (non-blocking); False on a closed stdin."""
    try:
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.readline() != ""
    except (ValueError, OSError):
        pass
    return False


@dataclass
class HoldPhase:
    name: str
    ff_scale: float
    spring: list     # mean K (q_target - q) per joint over whole dither periods
    model: list      # mean g_hat(q) over the same samples


def hold_summary(phases: list) -> list:
    lines = [f"  {'phase':<9} {'':>7} " + " ".join(f"{j:>8}" for j in JOINTS)]
    for p in phases:
        lines.append(f"  {p.name:<9} {'spring':>7} " + " ".join(f"{v:+8.2f}" for v in p.spring))
    on = [p for p in phases if p.ff_scale > 0.5]
    off = [p for p in phases if p.ff_scale < 0.5]
    if on and off:
        lines.append("")
        lines.append("  With feedforward off the spring carries the whole gravity load; friction cancels")
        lines.append("  over the dither. With it on, the spring carries only the model error.")
        for k, j in enumerate(JOINTS):
            g_true = sum(p.spring[k] for p in off) / len(off)
            g_model = sum(p.model[k] for p in off) / len(off)
            residual = sum(p.spring[k] for p in on) / len(on)
            if abs(g_true) < 0.15:
                lines.append(f"  {j}: gravity {g_true:+.2f} N·m, too small to judge")
                continue
            ratio = g_true / g_model if abs(g_model) > 1e-3 else math.nan
            lines.append(f"  {j}: gravity {g_true:+.2f} N·m, model {g_model:+.2f} (measured/model {ratio:.2f}),"
                         f" left for the spring with feedforward {residual:+.2f} N·m"
                         f" ({100 * (1 - abs(residual) / abs(g_true)):.0f} % compensated)")
    return lines


# --- hardware -------------------------------------------------------------------


def run_on_hardware(args, cfg: dict, model: gm.GravityModel, csv_path: Path, original_max=None) -> tuple:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from candle_ros2.msg import ImpedanceCmd, MotionCmd
    from candle_ros2.srv import AddDevices, Generic, SetMode

    motors = gh.load_motors()
    ids = [m["id"] for m in motors]
    index_of = {m["id"]: i for i, m in enumerate(motors)}

    class Bench(Node):
        def __init__(self):
            super().__init__("impedance_test")
            self.q = [math.nan] * N
            self.dq = [0.0] * N
            self.tau = [math.nan] * N
            self.seen = [0.0] * N
            self.flip = 1.0
            self.create_subscription(JointState, "/md/joint_states", self.on_state, 50)
            self.pub = self.create_publisher(MotionCmd, "/md/motion_command", 10)
            self.gains_pub = self.create_publisher(ImpedanceCmd, "/md/impedance_command", 10)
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
                    continue
                m = motors[k]
                self.q[k] = m["d"] * m["g"] * pos
                self.dq[k] = m["d"] * m["g"] * vel
                self.tau[k] = m["d"] * eff / m["g"]
                self.seen[k] = now

        def fresh(self) -> bool:
            now = time.monotonic()
            return all(now - seen <= gh.FEEDBACK_TIMEOUT for seen in self.seen)

        def add(self, request, timeout=15.0):
            client = self.clients_["add"]
            if not client.wait_for_service(timeout_sec=timeout):
                raise gh.Abort("add_mds: service not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                return [False] * len(request.device_ids)
            return list(getattr(future.result(), "success", [True] * len(request.device_ids)))

        def call(self, name, request, label, timeout=15.0):
            client = self.clients_[name]
            if not client.wait_for_service(timeout_sec=timeout):
                raise gh.Abort(f"{label}: service not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                raise gh.Abort(f"{label}: no response")
            success = list(getattr(future.result(), "success", [True]))
            if not all(success):
                raise gh.Abort(f"{label}: success={success}")
            print(f"  {label}: OK")

        def send(self, q_joint, tau_joint=None):
            cmd = MotionCmd()
            cmd.device_ids = list(ids)
            self.flip = -self.flip  # never repeat a target, see JITTER
            cmd.target_position = [float(v + self.flip * JITTER) for v in to_actuator(motors, q=q_joint)]
            cmd.target_velocity = [0.0] * N
            cmd.target_torque = [float(v) for v in to_actuator(motors, tau=tau_joint or [0.0] * N)]
            self.pub.publish(cmd)

        def set_gains(self, K, D, max_torque=None):
            kp, kd, limit = actuator_gains(motors, K, D, max_torque or cfg["max_torque"])
            msg = ImpedanceCmd()
            msg.device_ids = list(ids)
            msg.kp, msg.kd, msg.max_output = [float(v) for v in kp], [float(v) for v in kd], [float(v) for v in limit]
            for _ in range(3):  # topic without acknowledgement; repeat a few times
                self.gains_pub.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.01)

        def spin_for(self, seconds, hold=None, tau=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)
                if hold is not None:
                    self.send(hold, tau)

    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = Bench()
    rows: list = []
    phases: list = []
    events: list = []
    enabled = False
    ever_enabled = False
    mode = "IDLE"
    abort = ""
    t0 = time.monotonic()
    state = {"error_since": None, "stall_since": None}

    def g_hat(q) -> list:
        torques = model.holding_torque_from_lists(list(JOINTS), list(q))
        return clamp([s * torques[j] for s, j in zip(cfg["gravity_scale"], JOINTS)], cfg["max_torque"])

    def guard(target, label, check_error=True):
        if not node.fresh():
            raise gh.Abort("feedback lost (a drive stopped answering)")
        now = time.monotonic()
        error = max(abs(a - b) for a, b in zip(target, node.q))
        if check_error and error > args.max_error:
            state["error_since"] = state["error_since"] or now
            if now - state["error_since"] > 1.0:
                raise gh.Abort(f"tracking error {error:.2f} rad for 1 s during '{label}'")
        else:
            state["error_since"] = None
        if max(abs(v) for v in node.tau if math.isfinite(v)) > args.abort_effort:
            state["stall_since"] = state["stall_since"] or now
            if now - state["stall_since"] > 1.0:
                raise gh.Abort(f"torque above {args.abort_effort} N·m for 1 s during '{label}'")
        else:
            state["stall_since"] = None

    def loop(duration, step, label, check_error=True):
        """Call step(t) -> (target, tau_ff) at RATE_HZ; step may return None to stop early."""
        begin = time.monotonic()
        next_send = begin
        while True:
            rclpy.spin_once(node, timeout_sec=0.002)
            now = time.monotonic()
            if now < next_send:
                continue
            next_send += 1.0 / RATE_HZ
            t = now - begin
            out = step(t)
            if out is None:
                return
            target, tau_ff = out
            guard(target, label, check_error)
            node.send(target, tau_ff)
            rows.append([round(now - t0, 3), label, mode, *target, *node.q, *node.dq, *node.tau, *tau_ff])
            if t >= duration:
                return

    def move(current, goal, label):
        """Positioning move in IMPEDANCE: blended target plus gravity feedforward."""
        duration = gh.move_duration(current, goal, args.speed)
        loop(duration, lambda t: (gh.blend(current, goal, t, duration), g_hat(node.q)), label)
        return tuple(goal)

    def set_mode(name):
        nonlocal mode
        node.call("mode", SetMode.Request(device_ids=ids, mode=[name] * N), f"set_mode {name}")
        mode = name

    def stiffen():
        """Hold where the arm is with the stiff spring: a gain write and a target, no mode change."""
        held = tuple(node.q)
        node.set_gains(cfg["hold"]["K"], cfg["hold"]["D"])
        node.spin_for(0.3, hold=held, tau=g_hat(held))
        return held

    try:
        gh.register_drives(lambda wanted: node.add(AddDevices.Request(device_ids=wanted)), ids,
                           pause=lambda: node.spin_for(0.5))
        deadline = time.monotonic() + 5.0
        while not node.fresh() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.fresh():
            raise gh.Abort("not all drives answer; check them with can_watch.sh")
        print(f"=== checking that the arm is still for {gh.SETTLE_STILL_SEC:.0f} s")
        baseline = list(node.q)
        node.spin_for(gh.SETTLE_STILL_SEC)
        if max(abs(a - b) for a, b in zip(node.q, baseline)) > gh.SETTLE_STILL_LIMIT:
            raise gh.Abort("the arm moved while it should rest; support it and retry")
        input("\n  The arm must rest on the HOME markers. Path clear, hand on the supply?\n"
              "  Press Enter to zero at home and enable in IMPEDANCE (Ctrl-C to cancel) ")
        # The mode is chosen here, once, disabled and at home: a mode change resets the
        # drives' target to 0, which at home is where the arm already is. No set_mode
        # happens again until the drives are disabled.
        node.call("zero", Generic.Request(device_ids=ids), "zero at home")
        hold = cfg["hold"]
        g_home = g_hat(gh.HOME)
        node.set_gains(hold["K"], hold["D"], switch_limits(g_home, cfg["max_torque"]))
        for _ in range(10):
            node.send(gh.HOME, g_home)
            node.spin_for(0.01)
        set_mode("IMPEDANCE")
        for _ in range(20):
            node.send(gh.HOME, g_home)
            node.spin_for(0.01)
        node.call("enable", Generic.Request(device_ids=ids), "enable")
        enabled = True
        ever_enabled = True
        end = time.monotonic() + SWITCH_WATCH
        while time.monotonic() < end:  # low torque ceiling until the drives clearly hold home
            node.send(gh.HOME, g_home)
            node.spin_for(0.01)
            moved = max(abs(v) for v in node.q)
            if moved > SWITCH_TOL:
                raise gh.Abort(f"the arm moved {moved:.3f} rad right after enabling; "
                               f"joints read {[round(v, 3) for v in node.q]}")
        node.set_gains(hold["K"], hold["D"])
        events.append("enabled in IMPEDANCE at home")

        pose = cfg["pose"]
        print("  -> prep")
        current = move(gh.HOME, gh.PREP, "prep")
        print("  -> prep_turned")
        current = move(current, gh.with_joint1(gh.PREP, pose[0]), "prep_turned")
        current = move(current, pose, "pose")
        node.spin_for(1.0, hold=current, tau=g_hat(current))

        # --- stage A ---------------------------------------------------------
        print(f"\n=== stage A: stiff spring K = {hold['K']} N·m/rad at the pose, feedforward on/off/on")
        input("  Press Enter to start (Ctrl-C to skip to the return) ")
        target = tuple(node.q)
        plan = [("ff on", 1.0, None), ("ramp off", None, False), ("ff off", 0.0, None),
                ("ramp on", None, True), ("ff on 2", 1.0, None)]
        clock = {"t": 0.0}  # dither runs continuously across phases
        for name, scale, rising in plan:
            duration = hold["ramp"] if scale is None else hold["phase"]
            samples = []
            start = clock["t"]

            def step(t, scale=scale, rising=rising, samples=samples, duration=duration, start=start):
                s = scale if scale is not None else ramp(t, 0.0, duration, rising)
                tgt = dither_target(target, hold["dither"], hold["hz"], start + t)
                model_now = g_hat(node.q)
                if scale is not None and duration - 4.0 <= t < duration:
                    samples.append(([k * (a - b) for k, a, b in zip(hold["K"], tgt, node.q)], model_now))
                return tgt, [s * v for v in model_now]

            print(f"  {name} ({duration:.0f} s)")
            loop(duration, step, f"A {name}")
            clock["t"] = start + duration
            if samples:
                spring = [sum(s[k] for s, _ in samples) / len(samples) for k in range(N)]
                modeled = [sum(m[k] for _, m in samples) / len(samples) for k in range(N)]
                phases.append(HoldPhase(name, scale, spring, modeled))

        # --- stage B ---------------------------------------------------------
        if not args.hold_only:
            drag = cfg["drag"]
            print(f"\n=== stage B: drag teaching, K = 0, damping {drag['D']}, "
                  f"friction feedforward {drag['alpha']:.0%} of F_c")
            input("  Put one hand on the forearm, then press Enter. Press Enter again to stop. ")
            anchor = tuple(node.q)  # joints with stiffness > 0 in drag stay sprung to this
            node.set_gains(drag["K"], drag["D"])
            events.append("drag started, free joints: "
                          + ", ".join(j for j, k in zip(JOINTS, drag["K"]) if k == 0))
            caught = {"why": ""}

            def drag_step(t):
                if enter_pressed():
                    return None
                q = list(node.q)
                ranges = drag_ranges(q, drag)
                k = outside_range(q, widen(ranges, drag["margin"]))
                over = [abs(v) - m for v, m in zip(node.dq, drag["max_speed"])]
                f = max(range(N), key=lambda i: over[i])
                if k >= 0 or over[f] > 0:
                    caught["why"] = (f"{JOINTS[k]} went {drag['margin']} rad past its range {ranges[k]}"
                                     f" (at {q[k]:+.3f} rad)" if k >= 0
                                     else f"{JOINTS[f]} speed {abs(node.dq[f]):.2f} rad/s above {drag['max_speed'][f]}")
                    return None
                wall = [w if k == 0 else 0.0 for w, k in zip(wall_torque(q, ranges, drag["wall"]), drag["K"])]
                buzz = math.sin(2 * math.pi * drag["dither_hz"] * t)
                ff = [a + b + c + d * buzz for a, b, c, d in
                      zip(g_hat(q), friction_ff(node.dq, cfg["friction"], cfg["eps"], drag["alpha"], cfg["deadband"]),
                          wall, drag["dither"])]
                target = tuple(a if k == 0 else b for a, b, k in zip(q, anchor, drag["K"]))
                return target, clamp(ff, cfg["max_torque"])

            loop(drag["seconds"], drag_step, "B drag", check_error=False)
            caught_at = stiffen()
            if caught["why"]:
                print(f"  CAUGHT: {caught['why']}; holding with the stiff spring")
                events.append(f"drag caught: {caught['why']}")
            else:
                events.append("drag ended")
            moved = [b - a for a, b in zip(pose, caught_at)]
            print("  drag ended at offset " + " ".join(f"{v:+.2f}" for v in moved) + " rad from the pose")

        # J1 may have been dragged far from the pose: bring J2..J5 back to prep at the
        # current J1 first, turn J1 only at prep (it is safe to turn only there), then home.
        current = tuple(node.q)
        for step in [gh.Step("move", gh.with_joint1(gh.PREP, current[0]), "retract")] + gh.return_route(current[0])[1:]:
            print(f"  -> {step.label}")
            current = move(current, step.target, step.label)
        node.spin_for(0.5, hold=current, tau=g_hat(current))
    except KeyboardInterrupt:
        abort = "Ctrl-C"
    except gh.Abort as exc:
        abort = str(exc)

    if abort and enabled:
        print(f"\n  ABORT: {abort}")
        if node.fresh():
            try:
                held = stiffen()
                input("  The arm is held by the stiff spring where it is. Press Enter to return home slowly,\n"
                      "  or Ctrl-C to disable now (support the arm first!) ")
                current = held
                for step in [gh.Step("move", gh.with_joint1(gh.PREP, held[0]), "prep_turned")] + gh.return_route(held[0])[1:]:
                    print(f"  -> {step.label}")
                    current = move(current, step.target, step.label)
            except (KeyboardInterrupt, gh.Abort) as exc:
                print(f"  not returning ({exc or 'Ctrl-C'})")
    if enabled and original_max and all(v is not None for v in original_max):
        # ImpedanceCmd wrote maxTorque, which persists in the drives until a power cycle
        limits = [v / m["g"] for v, m in zip(original_max, motors)]
        node.set_gains(cfg["hold"]["K"], cfg["hold"]["D"], limits)
        print("  restored the drives' maxTorque to " + ", ".join(f"{v:g}" for v in original_max) + " N·m")
    elif enabled:
        print("  could not read the original maxTorque; power-cycle the drives before normal use")
    if enabled:
        try:
            input("\n  Press Enter to disable the drives (the arm may settle slightly) ")
        except KeyboardInterrupt:
            pass
        try:
            node.call("disable", Generic.Request(device_ids=ids), "disable", timeout=3.0)
        except Exception as exc:
            print(f"  disable failed ({exc}); stopping md_node")
    elif abort and not ever_enabled:
        print(f"\n  STOPPED before enabling: {abort}")

    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t_s", "label", "mode"] + [f"target_{j}" for j in JOINTS] + [f"q_{j}" for j in JOINTS]
                        + [f"dq_{j}" for j in JOINTS] + [f"tau_{j}_Nm" for j in JOINTS]
                        + [f"ff_{j}_Nm" for j in JOINTS])
        writer.writerows(rows)
    node.destroy_node()
    rclpy.shutdown()
    return phases, events, abort


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Impedance test: gravity feedforward check and drag teaching")
    parser.add_argument("--config", type=Path, default=CONFIG_FILE)
    parser.add_argument("--hold-only", action="store_true", help="stage A only, no drag teaching")
    parser.add_argument("--speed", type=float, default=0.2, help="peak speed of positioning moves (rad/s)")
    parser.add_argument("--max-error", type=float, default=0.3, help="abort if tracking error exceeds this for 1 s (rad)")
    parser.add_argument("--abort-effort", type=float, default=8.0, help="abort on torque above this for 1 s (N·m)")
    parser.add_argument("--dry-run", action="store_true", help="print gains and model torques, no hardware")
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    model = gm.GravityModel.from_urdf(payloads=cfg["payloads"])
    plain = gm.GravityModel.from_urdf()
    motors = gh.load_motors()
    g_pose = {j: s * v for (j, v), s in zip(model.holding_torque_from_lists(list(JOINTS), list(cfg["pose"])).items(),
                                            cfg["gravity_scale"])}
    g_plain = plain.holding_torque_from_lists(list(JOINTS), list(cfg["pose"]))
    print("=== impedance test plan (joint side)")
    print("  pose      " + " ".join(f"{v:+7.3f}" for v in cfg["pose"]))
    print("  g_hat     " + " ".join(f"{g_pose[j]:+7.2f}" for j in JOINTS) + "  N·m (with payloads and gravity_scale)")
    print("  URDF only " + " ".join(f"{g_plain[j]:+7.2f}" for j in JOINTS) + "  N·m")
    print(f"  stage A: target swings ±{cfg['hold']['dither']} rad at {cfg['hold']['hz']} Hz around the pose")
    print("  sag at K  " + " ".join(f"{1000 * g_pose[j] / k if k else 0:+7.1f}" for j, k in zip(JOINTS, cfg["hold"]["K"]))
          + "  mrad without feedforward (stage A)")
    kp, kd, limit = actuator_gains(motors, cfg["hold"]["K"], cfg["hold"]["D"], cfg["max_torque"])
    print("  drive kp  " + " ".join(f"{v:7.2f}" for v in kp) + "  (actuator side, hold)")
    print("  drive kd  " + " ".join(f"{v:7.2f}" for v in kd))
    print("  max out   " + " ".join(f"{v:7.2f}" for v in limit))
    print(f"  drag: free joints {[j for j, k in zip(JOINTS, cfg['drag']['K']) if k == 0]}, damping {cfg['drag']['D']}, "
          f"friction {cfg['drag']['alpha']:.0%} of {cfg['friction']}")
    print("  drag ranges " + "  ".join(f"{j} {lo:+.2f}..{hi:+.2f}" for j, (lo, hi) in zip(JOINTS, cfg["drag"]["range"]))
          + f", soft wall {cfg['drag']['wall']:g} N·m/rad, caught {cfg['drag']['margin']:g} rad past an end"
          + f" or above {cfg['drag']['max_speed']} rad/s")
    if cfg["drag"]["j4_lower_vs_j3"]:
        print("  J4 lower end follows J3: " + ", ".join(f"J3 {a:.2f} -> {b:+.2f}" for a, b in cfg["drag"]["j4_lower_vs_j3"]))
    if args.dry_run:
        return 0

    gh.OUT_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S")
    base = gh.OUT_DIR / f"{stamp}_impedance"
    csv_path, report_path, log_path = (base.with_suffix(".csv"), base.with_suffix(".txt"),
                                       base.with_name(base.name + "_md_node.log"))
    gh.kill_leftovers()
    print("=== clearing latched drive warnings")
    for m in motors:
        subprocess.run(["candletool", "md", "-i", str(m["id"]), "clear"], check=False,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    original_max = read_max_torque([m["id"] for m in motors])
    print("=== drive maxTorque now: " + ", ".join("?" if v is None else f"{v:g}" for v in original_max) + " N·m")
    print("=== starting md_node")
    proc = gh.start_md_node(log_path)
    try:
        phases, events, abort = run_on_hardware(args, cfg, model, csv_path, original_max)
    finally:
        gh.stop_md_node(proc)
        gh.kill_leftovers()

    report = [f"impedance test {stamp}", f"config: {args.config}", f"abort: {abort or 'none'}",
              "events: " + ("; ".join(events) or "none"), "", "stage A (mean over the last 4 s of each phase, one dither period)"]
    report += hold_summary(phases) if phases else ["  not reached"]
    report += ["", f"csv: {csv_path}", f"md_node log: {log_path}"]
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n=== RESULT")
    for line in report:
        print("  " + line)
    print(f"  report: {report_path}")
    return 0 if not abort else 2


if __name__ == "__main__":
    sys.exit(main())
