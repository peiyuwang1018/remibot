#!/usr/bin/env python3
"""Identify joint friction with constant-speed sweeps, without trusting the gravity model.

Usage (through friction_sweep_test.sh, which sources ROS):
    ./scripts/friction_sweep_test.sh                    # all joints in scripts/friction_sweep.yaml
    ./scripts/friction_sweep_test.sh --joints joint2    # one joint
    ./scripts/friction_sweep_test.sh --dry-run          # plan, range ends and duration only

Before starting: power on with the arm resting on the home markers, nothing in the
work area, one hand on the supply OUTPUT key, console stopped
(bash scripts/stop_kitchen_arm.sh). The script starts its own md_node.

Principle: a joint moving at constant speed v needs tau = g(q) + f(v). Sweeping
the same range up (+v) and down (-v) gives, at every angle q,
    gravity   g(q) ~ (tau_up(q) + tau_down(q)) / 2
    friction  f(v) ~ (tau_up(q) - tau_down(q)) / 2      (mean of both directions)
Doing this at several speeds gives f against v, fitted as Coulomb + viscous:
    f(v) = F_c + F_v * v.
With the URDF model g_hat(q), the two directions are also reported separately
(f_up = tau_up - g_hat, f_down = g_hat - tau_down).

At each reversal the torque swings from +f to -f. The motor angle needed for that
swing ("reversal travel") includes compliance and, for J1, belt backlash.

Safety as in gravity_hold_test: abort on lost feedback, a tracking error above
--max-error for 1 s, or a stall above --abort-effort; the arm is then held and
the operator chooses between a slow return home (Enter) and disabling (Ctrl-C).
"""

from __future__ import annotations

import argparse
import csv
import math
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))

import gravity_hold_test as gh  # noqa: E402  (shared helpers, verified on hardware)
import gravity_model as gm  # noqa: E402

CONFIG_FILE = SCRIPTS / "friction_sweep.yaml"
JOINTS = gh.JOINTS
N = gh.N  # number of arm joints (5 or 6)
BIN_WIDTH = 0.05
STEADY_MARGIN = 0.15  # s trimmed at both ends of the constant-speed phase
RATE_HZ = 100.0


# --- pure helpers (tested offline) --------------------------------------------


@dataclass(frozen=True)
class Trapezoid:
    start: float
    end: float
    speed: float
    accel: float
    skip: float = 0.0  # travel after the start excluded from analysis (reversal take-up)

    @property
    def distance(self) -> float:
        return abs(self.end - self.start)

    @property
    def ramp_time(self) -> float:
        return min(self.speed / self.accel, math.sqrt(self.distance / self.accel))

    @property
    def peak(self) -> float:
        return self.accel * self.ramp_time

    @property
    def cruise_time(self) -> float:
        cruise = self.distance - self.peak * self.ramp_time
        return max(0.0, cruise / self.peak) if self.peak > 0 else 0.0

    @property
    def duration(self) -> float:
        return 2 * self.ramp_time + self.cruise_time

    def at(self, t: float) -> tuple:
        """Position, signed velocity and whether t lies in the trimmed constant-speed phase."""
        sign = 1.0 if self.end >= self.start else -1.0
        t = min(max(t, 0.0), self.duration)
        tr, tc, a, vp = self.ramp_time, self.cruise_time, self.accel, self.peak
        if t < tr:
            s, v = 0.5 * a * t * t, a * t
        elif t < tr + tc:
            s, v = 0.5 * a * tr * tr + vp * (t - tr), vp
        else:
            td = self.duration - t
            s, v = self.distance - 0.5 * a * td * td, a * td
        steady = (tc > 2 * STEADY_MARGIN and tr + STEADY_MARGIN <= t <= tr + tc - STEADY_MARGIN
                  and s >= self.skip)
        return self.start + sign * s, sign * v, steady


@dataclass(frozen=True)
class Sweep:
    joint: int
    start: float
    end: float
    speed: float

    @property
    def direction(self) -> int:
        return 1 if self.end >= self.start else -1


def load_config(path: Path = CONFIG_FILE) -> dict:
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    base = tuple(float(v) for v in cfg["base_pose"])
    if gh.clamp_pose(base) != base:
        raise ValueError("base_pose is outside the joint limits")
    ranges = {}
    for name, (lo, hi) in cfg["ranges"].items():
        index = JOINTS.index(name)
        lo, hi = float(lo), float(hi)
        limit_lo, limit_hi = gh.LIMITS[index]
        if not limit_lo <= lo < hi <= limit_hi:
            raise ValueError(f"range of {name} must lie inside {gh.LIMITS[index]} with low < high")
        ranges[name] = (lo, hi)
    order = [str(j) for j in cfg["order"]]
    for name in order:
        if name not in ranges:
            raise ValueError(f"{name} is in order but has no range")
    speeds = sorted(float(v) for v in cfg["speeds"])
    if not speeds or speeds[0] <= 0:
        raise ValueError("speeds must be positive")
    skip = float(cfg.get("skip_travel", 0.1))
    shortest = min(hi - lo for lo, hi in ranges.values())
    if not 0 <= skip < 0.6 * shortest:
        raise ValueError(f"skip_travel {skip} leaves too little of the shortest range {shortest:.2f} rad")
    return {"base": base, "order": order, "ranges": ranges, "speeds": speeds,
            "accel": float(cfg["acceleration"]), "pause": float(cfg["pause"]), "skip": skip}


def build_plan(cfg: dict, joints: list) -> list:
    """Steps: ('move', pose, label) | ('sweep', Sweep, pose_at_end) | ('pause', seconds)."""
    base = cfg["base"]
    steps = [("move", gh.PREP, "prep"), ("move", gh.with_joint1(gh.PREP, base[0]), "prep_turned"),
             ("move", base, "base")]
    for name in joints:
        index = JOINTS.index(name)
        lo, hi = cfg["ranges"][name]
        low_pose = tuple(lo if k == index else v for k, v in enumerate(base))
        steps.append(("move", low_pose, f"{name} low end"))
        for speed in cfg["speeds"]:
            steps.append(("pause", cfg["pause"]))
            steps.append(("sweep", Sweep(index, lo, hi, speed)))
            steps.append(("pause", cfg["pause"]))
            steps.append(("sweep", Sweep(index, hi, lo, speed)))
        steps.append(("move", base, "base"))
    return steps


def plan_duration(cfg: dict, joints: list) -> float:
    total = 0.0
    for step in build_plan(cfg, joints):
        if step[0] == "sweep":
            s = step[1]
            total += Trapezoid(s.start, s.end, s.speed, cfg["accel"]).duration
        elif step[0] == "pause":
            total += step[1]
        else:
            total += 4.0  # positioning moves, rough
    return total


@dataclass
class Sample:
    q: tuple       # all joints, measured
    dq: float      # tested joint, measured
    tau: float     # tested joint, joint side
    steady: bool


@dataclass
class Pass:
    joint: int
    speed: float
    direction: int
    samples: list = field(default_factory=list)


def fit_line(xs, ys) -> tuple:
    """Least squares y = a + b x; returns (a, b, r2). Needs two distinct x values."""
    n = len(xs)
    if n < 2 or len(set(xs)) < 2:
        return math.nan, math.nan, math.nan
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    b = sxy / sxx
    a = my - b * mx
    ss_res = sum((y - a - b * x) ** 2 for x, y in zip(xs, ys))
    ss_tot = sum((y - my) ** 2 for y in ys)
    return a, b, (1.0 - ss_res / ss_tot) if ss_tot > 1e-12 else 1.0


def _bins(samples: list, joint: int) -> dict:
    out: dict = {}
    for s in samples:
        if not s.steady or not all(math.isfinite(v) for v in (s.tau, s.q[joint])):
            continue
        key = round(s.q[joint] / BIN_WIDTH)
        out.setdefault(key, []).append(s)
    return out


def _mean(values) -> float:
    values = list(values)
    return sum(values) / len(values) if values else math.nan


def reversal_travel(passes: list, joint: int, friction: float, gravity_at) -> float:
    """Motor angle the joint travels after a reversal until friction has swung 75 %.

    Right after a reversal the residual tau - g(q) still sits at the old side
    (-F for an up pass); it reaches +F/2 only after compliance and backlash are
    taken up. Uses the slowest sweeps. NaN when friction is too small to judge.
    """
    if not math.isfinite(friction) or friction < 0.1:
        return math.nan
    slowest = min(p.speed for p in passes)
    travels = []
    for p in passes:
        if p.speed != slowest or not p.samples:
            continue
        q0 = p.samples[0].q[joint]
        for s in p.samples:
            residual = p.direction * (s.tau - gravity_at(s.q))
            if residual >= 0.5 * friction:
                travels.append(abs(s.q[joint] - q0))
                break
    return _mean(travels) if travels else math.nan


@dataclass
class JointResult:
    joint: str
    per_speed: list         # (speed, f_sym, f_up, f_down, bins)
    fit_sym: tuple          # (F_c, F_v, r2)
    fit_up: tuple
    fit_down: tuple
    gravity_scale: float    # measured gravity / model over the sweep
    gravity_load: float     # max |model| over the sweep
    reversal: float         # rad


def _gravity_lookup(passes: list, joint: int, model_tau):
    """Measured gravity g(q) = (up + down) / 2 per bin at the slowest speed, nearest bin."""
    slowest = min(p.speed for p in passes)
    up = _bins([s for p in passes if p.speed == slowest and p.direction > 0 for s in p.samples], joint)
    down = _bins([s for p in passes if p.speed == slowest and p.direction < 0 for s in p.samples], joint)
    table = {k: 0.5 * (_mean(s.tau for s in up[k]) + _mean(s.tau for s in down[k])) for k in set(up) & set(down)}
    if not table:
        return model_tau

    def at(q) -> float:
        key = min(table, key=lambda k: abs(k - q[joint] / BIN_WIDTH))
        return table[key]
    return at


def analyze_joint(passes: list, model: gm.GravityModel, joint: int) -> JointResult:
    def model_tau(q) -> float:
        return model.holding_torque_from_lists(list(JOINTS), list(q))[JOINTS[joint]]

    per_speed = []
    g_pairs = []
    for speed in sorted({p.speed for p in passes}):
        up = [s for p in passes if p.speed == speed and p.direction > 0 for s in p.samples]
        down = [s for p in passes if p.speed == speed and p.direction < 0 for s in p.samples]
        bins_up, bins_down = _bins(up, joint), _bins(down, joint)
        f_sym, f_up, f_down = [], [], []
        for key in sorted(set(bins_up) & set(bins_down)):
            tu = _mean(s.tau for s in bins_up[key])
            td = _mean(s.tau for s in bins_down[key])
            q_mean = tuple(_mean(s.q[k] for s in bins_up[key] + bins_down[key]) for k in range(N))
            g_hat = model_tau(q_mean)
            f_sym.append(0.5 * (tu - td))
            f_up.append(tu - g_hat)
            f_down.append(g_hat - td)
            g_pairs.append((g_hat, 0.5 * (tu + td)))
        per_speed.append((speed, _mean(f_sym), _mean(f_up), _mean(f_down), len(f_sym)))
    usable = [row for row in per_speed if row[4] > 0]
    speeds = [row[0] for row in usable]
    fits = [fit_line(speeds, [row[col] for row in usable]) for col in (1, 2, 3)]
    load = max((abs(g) for g, _ in g_pairs), default=0.0)
    denom = sum(g * g for g, _ in g_pairs)
    scale = sum(g * m for g, m in g_pairs) / denom if denom > 1e-9 and load >= 0.3 else math.nan
    friction = fits[0][0] if math.isfinite(fits[0][0]) else _mean(row[1] for row in usable)
    travel = reversal_travel(passes, joint, friction, _gravity_lookup(passes, joint, model_tau))
    return JointResult(JOINTS[joint], per_speed, fits[0], fits[1], fits[2], scale, load, travel)


def format_results(results: list) -> list:
    lines = []
    for r in results:
        lines.append(f"{r.joint}")
        if not any(row[4] for row in r.per_speed):
            lines += ["  no complete up/down pair recorded", ""]
            continue
        lines.append(f"  {'speed':>6} {'f mean':>7} {'f up':>7} {'f down':>7} {'bins':>5}   (N·m; up/down use the URDF model)")
        for speed, f_sym, f_up, f_down, n in r.per_speed:
            if n == 0:
                continue
            lines.append(f"  {speed:6.2f} {f_sym:7.2f} {f_up:7.2f} {f_down:7.2f} {n:5d}")
        for label, (fc, fv, r2) in (("mean", r.fit_sym), ("up", r.fit_up), ("down", r.fit_down)):
            if math.isfinite(fc):
                lines.append(f"  fit {label:<4} F_c {fc:+.2f} N·m, F_v {fv:+.2f} N·m·s/rad, R² {r2:.2f}")
        if math.isfinite(r.gravity_scale):
            lines.append(f"  gravity over the sweep: measured/model {r.gravity_scale:.2f}")
        else:
            lines.append(f"  gravity over the sweep: load below 0.3 N·m (max {r.gravity_load:.2f}), scale not judged")
        if math.isfinite(r.reversal):
            lines.append(f"  reversal travel {r.reversal:.3f} rad ({math.degrees(r.reversal):.1f}°): "
                         "compliance plus backlash")
        lines.append("")
    return lines


# --- hardware -------------------------------------------------------------------


def run_on_hardware(args, cfg: dict, joints: list, csv_path: Path) -> tuple:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from candle_ros2.msg import MotionCmd
    from candle_ros2.srv import AddDevices, Generic, SetMode

    motors = gh.load_motors()
    ids = [m["id"] for m in motors]
    index_of = {m["id"]: i for i, m in enumerate(motors)}

    class Bench(Node):
        def __init__(self):
            super().__init__("friction_sweep_test")
            self.q = [math.nan] * N
            self.dq = [math.nan] * N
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

        def send(self, q_joint):
            cmd = MotionCmd()
            cmd.device_ids = list(ids)
            cmd.target_position = [float(m["d"] * q / m["g"]) for m, q in zip(motors, q_joint)]
            cmd.target_velocity = [0.0] * N
            cmd.target_torque = [0.0] * N
            self.pub.publish(cmd)

        def spin_for(self, seconds, hold=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)
                if hold is not None:
                    self.send(hold)

    try:  # keep Ctrl-C for our own abort handling
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = Bench()
    rows: list = []
    passes: list = []
    enabled = False
    abort = ""
    t0 = time.monotonic()
    state = {"error_since": None, "stall_since": None}

    def guard(target, label):
        if not node.fresh():
            raise gh.Abort("feedback lost (a drive stopped answering)")
        now = time.monotonic()
        error = max(abs(a - b) for a, b in zip(target, node.q))
        if error > args.max_error:
            state["error_since"] = state["error_since"] or now
            if now - state["error_since"] > 1.0:
                raise gh.Abort(f"tracking error {error:.2f} rad for 1 s during '{label}'")
        else:
            state["error_since"] = None
        if max(abs(v) for v in node.tau if math.isfinite(v)) > args.abort_effort and error > 0.05:
            state["stall_since"] = state["stall_since"] or now
            if now - state["stall_since"] > 1.0:
                raise gh.Abort(f"stall above {args.abort_effort} N·m for 1 s during '{label}'")
        else:
            state["stall_since"] = None

    def run_profile(duration, target_at, label, record=None):
        begin = time.monotonic()
        next_send = begin
        while True:
            rclpy.spin_once(node, timeout_sec=0.002)
            now = time.monotonic()
            if now < next_send:
                continue
            next_send += 1.0 / RATE_HZ
            t = now - begin
            target, steady = target_at(t)
            guard(target, label)
            node.send(target)
            rows.append([round(now - t0, 3), label, int(steady), *target, *node.q, *node.dq, *node.tau])
            if record is not None:
                record(steady)
            if t >= duration:
                return tuple(target)

    def move(current, goal, label):
        duration = gh.move_duration(current, goal, args.speed)
        return run_profile(duration, lambda t: (gh.blend(current, goal, t, duration), False), label)

    def sweep(current, s: Sweep):
        profile = Trapezoid(s.start, s.end, s.speed, cfg["accel"], cfg["skip"])
        p = Pass(s.joint, s.speed, s.direction)

        def target_at(t):
            pos, _, steady = profile.at(t)
            return tuple(pos if k == s.joint else v for k, v in enumerate(current)), steady

        def record(steady):
            p.samples.append(Sample(tuple(node.q), node.dq[s.joint], node.tau[s.joint], steady))

        label = f"{JOINTS[s.joint]} {'up' if s.direction > 0 else 'down'} {s.speed:.2f} rad/s"
        print(f"  sweep {label}")
        end = run_profile(profile.duration, target_at, label, record)
        passes.append(p)
        return end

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
              "  Press Enter to zero at home and enable (Ctrl-C to cancel) ")
        node.call("zero", Generic.Request(device_ids=ids), "zero at home")
        node.call("mode", SetMode.Request(device_ids=ids, mode=["POSITION_PID"] * N), "set_mode POSITION_PID")
        for _ in range(30):
            node.send(gh.HOME)
            node.spin_for(0.01)
        node.call("enable", Generic.Request(device_ids=ids), "enable")
        enabled = True
        node.spin_for(0.5, hold=gh.HOME)
        if max(abs(v) for v in node.q) > 0.05:
            raise gh.Abort(f"after zeroing the joints read {[round(v, 3) for v in node.q]}, not 0")

        current = gh.HOME
        for step in build_plan(cfg, joints):
            if step[0] == "move":
                print(f"  -> {step[2]}")
                current = move(current, step[1], step[2])
            elif step[0] == "pause":
                node.spin_for(step[1], hold=current)
            else:
                current = sweep(current, step[1])
        for step in gh.return_route(cfg["base"][0]):
            print(f"  -> {step.label}")
            current = move(current, step.target, step.label)
    except KeyboardInterrupt:
        abort = "Ctrl-C"
    except gh.Abort as exc:
        abort = str(exc)

    if abort and enabled:
        print(f"\n  ABORT: {abort}")
        if node.fresh():
            held = tuple(node.q)
            node.spin_for(0.2, hold=held)
            try:
                input("  The arm is held where it is. Press Enter to return home slowly,\n"
                      "  or Ctrl-C to disable now (support the arm first!) ")
                current = held
                for step in gh.return_route(held[0]):
                    print(f"  -> {step.label}")
                    current = move(current, step.target, step.label)
            except (KeyboardInterrupt, gh.Abort) as exc:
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
        writer.writerow(["t_s", "label", "steady"] + [f"target_{j}" for j in JOINTS]
                        + [f"q_{j}" for j in JOINTS] + [f"dq_{j}" for j in JOINTS]
                        + [f"tau_{j}_Nm" for j in JOINTS])
        writer.writerows(rows)
    node.destroy_node()
    rclpy.shutdown()
    return passes, abort


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Friction identification by constant-speed sweeps")
    parser.add_argument("--config", type=Path, default=CONFIG_FILE, help="settings (default scripts/friction_sweep.yaml)")
    parser.add_argument("--joints", default="", help="comma-separated subset, e.g. joint2,joint3")
    parser.add_argument("--speed", type=float, default=0.2, help="peak speed of positioning moves (rad/s)")
    parser.add_argument("--max-error", type=float, default=0.3, help="abort if tracking error exceeds this for 1 s (rad)")
    parser.add_argument("--abort-effort", type=float, default=10.0, help="abort on a stall above this joint torque (N·m)")
    parser.add_argument("--dry-run", action="store_true", help="print the plan and duration, no hardware")
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    joints = [j.strip() for j in args.joints.split(",") if j.strip()] or cfg["order"]
    for name in joints:
        if name not in cfg["ranges"]:
            raise SystemExit(f"{name} has no range in {args.config}")

    print("=== sweep plan (joint side, rad)")
    print("  base pose " + " ".join(f"{v:+.3f}" for v in cfg["base"]))
    for name in joints:
        lo, hi = cfg["ranges"][name]
        print(f"  {name}: {lo:+.3f} .. {hi:+.3f} rad at {', '.join(f'{v:g}' for v in cfg['speeds'])} rad/s, up and down")
    print(f"  the first {cfg['skip']:.2f} rad after each reversal are left out of the fit")
    print(f"  estimated duration {plan_duration(cfg, joints) / 60:.1f} min plus the way there and back")
    if args.dry_run:
        return 0

    model = gm.GravityModel.from_urdf()
    gh.OUT_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S")
    base = gh.OUT_DIR / f"{stamp}_friction_sweep"
    csv_path, report_path, log_path = (base.with_suffix(".csv"), base.with_suffix(".txt"),
                                       base.with_name(base.name + "_md_node.log"))
    gh.kill_leftovers()
    print("=== clearing latched drive warnings")
    for m in gh.load_motors():
        subprocess.run(["candletool", "md", "-i", str(m["id"]), "clear"], check=False,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print("=== starting md_node")
    proc = gh.start_md_node(log_path)
    try:
        passes, abort = run_on_hardware(args, cfg, joints, csv_path)
    finally:
        gh.stop_md_node(proc)
        gh.kill_leftovers()

    results = []
    for name in joints:
        index = JOINTS.index(name)
        mine = [p for p in passes if p.joint == index]
        if mine:
            results.append(analyze_joint(mine, model, index))
    report = [f"friction sweep {stamp}", f"config: {args.config}", f"abort: {abort or 'none'}", ""]
    report += format_results(results) if results else ["no complete sweep recorded"]
    report += [f"csv: {csv_path}", f"md_node log: {log_path}"]
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n=== RESULT")
    for line in report:
        print("  " + line)
    print(f"  report: {report_path}")
    return 0 if not abort else 2


if __name__ == "__main__":
    sys.exit(main())
