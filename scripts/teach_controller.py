#!/usr/bin/env python3
"""Teaching (drag) mode for the console: impedance control, recording, safe entry and exit.

Started by the bringup launch after motor_init. Idle until the state manager asks
it to enter teaching; while active it owns /md/motion_command and publishes
/arm/teach_active = true so the joint mapper stops forwarding /arm/joint_targets.

Enter (only from home, drives enabled in POSITION_PID by motor_init):
  low torque ceiling -> set_mode IMPEDANCE at home -> 0.5 s watch -> normal limits
  -> home -> teach pose (prep since 4 Dec; impedance_test.yaml teach_pose) -> DRAG.
  If teach_pose has J1 turned, J1 turns at prep first (J1 may only turn at prep).
  A mode change resets the drives' target to 0 (2 Dec 2026, J1 swung back from
  1.85 rad), which is harmless only at home, so set_mode is called at home only.
Drag: K = 0 on the free joints, feedforward = gravity + part of the Coulomb
  friction, soft walls at the range ends. Past a wall or too fast the arm is
  caught: stiff spring, target pulled back inside the range, then drag resumes.
Record: while dragging, joint angles, velocities and measured torques at 100 Hz, plus
  every phase change (catch, hold, ...), to ~/remibot_teach/<name>.json
  (format in remibot_console/teach_recording.py).
Hold: stiff spring where the arm is (used for ESTOP), until exit.
Lost drive: a drive silent for 0.3 s, or one that answers but whose torque has not
  followed its command for 0.4 s (3 Dec: J3 at its firmware position limit), ends
  teaching. The other joints stay held by the stiff spring, the lost one gets no
  spring and no feedforward, until the supply is cut (all drives silent) or the
  state manager releases the controller with exit. Then the drives need Initialize.
Exit: stiff spring, J2..J5 back to prep at the current J1, J1 turned at prep, home,
  low ceiling, set_mode POSITION_PID at home, watch, drive maxTorque restored.

Settings: scripts/impedance_test.yaml (the same values as the bench test).
Interfaces:
  services  /remibot/teach/{enter,exit,hold,record_start,record_stop}  std_srvs/Trigger
  topics    /remibot/teach/status (String, JSON), /arm/teach_active (Bool, latched)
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
import gravity_model as gm  # noqa: E402
import impedance_test as it  # noqa: E402
from remibot_console import teach_recording as tr  # noqa: E402

JOINTS = gh.JOINTS
N = gh.N  # number of arm joints (5 or 6)
RATE_HZ = 100.0
HOME_TOL = 0.05           # rad: every joint within this of 0 to count as home
FEEDBACK_TIMEOUT = 0.3
TRACK_ERROR = 0.3         # rad for 1 s during a positioning move -> hold
CATCH_RETURN_SEC = 1.0
CATCH_SETTLE_SEC = 0.5
CATCH_MISS = 0.03          # rad; a range catch that recovered < 40 % of its pull -> hold, do not loop
RECORD_EVERY = 1          # ticks: 100 Hz, the raw rate; trimming and resampling come later
MOVE_SPEED = 0.2          # rad/s peak for positioning moves
DEFAULT_DRIVE_MAX = (24.0, 24.0, 24.0, 7.0, 4.1)   # actuator side, read with candletool on 2 Dec
# A drive that answers but ignores its commands. Its measured torque is its own
# output, so it equals K (target - q) - D dq + feedforward, clipped, whatever the
# hand does. Checked on 3 Dec data: healthy drives stayed below 0.4 N*m for at most
# 0.18 s in a row; J3 after its firmware limit was found 1.8 s after it stopped.
SWITCH_SPAN = 0.08        # rad: a rest point further from the target than this is not trusted
OBEY_TOL = 0.4            # N*m joint side, on |measured - expected| low-passed with OBEY_TAU
OBEY_TAU = 0.1            # s
OBEY_SEC = 0.4            # s above OBEY_TOL -> the drive counts as lost
OBEY_SETTLE = 0.3         # s after new gains before the check resumes
OBEY_PHASES = {"DRAG", "CATCH", "HOLD"}   # IMPEDANCE with known gains and a target that is not ramping


@dataclass
class Output:
    target: tuple | None = None          # joint-side targets to send, None = send nothing
    tau: tuple = (0.0,) * N
    gains: tuple | None = None           # (K, D, max_torque joint side) to publish once
    mode: str | None = None              # set_mode request to issue
    disable: bool = False


@dataclass
class Segment:
    start: tuple
    goal: tuple
    duration: float
    label: str


def plan_moves(points: list, speed: float = MOVE_SPEED) -> list:
    """Straight joint-space segments through the given (pose, label) list."""
    out = []
    for (a, _), (b, label) in zip(points, points[1:]):
        if max(abs(x - y) for x, y in zip(a, b)) > 1e-6:
            out.append(Segment(tuple(a), tuple(b), gh.move_duration(a, b, speed), label))
    return out


def entry_route(pose: tuple) -> list:
    return plan_moves([(gh.HOME, "home"), (gh.PREP, "prep"), (gh.with_joint1(gh.PREP, pose[0]), "prep_turned"),
                       (tuple(pose), "teach pose")])


def exit_route(q: tuple) -> list:
    """J2..J5 to prep at the current J1, then J1 to 0 at prep, then home."""
    return plan_moves([(tuple(q), "here"), (gh.with_joint1(gh.PREP, q[0]), "retract"), (gh.PREP, "prep"),
                       (gh.HOME, "home")])


def clamp_to_ranges(q, ranges) -> tuple:
    return tuple(min(hi, max(lo, v)) for v, (lo, hi) in zip(q, ranges))


@dataclass
class TeachCore:
    """Teaching state machine without ROS. Call tick() at RATE_HZ."""

    cfg: dict
    model: gm.GravityModel
    teach_dir: Path = tr.TEACH_DIR
    drive_max: tuple = DEFAULT_DRIVE_MAX
    motors: list = field(default_factory=gh.load_motors)
    phase: str = "IDLE"
    active: bool = False
    recording: bool = False
    detail: str = ""
    last_file: str = ""
    event: str = ""
    event_seq: int = 0
    samples: list = field(default_factory=list)
    events: list = field(default_factory=list)
    _since: float = 0.0
    _route: list = field(default_factory=list)
    _hold: tuple = (0.0,) * N
    _catch_from: tuple = (0.0,) * N
    _catch_to: tuple = (0.0,) * N
    _mode_wait: str = ""
    _mode_result: bool | None = None
    _error_since: float | None = None
    _ticks: int = 0
    _stale_since: float | None = None
    _phase_started: bool = False
    _lost: tuple = ()
    _tau_now: tuple | None = None
    _switch_q: tuple | None = None
    _all_silent_since: float | None = None
    _last_out: Output | None = None
    _gains: tuple | None = None
    _gains_at: float = 0.0
    _obey_t: float | None = None
    _obey_ema: list = field(default_factory=lambda: [0.0] * N)
    _obey_since: list = field(default_factory=lambda: [None] * N)

    # --- helpers ---------------------------------------------------------------

    def g_hat(self, q) -> list:
        torques = self.model.holding_torque_from_lists(list(JOINTS), list(q))
        return it.clamp([s * torques[j] for s, j in zip(self.cfg["gravity_scale"], JOINTS)], self.cfg["max_torque"])

    def _emit(self, event: str, detail: str = "") -> None:
        self.event = event
        self.event_seq += 1
        if detail:
            self.detail = detail

    def _go(self, phase: str, now: float, detail: str = "") -> None:
        if self.recording and phase != self.phase:
            self.events.append((now, phase, detail))
        self.phase = phase
        self._since = now
        self._phase_started = False
        if detail:
            self.detail = detail

    def _first(self) -> bool:
        """True on the first tick of the current phase."""
        first = not self._phase_started
        self._phase_started = True
        return first

    def _hold_gains(self, limit=None) -> tuple:
        return (self.cfg["hold"]["K"], self.cfg["hold"]["D"], limit or self.cfg["max_torque"])

    def status(self) -> dict:
        return {"phase": self.phase, "active": self.active, "recording": self.recording,
                "samples": len(self.samples), "last_file": self.last_file, "detail": self.detail,
                "event": self.event, "event_seq": self.event_seq,
                "lost": [JOINTS[k] for k in self._lost]}

    def _joint_label(self, k: int) -> str:
        motor_id = self.motors[k].get("id") if k < len(self.motors) else None
        return f"{JOINTS[k]} (drive {motor_id})" if motor_id is not None else JOINTS[k]

    # --- requests (return accepted, reason) -------------------------------------

    def request_enter(self, q, fresh: bool, now: float) -> tuple:
        if self.phase not in {"IDLE", "FAULT"}:
            return False, f"teaching is {self.phase}, not idle"
        if not fresh:
            return False, "no fresh drive feedback"
        far = [j for j, v in zip(JOINTS, q) if abs(v) > HOME_TOL]
        if far:
            return False, f"the arm must be at home to enter teaching ({', '.join(far)} away from 0)"
        self.active = True
        self.detail = ""
        self._hold = tuple(gh.HOME)
        self._go("ENTER_SWITCH", now, "switching to IMPEDANCE at home")
        return True, "entering teaching"

    def request_exit(self, q, now: float) -> tuple:
        if self.phase in {"IDLE", "FAULT"}:
            return False, f"teaching is {self.phase}"
        if self.phase == "LOST":
            # No route home without every drive. Stop publishing so that
            # re-initialisation owns the drives; they keep the last hold command.
            self._release(now, "released after a lost drive; cut the supply, then initialise at the home markers")
            return True, "teaching released after a lost drive"
        if self.phase.startswith("EXIT"):
            return True, "already exiting"
        if self.phase in {"ENTER_SWITCH", "ENTER_WATCH"}:
            return False, "wait until the switch to IMPEDANCE has finished"
        self._stop_recording(now)
        self._route = exit_route(q)
        self._go("EXIT_MOVE", now, "returning home")
        return True, "exiting teaching"

    def request_hold(self, q, now: float) -> tuple:
        if self.phase == "LOST":
            return True, "already holding the joints whose drives answer"
        if not self.active or self.phase.startswith("ENTER_S") or self.phase.startswith("EXIT_S") \
                or self.phase == "EXIT_WATCH":
            return False, f"nothing to hold in {self.phase}"
        self._stop_recording(now)
        self._hold = tuple(q)
        self._go("HOLD", now, "held by the stiff spring; exit to return home")
        return True, "holding"

    def request_record(self, start: bool, now: float) -> tuple:
        if start:
            if self.phase not in {"DRAG", "CATCH"}:
                return False, "recording needs the arm in drag"
            if self.recording:
                return True, "already recording"
            self.recording = True
            self.samples = []
            self.events = []
            return True, "recording"
        if not self.recording:
            return False, "not recording"
        return self._stop_recording(now)

    def _stop_recording(self, now: float) -> tuple:
        if not self.recording:
            return True, "not recording"
        self.recording = False
        if len(self.samples) < 2:
            self.samples = []
            return False, "recording too short, nothing saved"
        try:
            path = tr.save_recording(
                self.samples, self.teach_dir, rate_hz=RATE_HZ / RECORD_EVERY, events=self.events,
                meta={"source": "teach_controller", "teach_pose": list(self.cfg.get("teach_pose", []))})
        except (tr.RecordingError, OSError) as exc:
            return False, f"saving failed: {exc}"
        self.last_file = path.name
        self._emit("recorded", f"saved {path.name} ({len(self.samples)} samples)")
        self.samples = []
        return True, f"saved {path.name}"

    def mode_result(self, ok: bool) -> None:
        self._mode_result = ok

    # --- control tick -------------------------------------------------------------

    def tick(self, now: float, q, dq, fresh: bool, alive=None, tau=None) -> Output:
        """One control step.

        fresh: every drive answered within FEEDBACK_TIMEOUT. alive: the same per
        joint (defaults to fresh for all). tau: measured joint-side torque per joint,
        None where unknown; enables the check that each drive obeys its command.
        """
        self._ticks += 1
        if not self.active:
            return Output()
        alive = tuple(bool(a) for a in alive) if alive is not None else (bool(fresh),) * N
        q, dq = tuple(q), tuple(dq)
        self._tau_now = tuple(tau) if tau is not None else None
        if self.phase == "LOST":
            return self._remember(now, self._tick_lost(now, q, alive))
        if not all(alive):
            self._stale_since = self._stale_since or now
            if now - self._stale_since > FEEDBACK_TIMEOUT and self.phase != "FAULT":
                lost = [k for k in range(N) if not alive[k]]
                return self._remember(now, self._lose(now, q, lost, "silent for more than 0.3 s"))
            return Output()
        self._stale_since = None
        k, measured, expected = self._check_obey(now, q, dq, tau)
        if k >= 0:
            why = (f"not following its commands ({measured:+.2f} N*m measured, {expected:+.2f} expected); "
                   "it may have reached its firmware position limit")
            return self._remember(now, self._lose(now, q, [k], why))
        handler = getattr(self, f"_tick_{self.phase.lower()}")
        return self._remember(now, handler(now, q, dq))

    def _remember(self, now: float, out: Output) -> Output:
        if out.target is not None:
            self._last_out = out
        if out.gains is not None:
            self._gains = out.gains
            self._gains_at = now
        return out

    # --- lost drive ------------------------------------------------------------------

    def _check_obey(self, now, q, dq, tau) -> tuple:
        """(joint, measured, expected) of a drive that stopped obeying, else (-1, 0, 0)."""
        last, gains = self._last_out, self._gains
        if tau is None or self.phase not in OBEY_PHASES or last is None or gains is None \
                or now - self._gains_at < OBEY_SETTLE:
            self._obey_t = None
            self._obey_ema = [0.0] * N
            self._obey_since = [None] * N
            return -1, 0.0, 0.0
        K, D, limit = gains
        ramping = self.phase == "CATCH" and now - self._since < CATCH_RETURN_SEC
        a = 1.0 if self._obey_t is None else min(1.0, (now - self._obey_t) / OBEY_TAU)
        self._obey_t = now
        for k in range(N):
            measured = tau[k]
            if measured is None or math.isnan(measured) or (ramping and K[k] > 0):
                self._obey_ema[k], self._obey_since[k] = 0.0, None
                continue
            expected = K[k] * (last.target[k] - q[k]) - D[k] * dq[k] + last.tau[k]
            expected = max(-limit[k], min(limit[k], expected))
            self._obey_ema[k] += a * (abs(measured - expected) - self._obey_ema[k])
            if self._obey_ema[k] <= OBEY_TOL:
                self._obey_since[k] = None
                continue
            self._obey_since[k] = self._obey_since[k] or now
            if now - self._obey_since[k] >= OBEY_SEC:
                return k, measured, expected
        return -1, 0.0, 0.0

    def _lose(self, now, q, lost: list, why: str) -> Output:
        self._stop_recording(now)
        self._route = []
        names = ", ".join(self._joint_label(k) for k in lost)
        if len(lost) >= N:
            self.recording = False
            self.active = False
            self._go("FAULT", now, "drive feedback lost while teaching")
            self._emit("fault")
            return Output()
        self._lost = tuple(lost)
        self._hold = tuple(q)
        self._all_silent_since = None
        self._go("LOST", now, f"{names}: {why}. The other joints are held by the stiff spring; "
                              "support the arm, cut the supply, then initialise at the home markers")
        self._emit("fault")
        return self._lost_output(with_gains=True)

    def _lost_output(self, with_gains: bool) -> Output:
        K, D, limit = self._hold_gains()
        K = tuple(0.0 if k in self._lost else v for k, v in enumerate(K))
        tau = tuple(0.0 if k in self._lost else v for k, v in enumerate(self.g_hat(self._hold)))
        return Output(target=self._hold, tau=tau, gains=(K, tuple(D), tuple(limit)) if with_gains else None)

    def _tick_lost(self, now, q, alive) -> Output:
        if any(alive):
            self._all_silent_since = None
            return self._lost_output(with_gains=False)
        self._all_silent_since = self._all_silent_since or now
        if now - self._all_silent_since > FEEDBACK_TIMEOUT:
            self._release(now, "all drives silent (supply cut); initialise at the home markers")
            return Output()
        return self._lost_output(with_gains=False)

    def _release(self, now, detail: str) -> None:
        self.recording = False
        self.active = False
        self._go("FAULT", now, detail)

    def _tick_fault(self, now, q, dq) -> Output:
        return Output()

    def _tick_enter_switch(self, now, q, dq) -> Output:
        g0 = tuple(self.g_hat(gh.HOME))
        elapsed = now - self._since
        if elapsed < 0.1:   # low ceiling, then hold home for a moment before the switch
            gains = self._hold_gains(it.switch_limits(g0, self.cfg["max_torque"])) if self._first() else None
            return Output(target=gh.HOME, tau=g0, gains=gains)
        if not self._mode_wait:
            self._mode_wait, self._mode_result = "IMPEDANCE", None
            self._switch_q = q
            return Output(target=gh.HOME, tau=g0, mode="IMPEDANCE")
        if self._mode_result is None:
            if elapsed > 5.0:
                return self._fail_enter(now, "set_mode IMPEDANCE did not answer")
            return Output(target=gh.HOME, tau=g0)
        self._mode_wait = ""
        if not self._mode_result:
            return self._fail_enter(now, "set_mode IMPEDANCE refused")
        self._go("ENTER_WATCH", now)
        return Output(target=gh.HOME, tau=g0)

    def _fail_enter(self, now, why: str) -> Output:
        # Still at home: return to POSITION_PID there and give control back.
        self._route = []
        self._go("EXIT_SWITCH", now, f"enter failed: {why}; returning to POSITION_PID at home")
        return Output(target=gh.HOME, tau=tuple(self.g_hat(gh.HOME)))

    def _watch(self, now, q, hold, tau, next_phase, mode_name) -> Output:
        # Measured from where each joint rested when set_mode was issued, not from home:
        # the stiff spring can leave a joint a few hundredths short of home against
        # static friction (3 Dec, 16:32: J2 at +0.040), and the new mode then closes that
        # gap (4 Dec, 17:12: POSITION_PID pulled J2 from about +0.039 to +0.009 and the
        # old check called it a jump). Motion between the rest point and the target is
        # expected; anything beyond it by more than SWITCH_TOL is a jump.
        ref = self._switch_q or hold
        excess = []
        for a, r, h in zip(q, ref, hold):
            near = h + max(-SWITCH_SPAN, min(SWITCH_SPAN, r - h))   # long gaps are not trusted
            lo, hi = min(near, h) - it.SWITCH_TOL, max(near, h) + it.SWITCH_TOL
            excess.append(max(lo - a, a - hi, 0.0))
        k = max(range(N), key=lambda i: excess[i])
        if excess[k] > 0.0:
            self.recording = False
            self.active = False
            self._go("FAULT", now, f"{JOINTS[k]} moved to {q[k]:+.3f} rad right after set_mode {mode_name} "
                                   f"(rested at {ref[k]:+.3f}, target {hold[k]:+.3f}); "
                                   "drives disabled, support the arm and recalibrate")
            self._emit("fault")
            return Output(disable=True)
        if now - self._since >= it.SWITCH_WATCH:
            return next_phase()
        return Output(target=hold, tau=tau)

    def _tick_enter_watch(self, now, q, dq) -> Output:
        g0 = tuple(self.g_hat(gh.HOME))

        def done():
            self._route = entry_route(self.cfg["teach_pose"])
            self._go("ENTER_MOVE", now, "moving to the teach pose")
            return Output(target=gh.HOME, tau=g0, gains=self._hold_gains())
        return self._watch(now, q, gh.HOME, g0, done, "IMPEDANCE")

    def _follow_route(self, now, q, label, on_done) -> Output:
        while self._route:
            seg = self._route[0]
            t = now - self._since
            if t <= seg.duration:
                target = gh.blend(seg.start, seg.goal, t, seg.duration)
                err = max(abs(a - b) for a, b in zip(target, q))
                if err > TRACK_ERROR:
                    self._error_since = self._error_since or now
                    if now - self._error_since > 1.0:
                        self._error_since = None
                        self._route = []
                        self._hold = q
                        self._go("HOLD", now, f"tracking error {err:.2f} rad during {seg.label}; held, exit to retry")
                        self._emit("fault_hold")
                        return Output(target=q, tau=tuple(self.g_hat(q)))
                else:
                    self._error_since = None
                return Output(target=target, tau=tuple(self.g_hat(q)))
            self._route.pop(0)
            self._since = now
        return on_done()

    def _tick_enter_move(self, now, q, dq) -> Output:
        def arrived():
            self._go("DRAG", now, "drag: move the arm by hand")
            self._emit("entered")
            return Output(target=q, tau=tuple(self.g_hat(q)), gains=self._drag_gains())
        return self._follow_route(now, q, "enter", arrived)

    def _drag_gains(self) -> tuple:
        drag = self.cfg["drag"]
        return (drag["K"], drag["D"], self.cfg["max_torque"])

    def _record(self, now, q, dq=None) -> None:
        if self.recording and self._ticks % RECORD_EVERY == 0:
            self.samples.append((now, q, dq, self._tau_now))

    def _tick_drag(self, now, q, dq) -> Output:
        drag = self.cfg["drag"]
        self._record(now, q, dq)
        ranges = it.drag_ranges(q, drag)
        k = it.outside_range(q, it.widen(ranges, drag["margin"]))
        over = [abs(v) - m for v, m in zip(dq, drag["max_speed"])]
        f = max(range(N), key=lambda i: over[i])
        if k >= 0 or over[f] > 0:
            why = (f"{JOINTS[k]} past its range" if k >= 0 else f"{JOINTS[f]} faster than {drag['max_speed'][f]} rad/s")
            self._catch_from = q
            # Clamp J1..J3 first: J4's lower bound follows the clamped J3.
            self._catch_to = clamp_to_ranges(q, it.drag_ranges(clamp_to_ranges(q, drag["range"]), drag))
            self._go("CATCH", now, f"caught: {why}; pulling back, drag resumes in {CATCH_RETURN_SEC + CATCH_SETTLE_SEC:.1f} s")
            return Output(target=q, tau=tuple(self.g_hat(q)), gains=self._hold_gains())
        wall = [w if kk == 0 else 0.0 for w, kk in zip(it.wall_torque(q, ranges, drag["wall"]), drag["K"])]
        fric = it.friction_ff(dq, self.cfg["friction"], self.cfg["eps"], drag["alpha"], self.cfg["deadband"])
        tau = it.clamp([a + b + c for a, b, c in zip(self.g_hat(q), fric, wall)], self.cfg["max_torque"])
        anchor = self.cfg["teach_pose"]
        target = tuple(a if kk == 0 else b for a, b, kk in zip(q, anchor, drag["K"]))
        return Output(target=target, tau=tuple(tau))

    def _tick_catch(self, now, q, dq) -> Output:
        self._record(now, q, dq)
        t = now - self._since
        target = gh.blend(self._catch_from, self._catch_to, t, CATCH_RETURN_SEC)
        if t >= CATCH_RETURN_SEC + CATCH_SETTLE_SEC:
            # Only joints the catch had to move back (range catches); a speed catch
            # holds in place and has nothing to check.
            pull = [abs(b - a) for a, b in zip(self._catch_from, self._catch_to)]
            # Shortfall towards the target only: a joint carried past the target
            # (3 Dec, 16:31: J3 lifted to 0.238 above its 0.200 target) has followed.
            miss = [max(0.0, (b - a) * math.copysign(1.0, b - c)) if p > 1e-6 else 0.0
                    for a, b, c, p in zip(q, self._catch_to, self._catch_from, pull)]
            k = max(range(N), key=lambda i: miss[i])
            if miss[k] > max(CATCH_MISS, 0.6 * pull[k]):
                # The stiff spring could not bring the joint back: its drive is not
                # producing torque (3 Dec: J3 went limp after reaching its firmware
                # position limit). Re-catching every 1.5 s would only lock the other
                # joints, so stop and say why.
                self._hold = q
                self._go("HOLD", now, f"{JOINTS[k]} did not follow the catch ({q[k]:+.3f} rad, target "
                                      f"{self._catch_to[k]:+.3f}); its drive may have stopped. Support the arm, "
                                      "check the drive, then exit")
                self._emit("fault_hold")
                return Output(target=q, tau=tuple(self.g_hat(q)), gains=self._hold_gains())
            self._go("DRAG", now, "drag: move the arm by hand")
            return Output(target=q, tau=tuple(self.g_hat(q)), gains=self._drag_gains())
        return Output(target=target, tau=tuple(self.g_hat(target)))

    def _tick_hold(self, now, q, dq) -> Output:
        gains = self._hold_gains() if self._first() else None
        return Output(target=self._hold, tau=tuple(self.g_hat(self._hold)), gains=gains)

    def _tick_exit_move(self, now, q, dq) -> Output:
        gains = self._hold_gains() if self._first() else None
        out = self._follow_route(now, q, "exit", lambda: self._at_home_exit(now))
        if gains and out.gains is None:
            out.gains = gains
        return out

    def _at_home_exit(self, now) -> Output:
        self._go("EXIT_SWITCH", now, "switching back to POSITION_PID at home")
        return Output(target=gh.HOME, tau=tuple(self.g_hat(gh.HOME)))

    def _tick_exit_switch(self, now, q, dq) -> Output:
        g0 = tuple(self.g_hat(gh.HOME))
        elapsed = now - self._since
        if elapsed < 0.3:   # settle at home under a low ceiling before the switch
            gains = self._hold_gains(it.switch_limits(g0, self.cfg["max_torque"])) if self._first() else None
            return Output(target=gh.HOME, tau=g0, gains=gains)
        if not self._mode_wait:
            self._mode_wait, self._mode_result = "POSITION_PID", None
            self._switch_q = q
            return Output(target=gh.HOME, tau=g0, mode="POSITION_PID")
        if self._mode_result is None:
            if elapsed > 5.0:
                return self._exit_fault(now, "set_mode POSITION_PID did not answer")
            return Output(target=gh.HOME, tau=g0)
        self._mode_wait = ""
        if not self._mode_result:
            return self._exit_fault(now, "set_mode POSITION_PID refused")
        self._go("EXIT_WATCH", now)
        return Output(target=gh.HOME, tau=g0)

    def _exit_fault(self, now, why) -> Output:
        self._hold = tuple(gh.HOME)
        self._go("HOLD", now, f"{why}; holding at home in IMPEDANCE, try exit again")
        self._emit("fault_hold")
        return Output(target=gh.HOME, tau=tuple(self.g_hat(gh.HOME)))

    def _tick_exit_watch(self, now, q, dq) -> Output:
        def done():
            limits = [v / m["g"] for v, m in zip(self.drive_max, self.motors)]
            self.active = False
            failed = self.detail.startswith("enter failed")
            self._go("IDLE", now, self.detail if failed else "teaching ended; POSITION_PID at home")
            self._emit("exited")
            return Output(target=gh.HOME, gains=self._hold_gains(limits))
        return self._watch(now, q, gh.HOME, (0.0,) * N, done, "POSITION_PID")


# --- ROS node ---------------------------------------------------------------------


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from candle_ros2.msg import ImpedanceCmd, MotionCmd
    from candle_ros2.srv import Generic, SetMode

    cfg = it.load_config()
    model = gm.GravityModel.from_urdf(payloads=cfg["payloads"])
    motors = gh.load_motors()
    ids = [m["id"] for m in motors]
    index_of = {m["id"]: i for i, m in enumerate(motors)}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class TeachController(Node):
        def __init__(self):
            super().__init__("teach_controller")
            self.core = TeachCore(cfg, model, motors=motors)
            self.q = [math.nan] * N
            self.dq = [0.0] * N
            self.tau = [math.nan] * N
            self.seen = [0.0] * N
            self.flip = 1.0
            self.motion_pub = self.create_publisher(MotionCmd, "/md/motion_command", 10)
            self.gains_pub = self.create_publisher(ImpedanceCmd, "/md/impedance_command", 10)
            self.active_pub = self.create_publisher(Bool, "/arm/teach_active", latched)
            self.status_pub = self.create_publisher(String, "/remibot/teach/status", latched)
            self.mode_client = self.create_client(SetMode, "/md/set_mode")
            self.disable_client = self.create_client(Generic, "/md/disable")
            self.create_subscription(JointState, "/md/joint_states", self.on_state, 50)
            for name, handler in (("enter", self.srv_enter), ("exit", self.srv_exit), ("hold", self.srv_hold),
                                  ("record_start", self.srv_record_start), ("record_stop", self.srv_record_stop)):
                self.create_service(Trigger, f"/remibot/teach/{name}", handler)
            self._last_active = None
            self._last_status = ""
            self._logged_lost = ""
            self.create_timer(1.0 / RATE_HZ, self.tick)
            self.create_timer(0.2, self.publish_status)
            self.publish_status()
            self.get_logger().info("teach controller idle; /remibot/teach/enter starts teaching from home")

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
                self.tau[k] = m["d"] * eff / m["g"]     # actuator torque -> joint side
                self.seen[k] = now

        def alive(self) -> list:
            now = time.monotonic()
            return [now - s <= FEEDBACK_TIMEOUT for s in self.seen]

        def fresh(self) -> bool:
            return all(self.alive())

        def respond(self, response, result):
            response.success, response.message = bool(result[0]), str(result[1])
            self.get_logger().info(f"teach request: {response.message}") if result[0] else \
                self.get_logger().warning(f"teach request refused: {response.message}")
            self.publish_status()
            return response

        def srv_enter(self, _req, res):
            return self.respond(res, self.core.request_enter(self.q, self.fresh(), time.monotonic()))

        def srv_exit(self, _req, res):
            return self.respond(res, self.core.request_exit(self.q, time.monotonic()))

        def srv_hold(self, _req, res):
            return self.respond(res, self.core.request_hold(self.q, time.monotonic()))

        def srv_record_start(self, _req, res):
            return self.respond(res, self.core.request_record(True, time.monotonic()))

        def srv_record_stop(self, _req, res):
            return self.respond(res, self.core.request_record(False, time.monotonic()))

        def tick(self):
            alive = self.alive()
            out = self.core.tick(time.monotonic(), self.q, self.dq, all(alive), alive=alive, tau=list(self.tau))
            # Leave a lost drive out: every write to a silent drive waits for a
            # timeout in md_node and slows the bus loop for the drives that still answer.
            use = [k for k in range(len(ids)) if k not in self.core._lost]
            if out.gains is not None:
                K, D, limit = out.gains
                kp, kd, mx = it.actuator_gains(motors, K, D, limit)
                msg = ImpedanceCmd()
                msg.device_ids = [ids[k] for k in use]
                msg.kp = [float(kp[k]) for k in use]
                msg.kd = [float(kd[k]) for k in use]
                msg.max_output = [float(mx[k]) for k in use]
                self.gains_pub.publish(msg)
            if out.target is not None:
                self.flip = -self.flip   # never repeat a target (impedance_test.JITTER)
                pos = it.to_actuator(motors, q=out.target)
                torque = it.to_actuator(motors, tau=out.tau)
                cmd = MotionCmd()
                cmd.device_ids = [ids[k] for k in use]
                cmd.target_position = [float(pos[k] + self.flip * it.JITTER) for k in use]
                cmd.target_velocity = [0.0] * len(use)
                cmd.target_torque = [float(torque[k]) for k in use]
                self.motion_pub.publish(cmd)
            if self.core.phase == "LOST" and self._logged_lost != self.core.detail:
                self._logged_lost = self.core.detail
                self.get_logger().error(self.core.detail)
            if out.mode:
                self.call_mode(out.mode)
            if out.disable:
                self.disable_client.call_async(Generic.Request(device_ids=list(ids)))
                self.get_logger().error(self.core.detail)
            if self._last_active != self.core.active:
                self._last_active = self.core.active
                self.active_pub.publish(Bool(data=self.core.active))
                self.publish_status()
            status = json.dumps(self.core.status(), sort_keys=True)
            if status != self._last_status and self.core.event_seq:
                self.publish_status()

        def call_mode(self, name):
            if not self.mode_client.service_is_ready():
                self.core.mode_result(False)
                return
            future = self.mode_client.call_async(SetMode.Request(device_ids=list(ids), mode=[name] * N))

            def done(fut):
                try:
                    ok = all(fut.result().success)
                except Exception:  # noqa: BLE001
                    ok = False
                self.core.mode_result(ok)
            future.add_done_callback(done)

        def publish_status(self):
            status = json.dumps(self.core.status(), sort_keys=True)
            self._last_status = status
            self.status_pub.publish(String(data=status))

    rclpy.init()
    node = TeachController()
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
