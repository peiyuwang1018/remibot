"""Edit a taught trajectory into a clean one, without touching the recording.

An edit is a list of operations applied in order to the raw recording; saving writes
a new library file (format 2) whose meta records the source recording and the
operation list, so every edited version can be rebuilt from its raw data and opened
again for further editing. Pure Python + numpy (no ROS, no Qt).

Operations (dicts, times in s on the timeline they are applied to):
    {"op": "trim", "start": a, "end": b}         keep [a, b]
    {"op": "cut", "start": a, "end": b}          remove (a, b), join with a smooth blend
    {"op": "cut_pauses", "min": 0.6, "keep": 0.2, "speed": 0.03}
                                                 shorten every stretch where all joints
                                                 move slower than speed (rad/s) for at
                                                 least min s down to keep s
    {"op": "freeze", "joint": k}                 joint k stays at its first value
    {"op": "smooth", "sigma": 0.05}              Gaussian smoothing of the angles (s)
    {"op": "speed", "factor": f}                 play f times as fast

finalize() then resamples at 100 Hz and slows the whole trajectory uniformly until
every joint keeps the replay speed limit (measured as the replay measures it, so the
replay does not slow it again); check() compares the result with the drive position
limits (with a margin) and looks for jumps; high accelerations are warnings.
"""

from __future__ import annotations

import copy
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import teach_recording as tr

DT = 0.01                                   # s, resampling step of an edited version
MAX_ACCEL = (2.5, 2.5, 2.5) + (4.0,) * (len(tr.JOINTS) - 3)   # rad/s^2, above this a version gets a warning
DRIVE_MARGIN = 0.02                         # rad kept clear of the drive position limits
JUMP = 0.05                                 # rad between neighbouring samples
END_SPEED = 0.05                            # rad/s, an end faster than this is "still moving"
ACCEL_SIGMA = 0.08                          # s, smoothing used only to judge acceleration
BLEND_MIN = 0.1                             # s, shortest blend across a cut
DEJITTER = 0.03                             # s, smoothing every version gets (see finalize)
SPEED_HEADROOM = 0.97                       # stay this far under the replay speed limit
VERSION_RE = re.compile(r"^(?P<base>.+)_v(?P<n>\d+)$")
OPS = ("trim", "cut", "cut_pauses", "freeze", "smooth", "speed")


class EditError(ValueError):
    pass


def drive_limits() -> tuple:
    """Joint-side limits the drives hold (set_hardware_limits.py): the software band
    shrunk to 95 % about its centre, a lower bound >= 0 pushed to -0.01."""
    out = []
    for lo, hi in tr.REPLAY_LIMITS:
        centre, half = (lo + hi) / 2, (hi - lo) / 2 * 0.95
        a, b = centre - half, centre + half
        out.append((-0.01 if a >= 0 else a, 0.01 if b <= 0 else b))
    return tuple(out)


DRIVE_LIMITS = drive_limits()


@dataclass
class Track:
    t: np.ndarray                     # (N,) s, from 0, increasing
    q: np.ndarray                     # (N, joints) rad
    events: list = field(default_factory=list)   # (t, phase, detail)

    @property
    def duration(self) -> float:
        return float(self.t[-1] - self.t[0]) if len(self.t) else 0.0

    def copy(self) -> "Track":
        return Track(self.t.copy(), self.q.copy(), list(self.events))


def from_recording(rec: tr.Recording) -> Track:
    """Raw samples, with repeated samples dropped: the controller records at 100 Hz,
    the drives report at about 70 Hz, so some rows repeat the previous one."""
    t = np.asarray(rec.times, dtype=float)
    q = np.asarray(rec.positions, dtype=float)
    keep = np.ones(len(t), dtype=bool)
    keep[1:] = np.any(np.abs(np.diff(q, axis=0)) > 1e-9, axis=1)
    keep[-1] = True
    t, q = t[keep], q[keep]
    t = t - t[0]
    return Track(t, q, [(float(e[0]), e[1], e[2]) for e in rec.events])


# --- helpers ------------------------------------------------------------------------


def sample(track: Track, when: float) -> np.ndarray:
    return np.array([np.interp(when, track.t, track.q[:, k]) for k in range(track.q.shape[1])])


def gaussian(track: Track, sigma: float) -> np.ndarray:
    """Angles smoothed with a Gaussian of sigma seconds (evaluated on the samples' times,
    so uneven spacing is handled); the ends are held, not pulled towards zero."""
    if sigma <= 0:
        return track.q.copy()
    t = track.t
    out = np.empty_like(track.q)
    reach = 3 * sigma
    lo = np.searchsorted(t, t - reach, side="left")
    hi = np.searchsorted(t, t + reach, side="right")
    for i in range(len(t)):
        w = np.exp(-0.5 * ((t[lo[i]:hi[i]] - t[i]) / sigma) ** 2)
        out[i] = w @ track.q[lo[i]:hi[i]] / w.sum()
    # a one-sided window near an end would move the first and last pose: fade the
    # smoothing in over 3 sigma so both ends stay exactly where they were
    a = np.clip(np.minimum(t - t[0], t[-1] - t) / reach, 0.0, 1.0)[:, None]
    return a * out + (1 - a) * track.q


def velocities(t: np.ndarray, q: np.ndarray) -> np.ndarray:
    if len(t) < 2:
        return np.zeros_like(q)
    return np.gradient(q, t, axis=0)


def blend_duration(delta: np.ndarray) -> float:
    """Shortest quintic blend over delta within the speed and acceleration limits."""
    vmax, amax = np.asarray(tr.REPLAY_MAX_SPEED), np.asarray(MAX_ACCEL)
    d = np.abs(delta)
    need = np.maximum(1.875 * d / vmax, np.sqrt(5.7735 * d / amax))
    return max(BLEND_MIN, float(need.max()))


def _shift_events(events, keep_until: float, removed: float, gone_after: float) -> list:
    out = []
    for t, phase, detail in events:
        if t <= keep_until:
            out.append((t, phase, detail))
        elif t >= gone_after:
            out.append((t - removed, phase, detail))
    return out


# --- operations ---------------------------------------------------------------------


def op_trim(track: Track, start: float, end: float) -> Track:
    start, end = max(0.0, float(start)), min(track.duration, float(end))
    if end - start < 0.1:
        raise EditError("trim: keep at least 0.1 s")
    inside = (track.t > start) & (track.t < end)
    t = np.concatenate([[start], track.t[inside], [end]])
    q = np.vstack([sample(track, start), track.q[inside], sample(track, end)])
    keep = np.concatenate([[True], np.diff(t) > 1e-9])
    events = [(e - start, p, d) for e, p, d in track.events if start <= e <= end]
    return Track(t[keep] - start, q[keep], events)


def op_cut(track: Track, start: float, end: float) -> Track:
    start, end = float(start), float(end)
    if not 0.0 < start < end < track.duration:
        raise EditError("cut: the cut must lie strictly inside the trajectory")
    qa, qb = sample(track, start), sample(track, end)
    blend = blend_duration(qb - qa)
    steps = max(2, int(math.ceil(blend / DT)))
    s = np.linspace(0.0, 1.0, steps + 1)[1:-1]
    shape = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
    before = track.t < start
    after = track.t > end
    t = np.concatenate([track.t[before], [start], start + s * blend, [start + blend],
                        track.t[after] - end + start + blend])
    q = np.vstack([track.q[before], qa, qa + shape[:, None] * (qb - qa), qb, track.q[after]])
    removed = (end - start) - blend
    events = _shift_events(track.events, start, removed, end)
    return Track(t, q, events)


def op_cut_pauses(track: Track, min_pause: float = 0.6, keep: float = 0.2,
                  speed: float = 0.03) -> Track:
    if keep < 0 or min_pause <= keep:
        raise EditError("cut_pauses: min must be longer than keep")
    smooth = Track(track.t, gaussian(track, 0.03))
    still = np.all(np.abs(velocities(smooth.t, smooth.q)) < speed, axis=1)
    runs, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        if (not s or i == len(still) - 1) and start is not None:
            end = i if s else i - 1
            runs.append((track.t[start], track.t[end]))
            start = None
    out = track
    # cut from the back so earlier times stay valid
    for a, b in reversed(runs):
        if b - a < min_pause:
            continue
        lo, hi = a + keep / 2, b - keep / 2
        if a <= 1e-9:            # leading pause: trim instead
            out = op_trim(out, b - keep / 2, out.duration)
        elif b >= track.duration - 1e-9:
            out = op_trim(out, 0.0, a + keep / 2)
        else:
            out = op_cut(out, lo, hi)
    return out


def op_freeze(track: Track, joint: int) -> Track:
    joint = int(joint)
    if not 0 <= joint < track.q.shape[1]:
        raise EditError(f"freeze: no joint {joint + 1}")
    q = track.q.copy()
    q[:, joint] = q[0, joint]
    return Track(track.t.copy(), q, list(track.events))


def op_smooth(track: Track, sigma: float) -> Track:
    sigma = float(sigma)
    if not 0 < sigma <= 0.5:
        raise EditError("smooth: sigma must be in (0, 0.5] s")
    return Track(track.t.copy(), gaussian(track, sigma), list(track.events))


def op_speed(track: Track, factor: float) -> Track:
    factor = float(factor)
    if not 0.1 <= factor <= 4.0:
        raise EditError("speed: factor must be between 0.1 and 4")
    return Track(track.t / factor, track.q.copy(), [(t / factor, p, d) for t, p, d in track.events])


def apply_op(track: Track, op: dict) -> Track:
    kind = op.get("op")
    if kind == "trim":
        return op_trim(track, op["start"], op["end"])
    if kind == "cut":
        return op_cut(track, op["start"], op["end"])
    if kind == "cut_pauses":
        return op_cut_pauses(track, op.get("min", 0.6), op.get("keep", 0.2), op.get("speed", 0.03))
    if kind == "freeze":
        return op_freeze(track, op["joint"])
    if kind == "smooth":
        return op_smooth(track, op["sigma"])
    if kind == "speed":
        return op_speed(track, op["factor"])
    raise EditError(f"unknown operation {kind!r}")


def apply(track: Track, ops) -> Track:
    for op in ops:
        track = apply_op(track, op)
    return track


def describe(op: dict) -> str:
    kind = op.get("op")
    if kind == "trim":
        return f"Trim to {op['start']:.2f}–{op['end']:.2f} s"
    if kind == "cut":
        return f"Cut {op['start']:.2f}–{op['end']:.2f} s"
    if kind == "cut_pauses":
        return f"Shorten pauses ≥ {op.get('min', 0.6):g} s to {op.get('keep', 0.2):g} s"
    if kind == "freeze":
        return f"Freeze J{int(op['joint']) + 1}"
    if kind == "smooth":
        return f"Smooth (σ {op['sigma'] * 1000:.0f} ms)"
    if kind == "speed":
        return f"Speed × {op['factor']:g}"
    return str(op)


# --- result -------------------------------------------------------------------------


@dataclass
class Result:
    track: Track                 # resampled, within the limits
    slowed: float                # factor the timeline was stretched by (1 = not slowed)
    peak_speed: tuple            # rad/s per joint, as the replay measures it
    peak_accel: tuple            # rad/s^2 per joint, smoothed estimate
    issues: list                 # (level "error"/"warning", text)

    @property
    def ok(self) -> bool:
        return not any(level == "error" for level, _ in self.issues)


def resample(track: Track, dt: float = DT) -> Track:
    n = max(2, int(math.floor(track.duration / dt + 1e-9)) + 1)
    t = np.linspace(0.0, (n - 1) * dt, n)
    if t[-1] < track.duration - 1e-9:
        t = np.append(t, track.duration)
    q = np.column_stack([np.interp(t, track.t, track.q[:, k]) for k in range(track.q.shape[1])])
    return Track(t, q, list(track.events))


def replay_speeds(track: Track) -> np.ndarray:
    """Peak speed per joint the way plan_replay measures it: straight segments
    between samples REPLAY_DT_SEC apart, so a version that passes here is replayed
    at its own timing and not slowed again."""
    dt = tr.REPLAY_DT_SEC
    grid = np.arange(0.0, track.duration + 1e-9, dt)
    if grid[-1] < track.duration - 1e-9:
        grid = np.append(grid, track.duration)
    q = np.column_stack([np.interp(grid, track.t, track.q[:, k]) for k in range(track.q.shape[1])])
    return (np.abs(np.diff(q, axis=0)) / np.diff(grid)[:, None]).max(axis=0)


def peak_accel(track: Track) -> np.ndarray:
    """Away from the ends (an end that is still moving is reported separately)."""
    v = velocities(track.t, gaussian(track, ACCEL_SIGMA))
    a = np.abs(velocities(track.t, v))
    inner = (track.t > track.t[0] + 3 * ACCEL_SIGMA) & (track.t < track.t[-1] - 3 * ACCEL_SIGMA)
    return a[inner].max(axis=0) if inner.any() else np.zeros(track.q.shape[1])


def end_speeds(track: Track, span: float = 0.1) -> tuple:
    """Mean speed per joint over the first and the last span seconds."""
    def mean_speed(a, b):
        qa, qb = sample(track, a), sample(track, b)
        return np.abs(qb - qa) / max(b - a, 1e-9)
    span = min(span, track.duration / 2)
    return mean_speed(0.0, span), mean_speed(track.duration - span, track.duration)


def stretch(track: Track, scale: float) -> Track:
    return Track(track.t * scale, track.q.copy(), [(t * scale, p, d) for t, p, d in track.events])


def finalize(track: Track, dt: float = DT) -> Result:
    """Resample at dt and slow the whole version uniformly until no joint is faster
    than the replay speed limit (the same measure the replay uses).

    The drives report at about 70 Hz while the controller records at 100 Hz, so the
    raw samples carry timing jitter that looks like speed spikes and would make the
    replay slow the motion more and more the slower it plays. A 30 ms smoothing
    (DEJITTER) removes it; it moves the angles by well under 1 degree."""
    if len(track.t) < 2 or track.duration <= 0:
        raise EditError("nothing left to replay")
    out = resample(Track(track.t, gaussian(track, DEJITTER), list(track.events)), dt)
    vmax = np.asarray(tr.REPLAY_MAX_SPEED) * SPEED_HEADROOM
    scale = 1.0
    for _ in range(6):
        need = float((replay_speeds(out) / vmax).max())
        if need <= 1.0:
            break
        step = need * 1.005
        scale *= step
        out = resample(stretch(out, step), dt)
    v, a = replay_speeds(out), peak_accel(out)
    issues = check(out)
    for k, (ak, am) in enumerate(zip(a, MAX_ACCEL)):
        if ak > am:
            issues.append(("warning", f"J{k + 1} accelerates at up to {math.degrees(ak):.0f}°/s² "
                                      f"(over {math.degrees(am):.0f}); smooth or slow down to calm it"))
    if scale > 1.0 + 1e-6:
        issues.append(("info", f"slowed by × {scale:.2f} to keep the replay speed limit"))
    return Result(out, scale, tuple(float(x) for x in v), tuple(float(x) for x in a), issues)


def bands() -> tuple:
    """Allowed band per joint: the drive limits less DRIVE_MARGIN; where the drive limit
    was pushed past a zero bound (J2 and J3 rest at 0 at home) the bound is the
    replay limit itself, so a trajectory may start and end at home."""
    out = []
    for (lo, hi), (rlo, rhi) in zip(DRIVE_LIMITS, tr.REPLAY_LIMITS):
        a = rlo if lo < rlo else lo + DRIVE_MARGIN
        b = rhi if hi > rhi else hi - DRIVE_MARGIN
        out.append((a, b))
    return tuple(out)


def check(track: Track) -> list:
    issues = []
    for k, (lo, hi) in enumerate(bands()):
        qmin, qmax = float(track.q[:, k].min()), float(track.q[:, k].max())
        if qmin < lo - 1e-9 or qmax > hi + 1e-9:
            issues.append(("error", f"J{k + 1} goes to {math.degrees(qmin):.1f}…{math.degrees(qmax):.1f}°, "
                                    f"allowed {math.degrees(lo):.1f}…{math.degrees(hi):.1f}° "
                                    f"(drive limits less {math.degrees(DRIVE_MARGIN):.1f}°)"))
    steps = np.abs(np.diff(track.q, axis=0)).max(axis=1) if len(track.t) > 1 else np.zeros(0)
    if len(steps) and steps.max() > JUMP:
        i = int(steps.argmax())
        issues.append(("error", f"jump of {math.degrees(steps.max()):.1f}° at {track.t[i]:.2f} s"))
    span = track.q.max(axis=0) - track.q.min(axis=0)
    if span.max() < 0.01:
        issues.append(("error", "no motion left"))
    for which, speeds in zip(("starts", "ends"), end_speeds(track)):
        k = int(speeds.argmax())
        if speeds[k] > END_SPEED:
            issues.append(("warning", f"{which} while J{k + 1} still moves at "
                                      f"{math.degrees(speeds[k]):.0f}°/s; trim to a still point, "
                                      "or the replay starts or stops with a jolt"))
    if track.duration < 0.5:
        issues.append(("warning", f"only {track.duration:.2f} s long"))
    return issues


# --- versions -----------------------------------------------------------------------


def root_and_ops(rec: tr.Recording, directory: Path = tr.TEACH_DIR) -> tuple:
    """(raw recording, ops) for editing rec: an edited version reopens on its source
    with its operations; a raw recording starts with none."""
    source = rec.meta.get("derived_from") if isinstance(rec.meta, dict) else None
    ops = rec.meta.get("edits") if isinstance(rec.meta, dict) else None
    if source and isinstance(ops, list):
        try:
            return tr.load_recording(tr.resolve_recording(source, directory)), copy.deepcopy(ops)
        except tr.RecordingError:
            pass          # source deleted: edit the version itself
    return rec, []


def next_version_name(source: str, directory: Path = tr.TEACH_DIR) -> str:
    m = VERSION_RE.match(source)
    base = m.group("base") if m else source
    taken = {p.stem for p in Path(directory).glob(f"{base}_v*.json")}
    taken |= {p.stem for p in (Path(directory) / tr.TRASH).glob(f"{base}_v*.json")}
    n = 1
    while f"{base}_v{n}" in taken:
        n += 1
    return f"{base}_v{n}"


def save_version(source: tr.Recording, ops: list, result: Result, title: str,
                 description: str = "", directory: Path = tr.TEACH_DIR) -> Path:
    if not result.ok:
        raise EditError("fix the errors before saving: "
                        + "; ".join(text for level, text in result.issues if level == "error"))
    track = result.track
    v = velocities(track.t, track.q)
    samples = [(float(t), tuple(q), tuple(dq), None) for t, q, dq in zip(track.t, track.q, v)]
    name = next_version_name(source.name, directory)
    meta = {"source": "trajectory_editor", "derived_from": source.name, "edits": copy.deepcopy(ops),
            "slowed": round(result.slowed, 4)}
    return tr.save_recording(samples, directory, name=name, rate_hz=1.0 / DT, events=track.events,
                             title=title, description=description, meta=meta)
