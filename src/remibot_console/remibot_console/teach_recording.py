"""Taught trajectories: file format, the trajectory library, and the replay plan.

Pure Python (no ROS), shared by scripts/teach_controller.py, which records while
the operator drags the arm, the system state manager, which replays, and the
console's trajectory library tab.

File: ~/remibot_teach/<name>.json (REMIBOT_TEACH_DIR overrides the folder).
<name> is the recording's fixed id (teach_YYYYmmdd_HHMMSS); the operator gives it a
title and a description, which are the only fields ever changed after saving.
    {"format": 2, "name": id, "title": ..., "description": ..., "created": ISO time,
     "joints": [joint1..jointN], "rate_hz": 100, "duration": s, "samples": n,
     "points":     [[t, q1..q5], ...]     joint side, rad, t from 0
     "velocities": [[dq1..dq5], ...]      rad/s, or null
     "torques":    [[tau1..tau5], ...]    measured joint torque N*m, or null
     "events":     [[t, phase, detail], ...]   teach controller phase changes
     "meta": {...}}
Format 1 (points only, 50 Hz) still loads. Deleting moves a file to .trash/.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Sequence

from remibot_console.arm import ARM  # noqa: E402

JOINTS = ARM.joints  # joint1..joint5, or joint1..joint6 on the six-axis arm
TEACH_DIR = Path(os.environ.get("REMIBOT_TEACH_DIR", "~/remibot_teach")).expanduser()
TRASH = ".trash"
FORMAT = 2
READABLE_FORMATS = (1, 2)
TITLE_MAX = 80
# Replay through the trajectory bridge in POSITION_PID (used by the state manager,
# and by the library tab to tell beforehand whether a recording can be replayed).
REPLAY_LIMITS = tuple(ARM.limits)  # joint side, the same band as the mapper and the drives
# rad/s; slower recordings are kept as taught. J1-J3 0.5, the wrist joints 0.8.
REPLAY_MAX_SPEED = (0.5, 0.5, 0.5) + (0.8,) * (len(JOINTS) - 3)
REPLAY_DT_SEC = 0.05
STILL_RAD = 0.002          # motion below this at either end counts as standing still
MIN_DURATION_SEC = 0.5


class RecordingError(ValueError):
    pass


@dataclass(frozen=True)
class Recording:
    name: str
    path: Path
    times: tuple            # s, starting at 0
    positions: tuple        # tuple of N-tuples (one value per joint), joint side, rad
    velocities: tuple | None = None
    torques: tuple | None = None
    events: tuple = ()      # (t, phase, detail)
    title: str = ""
    description: str = ""
    created: str = ""
    rate_hz: float = 0.0
    meta: dict = field(default_factory=dict)

    @property
    def duration(self) -> float:
        return self.times[-1] - self.times[0] if self.times else 0.0

    @property
    def label(self) -> str:
        return self.title or self.name


def recording_name(now: datetime | None = None) -> str:
    return (now or datetime.now()).strftime("teach_%Y%m%d_%H%M%S")


def _row(values, digits: int, what: str, t) -> list | None:
    if values is None:
        return None
    values = [float(v) for v in values]
    if len(values) != len(JOINTS):
        raise RecordingError(f"bad {what} at t={t}: {values}")
    return [round(v, digits) if math.isfinite(v) else None for v in values]


def save_recording(samples: Sequence, directory: Path = TEACH_DIR, name: str | None = None,
                   rate_hz: float = 100.0, events: Sequence = (), title: str = "",
                   description: str = "", meta: dict | None = None) -> Path:
    """samples: (t, q) or (t, q, dq, tau); q one angle per joint, dq and tau one value per joint or
    None. Times (also of events) are shifted to start at the first sample."""
    if len(samples) < 2:
        raise RecordingError("a recording needs at least two samples")
    t0 = float(samples[0][0])
    points, velocities, torques = [], [], []
    for sample in samples:
        t, q = sample[0], sample[1]
        dq = sample[2] if len(sample) > 2 else None
        tau = sample[3] if len(sample) > 3 else None
        q = [float(v) for v in q]
        if len(q) != len(JOINTS) or not all(math.isfinite(v) for v in q):
            raise RecordingError(f"bad sample at t={t}: {q}")
        points.append([round(float(t) - t0, 4)] + [round(v, 5) for v in q])
        velocities.append(_row(dq, 4, "velocity", t))
        torques.append(_row(tau, 3, "torque", t))
    name = name or recording_name()
    data = {
        "format": FORMAT, "name": name, "title": _clean_title(title) if title else "",
        "description": str(description or ""),
        "created": datetime.now().isoformat(timespec="seconds"),
        "joints": list(JOINTS), "rate_hz": rate_hz,
        "duration": round(points[-1][0], 3), "samples": len(points),
        "points": points,
        "velocities": None if all(v is None for v in velocities) else velocities,
        "torques": None if all(v is None for v in torques) else torques,
        "events": [[round(float(t) - t0, 4), str(phase), str(detail)] for t, phase, detail in events],
        "meta": dict(meta or {}),
    }
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{name}.json"
    _write(path, data)
    return path


def _write(path: Path, data: dict) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
    os.replace(tmp, path)


def _clean_title(title: str) -> str:
    title = " ".join(str(title).split())
    if not title:
        raise RecordingError("the title is empty")
    if len(title) > TITLE_MAX:
        raise RecordingError(f"the title is longer than {TITLE_MAX} characters")
    return title


def _read(path: Path) -> dict:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise RecordingError(f"cannot read {Path(path).name}: {exc}") from exc
    if not isinstance(data, dict) or data.get("format") not in READABLE_FORMATS:
        raise RecordingError(f"{Path(path).name}: unsupported format")
    if list(data.get("joints", [])) != list(JOINTS):
        raise RecordingError(f"{Path(path).name}: recorded with {len(data.get('joints') or [])} joints, "
                             f"this arm has {len(JOINTS)}")
    return data


def _channel(data: dict, key: str, n: int, name: str):
    rows = data.get(key)
    if rows is None:
        return None
    if len(rows) != n:
        raise RecordingError(f"{name}: {key} has {len(rows)} rows for {n} points")
    out = []
    for row in rows:
        if row is None:
            out.append(None)
            continue
        if len(row) != len(JOINTS):
            raise RecordingError(f"{name}: malformed {key} row {row}")
        out.append(tuple(math.nan if v is None else float(v) for v in row))
    return tuple(out)


def load_recording(path: Path) -> Recording:
    path = Path(path)
    data = _read(path)
    points = data.get("points") or []
    if len(points) < 2:
        raise RecordingError(f"{path.name}: fewer than two points")
    times, positions = [], []
    for row in points:
        if len(row) != 1 + len(JOINTS):
            raise RecordingError(f"{path.name}: malformed point {row}")
        t = float(row[0])
        if times and t <= times[-1]:
            raise RecordingError(f"{path.name}: times must increase")
        times.append(t)
        positions.append(tuple(float(v) for v in row[1:]))
    events = tuple((float(e[0]), str(e[1]), str(e[2]) if len(e) > 2 else "")
                   for e in data.get("events") or [])
    return Recording(
        name=str(data.get("name", path.stem)), path=path, times=tuple(times),
        positions=tuple(positions),
        velocities=_channel(data, "velocities", len(points), path.name),
        torques=_channel(data, "torques", len(points), path.name),
        events=events, title=str(data.get("title") or ""),
        description=str(data.get("description") or ""), created=str(data.get("created") or ""),
        rate_hz=float(data.get("rate_hz") or 0.0), meta=dict(data.get("meta") or {}),
    )


def list_recordings(directory: Path = TEACH_DIR) -> list:
    """Recording files, newest first."""
    directory = Path(directory)
    if not directory.is_dir():
        return []
    return sorted(directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)


@dataclass(frozen=True)
class LibraryEntry:
    name: str
    path: Path
    title: str = ""
    description: str = ""
    created: str = ""
    duration: float = 0.0
    samples: int = 0
    events: int = 0
    format: int = 0
    error: str = ""         # set when the file cannot be read

    @property
    def label(self) -> str:
        return self.title or self.name


def list_library(directory: Path = TEACH_DIR) -> list:
    """LibraryEntry per recording file, newest first; unreadable files are listed with error."""
    entries = []
    for path in list_recordings(directory):
        try:
            data = _read(path)
            points = data.get("points") or []
            duration = float(data.get("duration", points[-1][0] - points[0][0] if points else 0.0))
            entries.append(LibraryEntry(
                name=str(data.get("name", path.stem)), path=path,
                title=str(data.get("title") or ""), description=str(data.get("description") or ""),
                created=str(data.get("created") or ""), duration=duration,
                samples=int(data.get("samples", len(points))), events=len(data.get("events") or []),
                format=int(data["format"])))
        except (RecordingError, KeyError, TypeError, ValueError, IndexError) as exc:
            entries.append(LibraryEntry(name=path.stem, path=path, error=str(exc)))
    return entries


def update_info(name: str, title: str | None = None, description: str | None = None,
                directory: Path = TEACH_DIR) -> Path:
    """Change the title and/or description; the recorded data are never touched."""
    path = resolve_recording(name, directory)
    data = _read(path)
    if title is not None:
        data["title"] = _clean_title(title)
    if description is not None:
        data["description"] = str(description).strip()
    stat = path.stat()
    _write(path, data)
    os.utime(path, ns=(stat.st_atime_ns, stat.st_mtime_ns))   # keep its place in "newest first"
    return path


def delete_recording(name: str, directory: Path = TEACH_DIR) -> Path:
    """Move a recording to <directory>/.trash/ (restorable by moving it back)."""
    path = resolve_recording(name, directory)
    trash = Path(directory) / TRASH
    trash.mkdir(parents=True, exist_ok=True)
    target = trash / path.name
    if target.exists():
        target = trash / f"{path.stem}_{datetime.now().strftime('%H%M%S%f')}{path.suffix}"
    os.replace(path, target)
    return target


def replay_points(rec: Recording) -> list:
    """The (t, q) points a replay through the state manager sends, every REPLAY_DT_SEC
    (also what the RViz preview shows: its Planned Path display steps 0.05 s per point).
    Raises RecordingError like plan_replay."""
    return plan_replay(rec, REPLAY_LIMITS, REPLAY_MAX_SPEED, dt=REPLAY_DT_SEC)


def replay_timing(rec: Recording) -> tuple:
    """(first, last, duration): the part of the recording a replay plays (times in the
    recording, s) and how long the replay takes, so a replay clock can be mapped back
    onto the recording: t_recording = first + t_replay * (last - first) / duration."""
    times, _ = trim_still_ends(rec.times, rec.positions)
    plan = replay_points(rec)
    return times[0], times[-1], plan[-1][0]


def check_replay(rec: Recording) -> tuple:
    """(ok, message, replay duration in s) for a replay through the state manager."""
    try:
        plan = replay_points(rec)
    except RecordingError as exc:
        return False, str(exc), 0.0
    duration = plan[-1][0]
    slower = duration > (rec.duration + 1e-6)
    note = f"replays in {duration:.1f} s" + (" (slowed to the replay speed limit)" if slower else "")
    return True, note, duration


def resolve_recording(name: str, directory: Path = TEACH_DIR) -> Path:
    """'' or 'latest' -> newest file; otherwise a name with or without .json."""
    files = list_recordings(directory)
    if not name or name.lower() == "latest":
        if not files:
            raise RecordingError(f"no recordings in {directory}")
        return files[0]
    path = Path(directory) / (name if name.endswith(".json") else f"{name}.json")
    if not path.is_file():
        raise RecordingError(f"no recording named {name!r} in {directory}")
    return path


def trim_still_ends(times, positions, still: float = STILL_RAD) -> tuple:
    """Drop the stretches at either end where the arm stands still."""
    def moved(i, ref):
        return max(abs(a - b) for a, b in zip(positions[i], positions[ref])) > still

    first = 0
    while first < len(times) - 1 and not moved(first + 1, 0):
        first += 1
    last = len(times) - 1
    while last > first and not moved(last - 1, len(times) - 1):
        last -= 1
    return times[first:last + 1], positions[first:last + 1]


def plan_replay(rec: Recording, limits: Sequence, max_speed: Sequence, dt: float = 0.1,
                slowdown: float = 1.0) -> list:
    """Replay points (t, q) every dt: still ends trimmed, slowed so no joint exceeds max_speed.

    Raises RecordingError if a point leaves the joint limits or the motion is too short.
    """
    times, positions = trim_still_ends(rec.times, rec.positions)
    if len(times) < 2 or times[-1] - times[0] < MIN_DURATION_SEC:
        raise RecordingError(f"{rec.name}: less than {MIN_DURATION_SEC} s of motion")
    for q in positions:
        for k, (v, (lo, hi)) in enumerate(zip(q, limits)):
            if not lo <= v <= hi:
                raise RecordingError(f"{rec.name}: {JOINTS[k]} = {v:.3f} outside {lo}..{hi}")
    # resample on a uniform grid by linear interpolation
    t0, t1 = times[0], times[-1]
    grid = [t0 + k * dt for k in range(int((t1 - t0) / dt) + 1)]
    if grid[-1] < t1 - 1e-9:
        grid.append(t1)
    samples, j = [], 0
    for t in grid:
        while j < len(times) - 2 and times[j + 1] < t:
            j += 1
        a, b = times[j], times[j + 1]
        s = 0.0 if b == a else min(1.0, max(0.0, (t - a) / (b - a)))
        samples.append((t - t0, tuple(p + s * (r - p) for p, r in zip(positions[j], positions[j + 1]))))
    # slow down until every segment respects the speed limits
    scale = max(1.0, float(slowdown))
    for (ta, qa), (tb, qb) in zip(samples, samples[1:]):
        span = tb - ta
        for k in range(len(JOINTS)):
            speed = abs(qb[k] - qa[k]) / span
            if speed > max_speed[k]:
                scale = max(scale, speed / max_speed[k])
    return [(t * scale, q) for t, q in samples]
