"""Episodes: one recording format for simulation and arm, and the conversion to training frames.

Raw format = the console's teach recording, format 2 (src/remibot_console/remibot_console/
teach_recording.py), one JSON file per episode:

    {"format": 2, "name": ..., "joints": [joint1..jointN], "rate_hz": 100, "duration": s,
     "samples": n, "points": [[t, q1..qN], ...], "velocities": [[dq1..dqN], ...] or null,
     "torques": [[...], ...] or null, "events": [[t, phase, detail], ...], "meta": {...}}

Simulated demonstrations add meta.source = "sim", the task, the seed and, in meta.commands,
the joint targets sent to the actuators ([[t, c1..cN], ...]). Recordings from the arm have no
commands.

to_frames() turns one episode into policy frames, the same way for both sources:
  1. trim: drop the still samples at the start, and at the end keep `keep_tail` seconds of
     stillness (the policy has to learn to stop at the goal);
  2. resample to the policy rate by linear interpolation in time;
  3. action a_t = q_{t+1}, the next joint position (the target the drives must reach next);
     with action="command" (simulation only) the recorded target instead;
  4. the last frame is dropped (it has no next position).
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

FORMAT = 2
STILL_RAD = 0.002          # joint motion below this counts as standing still (as in the console)


@dataclass
class Episode:
    name: str
    joints: list
    t: np.ndarray                      # (n,) s from 0
    q: np.ndarray                      # (n, N) rad
    qdot: Optional[np.ndarray] = None  # (n, N) rad/s
    commands: Optional[np.ndarray] = None   # (m, 1 + N): t, targets
    meta: dict = field(default_factory=dict)
    events: list = field(default_factory=list)

    @property
    def rate_hz(self) -> float:
        return (len(self.t) - 1) / (self.t[-1] - self.t[0]) if len(self.t) > 1 else 0.0


def save(episode: Episode, path: Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    meta = dict(episode.meta)
    if episode.commands is not None:
        meta["commands"] = np.round(episode.commands, 6).tolist()
    data = {
        "format": FORMAT,
        "name": episode.name,
        "title": meta.get("title", episode.name),
        "description": meta.get("description", ""),
        "created": meta.get("created", ""),
        "joints": list(episode.joints),
        "rate_hz": round(episode.rate_hz, 3),
        "duration": round(float(episode.t[-1] - episode.t[0]), 6),
        "samples": int(len(episode.t)),
        "points": np.round(np.column_stack([episode.t, episode.q]), 6).tolist(),
        "velocities": None if episode.qdot is None else np.round(episode.qdot, 6).tolist(),
        "torques": None,
        "events": episode.events,
        "meta": meta,
    }
    path.write_text(json.dumps(data, separators=(",", ":")))
    return path


def load(path: Path) -> Episode:
    data = json.loads(Path(path).read_text())
    if data.get("format") != FORMAT:
        raise ValueError(f"{path}: format {data.get('format')}, expected {FORMAT}")
    points = np.asarray(data["points"], dtype=float)
    meta = dict(data.get("meta") or {})
    commands = meta.pop("commands", None)
    return Episode(
        name=data.get("name", Path(path).stem),
        joints=list(data["joints"]),
        t=points[:, 0] - points[0, 0],
        q=points[:, 1:],
        qdot=None if data.get("velocities") is None else np.asarray(data["velocities"], dtype=float),
        commands=None if commands is None else np.asarray(commands, dtype=float),
        meta=meta,
        events=list(data.get("events") or []),
    )


def moving_span(q: np.ndarray, still: float = STILL_RAD) -> tuple:
    """(first, last) sample index where the arm is away from its start and end poses."""
    away_from_start = np.max(np.abs(q - q[0]), axis=1) > still
    away_from_end = np.max(np.abs(q - q[-1]), axis=1) > still
    first = int(np.argmax(away_from_start)) if away_from_start.any() else 0
    last = int(len(q) - 1 - np.argmax(away_from_end[::-1])) if away_from_end.any() else len(q) - 1
    return max(first - 1, 0), last


def to_frames(episode: Episode, fps: float = 20.0, keep_tail: float = 0.5,
              action: str = "next_state") -> dict:
    """Policy frames of one episode: {"t", "state", "velocity", "action"} arrays at `fps`."""
    first, last = moving_span(episode.q)
    t0 = episode.t[first]
    t_end = min(episode.t[-1], episode.t[last] + keep_tail)
    times = np.arange(t0, t_end + 1e-9, 1.0 / fps)
    if len(times) < 2:
        raise ValueError(f"{episode.name}: shorter than two frames after trimming")

    def resample(t, values):
        return np.column_stack([np.interp(times, t, values[:, j]) for j in range(values.shape[1])])

    state = resample(episode.t, episode.q)
    velocity = resample(episode.t, episode.qdot) if episode.qdot is not None else np.gradient(state, 1 / fps, axis=0)
    if action == "next_state":
        act = state[1:]
    elif action == "command":
        if episode.commands is None:
            raise ValueError(f"{episode.name}: no recorded commands (only simulated episodes have them)")
        c = episode.commands
        # The command in force at each frame time (zero-order hold).
        index = np.clip(np.searchsorted(c[:, 0], times[:-1], side="right") - 1, 0, len(c) - 1)
        act = c[index, 1:]
    else:
        raise ValueError(f"action must be next_state or command, got {action}")
    return {"t": times[:-1] - times[0], "state": state[:-1], "velocity": velocity[:-1], "action": act}
