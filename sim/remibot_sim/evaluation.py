"""Evaluation of task A policies on the fixed evaluation seeds.

    from remibot_sim.evaluation import ExpertPolicy, evaluate
    report = evaluate(ExpertPolicy(), seeds=EVAL_SEEDS)
    print(report.summary())

A policy is any object with
    reset(env, obs)   called after env.reset, before the first action
    act(obs) -> (6,)  the next joint target in rad, as the dataset's action
    name              a short label
    with_velocity     True if the policy expects the joint velocities in the observation

What is measured, per episode and over the evaluation set:

- success and the failure kind (collision_table, collision_mount, collision_self, timeout);
- the success rate with its 95 % Wilson interval: with 50 episodes a measured 90 % means
  somewhere between 79 % and 96 %, so two policies a few points apart are not different;
- time to success, next to the expert's time from the same start;
- off-path distance: for every state the policy visits, the distance (largest joint error, deg)
  to the nearest state of the expert's trajectory from the same start. A behaviour-cloned policy
  is trained only on states near the demonstrations; once a small error carries it away, it sees
  states it never saw in training and the error tends to grow (compounding error). The curve of
  this distance over time shows whether that happens.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

from .experts import EXPERTS
from .tasks import EVAL_SEEDS, ReachPoseEnv


def wilson(successes: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """95 % Wilson score interval of a success rate (better than p ± z·sqrt(p(1-p)/n) near 0 and 1)."""
    if n == 0:
        return 0.0, 1.0
    p = successes / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return max(0.0, centre - half), min(1.0, centre + half)


class ExpertPolicy:
    """A scripted expert as a policy: the upper reference of the evaluation.

    kind "minjerk" (the default, the demonstrations' expert) or "feedback" (remibot_sim.experts).
    """

    with_velocity = False

    def __init__(self, kind: str = "minjerk") -> None:
        self.kind = kind
        self.name = "expert" if kind == "minjerk" else f"expert_{kind}"
        self._expert = None

    def reset(self, env: ReachPoseEnv, obs) -> None:
        self._expert = EXPERTS[self.kind](np.asarray(obs)[:6], env.goal, env.dt)

    def act(self, obs) -> np.ndarray:
        return self._expert.act(obs)


@dataclass
class EpisodeResult:
    seed: int
    success: bool
    failure: Optional[str]
    steps: int
    time_s: float
    expert_time_s: float
    final_error_deg: float
    max_off_path_deg: float
    off_path_deg: list = field(repr=False)     # per control step


@dataclass
class Report:
    policy: str
    seeds: list
    episodes: list
    control_dt: float

    @property
    def n(self) -> int:
        return len(self.episodes)

    @property
    def successes(self) -> int:
        return sum(e.success for e in self.episodes)

    def failures(self) -> dict:
        out: dict = {}
        for e in self.episodes:
            if not e.success:
                out[e.failure] = out.get(e.failure, 0) + 1
        return out

    def off_path_curve(self) -> dict:
        """Mean and largest off-path distance at each control step over the episodes still running."""
        longest = max(len(e.off_path_deg) for e in self.episodes)
        grid = np.full((self.n, longest), np.nan)
        for i, e in enumerate(self.episodes):
            grid[i, : len(e.off_path_deg)] = e.off_path_deg
        running = np.sum(~np.isnan(grid), axis=0)
        with np.errstate(all="ignore"):
            mean = np.nanmean(grid, axis=0)
            worst = np.nanmax(grid, axis=0)
        return {"t_s": (np.arange(longest) * self.control_dt).round(3).tolist(),
                "mean_deg": np.round(mean, 4).tolist(), "max_deg": np.round(worst, 4).tolist(),
                "running": running.tolist()}

    def summary(self) -> str:
        lo, hi = wilson(self.successes, self.n)
        lines = [f"Policy: {self.policy}",
                 f"  success {self.successes}/{self.n} = {100 * self.successes / self.n:.0f} % "
                 f"(95 % Wilson interval {100 * lo:.0f}-{100 * hi:.0f} %)"]
        failures = self.failures()
        if failures:
            lines.append("  failures: " + ", ".join(f"{k} {v}" for k, v in sorted(failures.items())))
        ok = [e for e in self.episodes if e.success]
        if ok:
            ratio = np.array([e.time_s / e.expert_time_s for e in ok])
            lines.append(f"  time to success: median {np.median([e.time_s for e in ok]):.2f} s, "
                         f"{np.median(ratio):.2f} x the expert's (worst {ratio.max():.2f} x)")
        off = np.array([e.max_off_path_deg for e in self.episodes])
        worst = self.episodes[int(np.argmax(off))]
        lines.append(f"  off-path distance (largest per episode): median {np.median(off):.2f} deg, "
                     f"worst {off.max():.2f} deg (seed {worst.seed})")
        bad = [e.seed for e in self.episodes if not e.success]
        if bad:
            lines.append(f"  failed seeds: {bad[:12]}{' ...' if len(bad) > 12 else ''}")
        return "\n".join(lines)

    def to_dict(self) -> dict:
        lo, hi = wilson(self.successes, self.n)
        return {"policy": self.policy, "n": self.n, "successes": self.successes,
                "success_rate": self.successes / self.n, "wilson95": [lo, hi], "failures": self.failures(),
                "control_dt": self.control_dt, "off_path_curve": self.off_path_curve(),
                "episodes": [asdict(e) for e in self.episodes]}

    def save(self, path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=1))
        return path


def expert_trajectory(env: ReachPoseEnv, seed: int) -> tuple[np.ndarray, float]:
    """Joint angles at every control step of the expert from this seed's start, and its time to success."""
    obs, info = env.reset(seed=seed)
    policy = ExpertPolicy()
    policy.reset(env, obs)
    qs = [env.arm.q()]
    while True:
        obs, _, terminated, truncated, info = env.step(policy.act(obs))
        qs.append(env.arm.q())
        if terminated or truncated:
            break
    return np.array(qs), env.steps * env.dt


def off_path(qs: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """For each state in qs, the largest joint error (deg) to the nearest state in reference."""
    d = np.max(np.abs(qs[:, None, :] - reference[None, :, :]), axis=2)
    return np.degrees(d.min(axis=1))


def rollout(env: ReachPoseEnv, policy, seed: int, video=None, heading: str = "",
            t_end: float = 8.0) -> tuple[dict, np.ndarray]:
    """One episode; with a video (remibot_sim.video.EpisodeVideo) its frames are written as it runs."""
    obs, info = env.reset(seed=seed)
    policy.reset(env, obs)
    if video is not None:
        video.begin(heading, policy.name, t_end=t_end)
        env.on_substep = video.on_substep
    qs = [env.arm.q()]
    try:
        while True:
            obs, _, terminated, truncated, info = env.step(policy.act(obs))
            qs.append(env.arm.q())
            if video is not None and env._inside > 0 and video.state == "moving":
                video.status("inside the band, holding ...", "holding")
            elif video is not None and env._inside == 0 and video.state == "holding":
                video.status("left the band", "moving")
            if terminated or truncated:
                break
    finally:
        env.on_substep = None
    if video is not None:
        if info["success"]:
            video.status(f"SUCCESS: within {env.config.success_tolerance} rad for {env.config.success_hold} s",
                         "success")
        else:
            video.status(f"FAILURE: {info['failure']}", "failure")
        video.hold(1.0)
    return info, np.array(qs)


def make_env(policy) -> ReachPoseEnv:
    return ReachPoseEnv(with_velocity=bool(getattr(policy, "with_velocity", False)))


def evaluate(policy, seeds=EVAL_SEEDS, env: Optional[ReachPoseEnv] = None, progress=None) -> Report:
    env = env or make_env(policy)
    reference_env = ReachPoseEnv()
    episodes = []
    for i, seed in enumerate(seeds):
        reference, expert_time = expert_trajectory(reference_env, seed)
        info, qs = rollout(env, policy, seed)
        distance = off_path(qs, reference)
        episodes.append(EpisodeResult(
            seed=int(seed), success=bool(info["success"]), failure=info["failure"], steps=env.steps,
            time_s=round(env.steps * env.dt, 3), expert_time_s=round(expert_time, 3),
            final_error_deg=round(float(np.degrees(info["error"])), 4),
            max_off_path_deg=round(float(distance.max()), 4), off_path_deg=np.round(distance, 4).tolist()))
        if progress is not None:
            progress(i + 1, len(seeds), episodes[-1])
    return Report(policy=policy.name, seeds=[int(s) for s in seeds], episodes=episodes, control_dt=env.dt)
