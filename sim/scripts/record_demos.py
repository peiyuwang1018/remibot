#!/usr/bin/env python3
"""Record scripted demonstrations of task A in the raw episode format (one JSON per episode).

    uv run python scripts/record_demos.py --episodes 100
    uv run python scripts/record_demos.py --episodes 100 --noise 0.02 --out out/demos/task_a_noise
    uv run python scripts/record_demos.py --episodes 1000 --expert feedback --out out/demos/task_a_fb

Training seeds start at 0 (EVAL_SEEDS, 10000-10049, are kept for evaluation). Samples are taken
at 100 Hz, as the console's teach recordings, with the joint targets in meta.commands.

--noise adds Gaussian noise (rad, per joint and control step) to the target that is executed
while the expert is moving (not during the final hold), and meta.commands keeps its clean target. With the expert's command as the action
(convert_to_lerobot.py --action command) the data then shows how to get back on track from
states the noise-free expert never visits, as in DART (Laskey et al., 2017).
Only successful episodes are written; failures are counted and reported.
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))

from remibot_sim import episodes  # noqa: E402
from remibot_sim.arm import ARM_JOINTS  # noqa: E402
from remibot_sim.experts import EXPERTS  # noqa: E402
from remibot_sim.tasks import EVAL_SEEDS, ReachPoseEnv  # noqa: E402

RATE_HZ = 100
RECORD_HOLD = 1.5    # s at the goal before an episode ends (the task needs 0.5 s), so the converter
                     # can keep 0.5 s of standing still at the goal: the policy has to learn to stop


def record(env: ReachPoseEnv, seed: int, noise: float, rng: np.random.Generator, expert_kind: str = "minjerk"):
    samples = []
    every = int(round(1.0 / (RATE_HZ * env.arm.dt)))
    count = {"n": 0}

    def on_substep(t, q, qdot, target):
        count["n"] += 1
        if count["n"] % every == 0:
            samples.append((t, q, qdot))

    obs, info = env.reset(seed=seed)
    samples.append((env.arm.data.time, env.arm.q(), env.arm.qdot()))
    env.on_substep = on_substep
    expert = EXPERTS[expert_kind](obs[:6], env.goal, env.dt)
    commands = []
    while True:
        t = env.arm.data.time
        clean = expert.act(obs)
        moving = expert.moving()
        executed = clean + rng.normal(0.0, noise, size=6) if noise > 0 and moving else clean
        obs, _, terminated, truncated, info = env.step(executed)
        commands.append((t, clean))
        if terminated or truncated:
            break
    env.on_substep = None
    t = np.array([s[0] for s in samples])
    return episodes.Episode(
        name=f"task_a_seed{seed:05d}",
        joints=list(ARM_JOINTS),
        t=t - t[0],
        q=np.array([s[1] for s in samples]),
        qdot=np.array([s[2] for s in samples]),
        commands=np.array([[c[0] - t[0], *c[1]] for c in commands]),
        meta={"source": "sim", "task": "A", "seed": seed, "expert": type(expert).__name__,
              "noise_rad": noise, "control_hz": 1.0 / env.dt, "success": bool(info["success"]),
              "failure": info["failure"], "created": datetime.now().isoformat(timespec="seconds")},
    ), info


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--episodes", type=int, default=100)
    parser.add_argument("--seed", type=int, default=0, help="first training seed")
    parser.add_argument("--noise", type=float, default=0.0, help="std of the executed-target noise, rad")
    parser.add_argument("--out", type=Path, default=SIM_DIR / "out" / "demos" / "task_a")
    parser.add_argument("--expert", choices=sorted(EXPERTS), default="minjerk",
                        help="minjerk: speed depends on the phase; feedback: on the joint angles only")
    args = parser.parse_args()
    seeds = range(args.seed, args.seed + args.episodes)
    if set(seeds) & set(EVAL_SEEDS):
        print("training seeds overlap the evaluation seeds 10000-10049; choose others", file=sys.stderr)
        return 2
    env = ReachPoseEnv(success_hold=RECORD_HOLD)
    rng = np.random.default_rng(args.seed)
    written, failed, frames = 0, {}, 0
    for seed in seeds:
        episode, info = record(env, seed, args.noise, rng, args.expert)
        if info["success"]:
            episodes.save(episode, args.out / f"{episode.name}.json")
            written += 1
            frames += len(episode.t)
        else:
            failed[info["failure"]] = failed.get(info["failure"], 0) + 1
    print(f"{written} episodes written to {args.out} ({frames} samples at {RATE_HZ} Hz, "
          f"noise {args.noise} rad, expert {args.expert})")
    if failed:
        print(f"not written (failed): {failed}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
