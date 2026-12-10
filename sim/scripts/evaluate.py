#!/usr/bin/env python3
"""Evaluate a task A policy on the 50 fixed evaluation seeds (10000-10049).

    uv run python scripts/evaluate.py expert                         # the scripted expert, the reference
    uv run python scripts/evaluate.py expert_feedback                # the expert that sees only the angles
    uv run python scripts/evaluate.py out/policies/bc_state          # a trained policy
    uv run python scripts/evaluate.py out/policies/bc_state --viewer # watch it in the MuJoCo window
    uv run python scripts/evaluate.py out/policies/bc_state --seeds 10000 10007

Prints the success rate with its 95 % Wilson interval, the failure kinds, the time to success
next to the expert's, and the off-path distance (how far the policy strays from the expert's
path from the same start; see remibot_sim/evaluation.py). Writes out/eval/<policy>/report.json
and, unless --no-video, out/eval/<policy>/episodes.mp4 with four episodes: failures first if
there are any, then successes. --viewer needs a display; the video uses an off-screen context
(MUJOCO_GL=egl is set when there is no display).
"""

from __future__ import annotations

import argparse
import os
import shutil
import sys
import time
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))

if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from remibot_sim.evaluation import ExpertPolicy, evaluate, expert_trajectory, make_env, rollout  # noqa: E402
from remibot_sim.tasks import EVAL_SEEDS, ReachPoseEnv  # noqa: E402


def load_policy(spec: str):
    if spec == "expert":
        return ExpertPolicy()
    if spec.startswith("expert_"):
        return ExpertPolicy(spec.removeprefix("expert_"))
    from remibot_sim.bc import BCPolicy

    path = Path(spec)
    if not path.is_absolute() and not path.exists():
        path = SIM_DIR / spec
    return BCPolicy.load(path)


def watch(policy, seeds) -> None:
    import mujoco.viewer

    env = make_env(policy)
    with mujoco.viewer.launch_passive(env.arm.model, env.arm.data) as viewer:
        for seed in seeds:
            obs, info = env.reset(seed=seed)
            policy.reset(env, obs)
            viewer.sync()
            while viewer.is_running():
                started = time.monotonic()
                obs, _, terminated, truncated, info = env.step(policy.act(obs))
                viewer.sync()
                time.sleep(max(0.0, env.dt - (time.monotonic() - started)))
                if terminated or truncated:
                    break
            print(f"  seed {seed}: {'success' if info['success'] else info['failure']} after {env.steps * env.dt:.2f} s")
            if not viewer.is_running():
                return
            time.sleep(0.8)
        print("Close the MuJoCo window to finish.")
        while viewer.is_running():
            time.sleep(0.1)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("policy", help="'expert', 'expert_feedback' or a folder written by train_bc.py")
    parser.add_argument("--seeds", type=int, nargs="+", help="evaluation seeds (default 10000-10049)")
    parser.add_argument("--viewer", action="store_true", help="show the episodes in real time instead")
    parser.add_argument("--video-episodes", type=int, default=4)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()

    policy = load_policy(args.policy)
    seeds = args.seeds or list(EVAL_SEEDS)
    if args.viewer:
        watch(policy, seeds)
        return 0

    out = SIM_DIR / "out" / "eval" / policy.name
    started = time.monotonic()

    def progress(i, n, episode):
        mark = "." if episode.success else "x"
        print(mark, end="" if i < n else "\n", flush=True)

    print(f"Evaluating {policy.name} on {len(seeds)} seeds ('.' success, 'x' failure)")
    report = evaluate(policy, seeds, progress=progress)
    print(report.summary())
    path = report.save(out / "report.json")
    print(f"  ({time.monotonic() - started:.0f} s)  report: {path.relative_to(SIM_DIR)}")

    if not args.no_video and args.video_episodes > 0:
        if shutil.which("ffmpeg") is None:
            print("  no video: ffmpeg not found")
            return 0
        from remibot_sim.video import EpisodeVideo

        failed = [e for e in report.episodes if not e.success]
        chosen = (failed + [e for e in report.episodes if e.success])[: args.video_episodes]
        env = make_env(policy)
        reference_env = ReachPoseEnv()
        video = EpisodeVideo(env, out / "episodes.mp4")
        for k, e in enumerate(chosen):
            _, expert_time = expert_trajectory(reference_env, e.seed)
            heading = f"Episode {k + 1}/{len(chosen)}  ·  seed {e.seed}"
            rollout(env, policy, e.seed, video=video, heading=heading, t_end=max(e.time_s, expert_time) + 1.0)
        path = video.close()
        print(f"  video:  {path.relative_to(SIM_DIR)} ({len(chosen)} episodes, "
              f"{sum(not e.success for e in chosen)} of them failures)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
