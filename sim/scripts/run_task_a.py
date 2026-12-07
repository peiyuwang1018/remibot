#!/usr/bin/env python3
"""Run task A (random start -> prep pose) with the scripted expert and print what happened.

    uv run python scripts/run_task_a.py                      # 5 episodes, seeds 0-4
    uv run python scripts/run_task_a.py --eval               # the 50 fixed evaluation seeds
    uv run python scripts/run_task_a.py --viewer             # watch it in the MuJoCo window
    uv run python scripts/run_task_a.py --video out/task_a.mp4

One line per episode: seed, start pose (deg), steps, time, result and the largest joint error
at the end. The expert's success rate is the upper reference for the learned policies.
--viewer needs a display (on macOS run it with `uv run mjpython`); --video needs ffmpeg.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))

from remibot_sim.experts import JointSpaceExpert  # noqa: E402
from remibot_sim.tasks import EVAL_SEEDS, ReachPoseEnv  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--seed", type=int, default=0, help="first seed (episodes use seed, seed+1, ...)")
    parser.add_argument("--eval", action="store_true", help="run the fixed evaluation seeds instead")
    parser.add_argument("--viewer", action="store_true", help="show the episodes in real time")
    parser.add_argument("--video", type=Path, help="write the episodes to this mp4 (needs ffmpeg)")
    args = parser.parse_args()

    seeds = list(EVAL_SEEDS) if args.eval else list(range(args.seed, args.seed + args.episodes))
    env = ReachPoseEnv(render_mode="rgb_array" if args.video else None)
    print(f"Task A: {len(seeds)} episodes, control {1 / env.dt:.0f} Hz, success = every joint within "
          f"{env.config.success_tolerance} rad for {env.config.success_hold} s, limit {env.config.max_steps} steps\n")
    print(f"{'seed':>6}  {'start [deg]':<42} {'steps':>5} {'time':>6}  {'result':<16} {'error':>9}")

    video = None
    if args.video:
        if not shutil.which("ffmpeg"):
            print("ffmpeg not found: sudo apt install ffmpeg", file=sys.stderr)
            return 2
        args.video.parent.mkdir(parents=True, exist_ok=True)
        h, w = env._size
        video = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
             "-r", str(round(1 / env.dt)), "-i", "-", "-c:v", "libx264", "-preset", "veryfast",
             "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(args.video)],
            stdin=subprocess.PIPE)

    if args.viewer:
        # The window is closed by its context manager before the interpreter exits; closing it
        # later (at exit, or after other GL objects) crashed with "corrupted double-linked list".
        import mujoco.viewer
        with mujoco.viewer.launch_passive(env.arm.model, env.arm.data) as viewer:
            successes = run(env, seeds, viewer, None)
            print("\nClose the MuJoCo window to finish.")
            while viewer.is_running():
                time.sleep(0.1)
    else:
        successes = run(env, seeds, None, video)
    if video is not None:
        video.stdin.close()
        video.wait()
        print(f"\nVideo: {args.video}")
    print(f"\nExpert success: {successes}/{len(seeds)}")
    env.close()
    return 0


def run(env, seeds, viewer, video) -> int:
    successes = 0
    for seed in seeds:
        obs, info = env.reset(seed=seed)
        expert = JointSpaceExpert(obs[:6], env.goal, env.dt)
        if viewer is not None:
            viewer.sync()
        while True:
            started = time.perf_counter()
            obs, _, terminated, truncated, info = env.step(expert.act(obs))
            if video is not None:
                video.stdin.write(env.render().tobytes())
            if viewer is not None:
                if not viewer.is_running():
                    return successes
                viewer.sync()
                time.sleep(max(0.0, env.dt - (time.perf_counter() - started)))
            if terminated or truncated:
                break
        successes += info["success"]
        start = " ".join(f"{v:+5.0f}" for v in np.degrees(info["start"]))
        result = "success" if info["success"] else info["failure"]
        print(f"{seed:>6}  {start:<42} {info['steps']:>5} {info['steps'] * env.dt:5.1f}s  {result:<16} "
              f"{1000 * info['error']:6.1f} mrad")
    return successes


if __name__ == "__main__":
    sys.exit(main())
