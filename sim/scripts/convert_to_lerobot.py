#!/usr/bin/env python3
"""Convert raw episodes (teach recordings or simulated demonstrations) to a LeRobot dataset.

    uv run python scripts/convert_to_lerobot.py out/demos/task_a
    uv run python scripts/convert_to_lerobot.py out/demos/task_a --action command --name remibot_task_a_cmd

Reads every *.json in the folder (format 2), turns each into frames with
remibot_sim.episodes.to_frames (trim, resample to --fps, a_t = q_{t+1} or the command) and
writes them with LeRobotDataset.create / add_frame / save_episode / finalize. Features:

    observation.state     (N,) joint angles, rad
    observation.velocity  (N,) joint velocities, rad/s
    action                (N,) next joint target, rad

No cameras (task A). The dataset goes to out/datasets/<name>; the last --val share of the
episodes (by file name) is listed in out/datasets/<name>/splits.json as validation episodes.
Afterwards the dataset is opened again and checked: episode and frame counts, that every action
lies within the range of the states, the largest step between consecutive actions in an episode
and how far the action runs ahead of the state.
Needs the learn extra: uv sync --extra learn
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))

from remibot_sim import episodes  # noqa: E402

TASK_TEXT = {"A": "Move the arm from its start pose to the prep pose."}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source", type=Path, help="folder with the episode JSON files")
    parser.add_argument("--name", default="remibot_task_a", help="dataset name (folder under out/datasets)")
    parser.add_argument("--fps", type=float, default=20.0)
    parser.add_argument("--action", choices=("next_state", "command"), default="next_state")
    parser.add_argument("--keep-tail", type=float, default=0.5, help="s of stillness kept at the end")
    parser.add_argument("--val", type=float, default=0.1, help="share of episodes kept for validation")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()

    from datasets.utils.logging import disable_progress_bar
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    disable_progress_bar()

    files = sorted(args.source.glob("*.json"))
    if not files:
        print(f"no episode files in {args.source}", file=sys.stderr)
        return 2
    first = episodes.load(files[0])
    n = len(first.joints)
    root = SIM_DIR / "out" / "datasets" / args.name
    if root.exists():
        if not args.overwrite:
            print(f"{root} exists; add --overwrite to replace it", file=sys.stderr)
            return 2
        shutil.rmtree(root)
    vector = {"dtype": "float32", "shape": (n,), "names": list(first.joints)}
    features = {"observation.state": vector, "observation.velocity": vector, "action": vector}
    dataset = LeRobotDataset.create(repo_id=f"local/{args.name}", fps=int(args.fps), features=features,
                                    root=root, robot_type=f"remibot{n}", use_videos=False)

    names, lengths = [], []
    for path in files:
        episode = episodes.load(path)
        if list(episode.joints) != list(first.joints):
            print(f"{path.name}: joints {episode.joints} differ from {first.joints}; skipped", file=sys.stderr)
            continue
        frames = episodes.to_frames(episode, fps=args.fps, keep_tail=args.keep_tail, action=args.action)
        task = TASK_TEXT.get(str(episode.meta.get("task")), episode.meta.get("title") or "Teach recording")
        for state, velocity, act in zip(frames["state"], frames["velocity"], frames["action"]):
            dataset.add_frame({"observation.state": state.astype(np.float32),
                               "observation.velocity": velocity.astype(np.float32),
                               "action": act.astype(np.float32), "task": task})
        dataset.save_episode()
        names.append(episode.name)
        lengths.append(len(frames["t"]))
    dataset.finalize()

    n_val = int(round(args.val * len(names)))
    splits = {"train": list(range(len(names) - n_val)), "val": list(range(len(names) - n_val, len(names))),
              "episodes": names, "action": args.action, "fps": args.fps, "source": str(args.source)}
    (root / "splits.json").write_text(json.dumps(splits, indent=1))

    # Read it back.
    check = LeRobotDataset(repo_id=f"local/{args.name}", root=root)
    items = [check[i] for i in range(len(check))]
    actions = np.stack([x["action"].numpy() for x in items])
    states = np.stack([x["observation.state"].numpy() for x in items])
    episode = np.array([int(x["episode_index"]) for x in items])
    same = episode[1:] == episode[:-1]
    steps = np.abs(np.diff(actions, axis=0)).max(axis=1)[same]
    lead = np.abs(actions - states).max(axis=1)
    within = (actions >= states.min(axis=0) - 1e-3) & (actions <= states.max(axis=0) + 1e-3)
    print(f"Dataset {root}")
    print(f"  {check.num_episodes} episodes, {check.num_frames} frames at {args.fps:g} fps "
          f"({min(lengths)}-{max(lengths)} frames per episode), action = {args.action}")
    print(f"  train {len(splits['train'])} / val {len(splits['val'])} episodes (splits.json)")
    print(f"  actions inside the range of the states: {within.all()}")
    print(f"  largest change between consecutive actions in an episode: {np.degrees(steps.max()):.2f} deg")
    print(f"  largest action - state (how far ahead the target is): {np.degrees(lead.max()):.2f} deg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
