#!/usr/bin/env python3
"""Train the behaviour cloning baseline (small MLP) on a task A LeRobot dataset.

    uv run python scripts/train_bc.py --dataset remibot_task_a                    # -> out/policies/bc_state
    uv run python scripts/train_bc.py --dataset remibot_task_a --velocity         # -> out/policies/bc_state_vel
    uv run python scripts/train_bc.py --dataset remibot_task_a_dart --name bc_dart_state

Reads out/datasets/<dataset> (written by convert_to_lerobot.py) and its splits.json, trains on
the train episodes and reports the loss on the validation episodes every tenth of the run.
The validation loss says how well the network imitates the expert on states from the
demonstrations; it does not say whether the arm reaches the goal, because at run time the
policy sees its own states. That is what scripts/evaluate.py measures.

Writes out/policies/<name>/model.pt, config.json (with the dataset and the settings) and
history.csv. A few minutes on the CPU, well under a minute on the GPU.
Needs the learn extra: uv sync --extra learn
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))


def load_frames(root: Path) -> dict:
    """state, velocity, action and episode index of every frame of a LeRobot dataset."""
    from datasets.utils.logging import disable_progress_bar
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    disable_progress_bar()
    dataset = LeRobotDataset(repo_id=f"local/{root.name}", root=root)
    columns = {"state": "observation.state", "velocity": "observation.velocity", "action": "action",
               "episode": "episode_index"}
    try:
        table = dataset.hf_dataset.with_format("numpy")
        frames = {k: np.asarray(table[c]) for k, c in columns.items()}
        n = len(dataset)
        if all(len(v) == n for v in frames.values()) and frames["state"].shape[1:] == (6,) \
                and frames["state"].dtype != object:
            return frames
    except Exception:  # noqa: BLE001  other LeRobot layouts: go through the items below
        pass
    items = [dataset[i] for i in range(len(dataset))]
    return {k: np.stack([np.asarray(x[c]) for x in items]).squeeze() if k == "episode"
            else np.stack([np.asarray(x[c]) for x in items]) for k, c in columns.items()}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--dataset", default="remibot_task_a", help="folder under out/datasets")
    parser.add_argument("--name", help="policy folder under out/policies (default bc_state[_vel], or bc_<dataset tail>)")
    parser.add_argument("--velocity", action="store_true", help="joint velocities in the input as well")
    parser.add_argument("--epochs", type=int, default=300)
    parser.add_argument("--hidden", type=int, nargs="+", default=[256, 256])
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--episodes", type=int, help="train on only the first N training episodes")
    parser.add_argument("--keep", choices=("last", "best"), default="last",
                        help="keep the last epoch or the one with the lowest validation loss")
    parser.add_argument("--cpu", action="store_true", help="train on the CPU even if a GPU is there")
    args = parser.parse_args()

    from remibot_sim.bc import BCConfig, fit, save

    root = SIM_DIR / "out" / "datasets" / args.dataset
    if not (root / "splits.json").exists():
        print(f"{root}/splits.json not found; run convert_to_lerobot.py first", file=sys.stderr)
        return 2
    splits = json.loads((root / "splits.json").read_text())
    suffix = "_vel" if args.velocity else ""
    tail = args.dataset.removeprefix("remibot_task_a").strip("_")
    name = args.name or (f"bc_{tail}_state{suffix}" if tail else f"bc_state{suffix}")
    config = BCConfig(with_velocity=args.velocity, hidden=tuple(args.hidden), epochs=args.epochs,
                      lr=args.lr, seed=args.seed, keep=args.keep)
    train = splits["train"][: args.episodes] if args.episodes else splits["train"]

    started = time.monotonic()
    frames = load_frames(root)
    print(f"Dataset {root.name}: {len(frames['state'])} frames, action = {splits.get('action')}, "
          f"loaded in {time.monotonic() - started:.1f} s")
    print(f"Training {name}: input {'angles + velocities' if args.velocity else 'angles'} -> "
          f"delta to the next target, MLP {list(config.hidden)}, {config.epochs} epochs")
    model, history = fit(frames, train, splits["val"], config, device="cpu" if args.cpu else None)
    folder = save(model, config, history, SIM_DIR / "out" / "policies" / name,
                  meta={"dataset": args.dataset, "action": splits.get("action"), "fps": splits.get("fps"),
                        "train_episodes": len(train), "val_episodes": len(splits["val"])})
    last = history[-1]
    print(f"Done in {time.monotonic() - started:.0f} s: val loss {last['val_loss']:.5f}, "
          f"worst val action error {last['val_max_error_deg']:.3f} deg")
    print(f"Policy: {folder}")
    print(f"Next:   uv run python scripts/evaluate.py {folder.relative_to(SIM_DIR)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
