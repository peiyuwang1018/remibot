"""Behaviour cloning baseline for task A: a small MLP trained with squared error.

    model, history = fit(frames, train_episodes, val_episodes, BCConfig(with_velocity=False))
    save(model, config, history, "out/policies/bc_state")
    policy = BCPolicy.load("out/policies/bc_state")     # for remibot_sim.evaluation

Input: the six joint angles (rad), optionally followed by the six joint velocities (rad/s).
Output: the change to the next joint target, delta = a_t - q_t, so the action is q_t + delta.
Predicting the change instead of the absolute target keeps the output small and centred, and
the network cannot cheat by copying its input. Inputs and outputs are normalised with the mean
and standard deviation of the training set; the statistics are stored in the model, so the
policy takes and returns plain radians.

The loss is the mean squared error of the normalised delta. That is maximum likelihood under a
Gaussian with fixed variance: the network learns the mean action of the demonstrations in each
state. Task A has one action per state (the expert is deterministic), so the mean is right; when
demonstrators disagree (go left or right round an obstacle) the mean is wrong, which is where a
mixture output, ACT or Diffusion Policy come in.

Needs torch (installed with the learn extra).
"""

from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Optional

import numpy as np
import torch
from torch import nn


@dataclass
class BCConfig:
    with_velocity: bool = False
    hidden: tuple = (256, 256)
    epochs: int = 300
    batch_size: int = 256
    lr: float = 1e-3
    weight_decay: float = 1e-4
    seed: int = 0
    keep: str = "last"        # "last" epoch, or the epoch with the lowest validation loss ("best")


class MLP(nn.Module):
    """Normalise -> Linear/ReLU stack -> de-normalise. Takes and returns raw units."""

    def __init__(self, n_in: int, n_out: int, hidden=(256, 256)) -> None:
        super().__init__()
        layers, width = [], n_in
        for h in hidden:
            layers += [nn.Linear(width, h), nn.ReLU()]
            width = h
        layers.append(nn.Linear(width, n_out))
        self.net = nn.Sequential(*layers)
        for name, n in (("in_mean", n_in), ("in_std", n_in), ("out_mean", n_out), ("out_std", n_out)):
            self.register_buffer(name, torch.zeros(n) if "mean" in name else torch.ones(n))

    def set_stats(self, x: np.ndarray, y: np.ndarray) -> None:
        self.in_mean.copy_(torch.as_tensor(x.mean(0), dtype=torch.float32))
        self.in_std.copy_(torch.as_tensor(x.std(0) + 1e-6, dtype=torch.float32))
        self.out_mean.copy_(torch.as_tensor(y.mean(0), dtype=torch.float32))
        self.out_std.copy_(torch.as_tensor(y.std(0) + 1e-6, dtype=torch.float32))

    def forward_normalised(self, x: torch.Tensor) -> torch.Tensor:
        return self.net((x - self.in_mean) / self.in_std)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.forward_normalised(x) * self.out_std + self.out_mean


def inputs(state: np.ndarray, velocity: Optional[np.ndarray], with_velocity: bool) -> np.ndarray:
    return np.concatenate([state, velocity], axis=-1) if with_velocity else np.asarray(state)


def fit(frames: dict, train_episodes, val_episodes, config: BCConfig, device: Optional[str] = None,
        log: Optional[Callable[[str], None]] = print) -> tuple[MLP, list[dict]]:
    """frames: arrays state (N,6), velocity (N,6), action (N,6), episode (N,) of one dataset."""
    torch.manual_seed(config.seed)
    rng = np.random.default_rng(config.seed)
    device = device or ("cuda" if torch.cuda.is_available() else "cpu")
    episode = np.asarray(frames["episode"])
    x_all = inputs(frames["state"], frames.get("velocity"), config.with_velocity).astype(np.float32)
    y_all = (np.asarray(frames["action"]) - np.asarray(frames["state"])).astype(np.float32)
    train = np.isin(episode, list(train_episodes))
    val = np.isin(episode, list(val_episodes))
    model = MLP(x_all.shape[1], y_all.shape[1], config.hidden)
    model.set_stats(x_all[train], y_all[train])
    model.to(device)
    x_tr, y_tr = torch.as_tensor(x_all[train], device=device), torch.as_tensor(y_all[train], device=device)
    x_va, y_va = torch.as_tensor(x_all[val], device=device), torch.as_tensor(y_all[val], device=device)
    y_tr_n = (y_tr - model.out_mean) / model.out_std
    y_va_n = (y_va - model.out_mean) / model.out_std
    optimiser = torch.optim.AdamW(model.parameters(), lr=config.lr, weight_decay=config.weight_decay)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimiser, T_max=config.epochs)
    history = []
    best = (float("inf"), 0, None)
    n = len(x_tr)
    if log:
        log(f"  {int(train.sum())} train frames ({len(set(episode[train]))} episodes), "
            f"{int(val.sum())} val frames ({len(set(episode[val]))} episodes), device {device}")
    started = time.monotonic()
    for epoch in range(1, config.epochs + 1):
        model.train()
        order = torch.as_tensor(rng.permutation(n), device=device)
        total = 0.0
        for i in range(0, n, config.batch_size):
            idx = order[i: i + config.batch_size]
            loss = torch.mean((model.forward_normalised(x_tr[idx]) - y_tr_n[idx]) ** 2)
            optimiser.zero_grad()
            loss.backward()
            optimiser.step()
            total += loss.item() * len(idx)
        schedule.step()
        model.eval()
        with torch.no_grad():
            val_loss = torch.mean((model.forward_normalised(x_va) - y_va_n) ** 2).item() if len(x_va) else float("nan")
            val_deg = torch.rad2deg(torch.max(torch.abs(model(x_va) - y_va))).item() if len(x_va) else float("nan")
        row = {"epoch": epoch, "train_loss": total / n, "val_loss": val_loss, "val_max_error_deg": val_deg}
        history.append(row)
        if config.keep == "best" and val_loss < best[0]:
            best = (val_loss, epoch, {k: v.detach().clone() for k, v in model.state_dict().items()})
        if log and (epoch == 1 or epoch % max(1, config.epochs // 10) == 0):
            log(f"  epoch {epoch:4d}  train {row['train_loss']:.5f}  val {val_loss:.5f}  "
                f"val worst action error {val_deg:.3f} deg  ({time.monotonic() - started:.0f} s)")
    if config.keep == "best" and best[2] is not None:
        model.load_state_dict(best[2])
        if log:
            log(f"  keeping epoch {best[1]} (lowest validation loss {best[0]:.5f})")
    return model.cpu().eval(), history


def save(model: MLP, config: BCConfig, history: list[dict], folder, meta: Optional[dict] = None) -> Path:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), folder / "model.pt")
    n_in = model.in_mean.numel()
    (folder / "config.json").write_text(json.dumps(
        {"kind": "bc_mlp", "n_in": n_in, "n_out": model.out_mean.numel(), "config": asdict(config),
         **(meta or {})}, indent=1))
    with open(folder / "history.csv", "w") as f:
        f.write("epoch,train_loss,val_loss,val_max_error_deg\n")
        for r in history:
            f.write(f"{r['epoch']},{r['train_loss']:.6g},{r['val_loss']:.6g},{r['val_max_error_deg']:.6g}\n")
    return folder


class BCPolicy:
    """A trained MLP as a task A policy (see remibot_sim.evaluation)."""

    def __init__(self, model: MLP, with_velocity: bool, name: str) -> None:
        self.model, self.with_velocity, self.name = model.eval(), with_velocity, name

    @classmethod
    def load(cls, folder) -> "BCPolicy":
        folder = Path(folder)
        meta = json.loads((folder / "config.json").read_text())
        fields = {k: v for k, v in meta["config"].items() if k in BCConfig.__dataclass_fields__}
        config = BCConfig(**{**fields, "hidden": tuple(fields["hidden"])})
        model = MLP(meta["n_in"], meta["n_out"], config.hidden)
        model.load_state_dict(torch.load(folder / "model.pt", map_location="cpu"))
        return cls(model, config.with_velocity, folder.name)

    def reset(self, env, obs) -> None:
        pass

    def act(self, obs) -> np.ndarray:
        obs = np.asarray(obs, dtype=np.float32)
        x = obs if self.with_velocity else obs[:6]
        with torch.no_grad():
            delta = self.model(torch.as_tensor(x)[None])[0].numpy()
        return obs[:6].astype(float) + delta
