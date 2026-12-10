"""Task A: from a random start pose back to the prep pose, joint angles only.

    import gymnasium as gym, remibot_sim.tasks
    env = gym.make("Remibot/ReachPose-v0")
    obs, info = env.reset(seed=0)
    obs, reward, terminated, truncated, info = env.step(action)

The camera-free first experiment of the behaviour cloning chapter. Everything a policy sees and
does is a joint angle:

- observation: the six measured joint angles (rad), optionally followed by the six joint
  velocities (rad/s) with `with_velocity=True`;
- action: the next joint target (rad), what the drives get on the arm. It is clipped to the
  joint limits and to `max_lead` around the measured angles, like the console's jog;
- control at 20 Hz (25 physics steps of 2 ms), the gripper held open.

Success: every joint within `success_tolerance` of the prep pose for `success_hold` seconds.
Failure: an arm link touches the table (collision_table), the mount under the base
(collision_mount) or another link (collision_self), or `max_steps` pass (timeout).
The reward is 1 at success and 0 otherwise; imitation learning does not use it.

Starts are drawn uniformly from a joint box, rejected while the pose, or the straight joint-space
path from it to prep, collides, or the gripper is near the table, or the pose is too close to
prep. reset(seed=k) always gives the same start; EVAL_SEEDS is the fixed evaluation set and
training uses other seeds.

Not modelled: the five-axis arm's stow slot (J1 blocked near home with J2 low), cable limits.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Optional

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from ..arm import SimArm

# src/remibot_bringup/config/poses_6dof.yaml on feat/six-axis
PREP = (0.0, 0.471, 0.436, 0.035, 0.0, 0.0)
GRIPPER_OPEN = 0.0141
EVAL_SEEDS = tuple(range(10_000, 10_050))


@dataclass(frozen=True)
class TaskAConfig:
    goal: tuple = PREP
    start_low: tuple = (-1.2, 0.15, 0.15, -1.2, -0.8, -2.0)
    start_high: tuple = (1.2, 1.6, 1.9, 0.9, 0.8, 2.0)
    min_start_distance: float = 0.3     # rad, largest joint error at the start
    min_tcp_height: float = 0.05        # m above the table surface, start and path
    path_step: float = 0.02             # rad: largest joint move between poses checked along the path
    control_hz: float = 20.0
    max_steps: int = 300                # 15 s
    success_tolerance: float = 0.02     # rad, every joint
    success_hold: float = 0.5           # s
    max_lead: float = 0.15              # rad, target at most this far from the measured joint
    with_velocity: bool = False
    gravity_feedforward: bool = True


class ReachPoseEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 20}

    def __init__(self, config: Optional[TaskAConfig] = None, render_mode: Optional[str] = None,
                 camera: str = "front", width: int = 640, height: int = 480, **overrides) -> None:
        self.config = config or TaskAConfig(**overrides)
        c = self.config
        self.arm = SimArm(gravity_feedforward=c.gravity_feedforward)
        self.goal = np.array(c.goal, dtype=float)
        self.substeps = int(round(1.0 / (c.control_hz * self.arm.dt)))
        self.dt = self.substeps * self.arm.dt
        self.hold_steps = int(round(c.success_hold / self.dt))
        low, high = self.arm.limits[:, 0], self.arm.limits[:, 1]
        self.action_space = spaces.Box(low.astype(np.float32), high.astype(np.float32), dtype=np.float32)
        if c.with_velocity:
            vmax = np.full(6, 5.0)
            self.observation_space = spaces.Box(np.concatenate([low, -vmax]).astype(np.float32),
                                                np.concatenate([high, vmax]).astype(np.float32), dtype=np.float32)
        else:
            self.observation_space = spaces.Box(low.astype(np.float32), high.astype(np.float32), dtype=np.float32)
        self.render_mode = render_mode
        self._camera, self._size = camera, (height, width)
        self._renderer = None
        self.start: Optional[np.ndarray] = None
        # Called after every physics step with (time s, q, qdot, target); records demonstrations
        # at the physics rate (see scripts/record_demos.py).
        self.on_substep = None
        self.steps = 0
        self._inside = 0

    # --- start poses ------------------------------------------------------------

    def start_is_valid(self, q: np.ndarray) -> bool:
        c, arm = self.config, self.arm
        if np.max(np.abs(q - self.goal)) < c.min_start_distance:
            return False
        checks = max(2, int(np.ceil(np.max(np.abs(self.goal - q)) / c.path_step)) + 1)
        for s in np.linspace(0.0, 1.0, checks):
            p = q + s * (self.goal - q)
            if arm.collisions(p, GRIPPER_OPEN):
                return False
            if arm.tcp_at(p, GRIPPER_OPEN)[2] < c.min_tcp_height:
                return False
        return True

    def sample_start(self, rng: np.random.Generator) -> np.ndarray:
        low, high = np.array(self.config.start_low), np.array(self.config.start_high)
        for _ in range(10_000):
            q = rng.uniform(low, high)
            if self.start_is_valid(q):
                return q
        raise RuntimeError("no valid start pose in 10000 draws; widen start_low/start_high")

    # --- gym API ----------------------------------------------------------------

    def _obs(self) -> np.ndarray:
        q = self.arm.q()
        if self.config.with_velocity:
            return np.concatenate([q, self.arm.qdot()]).astype(np.float32)
        return q.astype(np.float32)

    def _info(self, **extra) -> dict:
        q = self.arm.q()
        return {"error": float(np.max(np.abs(q - self.goal))), "tcp": self.arm.tcp(), "steps": self.steps,
                "start": self.start.copy(), **extra}

    def reset(self, *, seed: Optional[int] = None, options: Optional[dict] = None):
        super().reset(seed=seed)
        start = None if options is None else options.get("start")
        self.start = np.array(start, dtype=float) if start is not None else self.sample_start(self.np_random)
        self.arm.set_joints(self.start, GRIPPER_OPEN)
        self.steps, self._inside = 0, 0
        return self._obs(), self._info(success=False, failure=None)

    def step(self, action):
        c, arm = self.config, self.arm
        q = arm.q()
        target = np.clip(np.asarray(action, dtype=float), arm.limits[:, 0], arm.limits[:, 1])
        target = np.clip(target, q - c.max_lead, q + c.max_lead)
        arm.data.ctrl[arm.ctrl_index] = target
        for _ in range(self.substeps):
            mujoco.mj_step(arm.model, arm.data)
            if self.on_substep is not None:
                self.on_substep(arm.data.time, arm.q(), arm.qdot(), target)
        self.steps += 1
        q = arm.q()
        self._inside = self._inside + 1 if np.max(np.abs(q - self.goal)) < c.success_tolerance else 0
        hits = arm.contacts() | arm.collisions(q, GRIPPER_OPEN)
        failure = next((f"collision_{kind}" for kind in ("table", "mount", "self") if kind in hits), None)
        success = self._inside >= self.hold_steps
        terminated = success or failure is not None
        truncated = not terminated and self.steps >= c.max_steps
        if truncated:
            failure = "timeout"
        return self._obs(), float(success), terminated, truncated, self._info(success=success, failure=failure)

    def render(self):
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.arm.model, *self._size)
        self._renderer.update_scene(self.arm.data, camera=self._camera)
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    def describe(self) -> dict:
        return {"task": "A, reach the prep pose", "control_dt": self.dt, **asdict(self.config)}
