"""Task A: seeded starts, the step contract, success and failure.

    uv run python -m unittest discover -s tests
"""

import unittest

import gymnasium as gym
import numpy as np

import remibot_sim.tasks  # noqa: F401  (registers the environments)
from remibot_sim.arm import SimArm
from remibot_sim.experts import JointSpaceExpert
from remibot_sim.tasks import EVAL_SEEDS, PREP, ReachPoseEnv


def run_expert(env, seed):
    obs, info = env.reset(seed=seed)
    expert = JointSpaceExpert(obs[:6], env.goal, env.dt)
    while True:
        obs, reward, terminated, truncated, info = env.step(expert.act(obs))
        if terminated or truncated:
            return reward, info


class TaskATest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = ReachPoseEnv()

    def test_registered_with_gymnasium(self):
        env = gym.make("Remibot/ReachPose-v0")
        obs, _ = env.reset(seed=0)
        self.assertEqual(obs.shape, (6,))
        env.close()

    def test_same_seed_same_start(self):
        a = self.env.reset(seed=123)[1]["start"]
        b = self.env.reset(seed=123)[1]["start"]
        c = self.env.reset(seed=124)[1]["start"]
        np.testing.assert_array_equal(a, b)
        self.assertGreater(np.max(np.abs(a - c)), 1e-3)

    def test_starts_are_valid(self):
        for seed in EVAL_SEEDS[:20]:
            start = self.env.reset(seed=seed)[1]["start"]
            self.assertGreaterEqual(np.max(np.abs(start - np.array(PREP))), self.env.config.min_start_distance)
            self.assertFalse(self.env.arm.collisions(start))

    def test_expert_succeeds_from_evaluation_starts(self):
        for seed in EVAL_SEEDS[:10]:
            reward, info = run_expert(self.env, seed)
            self.assertTrue(info["success"], (seed, info["failure"]))
            self.assertEqual(reward, 1.0)
            self.assertLess(info["error"], self.env.config.success_tolerance)

    def test_holding_still_times_out(self):
        obs, _ = self.env.reset(seed=3)
        for _ in range(self.env.config.max_steps):
            obs, _, terminated, truncated, info = self.env.step(obs)
            if terminated or truncated:
                break
        self.assertTrue(truncated)
        self.assertEqual(info["failure"], "timeout")

    def test_driving_into_the_table_fails(self):
        self.env.reset(seed=3)
        for _ in range(100):
            _, _, terminated, _, info = self.env.step(np.array([0, 1.7, 0.2, 0.3, 0, 0]))
            if terminated:
                break
        self.assertTrue(terminated)
        self.assertEqual(info["failure"], "collision_table")

    def test_action_is_limited_to_the_lead(self):
        obs, _ = self.env.reset(seed=5)
        self.env.step(obs + 1.0)
        ctrl = self.env.arm.data.ctrl[self.env.arm.ctrl_index]
        self.assertLessEqual(np.max(np.abs(ctrl - obs)), self.env.config.max_lead + 1e-6)

    def test_with_velocity(self):
        env = ReachPoseEnv(with_velocity=True)
        obs, _ = env.reset(seed=0)
        self.assertEqual(obs.shape, (12,))
        self.assertTrue(np.allclose(obs[6:], 0.0))


class StartPathTest(unittest.TestCase):
    def test_path_checked_finely_enough(self):
        """Seed 378 once passed with 12 checks although its path hit the mount near the start."""
        env = ReachPoseEnv()
        for seed in (378, 10000):
            env.reset(seed=seed)
            q0 = env.start
            for s in np.linspace(0.0, 1.0, 400):
                self.assertFalse(env.arm.collisions(q0 + s * (env.goal - q0)), (seed, s))


class SimArmTest(unittest.TestCase):
    def test_gravity_feedforward_removes_the_sag(self):
        for feedforward, at_most in ((False, 0.05), (True, 1e-3)):
            arm = SimArm(gravity_feedforward=feedforward)
            arm.set_joints(np.array(PREP), 0.0141)
            import mujoco
            for _ in range(1000):
                mujoco.mj_step(arm.model, arm.data)
            sag = np.max(np.abs(arm.q() - np.array(PREP)))
            self.assertLess(sag, at_most)
            if not feedforward:
                self.assertGreater(sag, 0.01)     # J3 settles about 0.02 rad low without it

    def test_collision_kinds(self):
        arm = SimArm()
        self.assertEqual(arm.collisions(np.array(PREP)), set())
        self.assertIn("table", arm.collisions(np.array([0, 1.5, 0.3, 0, 0, 0])))


if __name__ == "__main__":
    unittest.main()
