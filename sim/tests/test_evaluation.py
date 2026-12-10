"""Evaluation harness and the behaviour cloning baseline.

    uv run python -m unittest discover -s tests
The behaviour cloning test runs only where torch is installed (the learn extra).
"""

import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))
sys.path.insert(0, str(SIM_DIR / "scripts"))

from remibot_sim import episodes  # noqa: E402
from remibot_sim.evaluation import ExpertPolicy, evaluate, off_path, wilson  # noqa: E402
from remibot_sim.tasks import ReachPoseEnv  # noqa: E402

HAS_TORCH = importlib.util.find_spec("torch") is not None


class WilsonTest(unittest.TestCase):
    def test_known_values(self):
        lo, hi = wilson(45, 50)
        self.assertAlmostEqual(lo, 0.786, places=3)
        self.assertAlmostEqual(hi, 0.957, places=3)
        self.assertEqual(wilson(0, 0), (0.0, 1.0))
        self.assertEqual(wilson(50, 50)[1], 1.0)
        self.assertGreater(wilson(50, 50)[0], 0.9)


class OffPathTest(unittest.TestCase):
    def test_zero_on_the_path_and_distance_off_it(self):
        path = np.linspace(np.zeros(6), np.ones(6), 11)
        self.assertTrue(np.allclose(off_path(path, path), 0.0))
        shifted = path.copy()
        shifted[:, 2] += 0.01
        self.assertAlmostEqual(float(off_path(shifted, path).max()), np.degrees(0.01), places=6)


class ExpertEvaluationTest(unittest.TestCase):
    def test_expert_is_the_reference(self):
        report = evaluate(ExpertPolicy(), seeds=[10000, 10001])
        self.assertEqual(report.successes, 2)
        self.assertEqual(report.failures(), {})
        for e in report.episodes:
            self.assertAlmostEqual(e.max_off_path_deg, 0.0, places=6)
            self.assertAlmostEqual(e.time_s, e.expert_time_s, places=6)
        curve = report.off_path_curve()
        self.assertEqual(len(curve["t_s"]), len(curve["mean_deg"]))
        self.assertIn("success 2/2", report.summary())


class FeedbackExpertTest(unittest.TestCase):
    def test_action_depends_only_on_the_angles(self):
        from remibot_sim.experts import FeedbackExpert

        env = ReachPoseEnv()
        q = np.array([0.3, 0.9, 1.0, 0.4, 0.2, -0.5])
        a = FeedbackExpert(np.zeros(6), env.goal, env.dt).act(q)
        b = FeedbackExpert(np.ones(6), env.goal, env.dt)
        b.act(np.zeros(6))
        self.assertTrue(np.allclose(a, b.act(q)))
        step = np.abs(a - q) / env.dt
        self.assertTrue(np.all(step <= np.array([0.5, 0.5, 0.5, 0.5, 1.0, 1.0]) + 1e-9))
        e = env.goal - q
        self.assertTrue(np.allclose(np.cross(np.r_[(a - q)[:3]], np.r_[e[:3]]), 0.0, atol=1e-12))

    def test_it_succeeds(self):
        report = evaluate(ExpertPolicy("feedback"), seeds=[10000, 10001])
        self.assertEqual(report.successes, 2)
        self.assertEqual(report.policy, "expert_feedback")


@unittest.skipUnless(HAS_TORCH, "torch not installed (uv sync --extra learn)")
class BehaviourCloningTest(unittest.TestCase):
    def test_fit_save_load_act(self):
        from record_demos import record
        from remibot_sim.bc import BCConfig, BCPolicy, fit, save

        env = ReachPoseEnv(success_hold=1.5)
        rng = np.random.default_rng(0)
        parts = {"state": [], "velocity": [], "action": [], "episode": []}
        for k, seed in enumerate(range(6)):
            episode, info = record(env, seed, 0.0, rng)
            frames = episodes.to_frames(episode, fps=20, keep_tail=0.5, action="next_state")
            for key in ("state", "velocity", "action"):
                parts[key].append(frames[key])
            parts["episode"].append(np.full(len(frames["state"]), k))
        frames = {k: np.concatenate(v) for k, v in parts.items()}
        config = BCConfig(epochs=5, hidden=(32, 32))
        model, history = fit(frames, range(5), [5], config, device="cpu", log=None)
        self.assertEqual(len(history), 5)
        self.assertLess(history[-1]["train_loss"], history[0]["train_loss"])
        with tempfile.TemporaryDirectory() as tmp:
            policy = BCPolicy.load(save(model, config, history, Path(tmp) / "bc_test"))
        obs, _ = env.reset(seed=10000)
        policy.reset(env, obs)
        action = policy.act(obs)
        self.assertEqual(action.shape, (6,))
        self.assertTrue(np.all(np.isfinite(action)))
        self.assertLess(np.max(np.abs(action - obs[:6])), 0.5)


if __name__ == "__main__":
    unittest.main()
