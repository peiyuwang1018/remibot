"""Raw episodes, frames and the LeRobot conversion.

    uv run python -m unittest discover -s tests
The conversion test runs only where the learn extra is installed.
"""

import importlib.util
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR / "scripts"))

from record_demos import RECORD_HOLD, record  # noqa: E402
from remibot_sim import episodes  # noqa: E402
from remibot_sim.tasks import ReachPoseEnv  # noqa: E402

HAVE_LEROBOT = importlib.util.find_spec("lerobot") is not None


class EpisodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = ReachPoseEnv(success_hold=RECORD_HOLD)
        cls.episode, cls.info = record(cls.env, 7, 0.0, np.random.default_rng(0))

    def test_recorded_at_100_hz_and_successful(self):
        self.assertTrue(self.info["success"])
        self.assertAlmostEqual(self.episode.rate_hz, 100.0, delta=0.5)
        self.assertEqual(self.episode.q.shape[1], 6)

    def test_save_and_load_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = episodes.save(self.episode, Path(tmp) / "e.json")
            back = episodes.load(path)
        np.testing.assert_allclose(back.q, self.episode.q, atol=1e-6)
        np.testing.assert_allclose(back.commands, self.episode.commands, atol=1e-6)
        self.assertEqual(back.meta["seed"], 7)

    def test_frames_trim_resample_and_next_state_action(self):
        frames = episodes.to_frames(self.episode, fps=20.0, keep_tail=0.5)
        np.testing.assert_allclose(np.diff(frames["t"]), 0.05, atol=1e-9)
        np.testing.assert_allclose(frames["action"][:-1], frames["state"][1:], atol=1e-9)
        # The kept tail: the last frames stand still at the goal.
        still = np.max(np.abs(np.diff(frames["state"][-10:], axis=0)))
        self.assertLess(still, episodes.STILL_RAD)

    def test_replaying_the_actions_solves_the_task(self):
        for action in ("next_state", "command"):
            frames = episodes.to_frames(self.episode, action=action)
            self.env.reset(seed=7)
            for a in list(frames["action"]) + [frames["action"][-1]] * 40:
                _, _, terminated, truncated, info = self.env.step(a)
                if terminated or truncated:
                    break
            self.assertTrue(info["success"], action)

    def test_teach_recordings_have_no_commands(self):
        arm_like = episodes.Episode("teach", self.episode.joints, self.episode.t, self.episode.q)
        episodes.to_frames(arm_like)
        with self.assertRaises(ValueError):
            episodes.to_frames(arm_like, action="command")


@unittest.skipUnless(HAVE_LEROBOT, "LeRobot not installed (uv sync --extra learn)")
class ConvertTest(unittest.TestCase):
    def test_convert_three_episodes(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = ReachPoseEnv(success_hold=RECORD_HOLD)
            for seed in range(3):
                episode, _ = record(env, seed, 0.0, np.random.default_rng(seed))
                episodes.save(episode, Path(tmp) / f"{episode.name}.json")
            name = "test_convert_tmp"
            out = subprocess.run([sys.executable, str(SIM_DIR / "scripts" / "convert_to_lerobot.py"), tmp,
                                  "--name", name, "--overwrite"], capture_output=True, text=True)
            self.assertEqual(out.returncode, 0, out.stderr)
            self.assertIn("3 episodes", out.stdout)
            import shutil
            shutil.rmtree(SIM_DIR / "out" / "datasets" / name, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
