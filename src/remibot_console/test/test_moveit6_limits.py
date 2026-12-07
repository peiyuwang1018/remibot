"""The six-axis MoveIt config gives every joint explicit velocity and acceleration limits."""

import unittest
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[2] / "remibot6_moveit_config" / "config" / "joint_limits.yaml"


class MoveIt6LimitsTest(unittest.TestCase):
    def test_every_joint_is_limited(self):
        limits = yaml.safe_load(CONFIG.read_text())["joint_limits"]
        for joint in [f"joint{i}" for i in range(1, 7)] + ["finger_left", "finger_right"]:
            with self.subTest(joint=joint):
                entry = limits[joint]
                self.assertTrue(entry["has_velocity_limits"] and entry["has_acceleration_limits"])
                self.assertGreater(entry["max_velocity"], 0.0)
                self.assertGreater(entry["max_acceleration"], 0.0)
        # The heavy joints at the console's 0.5 scaling move as fast as the five-axis arm does.
        self.assertAlmostEqual(0.5 * limits["joint2"]["max_velocity"], 0.5)


if __name__ == "__main__":
    unittest.main()
