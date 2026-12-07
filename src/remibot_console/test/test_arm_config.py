"""One joint table per arm (scripts/arm_config.py) and the six-axis files that must agree with it."""

import math
import os
import subprocess
import sys
import textwrap
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts"))

import arm_config  # noqa: E402

LEGACY_FIVE_AXIS_LIMITS = {
    "joint1": (-math.pi, math.pi),
    "joint2": (0.0, 2.618),
    "joint3": (0.0, 2.182),
    "joint4": (-1.833, 1.222),
    "joint5": (-2 * math.pi, 2 * math.pi),
}


def urdf_joints(path: Path) -> dict:
    out = {}
    for joint in ET.parse(str(path)).getroot().findall("joint"):
        limit = joint.find("limit")
        if joint.get("type") == "revolute":
            out[joint.get("name")] = (float(limit.get("lower")), float(limit.get("upper")))
    return out


class SelectionTest(unittest.TestCase):
    def test_default_is_the_five_axis_arm(self):
        self.assertEqual(arm_config.arm_name({}), "5dof")
        self.assertEqual(arm_config.config_path({}).name, "motor_config.yaml")

    def test_six_axis_and_override(self):
        self.assertEqual(arm_config.config_path({"REMIBOT_ARM": "6DOF"}).name, "motor_config_6dof.yaml")
        self.assertEqual(arm_config.config_path({"REMIBOT_ARM": "6dof", "REMIBOT_MOTOR_CONFIG": "/x/y.yaml"}),
                         Path("/x/y.yaml"))

    def test_unknown_arm_is_rejected(self):
        with self.assertRaises(arm_config.ArmConfigError):
            arm_config.arm_name({"REMIBOT_ARM": "7dof"})

    def test_bad_files_are_rejected(self):
        import tempfile

        cases = {
            "order": "motors:\n  joint2: {id: 1}\n",
            "duplicate id": "motors:\n  joint1: {id: 1}\n  joint2: {id: 1}\n",
            "limits": "motors:\n  joint1: {id: 1, limits: [1.0, -1.0]}\n",
            "direction": "motors:\n  joint1: {id: 1, direction: 2}\n",
        }
        for name, text in cases.items():
            with self.subTest(name), tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "m.yaml"
                path.write_text(text, encoding="utf-8")
                with self.assertRaises(arm_config.ArmConfigError):
                    arm_config.load(path)


class FiveAxisTest(unittest.TestCase):
    def setUp(self):
        self.arm = arm_config.load(environ={})

    def test_matches_the_tables_the_scripts_used_to_keep(self):
        self.assertEqual(self.arm.joints, tuple(LEGACY_FIVE_AXIS_LIMITS))
        for joint, (lo, hi) in LEGACY_FIVE_AXIS_LIMITS.items():
            self.assertAlmostEqual(self.arm.limits[joint][0], lo, places=12)
            self.assertAlmostEqual(self.arm.limits[joint][1], hi, places=12)
        self.assertEqual(self.arm.ids, (11, 12, 13, 14, 15))
        self.assertEqual(self.arm.motor("joint4").gear_ratio, 1.5)
        self.assertEqual(self.arm.motor("joint4").direction, -1)

    def test_limits_stay_within_a_milliradian_of_the_urdf(self):
        for joint, (lo, hi) in urdf_joints(self.arm.urdf).items():
            self.assertAlmostEqual(self.arm.limits[joint][0], lo, delta=1e-3)
            self.assertAlmostEqual(self.arm.limits[joint][1], hi, delta=1e-3)

    def test_poses(self):
        poses = self.arm.poses()
        self.assertEqual(poses["prep"], (0.0, 0.471, 0.436, 0.035, 0.0))


class SixAxisTest(unittest.TestCase):
    def setUp(self):
        self.five = arm_config.load(environ={})
        self.arm = arm_config.load(environ={"REMIBOT_ARM": "6dof"})

    def test_first_four_joints_are_unchanged(self):
        self.assertEqual(self.arm.motors[:4], self.five.motors[:4])

    def test_tool_roll_moves_to_joint6(self):
        old, new = self.five.motor("joint5"), self.arm.motor("joint6")
        self.assertEqual((new.gear_ratio, new.direction), (old.gear_ratio, old.direction))
        self.assertEqual(len(set(self.arm.ids)), 6)

    def test_measured_wrist_limits(self):
        # 7 Dec 2026: J5 +-52.5 deg (mechanical stops), J6 +-180 deg for now
        lo5, hi5 = self.arm.limits["joint5"]
        self.assertAlmostEqual(hi5, math.radians(52.5), places=3)
        self.assertAlmostEqual(lo5, -math.radians(52.5), places=3)
        self.assertAlmostEqual(self.arm.limits["joint6"][1], math.pi, places=6)

    def test_urdf_has_the_same_joints_and_limits(self):
        joints = urdf_joints(self.arm.urdf)
        self.assertEqual(tuple(joints), self.arm.joints)
        for joint, (lo, hi) in joints.items():
            self.assertAlmostEqual(self.arm.limits[joint][0], lo, delta=1e-3)
            self.assertAlmostEqual(self.arm.limits[joint][1], hi, delta=1e-3)
        root = ET.parse(str(self.arm.urdf)).getroot()
        self.assertIn(self.arm.tip_link, {link.get("name") for link in root.findall("link")})
        for mesh in root.iter("mesh"):
            name = mesh.get("filename").replace("package://remibot_description/", "")
            self.assertTrue((REPO / "src" / "remibot_description" / name).exists(), name)

    def test_poses_have_six_values_inside_the_limits(self):
        for name, pose in self.arm.poses().items():
            self.assertEqual(len(pose), 6, name)
            for value, (lo, hi) in zip(pose, self.arm.limit_list):
                self.assertTrue(lo <= value <= hi, name)

    def test_moveit_package_lists_the_same_joints(self):
        config = REPO / "src" / self.arm.moveit_package / "config"
        controllers = yaml.safe_load((config / "moveit_controllers.yaml").read_text(encoding="utf-8"))
        arm_controller = controllers["moveit_simple_controller_manager"]["arm_controller"]
        self.assertEqual(tuple(arm_controller["joints"]), self.arm.joints)
        ros2 = yaml.safe_load((config / "ros2_controllers.yaml").read_text(encoding="utf-8"))
        self.assertEqual(tuple(ros2["arm_controller"]["ros__parameters"]["joints"]), self.arm.joints)
        srdf = ET.parse(str(config / "remibot6.srdf")).getroot()
        chain = srdf.find("group[@name='arm']/chain")
        self.assertEqual(chain.get("tip_link"), self.arm.tip_link)
        links = {link.get("name") for link in ET.parse(str(self.arm.urdf)).getroot().findall("link")}
        for pair in srdf.findall("disable_collisions"):
            self.assertIn(pair.get("link1"), links)
            self.assertIn(pair.get("link2"), links)

    def test_gravity_model_reads_the_six_axis_urdf(self):
        import gravity_model as gm

        model = gm.GravityModel.from_urdf(self.arm.urdf)
        self.assertEqual(tuple(model.joint_names), self.arm.joints)
        self.assertAlmostEqual(model.total_mass(), 2.511, places=2)
        torque = model.holding_torque(dict(zip(self.arm.joints, self.arm.poses()["prep"])))
        self.assertGreater(torque["joint3"], 1.0)


class SixAxisProcessTest(unittest.TestCase):
    """Modules read the arm once at import, so the six-axis checks run in a child process."""

    def run_six_axis(self, code: str) -> str:
        env = dict(os.environ, REMIBOT_ARM="6dof", QT_QPA_PLATFORM="offscreen")
        env.pop("REMIBOT_MOTOR_CONFIG", None)
        env["PYTHONPATH"] = os.pathsep.join(
            [str(REPO / "scripts"), str(REPO / "src" / "remibot_console"), env.get("PYTHONPATH", "")])
        result = subprocess.run([sys.executable, "-c", textwrap.dedent(code)], env=env,
                                capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stderr)
        return result.stdout.strip()

    def test_scripts_follow_the_six_axis_arm(self):
        out = self.run_six_axis("""
            import gravity_hold_test as gh, impedance_test as it
            cfg = it.load_config()
            poses, joint1, delta = gh.load_poses()
            print(gh.N, len(gh.PREP), len(cfg["drag"]["K"]), len(it.firmware_limits()), len(next(iter(poses.values()))))
        """)
        self.assertEqual(out, "6 6 6 6 6")

    def test_console_and_state_manager_follow_the_six_axis_arm(self):
        out = self.run_six_axis("""
            from kitchen_qt.config import JOINTS, JOINT_LIMITS_RAD
            from remibot_console import teach_recording as tr
            from remibot_console.system_state_manager import JOINT_NAMES, MANUAL_JOG_SPEED, ManualJog
            jog = ManualJog()
            buttons = [0] * 13
            buttons[12] = 1                                   # right back paddle: joint5 +
            first = jog.step([0.0] * 8, [0.0] * 6, 0.0, None, buttons)
            second = jog.step([0.0] * 8, [0.0] * 6, 0.05, None, buttons)
            moved = [i for i, v in enumerate(second) if abs(v) > 1e-9]
            print(len(JOINTS), len(JOINT_LIMITS_RAD), len(tr.JOINTS), len(tr.REPLAY_MAX_SPEED), len(JOINT_NAMES), len(MANUAL_JOG_SPEED), moved)
        """)
        self.assertEqual(out, "6 6 6 6 6 6 [4]")


if __name__ == "__main__":
    unittest.main()
