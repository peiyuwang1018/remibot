"""Tool jog: kinematics against finite differences, and each stick axis moves the tool alone."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO / "src" / "remibot_console"))

import arm_config  # noqa: E402
from remibot_console.cartesian_jog import CartesianJog  # noqa: E402
from remibot_console.kinematics import Chain, rotation_log  # noqa: E402
from kitchen_qt.joy_mapping import (  # noqa: E402
    AXIS_DPAD_H, AXIS_DPAD_V, AXIS_L2, AXIS_LEFT_LR, AXIS_LEFT_UD, AXIS_R2, AXIS_RIGHT_LR, AXIS_RIGHT_UD,
)

DT = 0.05


def load(arm):
    a = arm_config.load(environ={"REMIBOT_ARM": arm})
    return a, Chain.from_urdf(a.urdf, a.joints, a.tip_link)


def rest():
    axes = [0.0] * 8
    axes[AXIS_L2] = axes[AXIS_R2] = 1.0
    return axes


def work_pose(arm):
    q = np.array(arm.poses()["prep"])
    q[1] += 0.3
    q[2] += 0.5
    return q


def drive(jog, q, axes, buttons=(), seconds=2.0, follow=True):
    """Ideal arm: the measured joints reach every target."""
    t = 0.0
    jog.step(rest(), q, t)
    target = q
    for _ in range(int(seconds / DT)):
        t += DT
        target = np.array(jog.step(axes, q if not follow else target, t, None, buttons))
        if follow:
            q = target
    return target


class KinematicsTest(unittest.TestCase):
    def test_jacobian_matches_finite_differences(self):
        for name in ("5dof", "6dof"):
            arm, chain = load(name)
            q = work_pose(arm)
            jac, p, r = chain.jacobian(q)
            for k in range(chain.size):
                dq = q.copy()
                dq[k] += 1e-6
                p2, r2 = chain.forward(dq)
                np.testing.assert_allclose(jac[:3, k], (p2 - p) / 1e-6, atol=1e-5)
                np.testing.assert_allclose(jac[3:, k], rotation_log(r2 @ r.T) / 1e-6, atol=1e-5)

    def test_five_axis_prep_matches_the_old_joystick_table(self):
        arm, chain = load("5dof")
        p, _ = chain.forward(arm.poses()["prep"])
        # joy_arm_control.py TARGET_EE_POSITIONS["safe"], measured with tf2_echo base_link link5
        np.testing.assert_allclose(p, [0.060, 0.0, 0.205], atol=0.003)

    def test_rotation_log_round_trip(self):
        from remibot_console.kinematics import axis_angle

        for angle in (0.0, 0.3, 2.0, math.pi - 1e-4):
            axis = np.array([0.3, -0.5, 0.8]) / np.linalg.norm([0.3, -0.5, 0.8])
            np.testing.assert_allclose(rotation_log(axis_angle(axis, angle)), axis * angle, atol=1e-5)


class SixAxisJogTest(unittest.TestCase):
    def setUp(self):
        self.arm, self.chain = load("6dof")
        self.speed = (0.3,) * 5 + (0.6,)

    def jog(self):
        return CartesianJog(self.chain, self.arm.limit_list, self.speed, 0.15)

    def moved(self, axes, buttons=()):
        q0 = work_pose(self.arm)
        q1 = drive(self.jog(), q0, axes, buttons)
        p0, r0 = self.chain.forward(q0)
        p1, r1 = self.chain.forward(q1)
        return (p1 - p0), r0.T @ rotation_log(r1 @ r0.T)

    def test_each_translation_moves_the_tool_along_its_axis_only(self):
        # left stick up: forward at 5 cm/s; D-pad left (+1) and up (+1): left and up at 3 cm/s
        for index, value, direction, least in ((AXIS_LEFT_UD, 1.0, 0, 0.08), (AXIS_DPAD_H, 1.0, 1, 0.05),
                                               (AXIS_DPAD_V, 1.0, 2, 0.05)):
            with self.subTest(index=index):
                axes = rest()
                axes[index] = value
                dp, drot = self.moved(axes)
                self.assertGreater(dp[direction], least)
                self.assertLess(np.abs(np.delete(dp, direction)).max(), 0.002)
                self.assertLess(np.abs(drot).max(), math.radians(0.5))

    def test_each_rotation_turns_about_the_tool_axis_only(self):
        # right stick up: pitch (tip up, negative about y); left stick left: yaw left (+z);
        # right stick right (-1): roll clockwise seen from behind (+x)
        cases = ((AXIS_RIGHT_UD, 1.0, 1, -1), (AXIS_LEFT_LR, 1.0, 2, +1), (AXIS_RIGHT_LR, -1.0, 0, +1))
        for index, value, axis, sign in cases:
            with self.subTest(axis=axis):
                axes = rest()
                axes[index] = value
                dp, drot = self.moved(axes)
                self.assertGreater(sign * drot[axis], math.radians(10))
                self.assertLess(np.abs(np.delete(drot, axis)).max(), math.radians(0.5))
                self.assertLess(np.abs(dp).max(), 0.002)

    def test_joint_speeds_and_limits_hold(self):
        axes = rest()
        axes[AXIS_LEFT_LR] = 1.0                      # yaw until the wrist reaches its limit
        jog = self.jog()
        q = work_pose(self.arm)
        t = 0.0
        jog.step(rest(), q, t)
        for _ in range(200):
            t += DT
            new = np.array(jog.step(axes, q, t))
            self.assertTrue(np.all(np.abs(new - q) <= np.array(self.speed) * DT + 1e-9))
            for value, (lo, hi) in zip(new, self.arm.limit_list):
                self.assertTrue(lo <= value <= hi)
            q = new
        self.assertIn("joint limit", jog.status)

    def test_target_waits_for_the_arm(self):
        axes = rest()
        axes[AXIS_LEFT_UD] = 1.0
        q = work_pose(self.arm)
        target = drive(self.jog(), q, axes, follow=False)   # the arm never moves
        self.assertLessEqual(np.abs(target - q).max(), 0.15 + 1e-9)

    def test_floor(self):
        jog = CartesianJog(self.chain, self.arm.limit_list, self.speed, 0.15, floor_z=0.15)
        axes = rest()
        axes[AXIS_DPAD_V] = -1.0                       # D-pad down
        q = drive(jog, work_pose(self.arm), axes, seconds=4.0)
        self.assertGreater(self.chain.forward(q)[0][2], 0.15 - 0.003)

    def test_centred_sticks_give_no_target(self):
        jog = self.jog()
        self.assertIsNone(jog.step(rest(), work_pose(self.arm), 0.0))


class FiveAxisJogTest(unittest.TestCase):
    def test_position_comes_first(self):
        arm, chain = load("5dof")
        jog = CartesianJog(chain, arm.limit_list, (0.3,) * 4 + (0.6,), 0.15)
        axes = rest()
        axes[AXIS_DPAD_H] = 1.0           # D-pad left, sideways: the five-axis arm has to turn the tool to get there
        q0 = work_pose(arm)
        q1 = drive(jog, q0, axes)
        dp = chain.forward(q1)[0] - chain.forward(q0)[0]
        self.assertGreater(dp[1], 0.03)
        self.assertLess(abs(dp[2]), 0.002)


if __name__ == "__main__":
    unittest.main()


class JogFrameSwitchTest(unittest.TestCase):
    """The PS button switches the MANUAL jog between joints and the tool (state manager)."""

    def make(self):
        from remibot_console import system_state_manager as ssm

        class Log:
            def __getattr__(self, name):
                return lambda *args, **kwargs: None

        node = ssm.SystemStateManager.__new__(ssm.SystemStateManager)
        node.get_logger = lambda: Log()
        node.machine = ssm.DemoStateMachine()
        node._manual_jog = ssm.ManualJog()
        arm, chain = load("5dof")
        node._cartesian_jog = CartesianJog(chain, arm.limit_list, (0.3,) * 4 + (0.6,), 0.15)
        node._gripper_jog = None
        node._jog_frame = "JOINT"
        node.published = 0

        def publish():
            node.published += 1

        node._publish_state = publish
        return node

    def test_switch_only_in_manual(self):
        node = self.make()
        node._toggle_jog_frame()
        self.assertEqual(node._jog_frame, "JOINT")      # AUTO: ignored
        node.machine.mode = "MANUAL"
        node._toggle_jog_frame()
        self.assertEqual(node._jog_frame, "TOOL")
        node._toggle_jog_frame()
        self.assertEqual(node._jog_frame, "JOINT")
        self.assertEqual(node.published, 2)

    def test_mock_profile_jogs_without_drive_feedback(self):
        from remibot_console import system_state_manager as ssm

        node = self.make()
        node.machine.mode = "MANUAL"
        node.machine.layer2_state = "READY"
        node.machine.layer3_state = "IDLE"
        node._active_move_goal = None
        node._active_stir_goal = None
        node._drive_monitor = ssm.DriveFeedbackMonitor((11, 12), now=-100.0)   # never heard
        node._simulated_drives = False
        self.assertFalse(node._manual_jog_allowed())     # real drives silent: no jog
        node._simulated_drives = True
        self.assertTrue(node._manual_jog_allowed())      # mock: fake hardware, jog allowed

    def test_no_tool_jog_without_a_model(self):
        node = self.make()
        node._cartesian_jog = None
        node.machine.mode = "MANUAL"
        node._toggle_jog_frame()
        self.assertEqual(node._jog_frame, "JOINT")
