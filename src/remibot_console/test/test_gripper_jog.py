import unittest
from pathlib import Path

from kitchen_qt.joy_mapping import AXIS_L2, AXIS_R2
from remibot_console.gripper_jog import GRIPPER_SPEED, GripperJog, joint_limits

URDF = Path(__file__).resolve().parents[2] / "remibot_description" / "urdf" / "remibot6.urdf"
LOWER, UPPER = -0.0259, 0.0141


def axes(l2=1.0, r2=1.0):
    values = [0.0] * 8
    values[AXIS_L2] = l2
    values[AXIS_R2] = r2
    return values


def hold(jog, pressed, seconds, start=0.0, measured=None):
    jog.step(axes(), start)                       # triggers seen at rest first
    t = start
    target = None
    while t < start + seconds - 1e-9:
        t += 0.02
        target = jog.step(pressed, t, measured)
    return target


class GripperJogTest(unittest.TestCase):
    def test_limits_from_the_six_axis_urdf(self):
        self.assertEqual(joint_limits(URDF), (LOWER, UPPER))
        self.assertIsNone(joint_limits(URDF, "no_such_joint"))

    def test_r2_closes_and_l2_opens(self):
        jog = GripperJog(LOWER, UPPER)
        closed = hold(jog, axes(r2=-1.0), 1.0, measured=UPPER)
        self.assertAlmostEqual(closed, UPPER - GRIPPER_SPEED * 1.0, places=3)
        jog.step(axes(), 2.0)
        opened = hold(jog, axes(l2=-1.0), 0.5, start=2.0)
        self.assertAlmostEqual(opened, closed + GRIPPER_SPEED * 0.5, places=3)

    def test_target_stays_inside_the_limits(self):
        jog = GripperJog(LOWER, UPPER)
        self.assertAlmostEqual(hold(jog, axes(r2=-1.0), 5.0), LOWER)
        self.assertAlmostEqual(hold(jog, axes(l2=-1.0), 5.0, start=10.0), UPPER)

    def test_untouched_triggers_do_nothing(self):
        jog = GripperJog(LOWER, UPPER)
        self.assertIsNone(jog.step(axes(0.0, 0.0), 0.0))     # joy_node's 0.0 before first touch
        self.assertIsNone(jog.step(axes(), 0.1))

    def test_trigger_buttons_count_as_fully_pressed(self):
        from kitchen_qt.joy_mapping import BTN_R2

        jog = GripperJog(LOWER, UPPER)
        buttons = [0] * 13
        buttons[BTN_R2] = 1
        jog.step(axes(0.0, 0.0), 0.0, UPPER, buttons)   # axes never seen at rest: the button still counts
        target = jog.step(axes(0.0, 0.0), 0.5, None, buttons)
        self.assertAlmostEqual(target, UPPER - GRIPPER_SPEED * 0.1, places=4)   # dt clamped to 0.1 s

    def test_a_press_starts_from_the_measured_opening(self):
        jog = GripperJog(LOWER, UPPER)
        hold(jog, axes(r2=-1.0), 0.5, measured=UPPER)
        jog.step(axes(), 1.0)
        self.assertAlmostEqual(jog.step(axes(r2=-1.0), 1.02, measured=0.0), 0.0)
        self.assertAlmostEqual(jog.opening(LOWER), 0.0)
        self.assertAlmostEqual(jog.opening(UPPER), 1.0)


if __name__ == "__main__":
    unittest.main()
