"""Offline tests for the console's live 3D arm view."""

import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from kitchen_qt.config import DEFAULT_DATA_DIR, find_urdf  # noqa: E402
from kitchen_qt.ui.widgets.arm_view import MAX_TRIANGLES, ArmModel, ArmView, read_stl, thin  # noqa: E402

URDF = Path(find_urdf(None, DEFAULT_DATA_DIR))
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]


class ArmModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ArmModel(URDF)

    def test_loads_every_link_within_the_triangle_budget(self):
        self.assertEqual(self.model.missing, [])
        self.assertEqual({m.name for m in self.model.meshes},
                         {"base_link", "link1", "link2", "link3", "link4", "link5"})
        self.assertLess(self.model.triangle_count, MAX_TRIANGLES * 1.3)

    def test_forward_kinematics_follows_the_urdf(self):
        zero = self.model.poses({})
        np.testing.assert_allclose(zero["link2"][1], [0, 0, 0.065], atol=1e-9)
        np.testing.assert_allclose(zero["link3"][1], [-0.21751, 0, 0.065 + 0.10143], atol=1e-9)
        # J1 turns everything above it about -z
        turned = self.model.poses({"joint1": math.pi / 2})
        r1 = turned["link1"][0]
        np.testing.assert_allclose(r1 @ [1, 0, 0], [0, -1, 0], atol=1e-9)
        np.testing.assert_allclose(turned["link3"][1], [0, 0.21751, 0.065 + 0.10143], atol=1e-9)

    def test_thin_reduces_and_keeps_extent(self):
        tris = read_stl(Path(URDF).parents[1] / "mujoco" / "meshes" / "link3.STL")
        small = thin(tris, 800)
        self.assertLessEqual(len(small), 800)
        self.assertGreater(len(small), 100)
        span = tris.reshape(-1, 3).max(axis=0) - tris.reshape(-1, 3).min(axis=0)
        small_span = small.reshape(-1, 3).max(axis=0) - small.reshape(-1, 3).min(axis=0)
        np.testing.assert_allclose(small_span, span, rtol=0.1)


class ArmViewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_redraws_only_when_something_moved(self):
        view = ArmView(URDF, JOINTS)
        view.resize(400, 360)
        view.set_positions(dict(zip(JOINTS, (0.0, 0.471, 0.6, 0.0, 0.0))))
        self.assertTrue(view._dirty)
        image = view.grab()
        self.assertFalse(image.isNull())
        self.assertFalse(view._dirty)
        view.set_positions(dict(zip(JOINTS, (0.0, 0.471 + math.radians(0.05), 0.6, 0.0, 0.0))))
        self.assertFalse(view._dirty)          # below 0.1 degree
        view.set_positions({"joint2": 0.6})
        self.assertTrue(view._dirty)
        self.assertAlmostEqual(view.q["joint2"], 0.6)
        view.set_status("Feedback OK")
        view.grab()
        self.assertLess(view.last_frame_ms, 500)
        view.deleteLater()

    def test_missing_urdf_shows_a_message_instead_of_failing(self):
        with tempfile.TemporaryDirectory() as tmp:
            view = ArmView(Path(tmp) / "none.urdf", JOINTS)
            self.assertIsNone(view.model)
            self.assertIn("unavailable", view.message)
            self.assertFalse(view.grab().isNull())
            view.deleteLater()
        view = ArmView(None, JOINTS)
        self.assertIsNone(view.model)
        view.deleteLater()

    def test_projection_puts_the_arm_upright(self):
        view = ArmView(URDF, JOINTS)
        view.set_positions(dict(zip(JOINTS, (0.0, 0.471, 0.6, 0.0, 0.0))))
        tris, depth, colour = view.frame_triangles()
        self.assertEqual(len(tris), len(depth))
        self.assertTrue(np.all(np.diff(depth) >= 0))     # far to near
        self.assertGreater(float(tris[:, :, 1].max()), 0.1)   # screen y up: the arm rises above the base
        self.assertTrue(np.all((colour >= 0) & (colour <= 255)))
        view.deleteLater()

    def test_tool_readout_and_motion(self):
        view = ArmView(URDF, JOINTS, tip_link="link5")
        view.resize(400, 360)
        self.assertEqual(view.tip, "link5")
        q = [0.0, 0.471, 0.6, 0.0, 0.0]
        view.set_positions(dict(zip(JOINTS, q)), now=0.0)
        self.assertEqual(len(view.readout_lines()), 2)              # at rest: position and rpy only
        for k in range(1, 6):                                       # joint1 turns at 0.5 rad/s
            q[0] = 0.025 * k
            view.set_positions(dict(zip(JOINTS, q)), now=0.05 * k)
        v, w = view.motion()
        self.assertGreater(np.linalg.norm(v), 0.006)
        self.assertAlmostEqual(w[2], -0.5, delta=0.1)               # J1 turns about -z
        self.assertIn("turning", view.readout_lines()[-1])
        view._last_motion_at = time.monotonic()
        self.assertFalse(view.grab().isNull())
        view._last_motion_at = time.monotonic() - 1.0
        view._tick()                                                # no new angles: arrows go
        self.assertFalse(view.motion()[0].any() or view.motion()[1].any())
        view.deleteLater()

    def test_six_axis_gripper_slides_and_mimics(self):
        urdf = Path(__file__).resolve().parents[2] / "remibot_description" / "urdf" / "remibot6.urdf"
        view = ArmView(urdf, JOINTS + ["joint6"], tip_link="tcp")
        self.assertIn("finger_left", view.q)
        self.assertNotIn("finger_right", view.q)                     # follows finger_left
        closed = view.model.poses({"finger_left": -0.0259})
        opened = view.model.poses({"finger_left": 0.0141})
        left = opened["finger_left"][1] - closed["finger_left"][1]
        right = opened["finger_right"][1] - closed["finger_right"][1]
        self.assertAlmostEqual(float(np.linalg.norm(left)), 0.04, places=6)   # the full stroke
        np.testing.assert_allclose(right, -left, atol=1e-9)                     # mirrored by the mimic
        view.set_positions({"finger_left": 0.0141}, now=0.0)
        self.assertIn("gripper 100 % open", view.readout_lines()[1])
        view.deleteLater()

    def test_operation_badge(self):
        from types import SimpleNamespace

        view = ArmView(URDF, JOINTS)
        view.set_operation(SimpleNamespace(mode="MANUAL", manual_jog="TOOL", off_pose=False, layer3_state="IDLE"))
        self.assertEqual([b[0] for b in view.badges], ["MANUAL · TOOL JOG"])
        view.set_operation(SimpleNamespace(mode="AUTO", manual_jog="TOOL", off_pose=True, layer3_state="PREP_POSE"))
        self.assertEqual([b[0] for b in view.badges], ["AUTO", "jogged off PREP_POSE"])
        self.assertFalse(view.grab().isNull())
        view.deleteLater()

    def test_unknown_tip_falls_back_to_the_last_arm_link(self):
        view = ArmView(URDF, JOINTS, tip_link="tcp_missing")
        self.assertEqual(view.tip, "link5")
        view.deleteLater()


if __name__ == "__main__":
    unittest.main()
