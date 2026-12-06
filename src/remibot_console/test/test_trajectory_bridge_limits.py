import ast
import importlib.util
import math
import sys
from pathlib import Path
import unittest


SCRIPT_PATH = Path(__file__).resolve().parents[3] / "scripts" / "trajectory_bridge.py"


def load_limit_helpers():
    tree = ast.parse(SCRIPT_PATH.read_text(encoding="utf-8"))
    selected = []
    wanted_assignments = {"JOINT_LIMITS", "JOINT_LIMIT_TOLERANCE"}
    wanted_functions = {"position_within_limit", "clamp_position_to_limit"}
    for node in tree.body:
        if isinstance(node, ast.Assign):
            names = {target.id for target in node.targets if isinstance(target, ast.Name)}
            if names & wanted_assignments:
                selected.append(node)
        elif isinstance(node, ast.FunctionDef) and node.name in wanted_functions:
            selected.append(node)
    sys.path.insert(0, str(SCRIPT_PATH.parent))
    import arm_config

    namespace = {"math": math, "arm_config": arm_config}
    exec(
        compile(ast.Module(body=selected, type_ignores=[]), str(SCRIPT_PATH), "exec"),
        namespace,
    )
    return namespace


class TrajectoryLimitToleranceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        helpers = load_limit_helpers()
        cls.within_limit = staticmethod(helpers["position_within_limit"])
        cls.clamp = staticmethod(helpers["clamp_position_to_limit"])

    def test_physical_zero_offset_at_zero_limit_is_accepted_and_clamped(self):
        position = -1e-4
        self.assertTrue(self.within_limit("joint3", position))
        self.assertEqual(self.clamp("joint3", position), 0.0)

    def test_observed_joint3_zero_offset_is_accepted_and_clamped(self):
        observed_offsets = (-1.06527295429e-5, -0.00104396755341)
        for position in observed_offsets:
            with self.subTest(position=position):
                self.assertTrue(self.within_limit("joint3", position))
                self.assertEqual(self.clamp("joint3", position), 0.0)

    def test_exact_negative_zero_is_accepted_and_normalized(self):
        self.assertTrue(self.within_limit("joint3", -0.0))
        normalized = self.clamp("joint3", -0.0)
        self.assertEqual(normalized, 0.0)
        self.assertEqual(math.copysign(1.0, normalized), 1.0)

    def test_real_limit_violation_is_still_rejected(self):
        self.assertFalse(self.within_limit("joint3", -0.1))
        self.assertFalse(self.within_limit("joint3", 2.282))

    def test_mid_range_joint3_target_is_valid(self):
        self.assertTrue(self.within_limit("joint3", 0.785))


class TrajectoryCancellationTest(unittest.TestCase):
    def test_execute_loop_honors_goal_cancel_request(self):
        spec = importlib.util.spec_from_file_location("trajectory_bridge", SCRIPT_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)

        class Logger:
            def info(self, _message):
                pass

        class FakeBridge:
            def get_logger(self):
                return Logger()

        class Trajectory:
            joint_names = ["joint1"]
            points = [object()]

        class Request:
            trajectory = Trajectory()

        class GoalHandle:
            request = Request()
            is_cancel_requested = True

            def __init__(self):
                self.was_canceled = False

            def canceled(self):
                self.was_canceled = True

        goal = GoalHandle()
        module.TrajectoryBridge._execute_cb(FakeBridge(), goal)
        self.assertTrue(goal.was_canceled)

    def test_main_uses_multithreaded_executor_for_cancel_callbacks(self):
        source = SCRIPT_PATH.read_text(encoding="utf-8")
        self.assertIn("MultiThreadedExecutor(num_threads=2)", source)


if __name__ == "__main__":
    unittest.main()
