from pathlib import Path
import tempfile
import time
import unittest

from sensor_msgs.msg import JointState

from remibot_console.system_state_manager import (
    DRIVE_FEEDBACK_TIMEOUT_SEC,
    MANUAL_JOG_MAX_LEAD,
    MANUAL_JOG_SPEED,
    DriveFeedbackMonitor,
    ManualJog,
    LAYER2_STABLE_STATES,
    LAYER2_TRANSITIONAL_STATES,
    DemoStateMachine,
    JoystickEdgeMapper,
    JoystickHeartbeat,
    PoseConfigurationError,
    STIR_INTER_ROTATION_SETTLE_SEC,
    STIR_START_MOVE_TIMEOUT_SEC,
    SystemStateManager,
    TransitionReplayCache,
    TransitionDebouncer,
    TransitionResult,
    cartesian_attempt_can_retry,
    joint_state_is_complete_and_fresh,
    joint_state_is_newer_complete_and_fresh,
    inter_rotation_feedback_ready,
    load_pose_configuration,
    ordered_joint_positions,
    ordered_planning_joint_state,
)


POSES_FILE = (
    Path(__file__).resolve().parents[2]
    / "remibot_bringup"
    / "config"
    / "poses.yaml"
)


class DemoStateMachineTest(unittest.TestCase):
    def setUp(self):
        self.machine = DemoStateMachine()

    def reach_stowed(self):
        self.assertTrue(self.machine.on_motors_ready(True).accepted)
        self.assertEqual(self.machine.layer2_state, "WAITING_MANUAL_INIT")
        result = self.machine.request_transition("CALIBRATING")
        self.assertEqual([effect.name for effect in result.effects], ["START_CALIBRATION"])
        result = self.machine.on_calibration_complete(True)
        self.assertTrue(result.accepted)
        self.assertEqual(result.effects, ())
        self.assertEqual(self.machine.layer2_state, "STOWED")
        self.assertIsNone(self.machine.layer3_state)

    def reach_ready(self):
        self.reach_stowed()
        result = self.machine.request_transition("READY")
        self.assertTrue(result.accepted)
        self.assertEqual(result.effects, ())
        self.assertEqual(self.machine.layer2_state, "READY")
        self.assertEqual(self.machine.layer3_state, "IDLE")

    def reach_stirring(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("STIRRING")
        self.assertEqual(self.machine.layer3_state, "STIRRING")

    def test_jogged_off_a_pose_can_go_back_to_it(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.assertFalse(self.machine.request_transition("PREP_POSE").accepted)   # already there
        self.machine.toggle_mode()
        self.assertTrue(self.machine.on_manual_jog())
        self.assertFalse(self.machine.on_manual_jog())                            # reported once
        self.assertTrue(self.machine.snapshot()["off_pose"])
        self.machine.toggle_mode()                                                 # back to AUTO
        self.assertFalse(self.machine.request_transition("REPLAYING").accepted)
        result = self.machine.request_transition("PREP_POSE")
        self.assertTrue(result.accepted)
        self.assertEqual(result.effects[0].data["pose"], "prep")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "PREP_POSE")
        self.assertFalse(self.machine.off_pose)

    def test_jogged_off_over_pot_must_return_before_stirring(self):
        self.reach_ready()
        for target in ("PREP_POSE", "OVER_POT"):
            self.machine.request_transition(target)
            self.machine.on_arm_motion_complete(True)
        self.machine.on_manual_jog()
        self.assertFalse(self.machine.request_transition("STIRRING").accepted)
        result = self.machine.request_transition("OVER_POT")
        self.assertEqual(result.effects[0].data["pose"], "over_pot")
        self.machine.on_arm_motion_complete(True)
        self.assertTrue(self.machine.request_transition("STIRRING").accepted)

    def test_stow_clears_off_pose(self):
        self.reach_ready()
        self.machine.on_manual_jog()
        self.machine.request_transition("STOWED")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("READY")
        self.assertFalse(self.machine.off_pose)
        self.assertFalse(self.machine.request_transition("IDLE").accepted)

    def test_layer2_has_no_lift_states(self):
        for state in LAYER2_STABLE_STATES | LAYER2_TRANSITIONAL_STATES:
            self.assertNotIn("LIFT", state)
        self.assertEqual(LAYER2_STABLE_STATES, {"WAITING_MANUAL_INIT", "STOWED", "READY", "TEACHING"})
        self.assertEqual(
            LAYER2_TRANSITIONAL_STATES,
            {"CALIBRATING", "MOVING_TO_HOME", "TEACH_ENTERING", "TEACH_EXITING"},
        )

    def test_calibration_failure_latches_estop(self):
        self.machine.on_motors_ready(True)
        self.machine.request_transition("CALIBRATING")
        result = self.machine.on_calibration_complete(False)
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertEqual(result.effects[0].name, "STOP_ALL")

    def test_ready_cannot_be_skipped_from_waiting_or_calibrating(self):
        self.machine.on_motors_ready(True)
        self.assertFalse(self.machine.request_transition("READY").accepted)
        self.machine.request_transition("CALIBRATING")
        self.assertFalse(self.machine.request_transition("READY").accepted)
        self.assertFalse(self.machine.request_transition("STOWED").accepted)

    def test_stow_moves_home_before_disabling_layer3(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        result = self.machine.request_transition("STOWED")
        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.assertEqual(self.machine.next_action, "TO_STOWED")
        self.assertEqual(result.effects[0].name, "MOVE_JOINT_POSE")
        self.assertEqual(result.effects[0].data["pose"], "home")
        self.assertIsNone(self.machine.layer3_state)
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "STOWED")
        self.assertEqual(self.machine.next_action, "")

    def test_stow_motion_failure_latches_estop(self):
        self.reach_ready()
        self.machine.request_transition("STOWED")
        self.machine.on_arm_motion_complete(False)
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertIn("stow", self.machine.estop_reason)

    def test_stow_rejected_while_layer3_pose_moves(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        result = self.machine.request_transition("STOWED")
        self.assertFalse(result.accepted)
        self.assertEqual(self.machine.layer2_state, "READY")

    def test_removed_lift_targets_are_rejected(self):
        self.reach_stowed()
        for target in ("MOVING_TO_SAFE_LIFTING", "LIFTING_UP", "HOMING_LIFT", "LIFT_UNKNOWN"):
            with self.subTest(target=target):
                self.assertFalse(self.machine.request_transition(target).accepted)
                self.assertEqual(self.machine.layer2_state, "STOWED")

    def test_layer3_pose_round_trip_and_auto_guard(self):
        self.reach_ready()
        result = self.machine.request_transition("PREP_POSE")
        self.assertEqual(result.effects[0].data["pose"], "prep")
        self.assertEqual(self.machine.layer3_state, "IDLE")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "PREP_POSE")
        self.machine.toggle_mode()
        self.assertFalse(self.machine.request_transition("OVER_POT").accepted)
        self.machine.toggle_mode()
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "PREP_POSE")

    def test_stirring_checks_stop_only_between_atomic_rotations(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        result = self.machine.request_transition("STIRRING", stir_direction="CCW")
        self.assertEqual(result.effects[0].data["direction"], "CCW")
        result = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(self.machine.layer3_state, "STIRRING")
        self.assertEqual(result.effects[0].name, "START_STIR_ROTATION")
        stop = self.machine.request_transition("OVER_POT")
        self.assertTrue(stop.accepted)
        self.assertEqual(self.machine.layer3_state, "STIRRING")
        result = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.assertEqual(result.effects, ())

    def test_stop_during_inter_rotation_wait_skips_next_start_motion(self):
        self.reach_stirring()
        completed = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(completed.effects[0].name, "START_STIR_ROTATION")
        stop = self.machine.request_transition("OVER_POT")
        self.assertTrue(stop.accepted)

        boundary = self.machine.complete_stir_boundary_if_stop_requested()
        self.assertIsNotNone(boundary)
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.assertEqual(boundary.effects, ())

    def test_adapter_consumes_boundary_stop_before_any_ik_or_move_access(self):
        self.reach_stirring()
        self.machine.on_stir_rotation_complete(True)
        self.machine.request_transition("OVER_POT")

        class BoundaryAdapter:
            def __init__(adapter, machine):
                adapter.machine = machine
                adapter._inter_rotation_waiting = True
                adapter._stir_start_ready = True
                adapter.applied = []
                adapter.phase = "WAITING_FOR_ROTATION_SETTLE"

            def _clear_inter_rotation_wait(adapter):
                adapter._inter_rotation_waiting = False

            def _apply_result(adapter, result, *, internal=False):
                adapter.applied.append((result, internal))

            def _set_stir_phase(adapter, phase):
                adapter.phase = phase

        adapter = BoundaryAdapter(self.machine)
        handled = SystemStateManager._start_stir_rotation(adapter, "CW")
        self.assertTrue(handled)
        self.assertFalse(adapter._inter_rotation_waiting)
        self.assertFalse(adapter._stir_start_ready)
        self.assertEqual(adapter.phase, "")
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.assertEqual(adapter.applied[0][0].effects, ())

    def test_stow_during_stirring_waits_for_rotation_boundary(self):
        self.reach_stirring()
        queued = self.machine.request_transition("STOWED")
        self.assertTrue(queued.accepted)
        self.assertEqual(queued.effects, ())
        self.assertEqual(self.machine.layer3_state, "STIRRING")
        result = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.assertEqual(self.machine.next_action, "TO_STOWED")
        self.assertEqual(result.effects[0].data["pose"], "home")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "STOWED")

    def test_mode_toggle_matches_exact_stable_state_whitelist(self):
        machine = DemoStateMachine()
        machine._set_layer2("STOWED")
        self.assertTrue(machine.toggle_mode().accepted)

        for layer3 in ("IDLE", "PREP_POSE", "OVER_POT", "HOLDING_TOOL"):
            with self.subTest(layer3=layer3):
                machine = DemoStateMachine()
                machine._set_layer2("READY")
                machine.layer3_state = layer3
                self.assertTrue(machine.toggle_mode().accepted)

        self.machine._set_layer2("WAITING_MANUAL_INIT")
        self.assertFalse(self.machine.toggle_mode().accepted)
        self.assertEqual(self.machine.mode, "AUTO")

    def test_mode_toggle_rejects_transitional_states(self):
        for layer2 in ("MOVING_TO_HOME", "CALIBRATING"):
            with self.subTest(layer2=layer2):
                machine = DemoStateMachine()
                machine._set_layer2(layer2)
                result = machine.toggle_mode()
                self.assertFalse(result.accepted)
                self.assertIn("stable state", result.reason)
                self.assertEqual(machine.mode, "AUTO")

    def test_estop_before_calibration_resets_to_boot(self):
        self.assertTrue(self.machine.on_motors_ready(True).accepted)
        result = self.machine.request_estop("test")
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertEqual(result.effects[0].name, "STOP_ALL")
        self.assertFalse(self.machine.request_transition("READY").accepted)
        result = self.machine.reset_estop()
        self.assertEqual(self.machine.layer2_state, "BOOT")
        self.assertEqual(result.effects[0].name, "RECHECK_MOTORS")

    def test_estop_with_valid_calibration_resets_by_moving_home(self):
        self.reach_stirring()
        self.machine.on_stir_rotation_complete(False)  # planning failure
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertTrue(self.machine.calibration_valid)
        result = self.machine.reset_estop()
        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.assertEqual(self.machine.mode, "AUTO")
        self.assertEqual(
            [(effect.name, dict(effect.data)) for effect in result.effects],
            [("MOVE_JOINT_POSE", {"pose": "home"})],
        )
        self.assertTrue(self.machine.on_arm_motion_complete(True).accepted)
        self.assertEqual(self.machine.layer2_state, "STOWED")

    def test_failed_home_after_reset_latches_estop_again(self):
        self.reach_ready()
        self.machine.request_estop("test")
        self.machine.reset_estop()
        self.machine.on_arm_motion_complete(False)
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")

    def test_drive_feedback_loss_requires_reinit_at_home_markers(self):
        self.reach_ready()
        result = self.machine.on_drive_feedback_lost("IDs [14, 15] silent")
        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertIn("drive feedback lost", self.machine.estop_reason)
        self.assertFalse(self.machine.calibration_valid)
        self.assertTrue(self.machine.snapshot()["drive_reinit_required"])
        result = self.machine.reset_estop()
        self.assertEqual(self.machine.layer2_state, "BOOT")
        self.assertEqual(result.effects[0].name, "RECHECK_MOTORS")
        self.machine.on_motors_ready(True)
        self.assertEqual(self.machine.layer2_state, "WAITING_MANUAL_INIT")
        result = self.machine.request_transition("CALIBRATING")
        self.assertEqual(result.effects[0].name, "START_CALIBRATION")
        self.assertTrue(result.effects[0].data["reinit"])
        self.machine.on_calibration_complete(True)
        self.assertEqual(self.machine.layer2_state, "STOWED")
        self.assertTrue(self.machine.calibration_valid)
        self.assertFalse(self.machine.drive_reinit_required)

    def test_power_cut_after_software_estop_still_requires_reinit(self):
        # 2026-11-30: stir planning failed (ESTOP), then the supply was cut.
        self.reach_stirring()
        self.machine.on_stir_rotation_complete(False)
        result = self.machine.on_drive_feedback_lost("all drives silent")
        self.assertTrue(result.accepted)
        self.assertEqual(result.effects, ())
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.machine.reset_estop()
        self.assertEqual(self.machine.layer2_state, "BOOT")

    def test_first_calibration_does_not_reinit_drives(self):
        self.machine.on_motors_ready(True)
        result = self.machine.request_transition("CALIBRATING")
        self.assertFalse(result.effects[0].data["reinit"])

    def test_failed_reinit_reports_the_detail(self):
        self.reach_ready()
        self.machine.on_drive_feedback_lost("x")
        self.machine.reset_estop()
        self.machine.on_motors_ready(True)
        self.machine.request_transition("CALIBRATING")
        self.machine.on_calibration_complete(False, "/md/zero success=[False]")
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertIn("/md/zero", self.machine.estop_reason)
        self.assertTrue(self.machine.drive_reinit_required)

    def test_drive_feedback_loss_is_ignored_during_boot(self):
        self.assertFalse(self.machine.on_drive_feedback_lost("x").accepted)
        self.assertFalse(self.machine.drive_reinit_required)

    def test_motors_lost_after_ready_latches_estop(self):
        self.reach_ready()
        result = self.machine.on_motors_ready(False)
        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")

    def test_demo_rejects_tool_states(self):
        self.reach_ready()
        for target in ("HOLDING_TOOL", "APPROACHING_TOOL_1", "DOCKING", "UNDOCKING"):
            with self.subTest(target=target):
                self.assertFalse(self.machine.request_transition(target).accepted)
                self.assertEqual(self.machine.current_tool, 0)


class JoystickMappingTest(unittest.TestCase):
    def setUp(self):
        self.mapper = JoystickEdgeMapper()
        self.axes = [0.0] * 8
        self.snapshot = {
            "layer2_state": "READY",
            "layer3_state": "IDLE",
            "mode": "AUTO",
        }

    def press(self, button):
        buttons = [0] * 10
        buttons[button] = 1
        command, _ = self.mapper.map(self.axes, buttons, self.snapshot)
        self.mapper.map(self.axes, [0] * 10, self.snapshot)
        return command

    def test_preset_and_stir_buttons_map_to_requests(self):
        self.assertEqual(self.press(2).target, "PREP_POSE")
        self.snapshot["layer3_state"] = "PREP_POSE"
        self.assertEqual(self.press(3).target, "OVER_POT")
        self.snapshot["layer3_state"] = "OVER_POT"
        self.assertEqual(self.press(4).stir_direction, "CW")
        self.assertEqual(self.press(5).stir_direction, "CCW")
        self.snapshot["layer3_state"] = "STIRRING"
        self.assertEqual(self.press(3).target, "OVER_POT")

    def test_options_has_estop_priority(self):
        buttons = [0] * 10
        buttons[2] = 1
        buttons[9] = 1
        command, _ = self.mapper.map(self.axes, buttons, self.snapshot)
        self.assertEqual(command.kind, "ESTOP")

    def test_cross_and_triangle_work_in_manual_but_over_pot_does_not(self):
        self.snapshot["mode"] = "MANUAL"
        self.assertEqual(self.press(2).target, "PREP_POSE")
        self.snapshot["layer3_state"] = "PREP_POSE"
        self.assertIsNone(self.press(3))
        self.snapshot["layer3_state"] = "OVER_POT"
        self.assertEqual(self.press(0).target, "IDLE")

    def test_dpad_is_reported_for_debug_only(self):
        self.axes[6] = -1.0
        command, dpad = self.mapper.map(self.axes, [0] * 10, self.snapshot)
        self.assertIsNone(command)
        self.assertEqual(dpad, (-1, 0))


class HeartbeatAndConfigTest(unittest.TestCase):
    def test_inter_rotation_gate_waits_two_seconds_and_new_feedback(self):
        message = JointState()
        message.name = ["joint1", "joint2", "joint3", "joint4", "joint5"]
        message.position = [0.0] * 5
        ready_at = 12.0

        self.assertEqual(STIR_INTER_ROTATION_SETTLE_SEC, 2.0)
        self.assertFalse(
            inter_rotation_feedback_ready(message, 11.9, 11.9, 11, 10, ready_at)
        )
        self.assertFalse(
            inter_rotation_feedback_ready(message, 12.0, 12.0, 10, 10, ready_at)
        )
        self.assertTrue(
            inter_rotation_feedback_ready(message, 12.0, 12.0, 11, 10, ready_at)
        )

    def test_stir_start_move_timeout_includes_hardware_timing_margin(self):
        self.assertEqual(STIR_START_MOVE_TIMEOUT_SEC, 20.0)

    def test_cartesian_start_state_requires_complete_fresh_feedback(self):
        message = JointState()
        message.name = ["joint5", "joint3", "joint1", "joint4", "joint2"]
        message.position = [5.0, 3.0, 1.0, 4.0, 2.0]
        message.velocity = [0.5, 0.3, 0.1, 0.4, 0.2]
        now = time.monotonic()

        self.assertTrue(joint_state_is_complete_and_fresh(message, now, now + 0.49))
        self.assertFalse(joint_state_is_complete_and_fresh(message, now, now + 0.51))

        incomplete = JointState()
        incomplete.name = ["joint1", "joint2", "joint3", "joint4"]
        incomplete.position = [1.0, 2.0, 3.0, 4.0]
        self.assertFalse(joint_state_is_complete_and_fresh(incomplete, now, now))
        self.assertFalse(
            joint_state_is_newer_complete_and_fresh(message, now, now, 10, 10)
        )
        self.assertTrue(
            joint_state_is_newer_complete_and_fresh(message, now, now, 11, 10)
        )

        ordered = ordered_planning_joint_state(message)
        self.assertEqual(ordered.name, ["joint1", "joint2", "joint3", "joint4", "joint5"])
        self.assertEqual(list(ordered.position), [1.0, 2.0, 3.0, 4.0, 5.0])
        self.assertEqual(list(ordered.velocity), [0.1, 0.2, 0.3, 0.4, 0.5])
        self.assertEqual(
            ordered_joint_positions(message),
            (1.0, 2.0, 3.0, 4.0, 5.0),
        )

        missing_ik_joint = JointState()
        missing_ik_joint.name = ["joint1", "joint2", "joint3", "joint4"]
        missing_ik_joint.position = [1.0, 2.0, 3.0, 4.0]
        with self.assertRaisesRegex(ValueError, "joint5"):
            ordered_joint_positions(missing_ik_joint)

    def test_cartesian_failure_allows_exactly_one_retry(self):
        self.assertTrue(cartesian_attempt_can_retry(1))
        self.assertFalse(cartesian_attempt_can_retry(2))

    def test_heartbeat_uses_monotonic_deadline_and_exempts_boot_estop(self):
        heartbeat = JoystickHeartbeat(3.0)
        self.assertFalse(heartbeat.expired(10.0, "BOOT"))
        self.assertFalse(heartbeat.expired(20.0, "WAITING_MANUAL_INIT"))
        self.assertFalse(heartbeat.expired(22.9, "WAITING_MANUAL_INIT"))
        self.assertTrue(heartbeat.expired(23.1, "WAITING_MANUAL_INIT"))
        heartbeat.observe(30.0)
        self.assertFalse(heartbeat.expired(32.9, "READY"))
        self.assertTrue(heartbeat.expired(33.1, "READY"))
        self.assertFalse(heartbeat.expired(100.0, "EMERGENCY_STOP"))

    def test_pose_loader_reads_required_poses_without_lift_block(self):
        config = load_pose_configuration(POSES_FILE)
        self.assertEqual(set(config.poses), {"home", "prep", "over_pot"})
        self.assertEqual(config.poses["home"], (0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(config.poses["prep"], (0.0, 0.471, 0.436, 0.035, 0.0))
        self.assertFalse(hasattr(config, "lift_up_position"))

    def test_pose_loader_rejects_missing_or_non_finite_pose(self):
        cases = {
            "missing over_pot": (
                "poses:\n"
                "  home: {joints: [0, 0, 0, 0, 0], description: h}\n"
                "  prep: {joints: [0, 0, 0, 0, 0], description: p}\n"
            ),
            "nan joint": (
                "poses:\n"
                "  home: {joints: [0, 0, .nan, 0, 0], description: h}\n"
                "  prep: {joints: [0, 0, 0, 0, 0], description: p}\n"
                "  over_pot: {joints: [0, 0, 0, 0, 0], description: o}\n"
            ),
        }
        for label, text in cases.items():
            with self.subTest(case=label), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / "poses.yaml"
                path.write_text(text, encoding="utf-8")
                with self.assertRaises(PoseConfigurationError):
                    load_pose_configuration(path)

    def test_transition_request_ids_are_idempotent_and_payload_bound(self):
        cache = TransitionReplayCache(max_entries=2)
        result = TransitionResult(True, "mode changed")
        cache.remember("request-1", ("TOGGLE_MODE", "CW"), result)
        self.assertIs(
            cache.lookup("request-1", ("TOGGLE_MODE", "CW")),
            result,
        )
        with self.assertRaises(ValueError):
            cache.lookup("request-1", ("READY", "CW"))

    def test_duplicate_payloads_are_debounced_even_with_different_ids(self):
        debounce = TransitionDebouncer(0.25)
        fingerprint = ("TOGGLE_MODE", "CW")
        self.assertTrue(debounce.accept(fingerprint, 10.0))
        self.assertFalse(debounce.accept(fingerprint, 10.1))
        self.assertTrue(debounce.accept(fingerprint, 10.35))


class ApplyResultLoggingTest(unittest.TestCase):
    """rclpy raises if one call site logs with two different severities."""

    class CallSiteLogger:
        def __init__(self):
            self.sites = {}
            self.lines = []

        def _log(self, severity, message):
            import inspect

            caller = inspect.stack()[2]
            site = (caller.filename, caller.lineno)
            if self.sites.setdefault(site, severity) != severity:
                raise ValueError("Logger severity cannot be changed between calls.")
            self.lines.append((severity, message))

        def info(self, message):
            self._log("INFO", message)

        def warning(self, message):
            self._log("WARN", message)

    def test_accepted_then_rejected_results_do_not_crash(self):
        logger = self.CallSiteLogger()

        class Adapter:
            def get_logger(self):
                return logger

            def _publish_state(self):
                pass

            def _execute_effect(self, effect):
                return True

            def _defer_effect(self, effect):
                pass

        adapter = Adapter()
        for result in (
            TransitionResult(True, "accepted"),
            TransitionResult(False, "rejected"),
            TransitionResult(True, "accepted again"),
            TransitionResult(False, "internal rejection", ()),
        ):
            SystemStateManager._apply_result(adapter, result)
        SystemStateManager._apply_result(adapter, TransitionResult(False, "hidden"), internal=True)
        self.assertEqual(
            [severity for severity, _ in logger.lines],
            ["INFO", "WARN", "INFO", "WARN"],
        )


if __name__ == "__main__":
    unittest.main()


class DriveFeedbackMonitorTest(unittest.TestCase):
    IDS = (11, 12, 13, 14, 15)

    def frame(self, monitor, now, silent=(), missing=()):
        names, positions, velocities, efforts = [], [], [], []
        for drive_id in self.IDS:
            if drive_id in missing:
                continue
            names.append(f"Joint {drive_id}")
            if drive_id in silent:
                positions.append(0.0)
                velocities.append(0.0)
                efforts.append(0.0)
            else:
                positions.append(0.1 * drive_id)
                velocities.append(0.001)
                efforts.append(-0.002)
        monitor.observe(names, positions, velocities, efforts, now)

    def test_all_zero_frames_count_as_silence(self):
        monitor = DriveFeedbackMonitor(self.IDS, now=0.0)
        self.frame(monitor, 0.0)
        t = 0.0
        while t < 1.0:
            t += 0.16
            self.frame(monitor, t, silent=(14, 15))
        self.assertEqual(monitor.lost(t), (14, 15))

    def test_missing_names_count_as_silence(self):
        monitor = DriveFeedbackMonitor(self.IDS, now=0.0)
        self.frame(monitor, 0.0)
        self.frame(monitor, 0.5, missing=(12,))
        self.assertEqual(monitor.lost(0.5), (12,))

    def test_single_dropped_frame_is_not_loss(self):
        monitor = DriveFeedbackMonitor(self.IDS, now=0.0)
        for step in range(100):
            now = step * 0.009
            self.frame(monitor, now, silent=(13,) if step == 50 else ())
            self.assertEqual(monitor.lost(now), ())

    def test_never_seen_drive_is_lost_after_timeout_from_start(self):
        monitor = DriveFeedbackMonitor(self.IDS, now=10.0)
        self.assertEqual(monitor.lost(10.0 + DRIVE_FEEDBACK_TIMEOUT_SEC / 2), ())
        self.assertEqual(len(monitor.lost(10.0 + 2 * DRIVE_FEEDBACK_TIMEOUT_SEC)), 5)

    def test_fresh_positions_requires_every_drive(self):
        monitor = DriveFeedbackMonitor(self.IDS, now=0.0)
        self.frame(monitor, 1.0)
        self.assertEqual(len(monitor.fresh_positions(1.1, 0.3)), 5)
        self.assertIsNone(monitor.fresh_positions(2.0, 0.3))


class ManualJogTest(unittest.TestCase):
    REST = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    HOME = (0.0, 0.5, 0.5, 0.0, 0.0)

    def axes(self, **values):
        axes = list(self.REST)
        for index, value in values.items():
            axes[int(index[1:])] = value
        return axes

    def test_centred_sticks_send_nothing(self):
        jog = ManualJog()
        self.assertIsNone(jog.step(self.REST, self.HOME, 0.0))

    def test_left_stick_moves_joint1_at_limited_speed(self):
        jog = ManualJog()
        jog.step(self.REST, self.HOME, 0.0)
        first = jog.step(self.axes(a0=1.0), self.HOME, 1.0)
        self.assertEqual(first, self.HOME)  # seeding step does not move
        second = jog.step(self.axes(a0=1.0), self.HOME, 1.05)
        self.assertAlmostEqual(second[0], MANUAL_JOG_SPEED[0] * 0.05)
        self.assertEqual(second[1:], self.HOME[1:])

    def test_large_time_gap_is_clamped(self):
        jog = ManualJog()
        jog.step(self.axes(a0=1.0), self.HOME, 0.0)
        target = jog.step(self.axes(a0=1.0), self.HOME, 5.0)
        self.assertAlmostEqual(target[0], MANUAL_JOG_SPEED[0] * 0.1)

    def test_target_cannot_run_ahead_of_a_blocked_joint(self):
        jog = ManualJog()
        jog.step(self.axes(a1=-1.0), self.HOME, 0.0)
        target = None
        for step in range(1, 100):
            target = jog.step(self.axes(a1=-1.0), self.HOME, step * 0.05)
        self.assertAlmostEqual(target[1], self.HOME[1] - MANUAL_JOG_MAX_LEAD)

    def test_joint_limits_are_respected(self):
        jog = ManualJog()
        measured = (0.0, 0.01, 0.5, 0.0, 0.0)
        jog.step(self.axes(a1=-1.0), measured, 0.0)
        target = jog.step(self.axes(a1=-1.0), measured, 0.1)
        self.assertEqual(target[1], 0.0)

    def test_seed_from_last_command_only_when_close(self):
        jog = ManualJog()
        command = (0.0, 0.55, 0.5, 0.0, 0.0)
        self.assertEqual(jog.step(self.axes(a0=1.0), self.HOME, 0.0, command), command)
        jog = ManualJog()
        stale = (1.7, 1.4, 1.4, 1.0, 0.0)
        self.assertEqual(jog.step(self.axes(a0=1.0), self.HOME, 0.0, stale), self.HOME)

    def test_untouched_trigger_reporting_zero_is_ignored(self):
        jog = ManualJog()
        untouched = [0.0] * 8
        self.assertIsNone(jog.step(untouched, self.HOME, 0.0))
        jog.step(self.REST, self.HOME, 0.1)
        jog.step(self.axes(a2=-1.0), self.HOME, 0.2)
        target = jog.step(self.axes(a2=-1.0), self.HOME, 0.25)
        self.assertGreater(target[3], 0.0)


class DriveReinitSequenceTest(unittest.TestCase):
    """Drive the re-initialisation step machine with fake md services."""

    class Future:
        def __init__(self, success):
            self._success = success

        def done(self):
            return True

        def result(self):
            class Response:
                pass

            response = Response()
            response.success = self._success
            return response

    class Client:
        def __init__(self, log, name, success):
            self.log, self.name, self.success = log, name, success

        def service_is_ready(self):
            return True

        def call_async(self, request):
            self.log.append(self.name)
            return DriveReinitSequenceTest.Future(self.success)

    def make_adapter(self, fail=None):
        test = self
        log = []

        class Request:
            def __init__(self, **kwargs):
                self.__dict__.update(kwargs)

        class Srv:
            pass

        Srv.Request = Request

        class Logger:
            def info(self, *_):
                pass

            def warning(self, *_):
                pass

            def error(self, message):
                log.append(f"ERROR {message}")

        class Motion:
            pass

        class Pub:
            def publish(self, message):
                log.append(f"hold {message.target_position}")

        class Adapter:
            REINIT_SETTLE_SEC = SystemStateManager.REINIT_SETTLE_SEC
            REINIT_SETTLE_MOVE_LIMIT = SystemStateManager.REINIT_SETTLE_MOVE_LIMIT
            REINIT_SERVICE_TIMEOUT_SEC = SystemStateManager.REINIT_SERVICE_TIMEOUT_SEC
            REINIT_VERIFY_SEC = SystemStateManager.REINIT_VERIFY_SEC
            REINIT_VERIFY_TOLERANCE = SystemStateManager.REINIT_VERIFY_TOLERANCE
            _drive_reinit_tick = SystemStateManager._drive_reinit_tick
            _reinit_enter = SystemStateManager._reinit_enter
            _reinit_call = SystemStateManager._reinit_call
            _finish_drive_reinit = SystemStateManager._finish_drive_reinit
            _abort_drive_reinit = SystemStateManager._abort_drive_reinit
            _send_hold_zero = SystemStateManager._send_hold_zero

            def get_logger(self):
                return Logger()

            def _apply_result(self, result, internal=False):
                log.append(("result", result.accepted, result.reason))

        adapter = Adapter()
        adapter.machine = DemoStateMachine()
        adapter.machine.on_motors_ready(True)
        adapter.machine.drive_reinit_required = True
        adapter.machine.request_transition("CALIBRATING")
        adapter._drive_ids = (11, 12, 13, 14, 15)
        adapter._md_clients = {
            name: self.Client(log, name, [name != fail] * 5)
            for name in ("disable", "zero", "set_mode", "enable")
        }
        adapter._md_clients["Generic"] = Srv
        adapter._md_clients["SetMode"] = Srv
        adapter._md_motion_type = Motion
        adapter._md_motion_pub = Pub()
        adapter._reinit_timer = None
        adapter._drive_monitor = DriveFeedbackMonitor(adapter._drive_ids, now=time.monotonic())
        adapter._drive_loss_reported = False
        adapter._last_joint_target = (1.0,) * 5
        adapter._reinit = {"stage": "SETTLE", "stage_started": time.monotonic(),
                           "baseline": None, "future": None}
        return adapter, log

    def feed(self, adapter, positions):
        adapter._drive_monitor.observe(
            [f"Joint {i}" for i in adapter._drive_ids], positions, [1e-3] * 5, [1e-3] * 5,
            time.monotonic(),
        )

    def run_sequence(self, adapter, positions_before, positions_after):
        deadline = time.monotonic() + 8.0
        while adapter._reinit is not None and time.monotonic() < deadline:
            stage = adapter._reinit["stage"]
            self.feed(adapter, positions_after if stage in ("VERIFY",) else positions_before)
            adapter._drive_reinit_tick()
            time.sleep(0.02)

    def test_successful_sequence_order_and_result(self):
        adapter, log = self.make_adapter()
        self.run_sequence(adapter, [0.3, -0.07, 0.01, 0.15, 0.24], [1e-4] * 5)
        calls = [entry for entry in log if entry in ("disable", "zero", "set_mode", "enable")]
        self.assertEqual(calls, ["disable", "zero", "set_mode", "enable"])
        first_hold = next(i for i, e in enumerate(log) if str(e).startswith("hold"))
        self.assertLess(first_hold, log.index("enable"))
        self.assertEqual(adapter.machine.layer2_state, "STOWED")
        self.assertTrue(adapter.machine.calibration_valid)
        self.assertIsNone(adapter._last_joint_target)

    def test_service_failure_latches_estop_with_stage(self):
        adapter, log = self.make_adapter(fail="zero")
        self.run_sequence(adapter, [0.3] * 5, [1e-4] * 5)
        self.assertNotIn("enable", log)
        self.assertEqual(adapter.machine.layer2_state, "EMERGENCY_STOP")
        self.assertIn("/md/zero", adapter.machine.estop_reason)

    def test_moving_arm_aborts_before_zero(self):
        adapter, log = self.make_adapter()
        positions = [0.3] * 5
        deadline = time.monotonic() + 4.0
        while adapter._reinit is not None and time.monotonic() < deadline:
            positions = [value + 0.005 for value in positions]
            self.feed(adapter, positions)
            adapter._drive_reinit_tick()
            time.sleep(0.02)
        self.assertNotIn("zero", log)
        self.assertEqual(adapter.machine.layer2_state, "EMERGENCY_STOP")
        self.assertIn("moved", adapter.machine.estop_reason)
