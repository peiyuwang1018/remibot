#!/usr/bin/env python3
"""Publish complete, fresh arm feedback from CANdle as ROS joint states.

This is the hardware feedback path.  Command targets use
``/arm/joint_targets`` and must never be reflected back as measured state.

Effort is converted to the joint side by virtual work with the external
transmission: ``q_joint = direction * gear_ratio * q_act`` implies
``tau_joint = direction * tau_act / gear_ratio``.  A JSON health summary
(complete / missing / stale / all-zero) is published on
``/arm/feedback_status`` for the operator console; it never gates commands.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import json
from pathlib import Path
import re
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml


sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
CONFIG_PATH = str(ARM.path)
FEEDBACK_TOPIC = "/md/joint_states"
JOINT_STATE_TOPIC = "/joint_states"
STATUS_TOPIC = "/arm/feedback_status"
STATUS_RATE_HZ = 5.0
PUBLISH_RATE_HZ = 20.0
STALE_TIMEOUT_SEC = 0.5
WARNING_REPEAT_SEC = 2.0
EXPECTED_JOINTS = ARM.joints


@dataclass(frozen=True)
class JointFeedback:
    position: float
    velocity: float
    effort: float
    received_at: float
    all_zero: bool = False


def feedback_motor_id(name: str) -> int | None:
    """Parse CANdle's ``Joint <id>`` feedback name."""

    match = re.fullmatch(r"Joint\s+(\d+)", str(name).strip(), re.IGNORECASE)
    return int(match.group(1)) if match else None


def load_motor_mapping(config_path: str) -> dict[int, dict]:
    with open(config_path, encoding="utf-8") as config_file:
        motors = yaml.safe_load(config_file)["motors"]

    mapping = {}
    for joint_name, motor in motors.items():
        if joint_name not in EXPECTED_JOINTS:
            continue
        mapping[int(motor["id"])] = {
            "joint_name": joint_name,
            "direction": float(motor.get("direction", 1.0)),
            "gear_ratio": float(motor.get("gear_ratio", 1.0)),
        }

    mapped_joints = {item["joint_name"] for item in mapping.values()}
    missing = sorted(set(EXPECTED_JOINTS) - mapped_joints)
    if missing:
        raise ValueError(f"motor_config 缺少机械臂反馈映射: {missing}")
    return mapping


class FeedbackCache:
    """ROS-independent cache and conversion logic for deterministic tests."""

    def __init__(self, motor_mapping: dict[int, dict]):
        self.motor_mapping = motor_mapping
        self.samples: dict[str, JointFeedback] = {}

    def ingest(self, names, positions, velocities, received_at: float, efforts=()) -> None:
        # candle_ros2 may repeat a device name in one frame; consistently use
        # the first occurrence, matching the existing passive-check tooling.
        seen_motor_ids = set()
        for index, (name, motor_position) in enumerate(zip(names, positions)):
            motor_id = feedback_motor_id(name)
            if (
                motor_id is None
                or motor_id not in self.motor_mapping
                or motor_id in seen_motor_ids
            ):
                continue
            seen_motor_ids.add(motor_id)
            motor = self.motor_mapping[motor_id]
            scale = motor["direction"] * motor["gear_ratio"]
            motor_velocity = velocities[index] if index < len(velocities) else 0.0
            # A missing effort is unknown, not zero: publish NaN so the console
            # shows "--" instead of a fake 0 N·m.
            motor_effort = float(efforts[index]) if index < len(efforts) else math.nan
            self.samples[motor["joint_name"]] = JointFeedback(
                position=float(motor_position) * scale,
                velocity=float(motor_velocity) * scale,
                effort=motor["direction"] * float(motor_effort) / motor["gear_ratio"],
                received_at=received_at,
                # Exact zeros on every field were seen after the drives stopped
                # reporting; flag them for the operator instead of hiding them.
                all_zero=(
                    float(motor_position) == 0.0
                    and float(motor_velocity) == 0.0
                    and (motor_effort == 0.0 or math.isnan(motor_effort))
                ),
            )

    def complete_state(self, now: float):
        missing = [name for name in EXPECTED_JOINTS if name not in self.samples]
        stale = [
            name
            for name in EXPECTED_JOINTS
            if name in self.samples
            and now - self.samples[name].received_at > STALE_TIMEOUT_SEC
        ]
        if missing or stale:
            reasons = []
            if missing:
                reasons.append(f"缺失={missing}")
            if stale:
                reasons.append(f"超时>{STALE_TIMEOUT_SEC:.1f}s={stale}")
            return None, "，".join(reasons)

        return (
            (
                list(EXPECTED_JOINTS),
                [self.samples[name].position for name in EXPECTED_JOINTS],
                [self.samples[name].velocity for name in EXPECTED_JOINTS],
                [self.samples[name].effort for name in EXPECTED_JOINTS],
            ),
            "",
        )

    def health(self, now: float) -> dict:
        """Operator-facing summary; does not change what is published."""
        missing = [name for name in EXPECTED_JOINTS if name not in self.samples]
        stale = [
            name
            for name in EXPECTED_JOINTS
            if name in self.samples
            and now - self.samples[name].received_at > STALE_TIMEOUT_SEC
        ]
        present = [name for name in EXPECTED_JOINTS if name in self.samples]
        all_zero = bool(present) and not missing and all(
            self.samples[name].all_zero for name in present
        )
        if missing:
            state = "missing"
        elif stale:
            state = "stale"
        elif all_zero:
            state = "all_zero"
        else:
            state = "ok"
        ages = {
            name: round(now - self.samples[name].received_at, 3) for name in present
        }
        effort_missing = [
            name for name in present if math.isnan(self.samples[name].effort)
        ]
        return {
            "state": state,
            "missing": missing,
            "effort_missing": effort_missing,
            "stale": stale,
            "max_age_sec": max(ages.values()) if ages else None,
            "stale_timeout_sec": STALE_TIMEOUT_SEC,
        }


class ArmFeedbackBridge(Node):
    def __init__(self):
        super().__init__("arm_feedback_bridge")
        self.declare_parameter("config_path", CONFIG_PATH)
        config_path = str(self.get_parameter("config_path").value)
        self._cache = FeedbackCache(load_motor_mapping(config_path))
        self._lock = threading.Lock()
        self._last_warning = ""
        self._last_warning_at = float("-inf")
        self._feedback_was_valid = False

        self._publisher = self.create_publisher(JointState, JOINT_STATE_TOPIC, 10)
        self._status_publisher = self.create_publisher(String, STATUS_TOPIC, 10)
        self.create_subscription(
            JointState, FEEDBACK_TOPIC, self._feedback_callback, 10
        )
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._publish_if_complete)
        self.create_timer(1.0 / STATUS_RATE_HZ, self._publish_status)
        self.get_logger().info(
            f"机械臂反馈桥就绪: {FEEDBACK_TOPIC} -> {JOINT_STATE_TOPIC} "
            f"({PUBLISH_RATE_HZ:.0f} Hz, stale={STALE_TIMEOUT_SEC:.1f}s)"
        )

    def _feedback_callback(self, msg: JointState) -> None:
        with self._lock:
            self._cache.ingest(
                msg.name, msg.position, msg.velocity, time.monotonic(), msg.effort
            )

    def _publish_if_complete(self) -> None:
        now = time.monotonic()
        with self._lock:
            state, reason = self._cache.complete_state(now)

        if state is None:
            if (
                reason != self._last_warning
                or now - self._last_warning_at >= WARNING_REPEAT_SEC
            ):
                self.get_logger().warn(
                    "停止发布 /joint_states：五轴真实反馈不完整或已陈旧；" + reason
                )
                self._last_warning = reason
                self._last_warning_at = now
            self._feedback_was_valid = False
            return

        if not self._feedback_was_valid:
            self.get_logger().info("五轴真实反馈完整且新鲜，开始持续发布 /joint_states")
        self._feedback_was_valid = True
        self._last_warning = ""

        names, positions, velocities, efforts = state
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = names
        message.position = positions
        message.velocity = velocities
        message.effort = efforts
        self._publisher.publish(message)

    def _publish_status(self) -> None:
        with self._lock:
            summary = self._cache.health(time.monotonic())
        message = String()
        message.data = json.dumps(summary, separators=(",", ":"), sort_keys=True)
        self._status_publisher.publish(message)


def main():
    rclpy.init()
    node = ArmFeedbackBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
