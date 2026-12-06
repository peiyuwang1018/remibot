#!/usr/bin/env python3
"""
MoveIt2 轨迹执行桥接节点

作用：实现一个 FollowJointTrajectory action server，MoveIt2 执行轨迹时会把目标
发到这里。本节点按时间轴发布轨迹点到 /arm/joint_targets，
arm_joint_mapper.py 订阅这个话题，自动转发给真实电机。

这样 MoveIt2 侧完全不用改（还是照常"Plan & Execute"），
只需要在 moveit_controllers.yaml 里把 action server 名字指向这里（见文件末尾说明）。

反馈：本节点会同时监听 /md/joint_states（电机真实反馈），
把执行完成后的真实位置合并进最终反馈，让MoveIt知道实际到没到位。

安全：
  - 轨迹执行前会先做限位检查（用 JOINT_LIMITS），任何路点超限直接 abort 整条轨迹，不会部分执行
  - 执行中可以被 MoveIt 的 cancel 请求中断
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402

# 关节侧限位来自 motor_config*.yaml（REMIBOT_ARM=5dof|6dof），与 mapper、GUI 共用
JOINT_LIMITS = arm_config.load().limits

PUBLISH_RATE = 50.0  # Hz，等待轨迹时间轴时的检查频率
JOINT_LIMIT_TOLERANCE = 1e-2


def position_within_limit(name, position):
    """Accept numerical noise around a configured joint-limit boundary."""
    lo, hi = JOINT_LIMITS.get(name, (-math.inf, math.inf))
    return lo - JOINT_LIMIT_TOLERANCE <= position <= hi + JOINT_LIMIT_TOLERANCE


def clamp_position_to_limit(name, position):
    """Normalize an accepted near-boundary value to the exact limit."""
    lo, hi = JOINT_LIMITS.get(name, (-math.inf, math.inf))
    return max(lo, min(hi, position))


class TrajectoryBridge(Node):
    def __init__(self):
        super().__init__('trajectory_bridge')
        self.js_pub = self.create_publisher(JointState, '/arm/joint_targets', 10)

        self._real_positions = {}
        self.create_subscription(JointState, '/md/joint_states', self._real_js_cb, 10)

        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info('轨迹桥接节点就绪，等待 MoveIt 发送执行目标...')

    def _real_js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._real_positions[str(name)] = pos

    def _goal_cb(self, goal_request):
        traj = goal_request.trajectory
        # 执行前先做一次全轨迹限位检查，任何一个路点超限就直接拒绝整条轨迹
        for point_index, point in enumerate(traj.points):
            for name, pos in zip(traj.joint_names, point.positions):
                lo, hi = JOINT_LIMITS.get(name, (-math.inf, math.inf))
                if not position_within_limit(name, pos):
                    self.get_logger().error(
                        f'轨迹点[{point_index}] {name} 目标 {pos:.12g} '
                        f'超出限位[{lo:.6f}, {hi:.6f}] '
                        f'（容差 {JOINT_LIMIT_TOLERANCE:.1e}），拒绝执行')
                    return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        self.get_logger().warn('收到轨迹取消请求，正在停止后续路点发布')
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        traj = goal_handle.request.trajectory
        joint_names = traj.joint_names
        points = traj.points

        if not points:
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = joint_names

        start_time = time.time()

        for point in points:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('轨迹执行被取消')
                return FollowJointTrajectory.Result()

            # 等到轨迹点规定的时间戳
            target_t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            while time.time() - start_time < target_t:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.get_logger().info('轨迹执行被取消')
                    return FollowJointTrajectory.Result()
                time.sleep(1.0 / PUBLISH_RATE)

            # 发布这个路点到目标话题，交给 arm_joint_mapper.py 处理。
            # /joint_states 只允许由真实反馈桥发布。
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(joint_names)
            js.position = [
                clamp_position_to_limit(name, position)
                for name, position in zip(joint_names, point.positions)
            ]
            js.velocity = list(point.velocities) if point.velocities else [0.0] * len(joint_names)
            self.js_pub.publish(js)

            feedback.actual.positions = [
                self._real_positions.get(n, p) for n, p in zip(joint_names, point.positions)
            ]
            feedback.desired.positions = list(point.positions)
            goal_handle.publish_feedback(feedback)

        goal_handle.succeed()
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info('轨迹执行完成')
        return result


def main():
    rclpy.init()
    node = TrajectoryBridge()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

# ────────────────────────────────────────────────────────────────
# MoveIt2 侧需要的配置（moveit_controllers.yaml），让MoveIt知道去哪执行轨迹：
#
# moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager
# moveit_simple_controller_manager:
#   controller_names:
#     - arm_controller
#   arm_controller:
#     action_ns: follow_joint_trajectory
#     type: FollowJointTrajectory
#     default: true
#     joints:
#       - joint1
#       - joint2
#       - joint3
#       - joint4
#       - joint5
#       - joint6   （六轴）
#
# 这样MoveIt里点"Plan & Execute"时，会把轨迹发到
# /arm_controller/follow_joint_trajectory 这个action，正好是本节点监听的名字。
# ────────────────────────────────────────────────────────────────
