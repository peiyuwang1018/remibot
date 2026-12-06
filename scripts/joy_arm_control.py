#!/usr/bin/env python3
"""
手柄控制机械臂节点 - 带预设位姿、手动模式和搅拌功能

状态机：
  IDLE      → 自动模式，预设键生效，摇杆无效
  MANUAL    → 手动模式，摇杆控制关节，预设键无效
  POT_ABOVE → 在煮锅上方，搅拌键生效
  STIRRING  → 搅拌中，只有□键（停止搅拌回IDLE）生效

键位映射（PS4）：
  ○(1)  = 切换手动/自动模式
  ×(0)  = Home（自动模式）
  △(2)  = 安全高度（自动模式）
  □(3)  = 去锅上方（自动模式）/ 搅拌中立即停止回IDLE
  L1(4) = 顺时针搅拌（仅POT_ABOVE）
  R1(5) = 逆时针搅拌（仅POT_ABOVE）
  摇杆  = 关节控制（仅手动模式）

Marker 说明：
  /target_marker  → 红点，按键瞬间显示目标末端位置，2秒后消失
  /stir_trail     → 青色轨迹线，搅拌时实时显示末端划过的路径
"""

import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import rclpy.time

from sensor_msgs.msg import Joy, JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (MotionPlanRequest, Constraints, JointConstraint,
                              RobotState)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from geometry_msgs.msg import PoseStamped, Pose, Point
from visualization_msgs.msg import Marker
import tf2_ros

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402


# ── 常量 ─────────────────────────────────────────────────────────────

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
JOINT_NAMES = list(ARM.joints)
JOINT_LIMITS = ARM.limits
_POSES = ARM.poses()

HOME_JOINTS = list(_POSES['home'])
# Legacy SAFE_JOINTS used 6.283 on the roll joint; the shared prep pose keeps it at 0
# (J5 stopped at ~5.97 rad on 2026-11-29/30, see poses.yaml).
SAFE_JOINTS = list(_POSES['prep'])
POT_JOINTS = list(_POSES.get('over_pot', _POSES['prep']))
EEF_LINK = ARM.tip_link
ROLL_INDEX = ARM.size - 1          # tool roll: joint5 on the five-axis arm, joint6 on the six-axis arm

POT_TARGET = {
    'x':  -0.088,
    'y':  -0.240,
    'z':   0.220,
    'qx':  0.0,
    'qy':  0.7071,
    'qz':  0.0,
    'qw':  0.7071,
}

# 用 `ros2 run tf2_ros tf2_echo base_link link5`（六轴为 tcp）校准 home 和 safe 的值
TARGET_EE_POSITIONS = {
    'home': {'x':  -0.007, 'y':  0.000, 'z':  0.126},
    'safe': {'x': 0.060, 'y':  0.000, 'z':  0.205},
    'pot':  {'x': POT_TARGET['x'], 'y': POT_TARGET['y'], 'z': POT_TARGET['z']},
}

STIR_RADIUS   = 0.050
STIR_STEPS    = 36
STIR_EEF_STEP = 0.005
STIR_SPEED    = 0.3

TRAIL_MAX_POINTS       = 500
TARGET_MARKER_DURATION = 4.0

STEP = 0.024

AXIS_LEFT_LR  = 0
AXIS_LEFT_UD  = 1
AXIS_RIGHT_LR = 3
AXIS_RIGHT_UD = 4
AXIS_L2       = 2
AXIS_R2       = 5
AXIS_DPAD_UD  = 7   # 六轴：方向键上下控制 joint5

BTN_CROSS    = 0
BTN_CIRCLE   = 1
BTN_TRIANGLE = 2
BTN_SQUARE   = 3
BTN_L1       = 4
BTN_R1       = 5

STATE_IDLE      = 'IDLE'
STATE_MANUAL    = 'MANUAL'
STATE_POT_ABOVE = 'POT_ABOVE'
STATE_STIRRING  = 'STIRRING'


class JoyArmControl(Node):
    def __init__(self):
        super().__init__('joy_arm_control')

        self.state = STATE_IDLE
        self.joint_positions = list(HOME_JOINTS)
        self._stir_thread = None
        self._stir_stop = threading.Event()
        self._prev_buttons = []
        self._current_joint_state = None

        self._move_client = ActionClient(self, MoveGroup, '/move_action')
        self._traj_client = ActionClient(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory')
        self._cartesian_client = self.create_client(
            GetCartesianPath, '/compute_cartesian_path')
        self._ik_client = self.create_client(
            GetPositionIK, '/compute_ik')

        self._target_marker_pub = self.create_publisher(Marker, '/target_marker', 10)
        self._trail_pub         = self.create_publisher(Marker, '/stir_trail', 10)

        self._tf_buffer   = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._trail_points        = []
        self._target_marker_timer = None

        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 10)
        self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.create_timer(0.02, self.send_trajectory)
        self.create_timer(0.05, self._update_trail)

        self.get_logger().info('Joy arm control started!')
        self.get_logger().info('○=切换手动/自动  当前：自动模式(IDLE)')
        self.get_logger().info('自动: ×=Home  △=SafeHeight  □=PotAbove')
        self.get_logger().info('手动: 摇杆控制关节')
        self.get_logger().info('L1=顺时针搅拌  R1=逆时针搅拌 (仅POT_ABOVE)')
        self.get_logger().info('搅拌中: □=立即停止')

    # ── 关节状态 ──────────────────────────────────────────────────────

    def _joint_state_cb(self, msg: JointState):
        self._current_joint_state = msg

    def _sync_joint_positions_from_state(self):
        if self._current_joint_state is None:
            return
        js = self._current_joint_state
        for i, name in enumerate(JOINT_NAMES):
            if name in js.name:
                self.joint_positions[i] = js.position[js.name.index(name)]

    # ── Marker ────────────────────────────────────────────────────────

    def _show_target_marker(self, x, y, z):
        marker = Marker()
        marker.header.frame_id    = 'base_link'
        marker.header.stamp       = self.get_clock().now().to_msg()
        marker.ns                 = 'target'
        marker.id                 = 0
        marker.type               = Marker.SPHERE
        marker.action             = Marker.ADD
        marker.pose.position.x    = x
        marker.pose.position.y    = y
        marker.pose.position.z    = z
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.025
        marker.color.r = 1.0
        marker.color.g = 0.1
        marker.color.b = 0.1
        marker.color.a = 1.0
        self._target_marker_pub.publish(marker)

        if self._target_marker_timer is not None:
            self._target_marker_timer.cancel()
        self._target_marker_timer = self.create_timer(
            TARGET_MARKER_DURATION, self._hide_target_marker)

    def _hide_target_marker(self):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp    = self.get_clock().now().to_msg()
        marker.ns              = 'target'
        marker.id              = 0
        marker.action          = Marker.DELETE
        self._target_marker_pub.publish(marker)
        if self._target_marker_timer is not None:
            self._target_marker_timer.cancel()
            self._target_marker_timer = None

    def _update_trail(self):
        if self.state != STATE_STIRRING:
            return
        try:
            t = self._tf_buffer.lookup_transform(
                'base_link', EEF_LINK, rclpy.time.Time())
            tr = t.transform.translation
        except Exception:
            return

        self._trail_points.append(Point(x=tr.x, y=tr.y, z=tr.z))
        if len(self._trail_points) > TRAIL_MAX_POINTS:
            self._trail_points.pop(0)
        if len(self._trail_points) < 2:
            return

        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp    = self.get_clock().now().to_msg()
        marker.ns              = 'stir_trail'
        marker.id              = 0
        marker.type            = Marker.LINE_STRIP
        marker.action          = Marker.ADD
        marker.scale.x         = 0.003
        marker.color.r         = 0.0
        marker.color.g         = 0.85
        marker.color.b         = 1.0
        marker.color.a         = 1.0
        marker.points          = list(self._trail_points)
        self._trail_pub.publish(marker)

    def _clear_trail(self):
        self._trail_points = []
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp    = self.get_clock().now().to_msg()
        marker.ns              = 'stir_trail'
        marker.id              = 0
        marker.action          = Marker.DELETE
        self._trail_pub.publish(marker)

    # ── 手柄回调 ──────────────────────────────────────────────────────

    def joy_callback(self, msg: Joy):
        axes    = msg.axes
        buttons = msg.buttons
        if len(buttons) < 8:
            return

        prev = self._prev_buttons
        if len(prev) != len(buttons):
            prev = [0] * len(buttons)

        def pressed(idx):
            return buttons[idx] == 1 and prev[idx] == 0

        if pressed(BTN_CIRCLE):
            if self.state == STATE_MANUAL:
                self.state = STATE_IDLE
                self.get_logger().info('切换 → 自动模式')
            elif self.state == STATE_IDLE:
                self._sync_joint_positions_from_state()
                self.state = STATE_MANUAL
                self.get_logger().info('切换 → 手动模式')
            else:
                self.get_logger().info(f'当前状态 {self.state}，无法切换手动模式')

        self._prev_buttons = list(buttons)

        # 搅拌中：□ 立即发停止信号，不阻塞
        if self.state == STATE_STIRRING:
            if pressed(BTN_SQUARE):
                self.get_logger().info('□ pressed → stopping stir')
                self._stir_stop.set()       # 只发信号，不 join，不阻塞
                self._clear_trail()
                self.state = STATE_IDLE
            return

        if self.state == STATE_MANUAL:
            def dz(v, t=0.1):
                return v if abs(v) > t else 0.0
            if len(axes) > 5:
                self.joint_positions[0] += dz(axes[AXIS_LEFT_LR])  * STEP
                self.joint_positions[1] += dz(axes[AXIS_LEFT_UD])  * STEP
                self.joint_positions[2] += dz(axes[AXIS_RIGHT_UD]) * STEP
                l2 = (1.0 - axes[AXIS_L2]) / 2.0
                r2 = (1.0 - axes[AXIS_R2]) / 2.0
                self.joint_positions[3] += (l2 - r2) * STEP
                self.joint_positions[ROLL_INDEX] += dz(axes[AXIS_RIGHT_LR]) * STEP
                if ARM.size == 6 and len(axes) > AXIS_DPAD_UD:
                    self.joint_positions[4] += axes[AXIS_DPAD_UD] * STEP
            for i, name in enumerate(JOINT_NAMES):
                lo, hi = JOINT_LIMITS[name]
                self.joint_positions[i] = max(lo, min(hi, self.joint_positions[i]))
            return

        if self.state == STATE_IDLE:
            if pressed(BTN_CROSS):
                p = TARGET_EE_POSITIONS['home']
                self._show_target_marker(p['x'], p['y'], p['z'])
                self.go_home()
            elif pressed(BTN_TRIANGLE):
                p = TARGET_EE_POSITIONS['safe']
                self._show_target_marker(p['x'], p['y'], p['z'])
                self.go_safe_height()
            elif pressed(BTN_SQUARE):
                p = TARGET_EE_POSITIONS['pot']
                self._show_target_marker(p['x'], p['y'], p['z'])
                self.go_to_pot_above()

        if self.state == STATE_POT_ABOVE:
            if pressed(BTN_L1):
                self.start_stir(clockwise=True)
            elif pressed(BTN_R1):
                self.start_stir(clockwise=False)

    # ── 预设动作 ──────────────────────────────────────────────────────

    def go_home(self):
        self.get_logger().info('→ Home')
        self.state = STATE_IDLE
        self._go_to_joints(HOME_JOINTS)

    def go_safe_height(self):
        self.get_logger().info('→ Safe Height')
        self.state = STATE_IDLE
        self._go_to_joints(SAFE_JOINTS)

    def go_to_pot_above(self):
        self.get_logger().info('→ Pot Above (joint target)')
        self.state = STATE_POT_ABOVE
        self._go_to_joints(POT_JOINTS, on_done=self._on_pot_above_reached)

    def _on_pot_above_reached(self):
        self._sync_joint_positions_from_state()
        self.get_logger().info('Arrived at Pot Above! L1/R1 to stir.')

    def _go_to_joints(self, joint_positions, on_done=None):
        goal = MoveGroup.Goal()
        req  = MotionPlanRequest()
        req.group_name                      = 'arm'
        req.num_planning_attempts           = 10
        req.allowed_planning_time           = 5.0
        req.max_velocity_scaling_factor     = 0.5
        req.max_acceleration_scaling_factor = 0.5

        c = Constraints()
        for name, pos in zip(JOINT_NAMES, joint_positions):
            jc = JointConstraint()
            jc.joint_name      = name
            jc.position        = float(pos)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight          = 1.0
            c.joint_constraints.append(jc)

        req.goal_constraints = [c]
        goal.request = req
        self._move_client.wait_for_server(timeout_sec=2.0)
        future = self._move_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f: self._on_joint_goal_accepted(f, joint_positions, on_done))

    def _on_joint_goal_accepted(self, future, joint_positions, on_done):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().warn('Joint goal rejected!')
            if self.state == STATE_POT_ABOVE:
                self.state = STATE_IDLE
            return
        gh.get_result_async().add_done_callback(
            lambda f: self._on_joint_goal_done(f, joint_positions, on_done))

    def _on_joint_goal_done(self, future, joint_positions, on_done):
        error_code = future.result().result.error_code.val
        if error_code != 1:
            self.get_logger().error(f'Joint goal failed! error_code={error_code}')
            if self.state == STATE_POT_ABOVE:
                self.state = STATE_IDLE
            return
        self.joint_positions = list(joint_positions)
        self._sync_joint_positions_from_state()
        self.get_logger().info('Goal reached, positions synced!')
        if on_done:
            on_done()

    # ── 搅拌 ─────────────────────────────────────────────────────────

    def start_stir(self, clockwise=True):
        if self.state != STATE_POT_ABOVE:
            return
        self.state = STATE_STIRRING
        self._clear_trail()
        self.get_logger().info(f'→ Stirring {"CW" if clockwise else "CCW"}')
        self._stir_stop.clear()
        self._stir_thread = threading.Thread(
            target=self._stir_loop, args=(clockwise,), daemon=True)
        self._stir_thread.start()

    def stop_stir(self):
        """同步停止，用于节点退出时"""
        self._stir_stop.set()
        if self._stir_thread:
            self._stir_thread.join(timeout=3.0)
        self.get_logger().info('Stir stopped.')

    def _make_stir_pose(self, angle: float) -> Pose:
        p = Pose()
        p.position.x    = POT_TARGET['x'] + STIR_RADIUS * math.cos(angle)
        p.position.y    = POT_TARGET['y'] + STIR_RADIUS * math.sin(angle)
        p.position.z    = POT_TARGET['z']
        p.orientation.x = POT_TARGET['qx']
        p.orientation.y = POT_TARGET['qy']
        p.orientation.z = POT_TARGET['qz']
        p.orientation.w = POT_TARGET['qw']
        return p

    def _sync_call(self, client, request, timeout=5.0):
        done   = threading.Event()
        result = [None]
        def cb(f):
            result[0] = f.result()
            done.set()
        client.call_async(request).add_done_callback(cb)
        done.wait(timeout=timeout)
        return result[0]

    def _move_to_stir_start(self, start_angle: float) -> bool:
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/compute_ik not available')
            return False

        ik_req = GetPositionIK.Request()
        ik_req.ik_request.group_name = 'arm'
        ps = PoseStamped()
        ps.header.frame_id = 'base_link'
        ps.pose = self._make_stir_pose(start_angle)
        ik_req.ik_request.pose_stamped = ps
        ik_req.ik_request.timeout.sec  = 1

        resp = self._sync_call(self._ik_client, ik_req, timeout=3.0)
        if resp is None or resp.error_code.val != 1:
            self.get_logger().error(
                f'IK failed for stir start: {resp.error_code.val if resp else "timeout"}')
            return False

        js = resp.solution.joint_state
        start_joints = []
        for name in JOINT_NAMES:
            if name in js.name:
                start_joints.append(js.position[js.name.index(name)])
            else:
                self.get_logger().error(f'IK solution missing joint: {name}')
                return False

        self.get_logger().info('Moving to stir start point...')
        done = threading.Event()
        self._go_to_joints(start_joints, on_done=lambda: done.set())
        done.wait(timeout=10.0)
        return True

    def _build_waypoints(self, clockwise: bool, start_angle: float):
        sign = -1.0 if clockwise else 1.0
        return [
            self._make_stir_pose(start_angle + sign * 2 * math.pi * i / STIR_STEPS)
            for i in range(STIR_STEPS + 1)
        ]

    def _stir_loop(self, clockwise: bool):
        if not self._cartesian_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error('/compute_cartesian_path not available!')
            self.state = STATE_POT_ABOVE
            return

        start_angle = 0.0

        if not self._move_to_stir_start(start_angle):
            self.get_logger().error('Failed to reach stir start point, aborting.')
            self.state = STATE_POT_ABOVE
            return

        # 移到起点过程中如果按了□，直接退出
        if self._stir_stop.is_set():
            self.get_logger().info('Stir cancelled before loop start.')
            return

        self.get_logger().info('At stir start, beginning Cartesian loop...')

        while not self._stir_stop.is_set():
            waypoints = self._build_waypoints(clockwise, start_angle)

            req = GetCartesianPath.Request()
            req.header.frame_id  = 'base_link'
            req.header.stamp     = self.get_clock().now().to_msg()
            req.group_name       = 'arm'
            req.link_name        = EEF_LINK
            req.waypoints        = waypoints
            req.max_step         = STIR_EEF_STEP
            req.jump_threshold   = 0.0
            req.avoid_collisions = True

            resp = self._sync_call(self._cartesian_client, req, timeout=5.0)

            if self._stir_stop.is_set():
                break

            if resp is None:
                self.get_logger().warn('Cartesian path timeout, retrying...')
                self._stir_stop.wait(timeout=0.5)
                continue

            if resp.fraction < 0.9:
                self.get_logger().warn(
                    f'Cartesian path {resp.fraction*100:.0f}% complete, retrying...')
                self._stir_stop.wait(timeout=0.5)
                continue

            self.get_logger().info(f'Executing stir ({resp.fraction*100:.0f}%)')

            exec_done = threading.Event()
            traj_goal = FollowJointTrajectory.Goal()
            traj_goal.trajectory = resp.solution.joint_trajectory

            def _exec_accepted(f):
                gh = f.result()
                if gh.accepted:
                    gh.get_result_async().add_done_callback(
                        lambda _: exec_done.set())
                else:
                    exec_done.set()

            self._traj_client.send_goal_async(traj_goal).add_done_callback(
                _exec_accepted)
            exec_done.wait(timeout=15.0)

            # 执行完立即检查停止信号
            if self._stir_stop.is_set():
                break

            self._stir_stop.wait(timeout=STIR_SPEED)

        self.get_logger().info('Stir loop exited.')

    # ── 轨迹发送（手动模式，20Hz）────────────────────────────────────

    def send_trajectory(self):
        if self.state != STATE_MANUAL:
            return
        if not self._traj_client.wait_for_server(timeout_sec=0.0):
            return
        goal  = FollowJointTrajectory.Goal()
        traj  = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        pt    = JointTrajectoryPoint()
        pt.positions = [float(p) for p in self.joint_positions]
        pt.time_from_start.nanosec = 50_000_000
        traj.points  = [pt]
        goal.trajectory = traj
        self._traj_client.send_goal_async(goal)


def main():
    rclpy.init()
    node = JoyArmControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_stir()   # 退出时同步等线程结束
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()