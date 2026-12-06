#!/usr/bin/env python3
"""
白名单版 joint_targets → 电机指令映射节点

用途：通过 JOINTS_TO_FORWARD 白名单选择可接收新指令的关节。硬件维修或隔离
      测试期间可以缩小白名单；白名单覆盖 motor_config 全部关节时，行为等价于
      全臂 mapper，但启动脚本无需改动。

其余逻辑（限位裁剪、方向/减速比换算）跟 arm_joint_mapper.py 完全一致，
默认白名单覆盖当前机械臂的全部关节（五轴 joint1-5，六轴 joint1-6），即全轴转发模式。
"""

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from candle_ros2.msg import MotionCmd

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
CONFIG_PATH = str(ARM.path)

# ⚠️ 只有这个白名单里的关节会被转发，其余的即使出现在目标消息里也会被忽略
# 默认转发当前机械臂的全部关节；隔离测试时改成例如 ['joint1', 'joint2']
JOINTS_TO_FORWARD = list(ARM.joints)

READY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 关节侧限位来自 motor_config*.yaml（与 URDF 一致），所有脚本共用同一份
JOINT_LIMITS = ARM.limits


def forwarding_mode(configured_joints, joints_to_forward):
    """Return the runtime mode and deterministic forwarded/skipped lists."""
    configured = list(configured_joints)
    allowed = set(joints_to_forward)
    forwarded = [name for name in configured if name in allowed]
    skipped = [name for name in configured if name not in allowed]
    mode = 'filtered' if skipped else 'full'
    return mode, forwarded, skipped


class FilteredArmJointMapper(Node):
    def __init__(self):
        super().__init__('arm_joint_mapper_filtered')
        with open(CONFIG_PATH) as f:
            self.config = yaml.safe_load(f)['motors']

        self._forwarding_mode, forwarded, skipped = forwarding_mode(
            self.config.keys(), JOINTS_TO_FORWARD
        )
        if skipped:
            self.get_logger().warn(
                f'隔离测试模式：只转发 {forwarded}；以下关节不会收到任何新指令'
                f'（保持 motor_init.py 设置的 zero 位置）：{skipped}'
            )
        else:
            self.get_logger().info(
                f'全轴转发模式：白名单覆盖 motor_config 全部关节 {forwarded}'
            )

        self.cmd_pub = self.create_publisher(MotionCmd, '/md/motion_command', 10)
        self._ready = False
        # While scripts/teach_controller.py drives the arm in IMPEDANCE mode it
        # owns /md/motion_command; forwarding targets then would fight it.
        self._teach_active = False
        self.create_subscription(Bool, '/arm/motors_ready', self._ready_cb, READY_QOS)
        self.create_subscription(Bool, '/arm/teach_active', self._teach_cb, READY_QOS)
        self.create_subscription(
            JointState, '/arm/joint_targets', self._joint_state_cb, 10
        )

        self.get_logger().info('等待 /arm/motors_ready ...')

    def _ready_cb(self, msg: Bool):
        if msg.data and not self._ready:
            self._ready = True
            mode = '全轴' if self._forwarding_mode == 'full' else '白名单过滤'
            self.get_logger().info(
                f'电机就绪，开始映射（{mode}）/arm/joint_targets → 电机指令'
            )

    def _teach_cb(self, msg: Bool):
        if bool(msg.data) != self._teach_active:
            self._teach_active = bool(msg.data)
            self.get_logger().info(
                '示教模式：暂停转发 /arm/joint_targets（teach_controller 接管电机指令）'
                if self._teach_active else '示教结束：恢复转发 /arm/joint_targets'
            )

    def _joint_state_cb(self, msg: JointState):
        if not self._ready or self._teach_active:
            return

        device_ids = []
        target_positions = []
        target_velocities = []
        target_torques = []

        for joint_name, m in self.config.items():
            if joint_name not in JOINTS_TO_FORWARD:
                continue  # 白名单之外的关节，直接跳过，不生成任何指令
            if joint_name not in msg.name:
                continue
            idx = msg.name.index(joint_name)
            joint_pos = msg.position[idx]
            joint_vel = msg.velocity[idx] if len(msg.velocity) > idx else 0.0

            lo, hi = JOINT_LIMITS[joint_name]
            if joint_pos < lo or joint_pos > hi:
                self.get_logger().warn(
                    f'{joint_name} 目标 {joint_pos:.3f} 超出限位[{lo:.3f}, {hi:.3f}]，已裁剪')
                joint_pos = max(lo, min(hi, joint_pos))

            sign = m.get('direction', 1)
            gear_ratio = m.get('gear_ratio', 1.0)

            # ⚠️ 今天实测确认：电机侧转动幅度 < 输出侧转动幅度
            # （大齿轮在电机侧、小齿轮在输出侧），所以是除法，不是乘法！
            motor_pos = sign * joint_pos / gear_ratio
            motor_vel = sign * joint_vel / gear_ratio

            device_ids.append(m['id'])
            target_positions.append(float(motor_pos))
            target_velocities.append(float(motor_vel))
            target_torques.append(0.0)

        if not device_ids:
            return

        cmd = MotionCmd()
        cmd.device_ids      = device_ids
        cmd.target_position = target_positions
        cmd.target_velocity = target_velocities
        cmd.target_torque   = target_torques
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = FilteredArmJointMapper()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
