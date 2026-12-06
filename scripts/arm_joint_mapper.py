#!/usr/bin/env python3
"""
全臂 joint_states → 电机指令映射节点

数据来源：/joint_states（MoveIt2轨迹执行 或 joy_arm_control 手动模式发布的关节角）
输出：/md/motion_command，按 motor_config.yaml 里的 id/gear_ratio/direction 转换

安全约束：
  - 发布前先用 JOINT_LIMITS 对目标位置做硬裁剪（clip），而不是超限就丢弃指令
    （丢弃会导致关节"卡住不动"、指令不连续，裁剪能保证至少停在边界，更安全可控）
  - 必须收到 /arm/motors_ready（来自 motor_init.py）之后才开始转发指令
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

READY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 关节侧限位来自 motor_config*.yaml（与 URDF 一致），所有脚本共用同一份
JOINT_LIMITS = ARM.limits


class ArmJointMapper(Node):
    def __init__(self):
        super().__init__('arm_joint_mapper')
        with open(CONFIG_PATH) as f:
            self.config = yaml.safe_load(f)['motors']

        self.cmd_pub = self.create_publisher(MotionCmd, '/md/motion_command', 10)
        self._ready = False
        self.create_subscription(Bool, '/arm/motors_ready', self._ready_cb, READY_QOS)
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 10)

        self.get_logger().info('等待 /arm/motors_ready ...')

    def _ready_cb(self, msg: Bool):
        if msg.data and not self._ready:
            self._ready = True
            self.get_logger().info('电机就绪，开始映射 joint_states → 电机指令')

    def _joint_state_cb(self, msg: JointState):
        if not self._ready:
            return

        device_ids = []
        target_positions = []
        target_velocities = []
        target_torques = []

        for joint_name, m in self.config.items():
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
    node = ArmJointMapper()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
