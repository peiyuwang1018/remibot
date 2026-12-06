#!/usr/bin/env python3
"""
机械臂电机初始化节点

流程：
  1. 上电后，通过 candle_ros2 注册全部电机
  2. 静置观察 5 秒，确认没有意外转动（安全检查，防止有关节在打滑/下坠）
  3. 调用 /md/zero，把当前姿态设为各电机零点
     ⚠️ 前提：上电时必须先手动把机械臂摆到 URDF 定义的零位姿态，再运行本节点！
  4. 设置 POSITION_PID 模式并使能
  5. 发布 /arm/motors_ready = true，供 arm_joint_mapper.py 等下游节点等待

用法：
  ros2 run <your_pkg> motor_init.py
"""

import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool
from sensor_msgs.msg import JointState
from candle_ros2.srv import AddDevices, Generic, SetMode

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
CONFIG_PATH = str(ARM.path)
SETTLE_TIME = 5.0              # 上电静置观察时间(s)
SETTLE_CHECK_INTERVAL = 0.5    # 静置检查采样间隔(s)
SETTLE_MOVE_THRESHOLD = 0.01   # rad，超过这个位移视为"没有静止"，中止初始化

# 消息持久化QoS：后启动的订阅者（比如arm_joint_mapper.py）也能收到这条消息，
# 不会因为"发布时订阅者还没起来"而错过
READY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class MotorInit(Node):
    def __init__(self):
        super().__init__('motor_init')
        with open(CONFIG_PATH) as f:
            self.config = yaml.safe_load(f)['motors']
        self.motor_ids = [m['id'] for m in self.config.values()]

        self.add_client  = self.create_client(AddDevices, '/md/add_mds')
        self.zero_client = self.create_client(Generic,    '/md/zero')
        self.mode_client = self.create_client(SetMode,    '/md/set_mode')
        self.ena_client  = self.create_client(Generic,    '/md/enable')

        self.ready_pub = self.create_publisher(Bool, '/arm/motors_ready', READY_QOS)

        # ⚠️ 假设 /md/joint_states 的 name 字段是电机ID的字符串形式，
        #    如果candle_ros2实际用的是别的话题名/字段格式，这里要相应调整
        self._last_positions = {}
        self.create_subscription(JointState, '/md/joint_states', self._js_cb, 10)

        self._baseline_positions = None
        self._settle_start = None
        self._settle_timer = None

        self._init_timer = self.create_timer(2.0, self._step1_add)

    def _js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._last_positions[str(name)] = pos

    # ── 初始化链 ──────────────────────────────────────────────────

    def _step1_add(self):
        self._init_timer.cancel()
        self._init_timer.destroy()
        self.get_logger().info(f'1. 注册电机 {self.motor_ids} ...')
        req = AddDevices.Request()
        req.device_ids = self.motor_ids
        self.add_client.wait_for_service()
        self.add_client.call_async(req).add_done_callback(self._step2_settle_start)

    def _step2_settle_start(self, future):
        res = future.result()
        if not all(res.success):
            self.get_logger().error('电机注册失败，检查ID和总线连接！')
            return
        self.get_logger().warn(
            f'2. 请确认机械臂已摆放到URDF零位姿态，接下来{SETTLE_TIME:.0f}秒内请勿触碰...')
        self._settle_start = time.time()
        self._baseline_positions = None
        self._settle_timer = self.create_timer(SETTLE_CHECK_INTERVAL, self._settle_check)

    def _settle_check(self):
        elapsed = time.time() - self._settle_start
        current = dict(self._last_positions)

        if self._baseline_positions is None:
            self._baseline_positions = current
        else:
            for name, pos in current.items():
                base = self._baseline_positions.get(name)
                if base is not None and abs(pos - base) > SETTLE_MOVE_THRESHOLD:
                    self._settle_timer.cancel()
                    self._settle_timer.destroy()
                    self.get_logger().error(
                        f'检测到电机 {name} 运动了 {abs(pos - base):.3f} rad，初始化中止！'
                        f'请手动扶稳机械臂后重新运行本节点。')
                    return

        if elapsed >= SETTLE_TIME:
            self._settle_timer.cancel()
            self._settle_timer.destroy()
            self.get_logger().info('3. 静置确认通过，执行 zero...')
            self._step3_zero()

    def _step3_zero(self):
        req = Generic.Request()
        req.device_ids = self.motor_ids
        self.zero_client.call_async(req).add_done_callback(self._step4_mode)

    def _step4_mode(self, future):
        if not all(future.result().success):
            self.get_logger().error('Zero失败！')
            return
        self.get_logger().info('4. 设置 POSITION_PID 模式...')
        req = SetMode.Request()
        req.device_ids = self.motor_ids
        req.mode = ['POSITION_PID'] * len(self.motor_ids)
        self.mode_client.call_async(req).add_done_callback(self._step5_enable)

    def _step5_enable(self, future):
        if not all(future.result().success):
            self.get_logger().error('设置模式失败！')
            return
        self.get_logger().info('5. 使能电机...')
        req = Generic.Request()
        req.device_ids = self.motor_ids
        self.ena_client.call_async(req).add_done_callback(self._step6_done)

    def _step6_done(self, future):
        if not all(future.result().success):
            self.get_logger().error('使能失败！')
            return
        self.get_logger().info('=== 初始化完成，机械臂就绪 ===')
        self.ready_pub.publish(Bool(data=True))


def main():
    rclpy.init()
    node = MotorInit()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
