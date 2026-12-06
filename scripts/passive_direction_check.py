#!/usr/bin/env python3
"""
电机转向标定 —— 被动读取版（零风险）

原理：把电机切到禁用状态（线圈短接，只有阻尼，无主动力矩），
      人手转动关节，脚本只读编码器数值变化，不发任何位置/力矩指令。
      全程电机不主动出力，不存在顶死结构的风险。

前提：
  - motor_init.py 已经跑完（电机已注册、已 zero）
  - 本脚本会一次性把全部关节切到 disable 状态，全程保持禁用，逐个测试时
    其余关节也不会有主动力矩，避免相互干扰；但这意味着机械臂没有任何支撑，
    可能因自重下垂，测试时请用手扶稳
  - 标定完成后关节位置不再是zero点，跑完本脚本后需要手动把机械臂摆回零位，
    重新运行一次 motor_init.py（会重新zero并把全部关节重新使能）
"""

import re
import time
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from candle_ros2.srv import Generic

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
CONFIG_PATH = str(ARM.path)
OBSERVE_TIME = 5.0   # 每个关节观察窗口(s)，这段时间内你用手转动它
MOVE_THRESHOLD = 0.01  # rad，超过这个变化量才认为"确实转动了"，否则视为没检测到移动


def set_direction(text, joint_name, sign):
    """Replace the direction value inside one joint's block of motor_config*.yaml."""
    pattern = re.compile(rf'(^  {re.escape(joint_name)}:\n(?:    .*\n)*?    direction: )-?\d+', re.M)
    new, count = pattern.subn(rf'\g<1>{int(sign)}', text, count=1)
    if count != 1:
        raise ValueError(f'{joint_name}: no direction line found')
    return new


class PassiveDirectionCheck(Node):
    def __init__(self):
        super().__init__('passive_direction_check')
        with open(CONFIG_PATH) as f:
            self.config = yaml.safe_load(f)

        self.disable_client = self.create_client(Generic, '/md/disable')
        self.enable_client  = self.create_client(Generic, '/md/enable')

        self._last_positions = {}
        self.create_subscription(JointState, '/md/joint_states', self._js_cb, 10)

        self.results = {}

    def _js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._last_positions[str(name)] = pos

    def _get_pos(self, motor_id):
        # /md/joint_states 的 name 字段格式是 "Joint <id>"，且同一ID可能出现两次
        # （两路数据源，比如内部/辅助编码器），取第一个匹配到的即可
        target = f'Joint {motor_id}'
        return self._last_positions.get(target)

    def check_all(self):
        all_ids = [m['id'] for m in self.config['motors'].values()]
        print(f'\n=== 先禁用全部关节 {all_ids}，避免测试过程中相互干扰 ===')
        print('⚠️ 全部关节失能后，机械臂没有任何主动力矩支撑，可能会因自重下垂，'
              '请准备好用手扶稳需要支撑的部位。')
        input('确认已准备好，按回车开始...')
        for motor_id in all_ids:
            self._disable(motor_id)

        for joint_name, m in self.config['motors'].items():
            self._check_one(joint_name, m)
        self._save()
        print('\n=== 全部标定完成 ===')
        print('⚠️ 关节位置已经不在零位了，请手动把机械臂摆回零位姿态，'
              '然后重新运行 motor_init.py 重新 zero 一次。')

    def _disable(self, motor_id):
        req = Generic.Request()
        req.device_ids = [motor_id]
        future = self.disable_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        return future.result() is not None and all(future.result().success)

    def _enable(self, motor_id):
        req = Generic.Request()
        req.device_ids = [motor_id]
        future = self.enable_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        return future.result() is not None and all(future.result().success)

    def _check_one(self, joint_name, m):
        motor_id = m['id']

        print(f'\n=== 标定 {joint_name} (电机ID={motor_id}) ===')
        print(f'  该关节已禁用（其余关节同样保持禁用状态，避免相互干扰）。')
        input(f'  请准备好，即将开始{OBSERVE_TIME:.0f}秒观察窗口，'
              f'按回车后请朝 URDF 正方向轻轻转动这个关节一小段角度，然后回车结束...')

        baseline = self._get_pos(motor_id)
        if baseline is None:
            print(f'  ⚠️ 没有收到 {motor_id} 的位置反馈，检查 /md/joint_states 话题和字段格式')
            return

        t0 = time.time()
        last_print = 0.0
        while True:
            rclpy.spin_once(self, timeout_sec=0.1)
            current = self._get_pos(motor_id)
            if current is not None and time.time() - last_print > 0.3:
                delta = current - baseline
                print(f'    当前位置: {current:.4f} rad   (相对起始变化: {delta:+.4f})')
                last_print = time.time()
            # 允许提前手动结束这一步，但这里用简单轮询无法读键盘不阻塞，
            # 所以固定用 OBSERVE_TIME 窗口，请在这段时间内完成转动动作
            if time.time() - t0 > OBSERVE_TIME:
                break

        final = self._get_pos(motor_id)
        delta = final - baseline

        if abs(delta) < MOVE_THRESHOLD:
            print(f'  ⚠️ 没有检测到明显移动（变化 {delta:.4f} < {MOVE_THRESHOLD}），'
                  f'可能没转到位或者反馈没更新，重新再试一次这个关节。')
            input('  按回车重试...')
            self._check_one(joint_name, m)
            return

        sign = 1 if delta > 0 else -1
        self.results[joint_name] = sign
        self.config['motors'][joint_name]['direction'] = sign
        print(f'  {joint_name}: 编码器变化 {delta:+.4f} rad → direction = {sign}')

    def _save(self):
        # 只改各关节的 direction 行，保留文件里的注释（例如六轴的“待实机确认”说明）
        text = Path(CONFIG_PATH).read_text(encoding='utf-8')
        for name, sign in self.results.items():
            text = set_direction(text, name, sign)
        Path(CONFIG_PATH).write_text(text, encoding='utf-8')
        print(f'\n已写回 {CONFIG_PATH}：')
        for name, sign in self.results.items():
            print(f'  {name}: direction = {sign}')


def main():
    rclpy.init()
    node = PassiveDirectionCheck()
    time.sleep(1.0)  # 等话题/服务连接建立
    node.check_all()
    rclpy.shutdown()


if __name__ == '__main__':
    main()