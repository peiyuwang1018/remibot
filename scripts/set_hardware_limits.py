#!/usr/bin/env python3
"""
固件层限位保护 —— 绝对防线

原理：MD控制器本身自带 positionLimitMin / positionLimitMax 两个寄存器，
      目前对所有电机都是"实际无限大"，等于完全没设防。
      本脚本把 motor_config.yaml 里各关节的 direction/gear_ratio，
      结合 JOINT_LIMITS（关节侧真实限位）换算成电机侧数值，写入这两个寄存器。

      写入后，电机固件本身会拒绝任何超出这个范围的指令，不依赖任何上层
      软件（ROS节点、脚本）的正确性 —— 哪怕上层代码有bug、进程没杀干净、
      发错了指令，固件这一层都会硬性拒绝，是真正的最后一道防线。

⚠️ 使用前必须先确认 JOINT_LIMITS 和实际 URDF、实际机械限位一致，
   这个脚本只负责"把已确认正确的限位写进固件"，不负责判断限位对不对。

默认是 dry-run（只打印计算结果，不真正写入），确认无误后加 --apply 才会真正执行。

用法：
  python3 set_hardware_limits.py          # 预览，不写入
  python3 set_hardware_limits.py --apply  # 真正写入固件
"""

import sys
import time
import subprocess
import yaml
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_config  # noqa: E402

ARM = arm_config.load()  # REMIBOT_ARM=5dof|6dof, see scripts/arm_config.py
CONFIG_PATH = str(ARM.path)

# 关节侧限位来自 motor_config*.yaml，与 mapper、轨迹桥和 GUI 共用同一份
JOINT_LIMITS = ARM.limits

# 安全余量：固件限位比软件限位（JOINT_LIMITS）再收紧一点，
# 这样正常情况下软件层会先触发裁剪，固件限位只在软件层失效时才真正起作用，
# 不会出现"刚好卡在固件边界上生硬撞停"的情况。
MARGIN_RATIO = 0.95

# ⚠️ 血泪教训（已用实测验证）：J2的固件下限只要写成非负数（试过0.0和0.065，
# 都会导致 calibration status: Error Setup 且clear不掉），必须写成负数
# （实测 -0.001 有效）才能正常工作。0.0 还会被固件当成"禁用限位"的特殊值，
# 静默重置成默认的无限大，更加隐蔽危险。
# 所以规则很简单粗暴但目前唯一验证有效：下限只要 >= 0，一律强制推到负数。
ZERO_AVOID_MARGIN = 0.01


def run_candletool(args):
    result = subprocess.run(['candletool'] + args, capture_output=True, text=True)
    return result.returncode == 0, result.stdout + result.stderr


def read_register(motor_id, register):
    ok, out = run_candletool(['md', '-i', str(motor_id), 'register', 'read', register])
    if not ok:
        return None
    for line in out.splitlines():
        if 'has a value of' in line:
            try:
                return float(line.strip().split('has a value of')[-1])
            except ValueError:
                return None
    return None


def read_register_with_retry(motor_id, register, retries=4, delay=1.5):
    """读取寄存器，失败自动重试。save刚执行完设备可能短暂无响应（需要时间
    把配置写入flash），第一次读失败不代表真的失败，重试几次再下结论。"""
    for attempt in range(retries):
        value = read_register(motor_id, register)
        if value is not None:
            return value
        time.sleep(delay)
    return None


def main():
    apply = '--apply' in sys.argv

    with open(CONFIG_PATH) as f:
        config = yaml.safe_load(f)['motors']

    print(f"{'关节':<8} {'电机ID':<6} {'关节侧限位':<24} {'电机侧限位（含余量）':<24}")
    print('-' * 70)

    plan = []
    for joint_name, m in config.items():
        if joint_name not in JOINT_LIMITS:
            print(f'⚠️ {joint_name} 没有在 JOINT_LIMITS 里定义，跳过')
            continue

        motor_id = m['id']
        sign = m.get('direction', 1)
        gear = m.get('gear_ratio', 1.0)
        jlo, jhi = JOINT_LIMITS[joint_name]

        # 先按方向/减速比换算到电机侧，再排序（sign为负时大小关系会翻转）
        b1 = sign * jlo * gear
        b2 = sign * jhi * gear
        mlo, mhi = sorted([b1, b2])

        # 收紧一点余量（对称地往中心收）
        center = (mlo + mhi) / 2
        half_range = (mhi - mlo) / 2 * MARGIN_RATIO
        mlo_final = center - half_range
        mhi_final = center + half_range

        # 规避固件坑：下限只要是非负数（>=0）就一律强制变负数；
        # 上限只要是非正数（<=0）也同理强制变正数（对称考虑，虽然目前只在下限上实测过）
        note = ''
        if mlo_final >= 0:
            mlo_final = -ZERO_AVOID_MARGIN
            note += ' [min已强制改为负数，规避固件坑]'
        if mhi_final <= 0:
            mhi_final = ZERO_AVOID_MARGIN
            note += ' [max已强制改为正数，规避固件坑]'

        plan.append((joint_name, motor_id, mlo_final, mhi_final))
        print(f'{joint_name:<8} {motor_id:<6} '
              f'[{jlo:.3f}, {jhi:.3f}]{"":<8} '
              f'[{mlo_final:.3f}, {mhi_final:.3f}]{note}')

    if not apply:
        print('\n（预览模式，未写入。确认无误后加 --apply 参数真正写入固件）')
        return

    print('\n=== 开始写入固件 ===')
    for joint_name, motor_id, mlo, mhi in plan:
        ok1, out1 = run_candletool(['md', '-i', str(motor_id), 'register', 'write',
                                     'positionLimitMin', f'{mlo:.6f}'])
        ok2, out2 = run_candletool(['md', '-i', str(motor_id), 'register', 'write',
                                     'positionLimitMax', f'{mhi:.6f}'])
        ok3, _ = run_candletool(['md', '-i', str(motor_id), 'save'])

        # save刚执行完，设备短暂无法响应CAN请求是正常现象（昨天已经踩过这个坑），
        # 先等一下，再用带重试的方式读回验证，不要一次失败就下结论
        time.sleep(2.0)
        readback_min = read_register_with_retry(motor_id, 'positionLimitMin')
        readback_max = read_register_with_retry(motor_id, 'positionLimitMax')
        min_ok = readback_min is not None and abs(readback_min - mlo) < 1e-3
        max_ok = readback_max is not None and abs(readback_max - mhi) < 1e-3

        status = '✅' if (ok1 and ok2 and ok3 and min_ok and max_ok) else '❌'
        print(f'{status} {joint_name} (ID={motor_id}): '
              f'min写入{mlo:.3f}/实读{readback_min} '
              f'max写入{mhi:.3f}/实读{readback_max}')
        if not (min_ok and max_ok):
            print(f'   ⚠️ 读回值和写入值不一致！可能又踩到固件坑，不要假设这次生效了，'
                  f'请手动用 candletool md -i {motor_id} info 确认实际状态。')
        if not (ok1 and ok2 and ok3):
            print(f'   详细输出:\n{out1}\n{out2}')


if __name__ == '__main__':
    main()