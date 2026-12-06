#!/bin/bash
# 按"关节语言"调参测试 —— 自动从 motor_config.yaml 读取 direction/gear_ratio 做换算，
# 用URDF正方向的角度直接发指令，不用自己心算符号。
# 换算公式：motor_target = direction * joint_target / gear_ratio（除法！）
# 实测确认：电机侧转动幅度 < 输出侧转动幅度（大齿轮在电机侧、小齿轮在输出侧）
#
# 用法：
#   ./tune_joint.sh <关节名> <寄存器设置|-> <模式> <关节侧目标值> [时长秒，默认4] [关节侧最小值] [关节侧最大值]
#
# 参数全部是"关节语言"（URDF定义的rad单位），不用再管电机侧符号/减速比。
#
# 示例（用URDF正方向 0.1rad 测试 joint4，安全范围限定在 -0.2~0.2rad）：
#   ./tune_joint.sh joint4 "motorVelPidKp=3.0,motorVelPidKi=0" VELOCITY_PID 0.1 4 -0.2 0.2

set -e

# 机械臂由 REMIBOT_ARM=5dof|6dof 选择（或 REMIBOT_MOTOR_CONFIG 指定文件），见 scripts/arm_config.py
CONFIG_PATH=$(python3 -c "import sys; sys.path.insert(0, '$(dirname "$0")'); import arm_config; print(arm_config.config_path())")
TUNE_SCRIPT="$(dirname "$0")/tune_motor.sh"

JOINT=$1
REGS=$2
MODE=$3
JOINT_TARGET=$4
DURATION=${5:-4}
JOINT_MIN=$6
JOINT_MAX=$7

if [ -z "$JOINT" ] || [ -z "$REGS" ] || [ -z "$MODE" ] || [ -z "$JOINT_TARGET" ]; then
    echo "用法: ./tune_joint.sh <关节名> <寄存器设置|-> <POSITION_PID|VELOCITY_PID> <关节侧目标值> [时长秒] [关节侧最小值] [关节侧最大值]"
    exit 1
fi

# 用python读取yaml，做换算，输出：电机ID 电机侧目标 [电机侧最小 电机侧最大]
RESULT=$(python3 - "$CONFIG_PATH" "$JOINT" "$JOINT_TARGET" "$JOINT_MIN" "$JOINT_MAX" <<'PYEOF'
import sys, yaml

config_path, joint, target, jmin, jmax = sys.argv[1:6]
with open(config_path) as f:
    config = yaml.safe_load(f)['motors']

if joint not in config:
    print(f"ERROR: 找不到关节 {joint}", file=sys.stderr)
    sys.exit(1)

m = config[joint]
motor_id = m['id']
sign = m.get('direction', 1)
gear = m.get('gear_ratio', 1.0)

# ⚠️ 实测确认：电机转动幅度 < 输出端转动幅度（大齿轮在电机侧、小齿轮在输出侧），
# 所以是除法，不是乘法！之前一直用乘法是反的。
motor_target = sign * float(target) / gear

out = f"{motor_id} {motor_target:.6f}"

if jmin and jmax:
    b1 = sign * float(jmin) / gear
    b2 = sign * float(jmax) / gear
    motor_min, motor_max = sorted([b1, b2])
    out += f" {motor_min:.6f} {motor_max:.6f}"

print(out)
PYEOF
)

if [[ "$RESULT" == ERROR* ]]; then
    echo "$RESULT"
    exit 1
fi

read -r MOTOR_ID MOTOR_TARGET MOTOR_MIN MOTOR_MAX <<< "$RESULT"

echo "=== 换算结果 ==="
echo "  关节: $JOINT → 电机ID: $MOTOR_ID"
echo "  关节侧目标 $JOINT_TARGET  →  电机侧目标 $MOTOR_TARGET"
if [ -n "$MOTOR_MIN" ]; then
    echo "  关节侧安全范围 [$JOINT_MIN, $JOINT_MAX]  →  电机侧安全范围 [$MOTOR_MIN, $MOTOR_MAX]"
fi
echo ""

if [ -n "$MOTOR_MIN" ]; then
    "$TUNE_SCRIPT" "$MOTOR_ID" "$REGS" "$MODE" "$MOTOR_TARGET" "$DURATION" "$MOTOR_MIN" "$MOTOR_MAX"
else
    "$TUNE_SCRIPT" "$MOTOR_ID" "$REGS" "$MODE" "$MOTOR_TARGET" "$DURATION"
fi