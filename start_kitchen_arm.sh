#!/bin/bash
set -euo pipefail

SESSION="kitchen_arm"
WS="${HOME}/kitchen_arm_ws"
MOTOR_WS="${HOME}/motor_test_ws"
PYTHON="/usr/bin/python3"
PROFILE="${1:-hardware}"
DRY_RUN="${REMIBOT_TMUX_DRY_RUN:-false}"
# Arm: REMIBOT_ARM=5dof (default) or 6dof, e.g. REMIBOT_ARM=6dof ./start_kitchen_arm.sh mock
ARM="${REMIBOT_ARM:-5dof}"
case "${ARM}" in
    5dof) MOTOR_CONFIG="${WS}/scripts/motor_config.yaml"; MOVEIT_PKG="kitchen_arm_moveit_config"; POSES_NAME="poses.yaml" ;;
    6dof) MOTOR_CONFIG="${WS}/scripts/motor_config_6dof.yaml"; MOVEIT_PKG="remibot6_moveit_config"; POSES_NAME="poses_6dof.yaml" ;;
    *) echo "REMIBOT_ARM must be 5dof or 6dof, got ${ARM}" >&2; exit 2 ;;
esac

PROFILE_OUTPUT="$(
    PYTHONPATH="${WS}/src/remibot_bringup" "${PYTHON}" - "${PROFILE}" <<'PY'
import sys

from remibot_bringup.profile import get_profile, simulated_drives

try:
    selected = get_profile(sys.argv[1])
except ValueError as exc:
    print(exc, file=sys.stderr)
    raise SystemExit(2)

selected["simulated_drives"] = simulated_drives(selected)
for key, value in selected.items():
    if isinstance(value, bool):
        value = "true" if value else "false"
    print(f"{key}={value}")
PY
)"

declare -A FLAGS
while IFS="=" read -r key value; do
    FLAGS["${key}"]="${value}"
done <<< "${PROFILE_OUTPUT}"

enabled() {
    [[ "${FLAGS[$1]}" == "true" ]]
}

KITCHEN_PREFIX="source /opt/ros/humble/setup.bash && source ${WS}/install/setup.bash && export REMIBOT_ARM=${ARM} REMIBOT_MOTOR_CONFIG=${MOTOR_CONFIG} REMIBOT_WS=${WS}"
if [[ "${FLAGS[simulated_drives]}" == "true" ]]; then
    # Mock recordings stay apart from the arm's: ~/remibot_teach_mock unless set.
    MOCK_TEACH_DIR="${REMIBOT_TEACH_DIR:-${HOME}/remibot_teach_mock}"
    KITCHEN_PREFIX="${KITCHEN_PREFIX} && export REMIBOT_TEACH_DIR=${MOCK_TEACH_DIR}"
    echo "Mock profile: recordings go to ${MOCK_TEACH_DIR}"
fi
MOTOR_PREFIX="${KITCHEN_PREFIX} && source ${MOTOR_WS}/install/setup.bash"
GUI_SOFTWARE_ENV="export LIBGL_ALWAYS_SOFTWARE=1 QT_OPENGL=software QT_QUICK_BACKEND=software QTWEBENGINE_CHROMIUM_FLAGS='--disable-gpu --disable-gpu-compositing --disable-features=Vulkan'"
PANE_COUNT=0
PANE_LABELS=()

if [[ "${DRY_RUN}" != "true" ]]; then
    # Kills the old session and leftover background ROS processes, which would
    # otherwise hold the CANdle ("Resource busy") or duplicate publishers.
    bash "${WS}/scripts/stop_kitchen_arm.sh" || true
fi

add_pane() {
    local label="$1"
    local command="$2"
    local pane_id
    if [[ "${DRY_RUN}" != "true" ]]; then
        if (( PANE_COUNT == 0 )); then
            tmux new-session -d -s "${SESSION}" -x 220 -y 50
            pane_id="$(tmux display-message -p -t "${SESSION}" '#{pane_id}')"
        else
            pane_id="$(tmux split-window -P -F '#{pane_id}' -t "${SESSION}")"
            tmux select-layout -t "${SESSION}" tiled >/dev/null
        fi
    fi
    PANE_LABELS+=("${label}")
    PANE_COUNT=$((PANE_COUNT + 1))
    if [[ "${DRY_RUN}" == "true" ]]; then
        printf "PLAN pane=%d label=%s command=%s\n" \
            "${PANE_COUNT}" "${label}" "${command}"
    else
        tmux select-pane -t "${pane_id}" -T "${PANE_COUNT}: ${label}"
        tmux send-keys -t "${pane_id}" "${command}" Enter
    fi
}

echo "Active profile: ${PROFILE} | arm: ${ARM}"
echo "Controller: ${FLAGS[controller_type]} | GUI backend: ${FLAGS[gui_backend]}"

if enabled start_moveit; then
    case "${FLAGS[controller_type]}" in
        fake_hardware)
            MOVEIT_COMMAND="${KITCHEN_PREFIX} && ros2 launch ${MOVEIT_PKG} demo.launch.py"
            ;;
        mujoco)
            echo "WARNING: MuJoCo bridge is deferred; preview uses fake_hardware."
            MOVEIT_COMMAND="${KITCHEN_PREFIX} && ros2 launch ${MOVEIT_PKG} demo.launch.py"
            ;;
        candle|none)
            MOVEIT_COMMAND="${KITCHEN_PREFIX} && (ros2 launch ${MOVEIT_PKG} rsp.launch.py &) && (ros2 launch ${MOVEIT_PKG} static_virtual_joint_tfs.launch.py &) && (ros2 launch ${MOVEIT_PKG} moveit_rviz.launch.py &) && ros2 launch ${MOVEIT_PKG} move_group.launch.py"
            ;;
    esac
    add_pane "MoveIt (${FLAGS[controller_type]})" "${MOVEIT_COMMAND}"
fi

if enabled start_candle && enabled start_motor_init; then
    add_pane "CANdle + motor init" \
        "${MOTOR_PREFIX} && echo '启动 CANdle + motor init...' && (ros2 run candle_ros2 candle_container &) && sleep 2 && ${PYTHON} ${WS}/scripts/motor_init.py"
elif enabled start_candle; then
    add_pane "CANdle" \
        "${MOTOR_PREFIX} && echo '启动 CANdle...' && ros2 run candle_ros2 candle_container"
elif enabled start_motor_init; then
    add_pane "Motor init" \
        "${MOTOR_PREFIX} && echo '启动 motor init...' && ${PYTHON} ${WS}/scripts/motor_init.py"
fi

if enabled start_arm_feedback_bridge; then
    add_pane "Arm feedback bridge" \
        "${MOTOR_PREFIX} && sleep 8 && echo '启动真实反馈桥...' && ${PYTHON} ${WS}/scripts/arm_feedback_bridge.py"
fi

if enabled start_gui && [[ "${FLAGS[gui_backend]}" =~ ^ros2(_state)?$ ]]; then
    add_pane "Visualization renderer" \
        "${KITCHEN_PREFIX} && sleep 1.5 && echo '启动 visualization_renderer...' && ros2 run remibot_console visualization_renderer"
fi

if enabled start_mapper && enabled start_trajectory_bridge; then
    add_pane "Mapper + trajectory bridge" \
        "${MOTOR_PREFIX} && echo '启动 mapper + trajectory bridge...' && (sleep 10 && ${PYTHON} ${WS}/scripts/trajectory_bridge.py &) && sleep 12 && ${PYTHON} ${WS}/scripts/arm_joint_mapper_filtered.py"
elif enabled start_mapper; then
    add_pane "Arm mapper (filtered)" \
        "${MOTOR_PREFIX} && sleep 12 && echo '启动 Arm mapper (filtered)...' && ${PYTHON} ${WS}/scripts/arm_joint_mapper_filtered.py"
elif enabled start_trajectory_bridge; then
    add_pane "Trajectory bridge" \
        "${KITCHEN_PREFIX} && sleep 10 && echo '启动 trajectory bridge...' && ${PYTHON} ${WS}/scripts/trajectory_bridge.py"
fi

if enabled start_mapper; then
    add_pane "Teach controller" \
        "${MOTOR_PREFIX} && sleep 13 && echo '启动 teach controller...' && ${PYTHON} ${WS}/scripts/teach_controller.py"
elif enabled simulated_drives; then
    add_pane "Mock drives (no CANdle)" \
        "${KITCHEN_PREFIX} && sleep 6 && echo '启动 mock drives（MoveIt fake hardware 代替驱动）...' && ${PYTHON} ${WS}/scripts/mock_drives.py"
fi

if enabled start_joy_node; then
    add_pane "Joy node" \
        "source /opt/ros/humble/setup.bash && sleep 9 && echo '启动手柄节点...' && ros2 run joy joy_node --ros-args -p device_id:=0"
fi

if enabled start_joy_arm_control; then
    add_pane "Joy arm control" \
        "${KITCHEN_PREFIX} && sleep 10 && echo '启动手柄控制...' && ${PYTHON} ${WS}/scripts/joy_arm_control.py"
fi

if enabled start_state_manager; then
    STATE_PREFIX="${MOTOR_PREFIX}"
    if enabled simulated_drives; then
        STATE_PREFIX="${KITCHEN_PREFIX}"
    fi
    add_pane "System state manager" \
        "${STATE_PREFIX} && sleep 15 && echo '启动 system_state_manager...' && ros2 run remibot_console system_state_manager --ros-args -p poses_file:=${WS}/src/remibot_bringup/config/${POSES_NAME} -p simulated_drives:=${FLAGS[simulated_drives]}"
fi

if enabled start_kitchen_scene; then
    add_pane "Kitchen scene" \
        "${KITCHEN_PREFIX} && sleep 8 && echo '加载厨房场景...' && ${PYTHON} ${WS}/scripts/kitchen_scene.py"
fi

if enabled start_recorder; then
    add_pane "Data recorder" \
        "${KITCHEN_PREFIX} && sleep 2 && echo '启动数据记录器...' && ros2 run remibot_console data_recorder --ros-args -p output_dir:=${WS}/data/recordings"
fi

if enabled start_gui; then
    GUI_DELAY=10
    if enabled start_state_manager; then
        GUI_DELAY=18
    fi
    GUI_EXTRA_ARGS=""
    if [[ "${REMIBOT_EDITOR:-1}" =~ ^(0|false|off|no)$ ]]; then
        GUI_EXTRA_ARGS=" --no-editor"
    fi
    add_pane "GUI (${FLAGS[gui_backend]})" \
        "${GUI_SOFTWARE_ENV} && ${KITCHEN_PREFIX} && sleep ${GUI_DELAY} && echo '启动操作台 GUI...' && ros2 run remibot_console kitchen_arm_gui --backend ${FLAGS[gui_backend]}${GUI_EXTRA_ARGS}"
fi

if (( PANE_COUNT == 0 )); then
    echo "Profile ${PROFILE} does not enable any tmux pane." >&2
    exit 2
fi

echo "========================================="
echo "   Kitchen Arm 启动中（tmux session）"
echo "   Active profile: ${PROFILE}"
echo "   窗格布局（tmux tiled）："
for ((index = 0; index < PANE_COUNT; index += 2)); do
    left="${PANE_LABELS[index]}"
    right=""
    left_number=$((index + 1))
    right_number=0
    if (( index + 1 < PANE_COUNT )); then
        right="${PANE_LABELS[index + 1]}"
        right_number=$((index + 2))
    fi
    if (( right_number > 0 )); then
        printf "   [%02d %-25s] [%02d %-25s]\n" \
            "${left_number}" "${left}" "${right_number}" "${right}"
    else
        printf "   [%02d %-25s]\n" "${left_number}" "${left}"
    fi
done
echo "   Ctrl+B 方向键 切换窗格"
echo "   Ctrl+B D      退出但保持运行"
echo "========================================="
if [[ "${DRY_RUN}" == "true" ]]; then
    echo "Dry run complete: ${PANE_COUNT} pane(s)."
else
    tmux attach-session -t "${SESSION}"
fi
