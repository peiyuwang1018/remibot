from __future__ import annotations

import os
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from remibot_bringup.profile import PROFILE_NAMES, get_profile, simulated_drives


PROFILE_VALUE = "profile"
GUI_SOFTWARE_RENDERING_ENV = {
    "LIBGL_ALWAYS_SOFTWARE": "1",
    "QT_OPENGL": "software",
    "QT_QUICK_BACKEND": "software",
    "QTWEBENGINE_CHROMIUM_FLAGS": (
        "--disable-gpu --disable-gpu-compositing --disable-features=Vulkan"
    ),
}
TRUE_VALUES = {"1", "true", "yes", "on"}
FALSE_VALUES = {"0", "false", "no", "off"}
LEGACY_OVERRIDES = {
    "start_joy_node": "start_joy",
    "start_mapper": "start_joint4_mapper",
    "start_joy_arm_control": "start_joy_control",
    "start_kitchen_scene": "start_scene",
}
# arm:=5dof|6dof selects the joint table (scripts/arm_config.py), the MoveIt package
# and the named poses. Every process started here gets REMIBOT_ARM,
# REMIBOT_MOTOR_CONFIG and REMIBOT_WS, so scripts, state manager and GUI agree.
ARMS = {
    "5dof": {"motor_config": "motor_config.yaml", "moveit": "kitchen_arm_moveit_config", "poses": "poses.yaml"},
    "6dof": {"motor_config": "motor_config_6dof.yaml", "moveit": "remibot6_moveit_config", "poses": "poses_6dof.yaml"},
}
MOTOR_INIT_DELAY_SEC = 2.0
KITCHEN_SCENE_DELAY_SEC = 8.0
ARM_FEEDBACK_BRIDGE_DELAY_SEC = 8.0
JOY_NODE_DELAY_SEC = 9.0
TRAJECTORY_BRIDGE_DELAY_SEC = 10.0
MAPPER_DELAY_SEC = 12.0
STATE_MANAGER_DELAY_SEC = 15.0
HARDWARE_GUI_DELAY_SEC = 18.0


def _source_prefix(workspace: Path) -> str:
    ros_distro = os.environ.get("ROS_DISTRO", "humble")
    return (
        f"source {shlex.quote(f'/opt/ros/{ros_distro}/setup.bash')} && "
        f"source {shlex.quote(str(workspace / 'install' / 'setup.bash'))}"
    )


def _parse_bool(value: str, argument_name: str) -> bool:
    normalized = value.strip().lower()
    if normalized in TRUE_VALUES:
        return True
    if normalized in FALSE_VALUES:
        return False
    raise ValueError(
        f"Launch argument {argument_name!r} must be true or false, got {value!r}"
    )


def _resolve_flag(context, profile: dict, flag_name: str) -> bool:
    value = LaunchConfiguration(flag_name).perform(context)
    if value != PROFILE_VALUE:
        return _parse_bool(value, flag_name)
    legacy_name = LEGACY_OVERRIDES.get(flag_name)
    if legacy_name:
        legacy_value = LaunchConfiguration(legacy_name).perform(context)
        if legacy_value:
            return _parse_bool(legacy_value, legacy_name)
    return bool(profile[flag_name])


def _resolve_choice(context, profile: dict, name: str, allowed: set[str]) -> str:
    value = LaunchConfiguration(name).perform(context)
    if value == PROFILE_VALUE:
        value = str(profile[name])
    if value not in allowed:
        choices = ", ".join(sorted(allowed))
        raise ValueError(f"Launch argument {name!r} must be one of: {choices}")
    return value


def _script_process(
    prefix: str,
    python_executable: str,
    script_path: Path,
) -> ExecuteProcess:
    return ExecuteProcess(
        cmd=[
            "bash",
            "-lc",
            f"{prefix} && {shlex.quote(python_executable)} "
            f"{shlex.quote(str(script_path))}",
        ],
        output="screen",
    )


def _moveit_actions(controller_type: str, moveit_package: str = "kitchen_arm_moveit_config") -> list:
    moveit_share = Path(get_package_share_directory(moveit_package))
    launch_dir = moveit_share / "launch"
    if controller_type == "fake_hardware":
        launch_names = ["demo.launch.py"]
    else:
        # The candle path uses trajectory_bridge as the action server. Loading
        # MoveIt without demo.launch.py avoids starting a fake controller_manager.
        launch_names = [
            "rsp.launch.py",
            "static_virtual_joint_tfs.launch.py",
            "move_group.launch.py",
            "moveit_rviz.launch.py",
        ]
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / launch_name))
        )
        for launch_name in launch_names
    ]


def _system_actions(context, *_args, **_kwargs):
    profile_name = LaunchConfiguration("profile").perform(context)
    profile = get_profile(profile_name)
    kitchen_ws = Path(LaunchConfiguration("kitchen_ws").perform(context)).expanduser()
    motor_ws = Path(LaunchConfiguration("motor_ws").perform(context)).expanduser()
    python_executable = LaunchConfiguration("python_executable").perform(context)
    scripts_dir = kitchen_ws / "scripts"
    arm_name = LaunchConfiguration("arm").perform(context).strip().lower()
    if arm_name not in ARMS:
        raise ValueError(f"Launch argument 'arm' must be one of {sorted(ARMS)}, got {arm_name!r}")
    arm = ARMS[arm_name]
    motor_config = scripts_dir / arm["motor_config"]
    poses_file = (
        Path(get_package_share_directory("remibot_bringup"))
        / "config"
        / arm["poses"]
    )
    arm_env = {
        "REMIBOT_ARM": arm_name,
        "REMIBOT_MOTOR_CONFIG": str(motor_config),
        "REMIBOT_WS": str(kitchen_ws),
    }

    flags = {
        name: _resolve_flag(context, profile, name)
        for name in (
            "start_moveit",
            "start_candle",
            "start_motor_init",
            "start_mapper",
            "start_trajectory_bridge",
            "start_arm_feedback_bridge",
            "start_joy_node",
            "start_joy_arm_control",
            "start_kitchen_scene",
            "start_recorder",
            "start_gui",
            "start_state_manager",
        )
    }
    gui_backend = _resolve_choice(
        context, profile, "gui_backend", {"mock", "none", "ros2", "ros2_state"}
    )
    controller_type = _resolve_choice(
        context,
        profile,
        "controller_type",
        {"candle", "fake_hardware", "mujoco", "none"},
    )
    start_renderer_value = LaunchConfiguration("start_renderer").perform(context)
    start_renderer = (
        flags["start_gui"] and gui_backend in {"ros2", "ros2_state"}
        if start_renderer_value == PROFILE_VALUE
        else _parse_bool(start_renderer_value, "start_renderer")
    )
    start_rviz_capture = _parse_bool(
        LaunchConfiguration("start_rviz_capture").perform(context),
        "start_rviz_capture",
    )

    logger = get_logger("remibot_bringup.profile")
    logger.info(f"Using Remibot profile: {profile_name}, arm: {arm_name} ({motor_config})")
    if flags["start_gui"] and gui_backend == "none":
        raise ValueError(
            "start_gui=true requires gui_backend=ros2, ros2_state, or mock"
        )
    effective_controller = controller_type
    if controller_type == "mujoco":
        logger.warning(
            "The preview MuJoCo controller bridge is deferred to Iteration 3b; "
            "falling back to fake_hardware (mock_components/GenericSystem)."
        )
        effective_controller = "fake_hardware"

    simulated = simulated_drives(
        {"start_state_manager": flags["start_state_manager"], "controller_type": effective_controller}
    )
    kitchen_prefix = _source_prefix(kitchen_ws) + "".join(
        f" && export {key}={shlex.quote(value)}" for key, value in arm_env.items()
    )
    mock_env = {}
    if simulated:
        # Mock recordings stay apart from the arm's.
        mock_dir = os.environ.get("REMIBOT_TEACH_DIR") or str(Path.home() / "remibot_teach_mock")
        mock_env = {"REMIBOT_TEACH_DIR": mock_dir}
        kitchen_prefix = f"{kitchen_prefix} && export REMIBOT_TEACH_DIR={shlex.quote(mock_dir)}"
    motor_prefix = (
        f"{kitchen_prefix} && source "
        f"{shlex.quote(str(motor_ws / 'install' / 'setup.bash'))}"
    )
    actions = [SetEnvironmentVariable(key, value) for key, value in arm_env.items()]

    if profile_name == "hardware":
        logger.info(
            "Hardware startup schedule: t+0 MoveIt/CANdle; "
            "t+1.5 visualization_renderer; t+2 motor_init/recorder; "
            "t+8 scene/arm_feedback_bridge; t+9 joy; "
            "t+10 trajectory_bridge; t+12 mapper; "
            "t+15 system_state_manager; t+18 GUI"
        )

    if flags["start_moveit"]:
        actions.extend(_moveit_actions(effective_controller, arm["moveit"]))
    if flags["start_candle"]:
        actions.append(
            ExecuteProcess(
                cmd=[
                    "bash",
                    "-lc",
                    f"{motor_prefix} && ros2 run candle_ros2 candle_container",
                ],
                output="screen",
            )
        )
    if flags["start_motor_init"]:
        actions.append(
            TimerAction(
                period=MOTOR_INIT_DELAY_SEC,
                actions=[
                    _script_process(
                        motor_prefix,
                        python_executable,
                        scripts_dir / "motor_init.py",
                    )
                ],
            )
        )
    if flags["start_arm_feedback_bridge"]:
        actions.append(
            TimerAction(
                period=ARM_FEEDBACK_BRIDGE_DELAY_SEC,
                actions=[
                    _script_process(
                        motor_prefix,
                        python_executable,
                        scripts_dir / "arm_feedback_bridge.py",
                    )
                ],
            )
        )
    if flags["start_joy_node"]:
        actions.append(
            TimerAction(
                period=JOY_NODE_DELAY_SEC,
                actions=[
                    Node(
                        package="joy",
                        executable="joy_node",
                        parameters=[{"device_id": 0}],
                        output="screen",
                    )
                ],
            )
        )
    if flags["start_mapper"]:
        actions.append(
            TimerAction(
                period=MAPPER_DELAY_SEC,
                actions=[
                    _script_process(
                        motor_prefix,
                        python_executable,
                        scripts_dir / "arm_joint_mapper_filtered.py",
                    )
                ],
            )
        )
        # Drag teaching (IMPEDANCE at home only); idle until the state manager
        # asks it to enter. It takes over /md/motion_command while active.
        actions.append(
            TimerAction(
                period=MAPPER_DELAY_SEC + 1.0,
                actions=[
                    _script_process(
                        motor_prefix,
                        python_executable,
                        scripts_dir / "teach_controller.py",
                    )
                ],
            )
        )
    if simulated and not flags["start_mapper"]:
        # Mock profile: motors_ready, joystick jog forwarding and the teach services
        # on MoveIt's fake hardware instead of the drives.
        actions.append(
            TimerAction(
                period=6.0,
                actions=[
                    _script_process(
                        kitchen_prefix,
                        python_executable,
                        scripts_dir / "mock_drives.py",
                    )
                ],
            )
        )
    if flags["start_trajectory_bridge"]:
        actions.append(
            TimerAction(
                period=TRAJECTORY_BRIDGE_DELAY_SEC,
                actions=[
                    _script_process(
                        kitchen_prefix,
                        python_executable,
                        scripts_dir / "trajectory_bridge.py",
                    )
                ],
            )
        )
    if flags["start_joy_arm_control"]:
        actions.append(
            TimerAction(
                period=10.0,
                actions=[
                    _script_process(
                        kitchen_prefix,
                        python_executable,
                        scripts_dir / "joy_arm_control.py",
                    )
                ],
            )
        )
    if flags["start_kitchen_scene"]:
        actions.append(
            TimerAction(
                period=KITCHEN_SCENE_DELAY_SEC,
                actions=[
                    _script_process(
                        kitchen_prefix,
                        python_executable,
                        scripts_dir / "kitchen_scene.py",
                    )
                ],
            )
        )
    if start_renderer:
        actions.append(
            TimerAction(
                period=1.5,
                actions=[
                    Node(
                        package="remibot_console",
                        executable="visualization_renderer",
                        output="screen",
                    )
                ],
            )
        )
    if start_rviz_capture:
        actions.append(
            TimerAction(
                period=6.0,
                actions=[
                    Node(
                        package="remibot_console",
                        executable="rviz_capture_renderer",
                        output="screen",
                    )
                ],
            )
        )
    if flags["start_recorder"]:
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    Node(
                        package="remibot_console",
                        executable="data_recorder",
                        parameters=[
                            {"output_dir": str(kitchen_ws / "data" / "recordings")}
                        ],
                        output="screen",
                    )
                ],
            )
        )
    if flags["start_state_manager"]:
        actions.append(
            TimerAction(
                period=STATE_MANAGER_DELAY_SEC,
                actions=[
                    Node(
                        package="remibot_console",
                        executable="system_state_manager",
                        parameters=[
                            {
                                "poses_file": str(poses_file),
                                "simulated_drives": simulated,
                            }
                        ],
                        additional_env=mock_env,
                        output="screen",
                    )
                ],
            )
        )
    if flags["start_gui"]:
        gui_delay = (
            HARDWARE_GUI_DELAY_SEC
            if flags["start_state_manager"]
            else 2.0
        )
        actions.append(
            TimerAction(
                period=gui_delay,
                actions=[
                    Node(
                        package="remibot_console",
                        executable="kitchen_arm_gui",
                        arguments=["--backend", gui_backend],
                        additional_env={**GUI_SOFTWARE_RENDERING_ENV, **mock_env},
                        output="screen",
                    )
                ],
            )
        )
    return actions


def _profile_flag_argument(name: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(
        name,
        default_value=PROFILE_VALUE,
        description="true/false overrides the selected profile default",
    )


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            "profile",
            default_value="hardware",
            description=f"Bringup profile: {', '.join(PROFILE_NAMES)}",
        ),
        DeclareLaunchArgument(
            "kitchen_ws", default_value=str(Path("~/kitchen_arm_ws").expanduser())
        ),
        DeclareLaunchArgument(
            "motor_ws", default_value=str(Path("~/motor_test_ws").expanduser())
        ),
        DeclareLaunchArgument("python_executable", default_value="/usr/bin/python3"),
        DeclareLaunchArgument(
            "arm",
            default_value=os.environ.get("REMIBOT_ARM", "5dof"),
            description="Arm: 5dof (kitchen_arm, default) or 6dof (remibot6 with gripper)",
        ),
    ]
    arguments.extend(
        _profile_flag_argument(name)
        for name in (
            "start_moveit",
            "start_candle",
            "start_motor_init",
            "start_mapper",
            "start_trajectory_bridge",
            "start_arm_feedback_bridge",
            "start_joy_node",
            "start_joy_arm_control",
            "start_kitchen_scene",
            "start_recorder",
            "start_gui",
            "start_state_manager",
        )
    )
    arguments.extend(
        [
            DeclareLaunchArgument("gui_backend", default_value=PROFILE_VALUE),
            DeclareLaunchArgument("controller_type", default_value=PROFILE_VALUE),
            DeclareLaunchArgument("start_renderer", default_value=PROFILE_VALUE),
            DeclareLaunchArgument("start_rviz_capture", default_value="false"),
            DeclareLaunchArgument("start_joy", default_value=""),
            DeclareLaunchArgument("start_joint4_mapper", default_value=""),
            DeclareLaunchArgument("start_joy_control", default_value=""),
            DeclareLaunchArgument("start_scene", default_value=""),
            OpaqueFunction(function=_system_actions),
        ]
    )
    return LaunchDescription(arguments)
