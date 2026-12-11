"""Run physical sensors, isolated virtual sensors, or nominal TF visualization."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage


OPTIONS = {
    "mode": "physical", "workspace": os.environ.get("REMIBOT_WORKSPACE", os.getcwd()),
    "external": "true", "gripper": "true", "infrared": "false", "external_fps": "30",
    "cloud_hz": "5.0", "cloud_stride": "2", "stale_ms": "180.0", "sync_slop_ms": "40.0",
    "gripper_device": "", "gripper_intrinsics": "", "factory_intrinsics_output": "",
    "physical_mounts": "", "simulation_mounts": "", "factory_intrinsics": "",
    "sim_fps": "12.0", "sim_motion": "false", "sim_domain": "", "rviz": "false", "preview": "false",
    "evaluation_output": "data/camera_mount_evaluation",
}


def launch_setup(context):
    args = {key: LaunchConfiguration(key).perform(context) for key in OPTIONS}

    def boolean(key):
        value = args[key].lower()
        if value not in ("true", "false"):
            raise ValueError(f"{key} must be true or false")
        return value == "true"

    mode = args["mode"]
    if mode not in ("physical", "sim", "frames", "evaluate"):
        raise ValueError("mode must be physical, sim, frames, or evaluate")
    if mode != "physical" and args["physical_mounts"]:
        raise ValueError("Measured transforms are only accepted in physical mode")
    if mode == "physical" and args["simulation_mounts"]:
        raise ValueError("Nominal mounts are only accepted in sim or frames mode")
    share = Path(get_package_share_directory("remibot_perception"))
    urdf = Path(get_package_share_directory("remibot_description")) / "urdf/remibot6.urdf"
    if mode == "evaluate":
        options = ["--output", str(Path(args["workspace"]) / args["evaluation_output"])]
        for key in ("simulation_mounts", "factory_intrinsics"):
            if args[key]:
                options.extend(("--mounts" if key == "simulation_mounts" else "--factory-intrinsics", args[key]))
        evaluator = ExecutableInPackage(package="remibot_perception", executable="mounting_evaluation")
        return [ExecuteProcess(cmd=[evaluator, *options], output="screen",
                               additional_env={"MUJOCO_GL": os.getenv("MUJOCO_GL", "egl"),
                                               "LP_NUM_THREADS": os.getenv("LP_NUM_THREADS", "4")})]
    params = {name: args[name] for name in ("mode", "gripper_device", "physical_mounts",
              "gripper_intrinsics", "factory_intrinsics_output", "factory_intrinsics")}
    params.update({name: boolean(name) for name in ("external", "gripper", "infrared", "sim_motion")})
    params.update({name: int(args[name]) for name in ("external_fps", "cloud_stride")})
    params.update({name: float(args[name]) for name in ("cloud_hz", "stale_ms", "sync_slop_ms", "sim_fps")})
    params.update(use_sim_time=mode == "sim", robot_urdf=str(urdf),
                  simulation_mounts=args["simulation_mounts"] or str(share / "config/simulation_mounts.yaml"))
    if mode in ("sim", "frames") and not params["factory_intrinsics"]:
        params["factory_intrinsics"] = str(share / "config/d435i_rgb_factory.json")
    actions = []
    if mode != "physical":
        domain = args["sim_domain"] or ("46" if mode == "sim" else "47")
        if not 1 <= int(domain) <= 232:
            raise ValueError("sim_domain must be a nonzero DDS domain")
        actions.append(SetEnvironmentVariable("ROS_DOMAIN_ID", domain))
        actions.append(Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
                            parameters=[{"robot_description": urdf.read_text(encoding="utf-8"),
                                         "use_sim_time": mode == "sim", "publish_frequency": 100.0}]))
        if mode == "frames":
            actions.append(Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"))
    extra_env = {"PYTHONPATH": os.pathsep.join(filter(None, (args["workspace"], os.getenv("PYTHONPATH"))))}
    if mode == "sim":
        extra_env["MUJOCO_GL"] = os.getenv("MUJOCO_GL", "egl")
        extra_env["LP_NUM_THREADS"] = os.getenv("LP_NUM_THREADS", "4")
    cameras = Node(package="remibot_perception", executable="cameras", output="screen",
                   parameters=[params], additional_env=extra_env)
    actions.append(RegisterEventHandler(OnProcessExit(target_action=cameras, on_exit=[
        Shutdown(reason="Camera source exited")])))
    actions.append(cameras)
    if boolean("rviz"):
        actions.append(Node(package="rviz2", executable="rviz2", output="screen",
                            arguments=["-d", str(share / "config/cameras.rviz")],
                            parameters=[{"use_sim_time": mode == "sim"}]))
    if boolean("preview") or (mode == "sim" and boolean("rviz")):
        actions.append(Node(package="remibot_perception", executable="camera_preview", output="screen",
                            additional_env=extra_env, parameters=[{"use_sim_time": mode == "sim"}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(key, default_value=value) for key, value in OPTIONS.items()] +
                             [OpaqueFunction(function=launch_setup)])
