"""Opt-in Humble physical or synthetic camera deployment."""

from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

PACKAGE = "remibot_perception_cpp"
DEFAULTS = {
    "profile": "normal", "source": "synthetic", "layout": "shared", "executor": "multi", "ipc": "true", "observer": "false",
    "external": "true", "gripper": "true", "rgb": "true", "depth": "true",
    "native_depth": "true", "aligned_depth": "true", "infrared": "false",
    "fps": "30", "cloud_hz": "5.0", "cloud_stride": "2", "cloud_crop": "",
    "temporal": "false", "temporal_alpha": "0.4", "temporal_delta_z16": "20",
    "stale_ms": "180.0", "source_timeout_ms": "5000", "qos_depth": "1", "sync_slop_ms": "40.0",
    "demand_driven": "true", "rectification": "true", "compressed": "false",
    "jpeg_quality": "85", "debug_images": "false", "ai_width": "0", "ai_height": "0",
    "ai_rectified": "false", "serial": "", "gripper_device": "", "gripper_intrinsics": "",
    "physical_mounts": "", "workspace": os.environ.get("REMIBOT_WORKSPACE", os.getcwd()),
    "gripper_config": "", "gripper_raw": "true", "native_mjpeg": "true",
    "retry_initial_ms": "250", "retry_max_ms": "5000", "retry_attempts": "8",
    "recovery_stable_ms": "1500", "health_period_ms": "1000", "health_timeout_ms": "",
    "warn_age_ms": "500", "error_age_ms": "3000",
    "external_faults": "", "gripper_faults": "",
}
PROFILES = {
    "normal": {},
    "development": {"debug_images": "true"},
    "calibration": {"external": "false", "gripper_raw": "true"},
    "low_bandwidth": {"gripper_raw": "false", "compressed": "true", "aligned_depth": "false", "cloud_hz": "0"},
    "cloud": {"cloud_hz": "5.0"},
    "benchmark": {"demand_driven": "false", "observer": "true"},
}
PROFILE_KEYS = {key for values in PROFILES.values() for key in values}


def setup(context):
    args = {key: LaunchConfiguration(key).perform(context) for key in DEFAULTS}
    if args["profile"] not in PROFILES:
        raise ValueError(f"Unknown profile {args['profile']}")
    for key in PROFILE_KEYS:
        if not args[key]:
            args[key] = PROFILES[args["profile"]].get(key, DEFAULTS[key])

    def flag(name):
        if args[name] not in ("true", "false"):
            raise ValueError(f"{name} must be true or false")
        return args[name] == "true"

    layout = args["layout"]
    if layout not in ("shared", "split", "standalone", "hybrid"):
        raise ValueError("layout must be shared, split, standalone or hybrid")
    managers = {"multi": "component_container_mt", "single": "component_container"}
    if args["executor"] not in managers:
        raise ValueError("executor must be multi or single")
    manager = managers[args["executor"]]
    if args["source"] not in ("physical", "synthetic") or not (flag("external") or flag("gripper")):
        raise ValueError("Select physical or synthetic and at least one camera")
    if args["source"] == "synthetic" and args["physical_mounts"]:
        raise ValueError("Measured transforms are only accepted for physical input")
    common = {key: args[key] for key in ("source", "physical_mounts")}
    common.update({key: int(args[key]) for key in (
        "fps", "qos_depth", "ai_width", "ai_height", "jpeg_quality", "source_timeout_ms",
        "retry_initial_ms", "retry_max_ms", "retry_attempts", "recovery_stable_ms",
        "health_period_ms", "warn_age_ms", "error_age_ms")})
    common.update({key: flag(key) for key in ("demand_driven", "compressed", "debug_images")})
    common["stale_ms"] = float(args["stale_ms"])
    specs = []
    observed_topics = []
    if flag("external"):
        external = {**common, "serial": args["serial"], "synthetic_faults": args["external_faults"]}
        external.update({key: flag(key) for key in ("rgb", "depth", "native_depth", "aligned_depth", "infrared", "temporal")})
        external.update(cloud_hz=float(args["cloud_hz"]), cloud_stride=int(args["cloud_stride"]),
                        temporal_alpha=float(args["temporal_alpha"]),
                        temporal_delta_z16=int(args["temporal_delta_z16"]))
        if args["cloud_crop"]:
            external["cloud_crop"] = [float(v) for v in args["cloud_crop"].split(",")]
        specs.append(("ExternalCamera", "external_camera", external))
        if external["rgb"]:
            observed_topics.append("external_camera/color/image_raw")
        if external["depth"] and external["native_depth"]:
            observed_topics.append("external_camera/depth/image")
        if external["rgb"] and external["depth"] and external["aligned_depth"]:
            observed_topics.append("external_camera/aligned_depth/image")
    if flag("gripper"):
        profile = Path(args["workspace"]) / "gripper_camera/remibot6_eye_in_hand.yaml"
        specs.append(("GripperCamera", "gripper_camera", {
            **common, "gripper_config": args["gripper_config"] or str(profile),
            "gripper_device": args["gripper_device"], "gripper_intrinsics": args["gripper_intrinsics"],
            "rectification": flag("rectification"), "ai_rectified": flag("ai_rectified"),
            "publish_raw": flag("gripper_raw"), "native_mjpeg": flag("native_mjpeg"),
            "synthetic_faults": args["gripper_faults"],
        }))
        if flag("gripper_raw"):
            observed_topics.append("gripper_camera/color/image_raw")
    enabled = [f"{cam}_camera" for cam in ("external", "gripper") if flag(cam)]
    period = common["health_period_ms"]
    timeout = int(args["health_timeout_ms"]) if args["health_timeout_ms"] else max(3000, 3 * period)
    if timeout < 2 * period:
        raise ValueError("health_timeout_ms must cover at least two camera health periods")
    specs.append(("CameraSync", "camera_sync", {"sync_slop_ms": float(args["sync_slop_ms"]),
                 "cameras": enabled, "pair_rgb": len(enabled) == 2 and flag("rgb"),
                 "health_timeout_ms": timeout}))
    if flag("observer") and observed_topics:
        specs.append(("ImageObserver", "image_observer", {"topics": observed_topics}))
    if layout == "standalone":
        return [Node(package=PACKAGE, executable=exe, parameters=[params], output="screen")
                for _, exe, params in specs]
    components = [
        ComposableNode(package=PACKAGE, plugin=f"remibot::{plugin}", parameters=[params],
                       extra_arguments=[{"use_intra_process_comms": flag("ipc")}])
        for plugin, _, params in specs
    ]
    if layout == "hybrid":
        cameras = [Node(package=PACKAGE, executable=exe, parameters=[params], output="screen")
                   for _, exe, params in specs[:len(enabled)]]
        return cameras + [ComposableNodeContainer(name="perception_consumers", namespace="", package="rclcpp_components",
                          executable=manager, output="screen", composable_node_descriptions=components[len(enabled):])]
    if layout == "split":
        # Separate acquisition/processing ownership and failure domains for the cameras.
        return [ComposableNodeContainer(name=exe+"_container", namespace="", package="rclcpp_components",
                                        executable=manager, output="screen",
                                        composable_node_descriptions=[component])
                for (_, exe, _), component in zip(specs, components)]
    return [ComposableNodeContainer(name="perception_container", namespace="", package="rclcpp_components",
                                    executable=manager, output="screen",
                                    composable_node_descriptions=components)]


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value="" if key in PROFILE_KEYS else value) for key, value in DEFAULTS.items()],
        OpaqueFunction(function=setup),
    ])
