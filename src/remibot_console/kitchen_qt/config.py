"""Runtime constants for the Qt operator console."""

from pathlib import Path
from typing import Any

try:
    import yaml
except ImportError:  # pragma: no cover - optional dependency for lightweight mock installs
    yaml = None

from remibot_console.arm import ARM  # five or six joints, from scripts/motor_config*.yaml

JOINTS = list(ARM.labels)
ROS_JOINT_NAMES = {ui_name: f"joint{index + 1}" for index, ui_name in enumerate(JOINTS)}
JOINT_LIMITS_RAD = dict(zip(JOINTS, ARM.limits))
HISTORY_LEN = 240
DATA_HZ = 30
UI_HZ = 20

CONTROL_MODES = ["Position PID", "Impedance PD", "Velocity PID", "Teaching", "Homing"]
TOOLS = ["Spatula", "Stirrer", "Empty"]
SPEED_LEVELS = {"Slow": 0.25, "Medium": 0.60, "Fast": 1.00}

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DATA_DIR = PROJECT_ROOT / "data"
DEFAULT_MJCF_PATHS = [
    PROJECT_ROOT / "assets" / "mujoco" / "kitchen_arm.xml",
    Path(__file__).resolve().parents[1] / "assets" / "mujoco" / "kitchen_arm.xml",
]
DEFAULT_URDF_PATHS = [
    PROJECT_ROOT / "assets" / "urdf" / "kitchen_arm.urdf",
    Path(__file__).resolve().parents[1] / "assets" / "urdf" / "kitchen_arm.urdf",
]
TRAJECTORY_DIR = "teaching_data"
CONFIG_FILE = "config.yaml"
VISUALIZATION_IMAGE_TOPICS = [
    "/remibot/visualization/image",
    "/remibot/visualization/fallback_image",
    "/rviz/rendered_image",
    "/camera/image_raw",
]
VISUALIZATION_COMPRESSED_IMAGE_TOPICS = [
    "/remibot/visualization/image/compressed",
    "/rviz/rendered_image/compressed",
]


def load_data_config(data_dir: Path = DEFAULT_DATA_DIR) -> dict[str, Any]:
    config_path = data_dir / CONFIG_FILE
    if not config_path.exists() or yaml is None:
        return {}
    loaded = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    return loaded if isinstance(loaded, dict) else {}


def find_mjcf(cli_arg: str | Path | None = None, data_dir: Path = DEFAULT_DATA_DIR) -> str | None:
    if cli_arg:
        return str(Path(cli_arg).expanduser())

    import os

    env_value = os.environ.get("REMIBOT_MJCF")
    if env_value:
        return str(Path(env_value).expanduser())

    config = load_data_config(data_dir)
    configured = config.get("mjcf_path")
    if configured:
        return str(Path(str(configured)).expanduser())

    if ARM.size != 5:
        # The bundled MJCF is the five-axis arm; the six-axis model lives in sim/ on sim/il.
        return None

    for bundled in DEFAULT_MJCF_PATHS:
        if bundled.exists():
            return str(bundled)

    try:
        from ament_index_python.packages import get_package_share_directory

        share_mjcf = Path(get_package_share_directory("remibot_console")) / "assets" / "mujoco" / "kitchen_arm.xml"
        if share_mjcf.exists():
            return str(share_mjcf)
    except Exception:
        pass

    for candidate in [
        Path("~/rl_ws/kitchen_arm_rl_v3.xml").expanduser(),
        Path("~/rl_ws/kitchen_arm_rl.xml").expanduser(),
    ]:
        if candidate.exists():
            return str(candidate)
    return None


def find_urdf(cli_arg: str | Path | None = None, data_dir: Path = DEFAULT_DATA_DIR) -> str | None:
    if cli_arg:
        return str(Path(cli_arg).expanduser())

    import os

    env_value = os.environ.get("REMIBOT_URDF")
    if env_value:
        return str(Path(env_value).expanduser())

    config = load_data_config(data_dir)
    configured = config.get("urdf_path")
    if configured:
        return str(Path(str(configured)).expanduser())

    if ARM.size != 5:
        # Six axes: the description package, from the source tree or the install space.
        if ARM.urdf and Path(ARM.urdf).exists():
            return ARM.urdf
        try:
            from ament_index_python.packages import get_package_share_directory

            share_urdf = Path(get_package_share_directory("remibot_description")) / "urdf" / "remibot6.urdf"
            if share_urdf.exists():
                return str(share_urdf)
        except Exception:
            pass
        return None

    for bundled in DEFAULT_URDF_PATHS:
        if bundled.exists():
            return str(bundled)

    try:
        from ament_index_python.packages import get_package_share_directory

        share_urdf = Path(get_package_share_directory("remibot_console")) / "assets" / "urdf" / "kitchen_arm.urdf"
        if share_urdf.exists():
            return str(share_urdf)
    except Exception:
        pass

    for candidate in [
        Path("~/kitchen_arm_ws/src/kitchen_arm.SLDASM/urdf/kitchen_arm.urdf").expanduser(),
        Path("~/kitchen_arm_ws/src/kitchen_arm.SLDASM/urdf/kitchen_arm.SLDASM.urdf").expanduser(),
        Path("~/kitchen_arm_ws/src/kitchen_arm_moveit_config/config/kitchen_arm.urdf.xacro").expanduser(),
    ]:
        if candidate.exists():
            return str(candidate)
    return None
