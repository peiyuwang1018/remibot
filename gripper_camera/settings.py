"""Camera discovery, readback and configuration for the optical test tools."""

from dataclasses import asdict
import json
import math
from pathlib import Path

from .v4l2 import CONTROL_UNAVAILABLE, Profile


DEFAULT_CONFIG = Path(__file__).with_name("remibot6_eye_in_hand.yaml")
FACTORY_DEFAULT = "factory_default"
LABELS = {
    "auto_exposure": "Exposure mode",
    "exposure_time_absolute": "Exposure (0.1 ms units)",
    "exposure_dynamic_framerate": "Dynamic frame rate",
    "power_line_frequency": "Power line frequency",
    "brightness": "Brightness",
    "contrast": "Contrast",
    "saturation": "Saturation",
    "gamma": "Gamma",
    "sharpness": "Sharpness",
    "white_balance_automatic": "Auto white balance",
    "white_balance_temperature": "White balance (K)",
    "backlight_compensation": "Backlight compensation",
}
DEPENDENT = ("exposure_time_absolute", "white_balance_temperature")


def known_controls(camera):
    return {name: info for name, info in camera.controls(detailed=True).items() if name in LABELS}


def capture_settings(camera, controls=None):
    if controls is None:
        controls = known_controls(camera)
    return {
        "device": str(camera.path), "usb_id": "0c45:6368",
        "profile": asdict(camera.profile),
        "controls": {name: info["value"] for name, info in controls.items()},
    }


def apply_control(camera, name, value, info):
    if type(value) is not int:
        raise ValueError(f"{name} must be an integer")
    if info["flags"] & CONTROL_UNAVAILABLE:
        raise ValueError(f"{name} is unavailable in the current camera mode")
    if "menu" in info:
        valid = value in info["menu"]
    else:
        valid = (info["minimum"] <= value <= info["maximum"]
                 and (value - info["minimum"]) % max(info["step"], 1) == 0)
    if not valid:
        raise ValueError(f"{name}={value} is outside the advertised values")
    actual = camera.set_control(name, value)
    if actual != value:
        raise ValueError(f"{name} requested {value}, read back {actual}")


def apply_controls(camera, values):
    issues = []
    order = sorted(values, key=lambda name: name in DEPENDENT)
    for name in order:
        info = known_controls(camera).get(name)
        if info is None:
            issues.append(f"{name} is unsupported")
            continue
        if name in DEPENDENT and info["flags"] & 0x10:
            continue
        try:
            apply_control(camera, name, values[name], info)
        except (OSError, ValueError) as exc:
            issues.append(f"{name}: {exc}")
    return issues


def read_configuration_file(path):
    if path.suffix.lower() == ".json":
        return json.loads(path.read_text(encoding="utf-8"))
    import yaml

    try:
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid YAML in {path}: {exc}") from exc


def parse_configuration(data, *, allow_factory_defaults=False):
    if not isinstance(data, dict) or data.get("schema") != 1 or data.get("usb_id") != "0c45:6368":
        raise ValueError("Expected a Microdia camera configuration (schema 1)")
    try:
        profile = Profile(**data["profile"])
        controls = data["controls"]
        if (type(profile.width) is not int or profile.width <= 0
                or type(profile.height) is not int or profile.height <= 0
                or profile.fourcc not in ("MJPG", "YUYV")
                or type(profile.fps) not in (int, float) or not math.isfinite(profile.fps) or profile.fps <= 0
                or not isinstance(controls, dict)
                or not all(name in LABELS and (
                    type(value) is int or (allow_factory_defaults and value == FACTORY_DEFAULT)
                ) for name, value in controls.items())):
            raise ValueError
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("Invalid camera profile or control values") from exc
    return profile, controls


def configured_controls(controls, overrides):
    effective = {**controls, **overrides}
    for mode, manual, dependent in (("auto_exposure", 1, "exposure_time_absolute"),
                                    ("white_balance_automatic", 0, "white_balance_temperature")):
        if mode in overrides and overrides[mode] != manual and dependent not in overrides:
            effective.pop(dependent, None)
    return effective


def start_configured(camera, requested, controls, *, exact_profile=True):
    actual = camera.start(requested)
    if exact_profile and not profile_match(requested, actual):
        raise RuntimeError(f"Requested {profile_name(requested)}, negotiated {profile_name(actual)}")
    advertised = known_controls(camera)
    targets = {}
    for name, value in controls.items():
        if name not in advertised:
            raise ValueError(f"{name} is unsupported on this camera")
        targets[name] = advertised[name]["default"] if value == FACTORY_DEFAULT else value
    issues = apply_controls(camera, targets)
    observed = camera.read_profile()
    if not profile_match(actual, observed):
        issues.append(f"negotiated {profile_name(actual)}, read back {profile_name(observed)}")
    current = known_controls(camera)
    for name, target in targets.items():
        info = current.get(name)
        if info is None or info["value"] != target or info["flags"] & 0x10:
            readback = info["value"] if info is not None else "unavailable"
            issues.append(f"{name}: expected an active value of {target}, read back {readback}")
    if issues:
        raise RuntimeError("Gripper camera configuration verification failed: " + " | ".join(issues))
    data = capture_settings(camera, current)
    data["requested_profile"] = asdict(requested)
    data["profile"] = asdict(observed)
    data["verified_controls"] = targets
    return data


def profile_name(profile):
    fps = "unknown" if profile.fps is None else f"{profile.fps:.3f}".rstrip("0").rstrip(".")
    return f"{profile.width}x{profile.height} {profile.fourcc} @ {fps} FPS"


def profile_match(left, right):
    return (left.width, left.height, left.fourcc) == (right.width, right.height, right.fourcc) and (
        left.fps is not None and right.fps is not None and math.isclose(left.fps, right.fps, abs_tol=0.01))
