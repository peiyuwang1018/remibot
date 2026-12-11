"""Screen virtual mount candidates using the URDF meshes and MuJoCo visibility rays."""

import argparse
from collections import Counter
import copy
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import yaml

from . import frames
from .sim import Scene, factory_color


def mount_pose(item, parent):
    rpy = item.get("rpy_rad")
    if rpy is None:
        dx, dy, dz = np.asarray(item["look_at_m"]) - item["xyz_m"]
        rpy = [0.0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx)]
    return {"parent": parent, "xyz_m": item["xyz_m"], "rpy_rad": rpy}


def target_surface(target):
    x, y, z = np.asarray(target["xyz_m"])
    sx, sy, sz = target["half_size_m"]
    return np.array([[x+dx*sx, y+dy*sy, z+sz+0.001] for dx in (-0.75, 0, 0.75) for dy in (-0.75, 0, 0.75)])


def occurrences(scene, camera, samples):
    count = Counter(scene.visible(camera, point) for point in samples)
    return {name: count[key] / len(samples) for name, key in (
        ("visible", "visible"), ("self_occluded", "robot_occluded"),
        ("outside", "outside"), ("scene_occluded", "scene_occluded"))}


def gripper_occupancy(scene, camera):
    indices, kinds = np.moveaxis(scene.render(camera, "segmentation"), -1, 0)
    geom = kinds == int(scene.mj.mjtObj.mjOBJ_GEOM)
    body = scene.model.geom_bodyid
    gripper = [scene.model.body(name).id for name in ("gripper_base", "finger_left", "finger_right")]
    return float(np.mean(geom & np.isin(body[np.maximum(indices, 0)], gripper)))


def analyze(scene, camera, design):
    workspace = [[x, y, scene.config["table_z_m"]+0.003]
                 for x in np.linspace(0.16, 0.52, 13) for y in np.linspace(-0.31, 0.31, 15)]
    rows = []
    for label, pose in design["poses"].items():
        target = scene.config["targets"][label]
        surface = target_surface(target)
        for opening in design["finger_openings_m"]:
            state = dict(zip(scene.joints[:6], pose["joints"]))
            scene.set_joints({**state, "finger_left": opening})
            tcp = scene.data.body("tcp").xpos
            row = {
                "pose": label, "finger_joint_m": opening, "tcp_visibility": scene.visible(camera, tcp),
                "target": occurrences(scene, camera, surface), "body_clearance_m": scene.clearance(camera),
                "camera_to_target_m": float(np.linalg.norm(scene.data.camera(camera).xpos - surface[4])),
                "camera_to_tcp_m": float(np.linalg.norm(scene.data.camera(camera).xpos - tcp)),
            }
            position = scene.data.camera(camera).xpos - surface[4]
            row["angle_from_table_normal_deg"] = math.degrees(math.acos(np.clip(position[2] /
                                                                               np.linalg.norm(position), -1, 1)))
            if camera == frames.EXTERNAL:
                row["workspace"] = occurrences(scene, camera, workspace)
                row["regions"] = {name: occurrences(scene, camera, target_surface(scene.config["targets"][name]))
                                  for name in ("pick", "place")}
            else:
                row["gripper_image_fraction"] = gripper_occupancy(scene, camera)
            rows.append(row)
    summary = {
        "minimum_clearance_m": min(row["body_clearance_m"] for row in rows),
        "tcp_visible": sum(row["tcp_visibility"] == "visible" for row in rows),
        "target_visible_mean": float(np.mean([row["target"]["visible"] for row in rows])),
        "camera_to_target_m": [min(row["camera_to_target_m"] for row in rows),
                               max(row["camera_to_target_m"] for row in rows)],
        "angle_from_table_normal_deg": [min(row["angle_from_table_normal_deg"] for row in rows),
                                        max(row["angle_from_table_normal_deg"] for row in rows)],
    }
    if camera == frames.EXTERNAL:
        summary["workspace_visible_mean"] = float(np.mean([row["workspace"]["visible"] for row in rows]))
        summary["workspace_self_occluded_mean"] = float(np.mean([row["workspace"]["self_occluded"] for row in rows]))
        summary["regions_visible"] = {name: float(np.mean([row["regions"][name]["visible"] for row in rows]))
                                      for name in ("pick", "place")}
    else:
        summary["gripper_image_fraction"] = float(np.mean([row["gripper_image_fraction"] for row in rows]))
    return {"summary": summary, "observations": rows}


def rank(camera, result):
    summary = result["summary"]
    clear = summary["minimum_clearance_m"] >= 0.005
    if camera == frames.EXTERNAL:
        score = 0.55*summary["workspace_visible_mean"] + 0.45*min(summary["regions_visible"].values())
    else:
        score = (0.50*summary["target_visible_mean"]
                 + 0.35*summary["tcp_visible"]/len(result["observations"])
                 + 0.15*(1-summary["gripper_image_fraction"]))
    return clear, score


def montage(scene, design, output):
    rows = []
    for label in ("pick", "place"):
        pose = dict(zip(scene.joints[:6], design["poses"][label]["joints"]))
        scene.set_joints({**pose, "finger_left": design["finger_openings_m"][1]})
        panels = []
        for camera, title in (("overview", "MuJoCo overview"), (frames.EXTERNAL, "External RGB"),
                              (frames.GRIPPER, "Gripper RGB")):
            rgb = scene.render(camera)
            height, width = rgb.shape[:2]
            scale = min(390/width, 250/height)
            resized = cv2.resize(rgb, (round(width*scale), round(height*scale)), interpolation=cv2.INTER_AREA)
            panel = np.full((282, 402, 3), 27, np.uint8)
            h, w = resized.shape[:2]
            y, x = 26 + (250-h)//2, (402-w)//2
            panel[y:y+h, x:x+w] = resized
            cv2.putText(panel, f"{label.capitalize()} | {title}", (9, 19), cv2.FONT_HERSHEY_SIMPLEX,
                        0.46, (235, 235, 235), 1, cv2.LINE_AA)
            if camera != "overview":
                for point, color in ((scene.data.body("tcp").xpos, (255, 215, 50)),
                                     (target_surface(scene.config["targets"][label])[4], (85, 235, 115))):
                    uv, z = scene.project(camera, point)
                    if z > 0 and np.all(uv >= 0) and np.all(uv < [width, height]):
                        cv2.drawMarker(panel, (x + round(uv[0]*scale), y + round(uv[1]*scale)), color,
                                       cv2.MARKER_CROSS, 12, 1)
            panels.append(panel)
        rows.append(np.hstack(panels))
    if not cv2.imwrite(str(output), cv2.cvtColor(np.vstack(rows), cv2.COLOR_RGB2BGR)):
        raise OSError(f"Could not write {output}")


def main():
    share = Path(get_package_share_directory("remibot_perception"))
    urdf = Path(get_package_share_directory("remibot_description")) / "urdf/remibot6.urdf"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mounts", type=Path, default=share / "config/simulation_mounts.yaml")
    parser.add_argument("--candidates", type=Path, default=share / "config/mounting_candidates.yaml")
    parser.add_argument("--factory-intrinsics", type=Path, default=share / "config/d435i_rgb_factory.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    source = frames.load_mounts(args.mounts, "simulation_only")
    design = yaml.safe_load(args.candidates.read_text(encoding="utf-8"))
    factory = factory_color(args.factory_intrinsics)
    final = copy.deepcopy(source)
    final["demo_poses"] = [{**dict(zip((f"joint{i}" for i in range(1, 7)), pose["joints"])),
                            "finger_left": opening}
                           for pose, opening in zip(design["poses"].values(), (0.0141, -0.0059, 0.0141))]
    report = {"scope": "simulation_only", "external_rgb_intrinsics": factory,
              "scores": {}, "selected": {}}
    for camera, key in ((frames.EXTERNAL, "external"), (frames.GRIPPER, "gripper")):
        results = {}
        for label, item in design[key].items():
            config = copy.deepcopy(source)
            config["mounts"][camera] = mount_pose(item, frames.MOUNTS[camera][0])
            scene = Scene(urdf, config, factory)
            try:
                result = analyze(scene, camera, design)
            finally:
                scene.close()
            clear, score = rank(camera, result)
            results[label] = {**result, "mount": config["mounts"][camera], "clearance_screen_passed": clear,
                              "visibility_score": score}
        label = max(results, key=lambda item: rank(camera, results[item]))
        report["scores"][camera] = results
        report["selected"][camera] = {"candidate": label, **results[label]["summary"],
                                      "clearance_screen_passed": results[label]["clearance_screen_passed"]}
        final["mounts"][camera] = results[label]["mount"]
    report["selected_mounts"] = final["mounts"]
    (args.output / "comparison.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    (args.output / "selected_mounts.yaml").write_text(yaml.safe_dump(final, sort_keys=False), encoding="utf-8")
    scene = Scene(urdf, final, factory)
    try:
        montage(scene, design, args.output / "simulated_views.png")
    finally:
        scene.close()
    print(json.dumps(report["selected"], indent=2))
