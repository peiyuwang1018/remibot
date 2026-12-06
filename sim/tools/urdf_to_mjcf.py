#!/usr/bin/env python3
"""Convert the SolidWorks-exported URDF into the MuJoCo arm model.

The URDF stays untouched. Everything MuJoCo needs on top of it (actuators,
joint friction and armature, missing lumped masses, the tool centre point and
keyframes) comes from remibot_sim/model/params.yaml, so a new CAD export only
means running this script again.

    uv run python tools/urdf_to_mjcf.py
    uv run python tools/urdf_to_mjcf.py --urdf ../src/kitchen_arm.SLDASM/urdf/kitchen_arm.urdf

Output: remibot_sim/model/remibot.xml (generated, do not edit by hand).
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import sys
from pathlib import Path

import mujoco
import yaml

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_DIR.parent
MODEL_DIR = SIM_DIR / "remibot_sim" / "model"
DEFAULT_PARAMS = MODEL_DIR / "params.yaml"
DEFAULT_OUT = MODEL_DIR / "remibot.xml"

# Arm collision geoms collide with objects in the scene (contype 1) but not with each other.
ARM_CONTYPE = 2
ARM_CONAFFINITY = 1
# Geom groups: the fine visual meshes are drawn (group 2) and never collide; the coarser
# collision meshes are in group 3, hidden unless the viewer turns that group on.
VISUAL_GROUP = 2
COLLISION_GROUP = 3


def load_urdf_text(urdf: Path, mesh_dir: Path) -> str:
    text = urdf.read_text(encoding="utf-8")
    text = re.sub(r"package://[^/\"]+/meshes/", "", text)
    compiler = (
        f'<mujoco><compiler meshdir="{mesh_dir.as_posix()}" discardvisual="false" '
        f'fusestatic="false" balanceinertia="true" strippath="true"/></mujoco>'
    )
    text, n = re.subn(r"(<robot\b[^>]*>)", r"\1" + compiler, text, count=1)
    if n != 1:
        raise SystemExit(f"{urdf}: no <robot> element found")
    return text


def build(urdf: Path, params: dict, out: Path) -> mujoco.MjSpec:
    mesh_dir = (REPO_ROOT / params["mesh_dir"]).resolve()
    urdf_text_raw = urdf.read_text(encoding="utf-8")
    spec = mujoco.MjSpec.from_string(load_urdf_text(urdf, mesh_dir))
    spec.modelname = params.get("model_name", "remibot")

    joint_names = [j.name for j in spec.joints]
    missing = [j for j in params["joints"] if j not in joint_names]
    if missing:
        raise SystemExit(f"params.yaml lists joints not in the URDF: {missing}; URDF has {joint_names}")
    mimics = set(re.findall(r'<joint\s+name="([^"]+)"[^>]*>(?:(?!</joint>).)*<mimic', urdf_text_raw, re.S))
    unparametrised = [j for j in joint_names if j not in params["joints"] and j not in mimics]
    if unparametrised:
        print(f"warning: no actuator parameters for {unparametrised}; they stay passive", file=sys.stderr)

    for geom in spec.geoms:
        if geom.contype == 0 and geom.conaffinity == 0:   # URDF <visual>
            geom.group = VISUAL_GROUP
            continue
        geom.contype = ARM_CONTYPE
        geom.conaffinity = ARM_CONAFFINITY
        geom.group = COLLISION_GROUP
        geom.rgba = [0.5, 0.5, 0.5, 0.4]

    for name, p in params["joints"].items():
        joint = spec.joint(name)
        joint.armature = p.get("armature", 0.0)
        joint.damping[0] = p.get("damping", 0.0)
        joint.frictionloss = p.get("frictionloss", 0.0)
        act = spec.add_actuator(name=f"act_{name}", target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=p["kp"], kv=p.get("kv", 0.0))
        act.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        act.ctrlrange = joint.range
        force = p.get("force")
        if force:
            act.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
            act.forcerange = [-force, force]

    for i, extra in enumerate(params.get("extra_masses") or []):
        body = spec.body(extra["body"])
        if body is None:
            raise SystemExit(f"extra_masses: unknown body {extra['body']}")
        lump = body.add_body(name=f"lump_{i}_{extra['body']}", pos=extra["pos"])
        lump.mass = extra["mass"]
        lump.inertia = [1e-6, 1e-6, 1e-6]
        lump.explicitinertial = True

    mount = params.get("mount")
    if mount:
        h = float(mount["height"])
        spec.body("base_link").pos = [0.0, 0.0, h]
        sx, sy = mount["size"]
        cx, cy = mount.get("center", [0.0, 0.0])
        spec.worldbody.add_geom(name="mount", type=mujoco.mjtGeom.mjGEOM_BOX, size=[sx / 2, sy / 2, h / 2],
                                pos=[cx, cy, h / 2], rgba=[0.35, 0.36, 0.38, 1])

    tcp = params.get("tcp")
    if tcp:
        spec.body(tcp["body"]).add_site(name="tcp", pos=tcp["pos"], size=[0.006, 0, 0],
                                         rgba=[0.9, 0.2, 0.2, 1], group=2)

    for key, values in (params.get("keyframes") or {}).items():
        unknown = set(values or {}) - set(joint_names)
        if unknown:
            raise SystemExit(f"keyframe {key}: unknown joints {sorted(unknown)}")
        q = {j: float((values or {}).get(j, 0.0)) for j in joint_names}
        spec.add_key(name=key, qpos=[q[j] for j in joint_names],
                     ctrl=[q[j] for j in params["joints"]])

    spec.compile()
    return spec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--params", type=Path, default=DEFAULT_PARAMS)
    parser.add_argument("--urdf", type=Path, help="override source_urdf from params.yaml")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args(argv)

    params = yaml.safe_load(args.params.read_text(encoding="utf-8"))
    urdf = (args.urdf or REPO_ROOT / params["source_urdf"]).resolve()
    out = args.out.resolve()
    spec = build(urdf, params, out)

    digest = hashlib.sha256(urdf.read_bytes()).hexdigest()[:12]
    header = (
        f"<!-- Generated by sim/tools/urdf_to_mjcf.py from {os.path.relpath(urdf, REPO_ROOT)} "
        f"(sha256 {digest}) and {os.path.relpath(args.params.resolve(), REPO_ROOT)}. Do not edit by hand. -->\n"
    )
    mesh_dir = (REPO_ROOT / params["mesh_dir"]).resolve()
    xml = spec.to_xml().replace(f'meshdir="{mesh_dir.as_posix()}', f'meshdir="{Path(os.path.relpath(mesh_dir, out.parent)).as_posix()}', 1)
    out.write_text(header + xml, encoding="utf-8")

    model = mujoco.MjModel.from_xml_path(str(out))
    print(f"wrote {os.path.relpath(out, REPO_ROOT)}: {model.njnt} joints, {model.nu} actuators, "
          f"mass {sum(model.body_mass):.3f} kg, urdf sha256 {digest}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
