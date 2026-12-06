#!/usr/bin/env python3
"""Assemble the Remibot URDF: kinematics table + Fusion geometry + estimated masses + gripper.

    uv run python tools/build_urdf.py

Inputs (paths in params.yaml):
  kinematics               joint positions, axes and ranges of the six arm joints
  remibot_sim/model/parts.yaml and parts/*.stl   from tools/cad_to_parts.py
  mass_model               densities and lumped masses per material class
  fingers                  stroke of the two prismatic finger joints

Output: remibot_sim/model/remibot.urdf (generated, do not edit by hand) and a mass table on stdout.
The fingers are prismatic along +y / -y of gripper_base; finger_right mimics finger_left.
"""

from __future__ import annotations

import argparse
import copy
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_DIR.parent
MODEL_DIR = SIM_DIR / "remibot_sim" / "model"
PARAMS = MODEL_DIR / "params.yaml"
GROUP_COLOURS = {
    "base_link": "0.25 0.25 0.27 1", "link1": "0.92 0.92 0.93 1", "link2": "0.25 0.25 0.27 1",
    "link3": "0.92 0.92 0.93 1", "link4": "0.25 0.25 0.27 1", "link5": "0.92 0.92 0.93 1",
    "gripper_base": "0.55 0.6 0.68 1", "finger_left": "0.2 0.45 0.75 1", "finger_right": "0.2 0.45 0.75 1",
}


def lump(solids: list[dict], mass_model: dict) -> tuple[float, np.ndarray, np.ndarray, dict]:
    """Total mass, centre of mass and inertia about it (link axes) for one group."""
    masses, coms, inertias, by_class = [], [], [], {}
    for s in solids:
        vol = s["volume_cm3"] * 1e-6
        cls = s["class"]
        value = mass_model[cls]
        if cls == "motor":
            if s["group"] not in value:
                raise SystemExit(f"mass_model.motor has no entry for the motor in {s['group']}")
            m = float(value[s["group"]])
        elif cls == "servo":
            m = float(value)
        else:
            m = float(value) * 1000.0 * vol  # g/cm^3 -> kg/m^3
        unit = np.array(s["unit_inertia"]).reshape(3, 3)
        inertia = unit * (m / vol) if vol > 0 else np.zeros((3, 3))
        masses.append(m)
        coms.append(np.array(s["com"]))
        inertias.append(inertia)
        by_class[cls] = by_class.get(cls, 0.0) + m
    total = sum(masses)
    com = sum(m * c for m, c in zip(masses, coms)) / total
    inertia = np.zeros((3, 3))
    for m, c, i in zip(masses, coms, inertias):
        d = c - com
        inertia += i + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return total, com, inertia, by_class


def set_inertial(link: ET.Element, mass: float, com: np.ndarray, inertia: np.ndarray) -> None:
    for old in link.findall("inertial"):
        link.remove(old)
    inertial = ET.Element("inertial")
    ET.SubElement(inertial, "origin", xyz=" ".join(f"{v:.6g}" for v in com), rpy="0 0 0")
    ET.SubElement(inertial, "mass", value=f"{mass:.6g}")
    ET.SubElement(inertial, "inertia", ixx=f"{inertia[0, 0]:.6g}", ixy=f"{inertia[0, 1]:.6g}",
                  ixz=f"{inertia[0, 2]:.6g}", iyy=f"{inertia[1, 1]:.6g}", iyz=f"{inertia[1, 2]:.6g}",
                  izz=f"{inertia[2, 2]:.6g}")
    link.insert(0, inertial)


def set_geometry(link: ET.Element, mesh: str, rgba: str) -> None:
    """mesh: path without .stl; visual uses <mesh>.stl, collision <mesh>_collision.stl."""
    for tag in ("visual", "collision"):
        for old in link.findall(tag):
            link.remove(old)
    for tag in ("visual", "collision"):
        el = ET.SubElement(link, tag)
        ET.SubElement(el, "origin", xyz="0 0 0", rpy="0 0 0")
        geom = ET.SubElement(el, "geometry")
        ET.SubElement(geom, "mesh", filename=f"{mesh}.stl" if tag == "visual" else f"{mesh}_collision.stl")
        if tag == "visual":
            material = ET.SubElement(el, "material", name="")
            ET.SubElement(material, "color", rgba=rgba)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--params", type=Path, default=PARAMS)
    args = parser.parse_args(argv)
    params = yaml.safe_load(args.params.read_text(encoding="utf-8"))
    solids = yaml.safe_load((MODEL_DIR / "parts.yaml").read_text(encoding="utf-8"))["solids"]
    out = REPO_ROOT / params["source_urdf"]
    mesh_rel = Path(os.path.relpath(REPO_ROOT / params["mesh_dir"], out.parent)).as_posix()

    robot = ET.Element("robot", name=params.get("model_name", "remibot"))
    tree = ET.ElementTree(robot)
    pos = {"base_link": np.zeros(3)}
    links = {"base_link": ET.SubElement(robot, "link", name="base_link")}
    for j in params["kinematics"]:
        pos[j["child"]] = np.array(j["pos"], dtype=float)
        links[j["child"]] = ET.SubElement(robot, "link", name=j["child"])
    for j in params["kinematics"]:
        el = ET.SubElement(robot, "joint", name=j["name"], type="revolute")
        rel = pos[j["child"]] - pos[j["parent"]]
        ET.SubElement(el, "origin", xyz=" ".join(f"{v:.6g}" for v in rel), rpy="0 0 0")
        ET.SubElement(el, "parent", link=j["parent"])
        ET.SubElement(el, "child", link=j["child"])
        ET.SubElement(el, "axis", xyz=" ".join(str(v) for v in j["axis"]))
        ET.SubElement(el, "limit", lower=str(j["range"][0]), upper=str(j["range"][1]), effort="0", velocity="0")
    groups: dict[str, list] = {}
    for s in solids:
        groups.setdefault(s["group"], []).append(s)

    if "finger_left" in groups:
        f = params["fingers"]
        for side, sign in (("left", 1), ("right", -1)):
            links[f"finger_{side}"] = ET.SubElement(robot, "link", name=f"finger_{side}")
            j = ET.SubElement(robot, "joint", name=f"finger_{side}", type="prismatic")
            ET.SubElement(j, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(j, "parent", link="gripper_base")
            ET.SubElement(j, "child", link=f"finger_{side}")
            ET.SubElement(j, "axis", xyz=f"0 {sign} 0")
            ET.SubElement(j, "limit", lower=str(f["lower"]), upper=str(f["upper"]), effort="20", velocity="0.1")
            if side == "right":
                ET.SubElement(j, "mimic", joint="finger_left", multiplier="1", offset="0")

    print(f"{'group':13} {'mass kg':>8}  {'com [m] in link frame':>30}  by class")
    total = 0.0
    for name, link in links.items():
        if name not in groups:
            raise SystemExit(f"no CAD solids for link {name}")
        mass, com, inertia, by_class = lump(groups[name], params["mass_model"])
        total += mass
        set_inertial(link, mass, com, inertia)
        set_geometry(link, f"{mesh_rel}/{name}", GROUP_COLOURS.get(name, "0.8 0.8 0.8 1"))
        detail = ", ".join(f"{k} {v:.3f}" for k, v in sorted(by_class.items()))
        print(f"{name:13} {mass:8.3f}  {np.array2string(com, precision=4, suppress_small=True):>30}  {detail}")
    print(f"{'total':13} {total:8.3f}")

    ET.indent(tree, space="  ")
    header = (f"<!-- Generated by sim/tools/build_urdf.py: kinematics from params.yaml, "
              f"geometry from {params['cad']['step']}, masses from params.yaml mass_model. Do not edit by hand. -->\n")
    out.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + header + ET.tostring(robot, encoding="unicode") + "\n",
                   encoding="utf-8")
    print(f"wrote {os.path.relpath(out, REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
