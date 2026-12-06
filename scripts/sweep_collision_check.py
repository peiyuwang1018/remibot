#!/usr/bin/env python3
"""Check a friction sweep plan for self-collision with the URDF collision meshes.

Usage:
    pip install trimesh python-fcl        # once; not needed by the bench tests themselves
    python3 scripts/sweep_collision_check.py                 # every joint in friction_sweep.yaml
    python3 scripts/sweep_collision_check.py --joints joint3,joint4 --margin 0.01

Walks each sweep of scripts/friction_sweep.yaml in 0.01 rad steps with the other
joints at base_pose, and reports the smallest distance between every link pair
that MoveIt checks (all pairs minus the <disable_collisions> entries of the SRDF).
Same meshes and same pair list as MoveIt, so a pair MoveIt would flag shows up here.

Not covered: cables, the gripper and anything else missing from the URDF, and the
kitchen scene (pot, pan, plate), which has no fixed place in the URDF.
"""

from __future__ import annotations

import argparse
import itertools
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent
REPO = SCRIPTS.parent
sys.path.insert(0, str(SCRIPTS))

import friction_sweep_test as fs  # noqa: E402
import gravity_model as gm  # noqa: E402

URDF = gm.DEFAULT_URDF
SRDF = (REPO / "src" / "kitchen_arm_moveit_config" / "config" / "kitchen_arm.srdf" if fs.N == 5
        else REPO / "src" / "remibot6_moveit_config" / "config" / "remibot6.srdf")
MESH_DIR = URDF.parent.parent / "meshes"
STEP = 0.01


def collision_meshes(urdf: Path = URDF) -> dict:
    """link -> (mesh path, collision origin xyz, rpy)."""
    out = {}
    for link in ET.parse(str(urdf)).getroot().findall("link"):
        col = link.find("collision")
        if col is None:
            continue
        mesh = col.find("geometry/mesh")
        origin = col.find("origin")
        xyz = gm._floats(origin.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0))
        rpy = gm._floats(origin.get("rpy") if origin is not None else None, (0.0, 0.0, 0.0))
        out[link.get("name")] = (MESH_DIR / Path(mesh.get("filename")).name, xyz, rpy)
    return out


def checked_pairs(links, srdf: Path = SRDF) -> list:
    disabled = {frozenset((d.get("link1"), d.get("link2")))
                for d in ET.parse(str(srdf)).getroot().findall("disable_collisions")}
    return [p for p in itertools.combinations(sorted(links), 2) if frozenset(p) not in disabled]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--config", type=Path, default=fs.CONFIG_FILE)
    parser.add_argument("--joints", default="", help="comma-separated subset")
    parser.add_argument("--margin", type=float, default=0.01, help="warn below this distance (m)")
    args = parser.parse_args(argv)
    try:
        import fcl
        import numpy as np
        import trimesh
    except ImportError:
        raise SystemExit("needs: pip install trimesh python-fcl")

    cfg = fs.load_config(args.config)
    joints = [j.strip() for j in args.joints.split(",") if j.strip()] or cfg["order"]
    model = gm.GravityModel.from_urdf()
    meshes = collision_meshes()
    objects = {}
    offsets = {}
    for link, (path, xyz, rpy) in meshes.items():
        mesh = trimesh.load_mesh(str(path))
        bvh = fcl.BVHModel()
        bvh.beginModel(len(mesh.vertices), len(mesh.faces))
        bvh.addSubModel(np.asarray(mesh.vertices, dtype=float), np.asarray(mesh.faces, dtype=np.int32))
        bvh.endModel()
        objects[link] = fcl.CollisionObject(bvh, fcl.Transform())
        offsets[link] = (np.array(gm.rpy_matrix(*rpy)), np.array(xyz))
    pairs = checked_pairs(meshes)
    print(f"checking {len(pairs)} link pairs (SRDF disables the rest): "
          + ", ".join(f"{a}-{b}" for a, b in pairs))

    def distances(q) -> dict:
        poses, _ = model._frames(dict(zip(fs.JOINTS, q)))
        for link, obj in objects.items():
            p, r = poses[link]
            r_off, p_off = offsets[link]
            r = np.array(r)
            obj.setTransform(fcl.Transform(r @ r_off, np.array(p) + r @ p_off))
        out = {}
        for a, b in pairs:
            result = fcl.DistanceResult()
            out[(a, b)] = fcl.distance(objects[a], objects[b], fcl.DistanceRequest(), result)
        return out

    worst_overall = math.inf
    for name in joints:
        index = fs.JOINTS.index(name)
        lo, hi = cfg["ranges"][name]
        steps = int(round((hi - lo) / STEP))
        closest = {pair: (math.inf, None) for pair in pairs}
        for k in range(steps + 1):
            value = lo + (hi - lo) * k / steps
            q = tuple(value if i == index else v for i, v in enumerate(cfg["base"]))
            for pair, d in distances(q).items():
                if d < closest[pair][0]:
                    closest[pair] = (d, value)
        print(f"\n{name} {lo:+.3f} .. {hi:+.3f} rad (others at base_pose)")
        for pair, (d, at) in sorted(closest.items(), key=lambda item: item[1][0])[:4]:
            flag = "  COLLISION" if d <= 0 else ("  < margin" if d < args.margin else "")
            print(f"  {pair[0]:>9}-{pair[1]:<6} min {d * 1000:7.1f} mm at {name} = {at:+.3f}{flag}")
        worst_overall = min(worst_overall, min(d for d, _ in closest.values()))
    print(f"\nsmallest distance over all sweeps: {worst_overall * 1000:.1f} mm "
          + ("(OK)" if worst_overall >= args.margin else "(CHECK)"))
    print("not covered: cables, gripper, kitchen scene")
    return 0 if worst_overall >= args.margin else 1


if __name__ == "__main__":
    sys.exit(main())
