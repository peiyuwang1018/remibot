#!/usr/bin/env python3
"""Check a taught or edited trajectory for self-collision with the URDF collision meshes.

Usage:
    pip install trimesh python-fcl        # once
    python3 scripts/trajectory_collision_check.py ~/remibot_teach/teach_20261204_103000_v1.json
    python3 scripts/trajectory_collision_check.py FILE --margin 0.01 --json

Walks the trajectory every --step seconds and reports, for every link pair MoveIt
checks (same meshes, same SRDF pair list as sweep_collision_check.py), the smallest
distance and when it happens. Exit code 0 = clear of --margin everywhere, 1 = closer
than the margin or touching, 2 = cannot check (missing packages or a bad file).
--json prints one JSON object instead of text (the trajectory editor reads it).

Not covered: cables, the gripper and anything else missing from the URDF, the table
and the kitchen scene.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent
REPO = SCRIPTS.parent
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(REPO / "src" / "remibot_console"))

import arm_config  # noqa: E402
import gravity_model as gm  # noqa: E402
from sweep_collision_check import checked_pairs, collision_meshes  # noqa: E402

JOINTS = arm_config.load().joints  # REMIBOT_ARM=5dof|6dof
NOT_COVERED = "cables, gripper, table and kitchen scene are not in the URDF"


def load_positions(path: Path):
    from remibot_console import teach_recording as tr
    rec = tr.load_recording(path)
    return rec.times, rec.positions


def resample(times, positions, step: float):
    out, j = [], 0
    t, end = times[0], times[-1]
    while True:
        while j < len(times) - 2 and times[j + 1] < t:
            j += 1
        a, b = times[j], times[j + 1] if len(times) > 1 else times[j]
        s = 0.0 if b == a else min(1.0, max(0.0, (t - a) / (b - a)))
        nxt = positions[min(j + 1, len(positions) - 1)]
        out.append((t - times[0], tuple(p + s * (r - p) for p, r in zip(positions[j], nxt))))
        if t >= end:
            return out
        t = min(end, t + step)


class Checker:
    def __init__(self):
        import fcl
        import numpy as np
        import trimesh
        self.fcl, self.np = fcl, np
        self.model = gm.GravityModel.from_urdf()
        self.objects, self.offsets = {}, {}
        meshes = collision_meshes()
        for link, (path, xyz, rpy) in meshes.items():
            mesh = trimesh.load_mesh(str(path))
            bvh = fcl.BVHModel()
            bvh.beginModel(len(mesh.vertices), len(mesh.faces))
            bvh.addSubModel(np.asarray(mesh.vertices, dtype=float), np.asarray(mesh.faces, dtype=np.int32))
            bvh.endModel()
            self.objects[link] = fcl.CollisionObject(bvh, fcl.Transform())
            self.offsets[link] = (np.array(gm.rpy_matrix(*rpy)), np.array(xyz))
        self.pairs = checked_pairs(meshes)

    def distances(self, q) -> dict:
        fcl, np = self.fcl, self.np
        poses, _ = self.model._frames(dict(zip(JOINTS, q)))
        for link, obj in self.objects.items():
            p, r = poses[link]
            r_off, p_off = self.offsets[link]
            r = np.array(r)
            obj.setTransform(fcl.Transform(r @ r_off, np.array(p) + r @ p_off))
        out = {}
        for a, b in self.pairs:
            out[(a, b)] = fcl.distance(self.objects[a], self.objects[b], fcl.DistanceRequest(),
                                       fcl.DistanceResult())
        return out


def check(path: Path, margin: float = 0.01, step: float = 0.05) -> dict:
    times, positions = load_positions(path)
    checker = Checker()
    closest = {pair: (math.inf, 0.0) for pair in checker.pairs}
    for t, q in resample(times, positions, step):
        for pair, d in checker.distances(q).items():
            if d < closest[pair][0]:
                closest[pair] = (d, t)
    rows = sorted(({"pair": f"{a}-{b}", "distance": round(d, 5), "at": round(at, 3)} for (a, b), (d, at) in closest.items()),
                  key=lambda row: row["distance"])
    worst = rows[0]["distance"] if rows else math.inf
    return {"ok": worst >= margin, "margin": margin, "closest": rows[:5], "pairs": len(rows),
            "not_covered": NOT_COVERED}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("file", type=Path)
    parser.add_argument("--margin", type=float, default=0.01, help="warn below this distance (m)")
    parser.add_argument("--step", type=float, default=0.05, help="check every STEP seconds")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    try:
        result = check(args.file, args.margin, args.step)
    except ImportError:
        result = {"error": "needs: pip install trimesh python-fcl"}
    except Exception as exc:  # bad file, missing meshes
        result = {"error": f"{type(exc).__name__}: {exc}"}
    if args.json:
        print(json.dumps(result))
    elif "error" in result:
        print(result["error"], file=sys.stderr)
    else:
        print(f"{args.file.name}: {result['pairs']} link pairs checked every {args.step:g} s")
        for row in result["closest"]:
            flag = "  COLLISION" if row["distance"] <= 0 else ("  < margin" if row["distance"] < args.margin else "")
            print(f"  {row['pair']:>18}  min {row['distance'] * 1000:7.1f} mm at {row['at']:.2f} s{flag}")
        print(("OK" if result["ok"] else "CHECK") + f" (margin {args.margin * 1000:.0f} mm); {NOT_COVERED}")
    if "error" in result:
        return 2
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
