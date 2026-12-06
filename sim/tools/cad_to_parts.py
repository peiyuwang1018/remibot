#!/usr/bin/env python3
"""Split the simplified Fusion STEP of the arm into per-link meshes and per-solid mass data.

    uv run --extra cad python tools/cad_to_parts.py

The STEP must show the arm at the URDF zero pose. Each solid is assigned to a link by
the rules under `cad.links` in params.yaml (first regex match on its STEP path; unnamed
solids inherit the path of the solid before them). Gripper solids are split into the
base and two fingers by their lateral position. Each solid also gets a material class:
`motor` (a 50-55 mm cylinder), or the first match under `cad.classes`, else `printed`.

Outputs, both under remibot_sim/model/:
  parts/<group>.stl            visual mesh per group, in that group's link frame (metres)
  parts/<group>_collision.stl  the same, decimated further for contacts
  parts/<group>_view.stl       the same, decimated for the console's live view (numpy + QPainter)
  parts.yaml          per solid: group, class, volume, centre of mass and geometric
                      inertia in the link frame; build_urdf.py turns these into masses

Needs gmsh, trimesh and fast-simplification (the `cad` extra). Run it only when the CAD changes.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np
import yaml

SIM_DIR = Path(__file__).resolve().parents[1]
MIN_SOLID_FACES = 24   # a decimated solid keeps at least this many faces
REPO_ROOT = SIM_DIR.parent
MODEL_DIR = SIM_DIR / "remibot_sim" / "model"
PARAMS = MODEL_DIR / "params.yaml"


def link_origins(params: dict) -> dict[str, np.ndarray]:
    """Base-frame position of each link frame at the zero pose (the position of its parent joint)."""
    origin = {"base_link": np.zeros(3)}
    for j in params["kinematics"]:
        origin[j["child"]] = np.array(j["pos"], dtype=float)
    return origin


def tessellate(step: Path, mesh_opts: dict | None = None):
    """Surface mesh of every solid. mesh_opts: curvature (elements per 2 pi of a curved
    edge), size_max and size_min (mm); see cad.mesh in params.yaml."""
    import gmsh
    import trimesh

    opts = {"curvature": 10, "size_max": 8.0, "size_min": 0.6, **(mesh_opts or {})}

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Geometry.OCCImportLabels", 1)
    gmsh.model.occ.importShapes(str(step))
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", opts["curvature"])
    gmsh.option.setNumber("Mesh.MeshSizeMax", opts["size_max"])
    gmsh.option.setNumber("Mesh.MeshSizeMin", opts["size_min"])
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    gmsh.model.mesh.generate(2)
    solids, last = [], ""
    for d, t in gmsh.model.getEntities(3):
        name = gmsh.model.getEntityName(d, t)
        if name:
            last = name
        surfs = gmsh.model.getBoundary([(d, t)], oriented=False, recursive=False)
        V, F, off = [], [], 0
        for _, st in surfs:
            nt, nc, _ = gmsh.model.mesh.getNodes(2, abs(st), includeBoundary=True)
            et, _, en = gmsh.model.mesh.getElements(2, abs(st))
            if not len(et):
                continue
            idx = {n: i for i, n in enumerate(nt)}
            V.append(nc.reshape(-1, 3))
            F.append(np.array([idx[n] for n in en[0]]).reshape(-1, 3) + off)
            off += len(nt)
        if not V:
            continue
        mesh = trimesh.Trimesh(np.vstack(V), np.vstack(F), process=True)
        mesh.fix_normals()
        solids.append({"tag": t, "path": name or last, "named": bool(name), "mesh": mesh})
    gmsh.finalize()
    return solids


def quadric_decimate(mesh, target: int):
    """Quadric decimation down to about target faces. fast-simplification stops early on
    large reductions (212k -> 12k faces when asked for 5k), so it is repeated until it gets
    there; the surface area stays within 1 %."""
    import fast_simplification
    import trimesh

    # Work at a size of about 100 units: in metres the quadric thresholds collapse
    # whole features (a link lost 6 % of its area at 1.5k faces), in millimetres they do not.
    k = 100.0 / max(float(mesh.extents.max()), 1e-9)
    vertices, faces = mesh.vertices * k, mesh.faces
    for _ in range(8):
        if len(faces) <= target:
            break
        reduction = min(0.98, 1.0 - target / len(faces))
        vertices, faces = fast_simplification.simplify(
            np.asarray(vertices, dtype=np.float32), np.asarray(faces, dtype=np.int32), target_reduction=reduction)
    return trimesh.Trimesh(np.asarray(vertices, dtype=float) / k, faces, process=True)


def is_motor(mesh, scale: float) -> bool:
    e = np.sort(mesh.bounding_box_oriented.primitive.extents * scale * 1000)
    for ax in range(3):
        o = [e[i] for i in range(3) if i != ax]
        if 50 <= o[0] <= 55 and 50 <= o[1] <= 55 and abs(o[0] - o[1]) < 2:
            cyl = np.pi / 4 * o[0] * o[1] * e[ax]
            if mesh.volume * (scale * 1000) ** 3 / cyl > 0.88:
                return True
    return False


def main(argv: list[str] | None = None) -> int:
    import trimesh

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--params", type=Path, default=PARAMS)
    args = parser.parse_args(argv)
    params = yaml.safe_load(args.params.read_text(encoding="utf-8"))
    cad = params["cad"]
    R = np.array(cad["rotation"], dtype=float)
    s = float(cad["scale"])
    origins = link_origins(params)

    step = REPO_ROOT / cad["step"]
    cache = SIM_DIR / "out" / "cad_cache.pkl"
    import hashlib, pickle
    mesh_opts = cad.get("mesh") or {}
    key = hashlib.sha256(step.read_bytes() + repr(sorted(mesh_opts.items())).encode()).hexdigest()
    if cache.exists() and pickle.loads(cache.read_bytes())[0] == key:
        solids = pickle.loads(cache.read_bytes())[1]
    else:
        solids = tessellate(step, mesh_opts)
        cache.parent.mkdir(exist_ok=True)
        cache.write_bytes(pickle.dumps((key, solids)))
    out_dir = MODEL_DIR / "parts"
    out_dir.mkdir(exist_ok=True)
    groups: dict[str, list] = {}
    records = []
    for sol in solids:
        path = sol["path"]
        link = next((r["link"] for r in cad["links"] if re.search(r["match"], path)), None)
        if link is None:
            raise SystemExit(f"no link rule matches solid {sol['tag']} {path}")
        mesh = sol["mesh"].copy()
        mesh.apply_transform(np.block([[R * s, np.zeros((3, 1))], [np.zeros((1, 3)), np.ones((1, 1))]]))
        group = link
        if link == "gripper":
            parent = cad["gripper"]["parent"]
            mesh.apply_translation(-origins[parent])
            y = mesh.center_mass[1]
            lim = cad["gripper"]["finger_offset"]
            fixed_part = sol["named"] and re.search(cad["gripper"]["base_parts"], path)
            moving = re.search(cad["gripper"]["finger_parts"], path) or (not fixed_part and abs(y) >= lim)
            group = ("finger_left" if y > 0 else "finger_right") if moving else "gripper_base"
        else:
            mesh.apply_translation(-origins[link])
        cls = "motor" if is_motor(sol["mesh"], s) else next(
            (c["class"] for c in cad["classes"] if re.search(c["match"], path)), cad.get("default_class", "printed"))
        vol = float(mesh.volume)
        records.append({
            "group": group, "class": cls, "path": path, "volume_cm3": round(vol * 1e6, 4),
            "com": [round(float(v), 6) for v in mesh.center_mass],
            # inertia of the solid at unit density (kg/m^3) about its own centre of mass, link axes
            "unit_inertia": [round(float(v), 12) for v in mesh.moment_inertia.ravel()],
        })
        skip_visual = cls in cad.get("hide_classes", []) and vol * 1e6 < cad.get("hide_below_cm3", 0)
        if not skip_visual:
            groups.setdefault(group, []).append(mesh)

    def decimated(meshes: list, target: float):
        """Decimate solid by solid, each to its share of target by surface area, so small
        solids keep their shape and the closed solids stay closed."""
        area = sum(m.area for m in meshes) or 1.0
        out = []
        for mesh in meshes:
            share = max(MIN_SOLID_FACES, int(target * mesh.area / area))
            out.append(quadric_decimate(mesh, share))
        return trimesh.util.concatenate(out)

    total_area = sum(m.area for meshes in groups.values() for m in meshes)
    for group, meshes in groups.items():
        area = sum(m.area for m in meshes)
        visual = decimated(meshes, cad.get("max_faces", 20000))
        visual.export(out_dir / f"{group}.stl")
        collision = decimated(meshes, cad.get("collision_faces", 3000))
        collision.export(out_dir / f"{group}_collision.stl")
        # The live view shares one budget across all links, by surface area.
        view = decimated(meshes, cad.get("view_faces", 8000) * area / total_area)
        view.export(out_dir / f"{group}_view.stl")
        print(f"parts/{group}: {len(meshes)} solids, {area * 1e4:.0f} cm2; faces visual {len(visual.faces)} "
              f"({visual.area / area:.3f} of the area), collision {len(collision.faces)} "
              f"({collision.area / area:.3f}), view {len(view.faces)} ({view.area / area:.3f})")

    summary = {}
    for r in records:
        key = (r["group"], r["class"])
        summary[key] = summary.get(key, 0) + r["volume_cm3"]
    (MODEL_DIR / "parts.yaml").write_text(
        "# Generated by tools/cad_to_parts.py from " + cad["step"] + ". Do not edit by hand.\n"
        + yaml.safe_dump({"solids": records}, sort_keys=False, allow_unicode=True, width=200), encoding="utf-8")
    print(f"parts.yaml: {len(records)} solids")
    for (g, c), v in sorted(summary.items()):
        print(f"  {g:13} {c:16} {v:9.1f} cm3")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
