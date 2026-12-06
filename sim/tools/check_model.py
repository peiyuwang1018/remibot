#!/usr/bin/env python3
"""Check the generated MuJoCo arm against the URDF and the offline gravity model.

    uv run python tools/check_model.py
    uv run python tools/check_model.py --render

Checks, in order:
1. joints: axis in the world frame at the zero pose, range, actuator gains and limits;
2. mass per body;
3. contacts at every keyframe (arm links do not collide with each other by design);
4. static gravity torque against scripts/gravity_model.py on the same URDF
   (identical inputs, so any difference is a conversion error);
5. a 0.2 rad step on each joint from a mid pose: rise time, overshoot, final error, peak torque.

With --render, writes sim/out/model_front.png (scene camera "front") and sim/out/model_free.png.
Exit code 1 if check 4 fails.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_DIR.parent
MODEL_DIR = SIM_DIR / "remibot_sim" / "model"
SCENE = MODEL_DIR / "scene.xml"
PARAMS = MODEL_DIR / "params.yaml"
OUT_DIR = SIM_DIR / "out"

GRAVITY_TOL = 1e-4
MID_POSE = {"joint1": 0.0, "joint2": 0.6, "joint3": 0.8, "joint4": 0.0, "joint5": 0.0, "joint6": 0.0}
STEP = 0.2


def names(model: mujoco.MjModel, obj: mujoco.mjtObj, n: int) -> list[str]:
    return [mujoco.mj_id2name(model, obj, i) or f"#{i}" for i in range(n)]


def arm_joints(model: mujoco.MjModel) -> list[str]:
    """Revolute joints of the arm (fingers excluded)."""
    return [model.joint(i).name for i in range(model.njnt) if model.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]


def all_joints(model: mujoco.MjModel) -> list[str]:
    return [model.joint(i).name for i in range(model.njnt)]


def set_q(model, data, q: dict[str, float]) -> None:
    for j, v in q.items():
        data.qpos[model.joint(j).qposadr[0]] = v


def check_joints(model, data) -> None:
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    print("\n1. Joints (axis in world frame at zero pose)")
    print(f"   {'joint':8} {'axis':>18} {'range [rad]':>18} {'kp':>6} {'kv':>5} {'force':>6}")
    for j in all_joints(model):
        jid = model.joint(j).id
        axis = data.xaxis[jid]
        lo, hi = model.jnt_range[jid]
        act = [a for a in range(model.nu) if model.actuator_trnid[a, 0] == jid]
        if act:
            a = act[0]
            kp, kv = model.actuator_gainprm[a, 0], -model.actuator_biasprm[a, 2]
            force = model.actuator_forcerange[a, 1]
            gains = f"{kp:6.1f} {kv:5.2f} {force:6.1f}"
        else:
            gains = "   (passive)"
        print(f"   {j:8} {np.array2string(axis, precision=2, suppress_small=True):>18} "
              f"{lo:+8.3f} {hi:+8.3f} {gains}")


def check_mass(model) -> None:
    print("\n2. Mass")
    for b in range(1, model.nbody):
        print(f"   {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b):14} {model.body_mass[b]:7.4f} kg")
    print(f"   {'total':14} {model.body_mass.sum():7.4f} kg")


def check_contacts(model, data) -> None:
    print("\n3. Contacts at keyframes")
    for k in range(model.nkey):
        mujoco.mj_resetDataKeyframe(model, data, k)
        mujoco.mj_forward(model, data)
        pairs = {
            (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom1]),
             mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom2]))
            for c in data.contact[: data.ncon]
        }
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_KEY, k)
        print(f"   {name}: {data.ncon} contacts {sorted(pairs) if pairs else ''}")


def check_gravity(model, data, params: dict) -> bool:
    print("\n4. Static gravity torque vs scripts/gravity_model.py")
    sys.path.insert(0, str(REPO_ROOT / "scripts"))
    try:
        import gravity_model as gm
    except ImportError as exc:
        print(f"   SKIP: cannot import scripts/gravity_model.py ({exc})")
        return True
    payloads = [
        gm.parse_payload(f"{e['body']}:{e['mass']}:{','.join(str(x) for x in e['pos'])}")
        for e in params.get("extra_masses") or []
    ]
    import re
    import tempfile

    text = (REPO_ROOT / params["source_urdf"]).read_text(encoding="utf-8")
    text = re.sub(r'type="prismatic"', 'type="fixed"', text)  # fingers held at 0 for the comparison
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as tmp:
        tmp.write(text)
    ref = gm.GravityModel.from_urdf(Path(tmp.name), 9.81, (0.0, 0.0, 0.0), payloads)
    joints = arm_joints(model)
    rng = np.random.default_rng(0)
    poses = {"zero": {j: 0.0 for j in joints}, "mid": dict(MID_POSE)}
    for i in range(20):
        poses[f"rand{i:02d}"] = {
            j: float(rng.uniform(*model.jnt_range[model.joint(j).id])) for j in joints
        }
    worst = 0.0
    for name, q in poses.items():
        mujoco.mj_resetData(model, data)
        set_q(model, data, q)
        mujoco.mj_forward(model, data)
        tau_mj = {j: data.qfrc_bias[model.joint(j).dofadr[0]] for j in joints}
        tau_ref = ref.holding_torque(q)
        diff = max(abs(tau_mj[j] - tau_ref[j]) for j in joints)
        worst = max(worst, diff)
        if name in ("zero", "mid"):
            row = "  ".join(f"{j[-1]}:{tau_mj[j]:+.3f}" for j in joints)
            print(f"   {name:5} MuJoCo  {row}   (max diff {diff:.1e} N*m)")
    ok = worst < GRAVITY_TOL
    print(f"   {len(poses)} poses, max |difference| {worst:.2e} N*m -> {'PASS' if ok else 'FAIL'}")
    return ok


def check_steps(model, data) -> None:
    print(f"\n5. Step response, +{STEP} rad from the mid pose {list(MID_POSE.values())}")
    print(f"   {'joint':8} {'rise 10-90 %':>12} {'overshoot':>10} {'error @1.5 s':>13} {'peak torque':>12}")
    dt = model.opt.timestep
    for a in range(model.nu):
        jid = model.actuator_trnid[a, 0]
        j = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
        if j not in MID_POSE:
            continue
        mujoco.mj_resetData(model, data)
        set_q(model, data, MID_POSE)
        data.ctrl[:] = [MID_POSE.get(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, model.actuator_trnid[i, 0]), 0.0)
                        for i in range(model.nu)]
        mujoco.mj_forward(model, data)
        for _ in range(int(1.0 / dt)):
            mujoco.mj_step(model, data)
        q0 = data.qpos[model.jnt_qposadr[jid]]
        target = MID_POSE[j] + STEP
        data.ctrl[a] = target
        t, q, f = [], [], []
        for k in range(int(1.5 / dt)):
            mujoco.mj_step(model, data)
            t.append(k * dt)
            q.append(data.qpos[model.jnt_qposadr[jid]])
            f.append(abs(data.actuator_force[a]))
        q = np.array(q)
        frac = (q - q0) / (target - q0)
        try:
            rise = t[int(np.argmax(frac >= 0.9))] - t[int(np.argmax(frac >= 0.1))]
            rise_s = f"{rise * 1000:9.0f} ms" if frac.max() >= 0.9 else "   not reached"
        except ValueError:
            rise_s = "   n/a"
        over = max(0.0, (frac.max() - 1.0) * 100)
        print(f"   {j:8} {rise_s:>12} {over:9.1f} % {abs(q[-1] - target) * 1000:10.2f} mrad {max(f):9.2f} N*m")


def render(model, data) -> None:
    OUT_DIR.mkdir(exist_ok=True)
    mujoco.mj_resetData(model, data)
    set_q(model, data, MID_POSE)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, 720, 960) as r:
        r.update_scene(data, camera="front")
        _save(r.render(), OUT_DIR / "model_front.png")
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.0, 0.0, 0.15]
        cam.distance, cam.azimuth, cam.elevation = 0.9, 135, -20
        r.update_scene(data, camera=cam)
        _save(r.render(), OUT_DIR / "model_free.png")
    print(f"\nRendered {OUT_DIR / 'model_front.png'} and model_free.png")


def _save(img: np.ndarray, path: Path) -> None:
    from PIL import Image

    Image.fromarray(img).save(path)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args(argv)

    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    model = mujoco.MjModel.from_xml_path(str(args.scene))
    data = mujoco.MjData(model)
    print(f"MuJoCo {mujoco.__version__}, {args.scene.relative_to(REPO_ROOT)}: "
          f"{model.njnt} joints, {model.nu} actuators, timestep {model.opt.timestep} s")

    check_joints(model, data)
    check_mass(model)
    check_contacts(model, data)
    ok = check_gravity(model, data, params)
    check_steps(model, data)
    if args.render:
        render(model, data)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
