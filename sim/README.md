# Remibot simulation

Pure-Python MuJoCo setup for the imitation-learning route (handbook upgrade plan, section 7).
No ROS needed. `COLCON_IGNORE` keeps `colcon build` out of this folder.

## Set up

    cd sim
    uv sync
    uv run python scripts/check_env.py

Add the learning stack (PyTorch, LeRobot) on machines that train:

    uv sync --extra learn

## Arm model

Three sources, one pipeline:

| Source | Gives | Tool |
| --- | --- | --- |
| `remibot_sim/model/params.yaml` → `kinematics` | six joint positions, axes, ranges (J1–J4 from the SolidWorks URDF, J5–J6 from the motor axes in the STEP) | `tools/build_urdf.py` |
| `cad/remibot_simplified_with_gripper.step` (Fusion, arm at the zero pose) | link and gripper geometry, volumes | `tools/cad_to_parts.py` (needs `uv sync --extra cad`) |
| `remibot_sim/model/params.yaml` → rest | densities, MA-p-45 motor masses, finger stroke, actuators, mount height | `tools/build_urdf.py`, `tools/urdf_to_mjcf.py` |

    uv run --extra cad python tools/cad_to_parts.py   # only when the STEP changes
    uv run python tools/build_urdf.py                 # writes remibot_sim/model/remibot.urdf
    uv run python tools/urdf_to_mjcf.py               # writes remibot_sim/model/remibot.xml

`remibot.urdf`, `remibot.xml`, `parts.yaml` and `parts/*.stl` are generated; do not edit them by hand.
Change `remibot_sim/model/params.yaml` (actuator gains, friction, armature, missing masses, tool point, keyframes)
or `remibot_sim/model/scene.xml` (table, lights, cameras), then:

    uv run python tools/urdf_to_mjcf.py
    uv run python tools/check_model.py --render

`check_model.py` compares MuJoCo's static gravity torque with `scripts/gravity_model.py` on the same URDF;
any difference above 1e-4 N*m is a conversion error and the script exits with code 1.

View the scene:

    uv run python -m mujoco.viewer --mjcf=remibot_sim/model/scene.xml

On macOS, scripts that use `mujoco.viewer.launch_passive` must run with `uv run mjpython` instead of `python`.
On a Linux machine without a display, set `MUJOCO_GL=egl` for offscreen rendering.

## Layout

| Path | Step | Content |
| --- | --- | --- |
| `remibot_sim/model/` | S1 | params.yaml, generated remibot.xml, scene.xml |
| `cad/` | S1 | simplified Fusion STEP of arm and gripper |
| `remibot_sim/model/parts/` | S1 | per-link meshes from the STEP: `<link>.stl` visual (12k faces), `<link>_collision.stl` (3k), `<link>_view.stl` for the console |
| `tools/` | S1 | cad_to_parts.py, build_urdf.py, urdf_to_mjcf.py, check_model.py |
| `scripts/check_env.py` | | environment check |

Tasks (S2), scripted demonstrations (S4), the episode converter (S3) and evaluation (S5) get their own subpackages
under `remibot_sim/` as they are written.
