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

## Task A: back to the prep pose

`remibot_sim/tasks/reach_pose.py`, registered as `Remibot/ReachPose-v0` when `remibot_sim.tasks` is imported.
Random start pose → prep pose `(0, 0.471, 0.436, 0.035, 0, 0)`; observation the six joint angles
(optionally plus velocities), action the next joint target, 20 Hz, gripper open. Success: every joint
within 0.02 rad for 0.5 s. Failures: `collision_table`, `collision_mount`, `collision_self`, `timeout`.
`reset(seed=k)` gives the same start every time; `EVAL_SEEDS` (10000–10049) is the evaluation set.

The drives hold position with integral action; the model's PD actuators would sag (J3 about 0.02 rad at prep),
so the tasks load the arm with gravity feed-forward through the actuators (`remibot_sim/arm.py`).

    uv run python scripts/run_task_a.py                 # scripted expert, seeds 0-4
    uv run python scripts/run_task_a.py --eval          # the 50 evaluation seeds
    uv run python scripts/run_task_a.py --viewer        # watch (macOS: uv run mjpython ...)
    uv run python scripts/run_task_a.py --video out/task_a.mp4   # Linux without display: MUJOCO_GL=egl
    uv run python -m unittest discover -s tests

`remibot_sim/experts.py` has the scripted expert: a straight joint-space line to the goal with a
minimum-jerk profile, at most 0.5 rad/s on J1–J4 and 1 rad/s on J5–J6. Start poses are sampled so that
this path is collision-free, so the expert succeeds from every start.

## Demonstrations and the LeRobot dataset

Raw episodes use the console's teach-recording format 2 (one JSON per episode, 100 Hz), so simulated
demonstrations and recordings from the arm go through the same converter (`remibot_sim/episodes.py`):
trim the still start and keep 0.5 s of stillness at the end, resample to 20 fps, action a_t = q_{t+1}
(or, for simulated episodes, the recorded command).

    uv run python scripts/record_demos.py --episodes 200                       # seeds 0-199 -> out/demos/task_a
    uv run python scripts/convert_to_lerobot.py out/demos/task_a               # -> out/datasets/remibot_task_a
    uv run python scripts/record_demos.py --episodes 200 --noise 0.02 --out out/demos/task_a_noise
    uv run python scripts/convert_to_lerobot.py out/demos/task_a_noise --action command --name remibot_task_a_dart

`--noise` perturbs the executed target while the expert moves and keeps its clean command, for DART-style
data. The converter needs the learn extra (`lerobot[dataset,training]`); it writes `splits.json` (last 10 %
of the episodes for validation) and reads the dataset back to check it.

## Evaluation and the behaviour cloning baseline

`scripts/evaluate.py` runs a policy from the 50 fixed evaluation starts (seeds 10000-10049, never used
for training) and reports the success rate with its 95 % Wilson interval, the failure kinds, the time to
success next to the expert's and the off-path distance: for every state the policy visits, how far it is
from the expert's path from the same start. It writes `out/eval/<policy>/report.json` and a video of four
episodes (failures first) with the arm, the goal pose as a ghost and the joint errors over time.

    uv run python scripts/evaluate.py expert                                   # reference: 50/50
    uv run python scripts/train_bc.py --dataset remibot_task_a                 # -> out/policies/bc_state
    uv run python scripts/evaluate.py out/policies/bc_state
    uv run python scripts/train_bc.py --dataset remibot_task_a --velocity      # -> bc_state_vel
    uv run python scripts/train_bc.py --dataset remibot_task_a_dart            # -> bc_dart_state
    uv run python scripts/evaluate.py out/policies/bc_state --viewer           # watch it live

Sweeps over the number of demonstrations, the epochs and the expert (`feedback`: an expert whose step
depends only on the joint angles, see `remibot_sim/experts.py`):

    uv run python scripts/record_demos.py --episodes 1000 --out out/demos/task_a_1k
    uv run python scripts/convert_to_lerobot.py out/demos/task_a_1k --name remibot_task_a_1k
    uv run python scripts/record_demos.py --episodes 1000 --expert feedback --out out/demos/task_a_fb_1k
    uv run python scripts/convert_to_lerobot.py out/demos/task_a_fb_1k --name remibot_task_a_fb_1k
    uv run python scripts/evaluate.py expert_feedback
    uv run python scripts/sweep_bc.py --datasets remibot_task_a_1k remibot_task_a_fb_1k \
        --episodes 25 50 100 200 400 900 --epochs 40 300 --seeds 0 1 2 --tag scaling

The baseline (`remibot_sim/bc.py`) is an MLP (two hidden layers of 256) from the joint angles,
optionally with the joint velocities, to the change of the joint target, trained with squared error on
normalised inputs and outputs. A low validation loss does not mean a working policy: with velocities in
the input the network can predict the next step from the current speed and never learn to start moving.

## Layout

| Path | Step | Content |
| --- | --- | --- |
| `remibot_sim/model/` | S1 | params.yaml, generated remibot.xml, scene.xml |
| `cad/` | S1 | simplified Fusion STEP of arm and gripper |
| `remibot_sim/model/parts/` | S1 | per-link meshes from the STEP: `<link>.stl` visual (12k faces), `<link>_collision.stl` (3k), `<link>_view.stl` for the console |
| `tools/` | S1 | cad_to_parts.py, build_urdf.py, urdf_to_mjcf.py, check_model.py |
| `scripts/check_env.py` | | environment check |
| `remibot_sim/arm.py` | S2 | the arm as the tasks use it: gravity feed-forward, joint indices, collision kinds |
| `remibot_sim/tasks/` | S2 | task A (`reach_pose.py`); task B to follow |
| `remibot_sim/experts.py` | S4 | scripted expert for task A |
| `scripts/run_task_a.py`, `tests/` | S2 | run the expert on task A; unit tests |
| `remibot_sim/episodes.py` | S3 | raw episode format (teach recording format 2), trimming, resampling, actions |
| `scripts/record_demos.py`, `scripts/convert_to_lerobot.py` | S4, S3 | record expert demonstrations; convert episodes to a LeRobot dataset |
| `remibot_sim/evaluation.py`, `scripts/evaluate.py`, `remibot_sim/video.py` | S5 | evaluation on the fixed seeds, report and explainer video |
| `remibot_sim/bc.py`, `scripts/train_bc.py`, `scripts/sweep_bc.py` | S6 | behaviour cloning baseline (MLP) and sweeps |


