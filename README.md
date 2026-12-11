# Kitchen Arm Workspace

A 5-DOF serial robotic arm (Remibot project) built on MAB Robotics MD20 series actuators, implementing a full control loop from **MoveIt2 trajectory planning** to **real motor commands**, with joystick manual control support.

---

The [Remibot Lab Handbook](https://peiyuwang1018.github.io/remibot/) covers the Mac-to-PC Git workflow, launch profiles, control graph and experiment roadmap.

## 1. Hardware

| Component | Description |
|---|---|
| Actuators | MAB Robotics MD80 series (J1~J3: `MA-p-45-36_KV80`, J4: `MA-p-45-10_KV75`, J5: `MA-p-40_10_K170`) |
| Communication adapter | CANdle (USB-to-CAN FD) |
| Power management | MAB PDS (Power Distribution System, with CTRL / Power Stage modules) |
| CAN bus | Motors daisy-chained; CAN and power share the same cable, except the PDS Power Stage output port, which carries power only (CAN bridges must be soldered to pass CAN through it) |

Motor CAN ID assignment: `joint1=11, joint2=12, joint3=13, joint4=14, joint5=15`, see `scripts/motor_config.yaml` for details.

---

## 2. Software Environment

- **OS**: Ubuntu 22.04
- **ROS version**: ROS 2 Humble
- **Toolchain**:
  - `candletool`: MAB's official CLI tool, used for motor CAN ID configuration, PID register read/write, firmware-level position limits, and fault diagnostics
  - `candle_ros2`: MAB's official ROS2 driver package, exposing `/md/*` topics and services that bridge the CANdle hardware to ROS2
  - **MoveIt2**: required to run `move_group`. Note that the joystick's automatic mode (IDLE state preset poses: ×/△/□, which use MoveGroup actions/services) **will not work unless `move_group` is running**. Manual mode (MANUAL state, direct joystick joint control via `trajectory_bridge.py`) does not depend on MoveIt2.

### Workspaces

This repository logically spans two ROS2 workspaces:

| Workspace | Purpose | Key packages |
|---|---|---|
| `motor_test_ws` (not included in this repo, clone/build separately) | Low-level motor driver | `candle_ros2` |
| `kitchen_arm_ws` (this repo) | Arm URDF, MoveIt2 config, control scripts | `kitchen_arm`, `kitchen_arm_moveit_config`, `remibot_bringup`, `remibot_console`, `trac_ik_kinematics_plugin`, `trac_ik_lib` |

> ⚠️ Both workspaces' `install/setup.bash` need to be sourced before running the scripts.

### Key dependencies

- `rclpy` (ROS2 Python client library)
- `moveit2` (`move_group`, `moveit_msgs`)
- `sensor_msgs`, `control_msgs` (`FollowJointTrajectory` action)
- `trac_ik_kinematics_plugin` (inverse kinematics solver)
- `pyyaml` (used by scripts to read `motor_config.yaml`)
- `ros2 joy` (joystick driver)

### Remibot6 dual-camera perception

The `feat/camera` work builds on the six-axis Remibot6 description and MoveIt
configuration. A fixed RealSense D435i provides an eye-to-hand RGB-D view. A
Microdia RGB camera on the gripper provides an eye-in-hand view. Both cameras
support standalone diagnostics and a ROS 2 Humble interface.

```mermaid
flowchart LR
    D435i["D435i · external RGB-D"] --> RGBD["perception/ · RGB-D, IR and point cloud"]
    Microdia["Microdia · gripper RGB"] --> Gripper["gripper_camera/ · V4L2 and calibration"]
    RGBD --> ROS["remibot_perception · ROS 2 adapter"]
    Gripper --> ROS
    URDF["Remibot6 URDF + CAD meshes"] --> MuJoCo["MuJoCo · virtual cameras and joint states"]
    MuJoCo --> ROS
    URDF --> RSP["robot_state_publisher"]
    ROS -->|"/joint_states · simulation"| RSP
    RSP --> RViz["RViz"]
    ROS --> Topics["Images, CameraInfo, cloud and timing"]
    ROS --> CameraTF["Camera TF and frusta"]
    Topics --> Preview["Qt live previews"]
    CameraTF --> RViz
```

| Layer | Responsibility |
|---|---|
| `perception/` | D435i acquisition, SDK alignment, active stereo viewer, Open3D point clouds, and depth/geometry evaluation. |
| `gripper_camera/` | Stable V4L2 device selection, verified 1080p MJPEG operating profile, focus evaluation, and pinhole/fisheye calibration with held-out comparisons. |
| `src/remibot_perception/` | Physical and simulated ROS 2 publishers, camera timing and approximate synchronization, optical TF, virtual mounting evaluation, and visualization launch. |
| `src/remibot_description/`, `src/remibot6_moveit_config/` | Existing six-axis robot description and MoveIt configuration. The robot state publisher owns robot link transforms from `/joint_states`. |

Physical camera publishers preserve source timestamps and pair the two RGB
streams approximately in ROS time. Simulation shares one clock across the
cameras and joint states and defaults to DDS domain 46. The nominal TF viewer
uses domain 47. Physical mounting transforms require a measured extrinsics
file. The Microdia publishes uncalibrated CameraInfo until a matching intrinsic
calibration is supplied.

**Quick start.** Run the ROS commands from the sourced Humble workspace after
building `remibot_perception`. Close standalone viewers before opening the same
physical cameras from ROS. [Docker setup and ROS build commands](docs/ros_camera_integration.md#launch)

```bash
./scripts/run_gripper_camera.sh                         # Standalone gripper viewer
ros2 launch remibot_perception cameras.launch.py         # Physical cameras
ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=frames rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=evaluate
```

- D435i development workflow. [Docker and USB setup](docs/realsense_docker.md), [RGB-D and IR viewer](docs/rgbd_perception.md), [point cloud viewer](docs/point_cloud.md), and [depth evaluation](docs/depth_evaluation.md).
- Microdia development workflow. [Operating profile, focus testing, and intrinsic calibration](docs/gripper_camera.md).
- ROS topic contracts, launch modes, and validation results. [ROS camera integration guide](docs/ros_camera_integration.md) and [simulated mounting views](docs/assets/remibot6-camera-mounts.png).

**Validation limits.** Physical dual-camera ROS publishing and the MuJoCo
viewpoints were tested. A D435i restart produced USB errors, so the optimized
alignment path still needs a hardware rerun. Physical hand-eye calibration and
the Microdia's physical intrinsics remain pending.

---

## 3. Directory Structure

```
kitchen_arm_ws/
├── src/                        # ROS2 package source (URDF, MoveIt config, etc.)
│   ├── remibot_console/        # Qt operator console and ROS2 renderer nodes
│   ├── remibot_bringup/        # Integrated console/system launch package
│   ├── kitchen_arm.SLDASM/     # 5-DOF URDF and meshes (package kitchen_arm)
│   ├── kitchen_arm_moveit_config/  # 5-DOF MoveIt config
│   ├── remibot_description/    # 6-DOF URDF and meshes, with the gripper
│   ├── remibot_perception/     # Remibot6 physical and simulated camera launch
│   └── remibot6_moveit_config/ # 6-DOF MoveIt config
├── perception/                 # D435i acquisition and geometry tools
├── gripper_camera/             # Microdia acquisition and calibration tools
├── scripts/                    # Core control/debug scripts for this project (details below)
├── build/ install/ log/        # colcon build artifacts (excluded via .gitignore)
├── start_kitchen_arm.sh        # One-click launch script
└── start_remibot_system.sh     # One-click launch script (backup / earlier version)
```

### Qt Operator Console

The GUI's single source of truth is now
`src/remibot_console/kitchen_qt/` in this repository. The former standalone
`peiyuwang1018/remibot-console` repository is archived read-only and should
not receive further development changes.

Build and launch the GUI independently:

```bash
cd ~/kitchen_arm_ws
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash

# Develop the GUI without a live ROS graph or robot hardware
ros2 run remibot_console kitchen_arm_gui --backend mock

# Connect to this workspace's ROS2 topics and actions
ros2 run remibot_console kitchen_arm_gui --backend ros2
```

The embedded MuJoCo viewport is optional. Install it from the workspace root
only when 3D rendering is required:

```bash
/usr/bin/python3 -m pip install --user -r requirements-mujoco.txt
```

ROS2 launch runs the console with the system interpreter
(`/usr/bin/python3`), so MuJoCo must be installed for that interpreter rather
than only in a Conda environment or another virtual environment. Without the
optional package, the console remains usable with its fallback visualization.

### Profiles

The bringup profile selects a complete process set for the current operation
or debugging task. The `hardware` profile starts the state manager; the other
profiles retain their isolated behavior. The five-axis baseline has no lift
column, so no profile starts a lift driver.

| Profile | Use case |
|---|---|
| `hardware` | Full demo stack: ROS2 state console, state manager, recording, joystick, MoveIt, and physical CANdle arm. |
| `sim` | MoveIt fake-hardware simulation with the ROS2 GUI and no CANdle. |
| `arm-inspect` | CANdle, motor initialization, and read-only ROS2 GUI for hardware inspection without motion mapping. |
| `ui-dev` | Pure mock GUI and state workflow development with no ROS graph or hardware. |
| `hardware-legacy` | Original hardware, MoveIt, and joystick path without the GUI or recorder. |
| `preview` | Preview-oriented stack; MuJoCo control is currently a stub and falls back to MoveIt fake hardware with a warning. |

Launch a profile in tmux:

```bash
./start_kitchen_arm.sh hardware
./start_kitchen_arm.sh sim
./start_kitchen_arm.sh arm-inspect
./start_kitchen_arm.sh ui-dev
./start_kitchen_arm.sh hardware-legacy
./start_kitchen_arm.sh preview
```

The same selection is available through ROS2 launch, for example:

```bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=ui-dev
ros2 launch remibot_bringup kitchen_arm_system.launch.py \
  profile:=hardware start_recorder:=false
```

Individual `start_*` launch arguments override profile defaults. `ui-dev`
requires no robot hardware and can run on any Ubuntu machine where this
workspace and its GUI dependencies have been built. It starts on the **System
State** tab and uses an internal mock state driver; it does not command a real
arm. The state diagrams run in `QWebEngineView` with software rendering. GPU
acceleration is disabled by default to avoid QtWebEngine compatibility and
compositor problems; the launch file, tmux launcher, and GUI entry point all
apply the same safe rendering environment automatically.

### Demo Setup

The hardware demo uses the real state backend and therefore requires the motor
workspace, the five-axis arm and the joystick. Layer 2 of the state machine is

`BOOT → WAITING_MANUAL_INIT → CALIBRATING → STOWED ⇄ READY`

Manual initialization zeroes the encoders with the arm at the URDF home pose,
so calibration ends in `STOWED` (arm at home, READY substates disabled).
**Enter Working** moves to `READY` without motion; **Stow** routes through
`MOVING_TO_HOME` before returning to `STOWED`. A stow requested while stirring
waits for the current rotation to finish. `poses.yaml` defines `home`, `prep`
and `over_pot`.

Build after changing a pose so the installed configuration is current:

```bash
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
source ~/motor_test_ws/install/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

Launch the complete demo in tmux:

```bash
./start_kitchen_arm.sh hardware
```

Or launch the same profile directly:

```bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=hardware
```

The expected operator flow is **Initialize → Enter Working → Prep → Over Pot →
Stir → Stow**. The state manager starts after the motor, MoveIt and joystick
dependencies and the GUI uses `--backend ros2_state`. During setup, these
topics confirm the system state and measured-feedback health:

```bash
ros2 topic echo /remibot/system_state
ros2 topic echo /arm/feedback_status
```

`arm_feedback_bridge.py` publishes joint-side effort on `/joint_states`
(`tau_joint = direction × tau_act / gear_ratio`) and a JSON health summary
(`ok`, `missing`, `stale`, `all_zero`) on `/arm/feedback_status`. The console
shows both in **System State → Feedback and Torque**, next to the offline
gravity-model holding torque. The **History** tab starts and ends recorder
segments, saves segment notes and runs `gravity_replay.py`. See
[`docs/iteration3b_demo_summary.md`](docs/iteration3b_demo_summary.md) for the
original demo walkthrough and ESTOP behavior; its lift steps no longer apply.

### Data Recording

The integrated launch starts the event-driven recorder by default. Use the
launch argument to disable it when recording is not wanted:

```bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py start_recorder:=true
# Disable for this launch:
ros2 launch remibot_bringup kitchen_arm_system.launch.py start_recorder:=false
```

`start_kitchen_arm.sh` also starts the recorder in its ninth tmux pane. To run
only the recorder, including a custom output directory, use:

```bash
ros2 run remibot_console data_recorder --ros-args \
  -p output_dir:=$HOME/kitchen_arm_ws/data/recordings
```

Install the MCAP storage plugin and the analysis dependencies before recording:

```bash
sudo apt install ros-humble-rosbag2-storage-mcap
/usr/bin/python3 -m pip install --user -r src/remibot_console/requirements.txt
```

The recorder is idle until a trajectory, joystick session, or manual segment
begins. Each completed segment lands under `data/recordings/` with
`segment.mcap` (ROS2 truth source), `segment.parquet` (joint-state table), and
`metadata.yaml`. Manual boundaries are available through
`/remibot/recording/start_segment` and `/remibot/recording/end_segment`
(`std_srvs/srv/Trigger`).

The recorder also stores `/arm/joint_targets` in MCAP. Each
measured Parquet row includes the latest dispatched joint target received
during that segment (`joint1_ref`, etc.). Missing references remain NaN.
Use a manual segment that starts before the goal and ends after settling.
The default table has five arm axes. For offline six-axis publishers, start
one standalone recorder with `--ros-args -p arm_dof:=6`. This parameter
selects recording columns only. The analyzer detects the joint columns in
both old and new tables.

Analyze one segment offline with the system Python used by ROS2:

```bash
/usr/bin/python3 scripts/analyze_run.py \
  data/recordings/<segment-directory>
```

The command prints per-joint statistics and writes `q_ref_vs_actual.png` and
`effort.png`. In the GUI, open the **History** tab, select a segment, then use
**Analyze** or **Replay to ROS**. Replay delegates to `ros2 bag play`; **Stop
replay** terminates that subprocess. Inline MuJoCo playback is not part of this
iteration.

Storage depends strongly on the rate and payload of discovered `/md/*` topics.
Budget roughly **100 MB to 1 GB per active recording hour**, measure the actual
hardware topic mix, and manage retention manually. The recorder does not
record while idle and does not delete old runs.

---

## 4. Script Reference (`scripts/` directory)

### 4.1 Configuration

| File | Purpose |
|---|---|
| `motor_config.yaml` | 5-DOF arm: CAN ID, gear ratio (`gear_ratio`), direction (`direction`) and joint limits per joint, plus the URDF, MoveIt package and poses file of that arm. Source of truth for all control scripts and the console. |
| `motor_config_6dof.yaml` | The same for the 6-DOF arm with the gripper. The ids and directions of joint5 and joint6 are marked as unchecked; joint5 turns ±52.5° (its mechanical stops), joint6 ±180° for now. |
| `arm_config.py` | Loads the selected file. `python3 scripts/arm_config.py` prints the arm in use. |
| `impedance_test_6dof.yaml`, `gravity_hold_poses_6dof.yaml` | 6-DOF versions of the drag-teaching settings and the holding-test poses, chosen automatically. |

**Five or six axes.** `REMIBOT_ARM=5dof` (default) or `REMIBOT_ARM=6dof` selects the arm for every script, the state manager and the console; `REMIBOT_MOTOR_CONFIG=<file>` overrides it. The launch file takes `arm:=6dof` and `start_kitchen_arm.sh` reads `REMIBOT_ARM`; both pass the choice to every process they start. Joint names stay `joint1`…`jointN`: on six axes `joint5` is the new wrist joint and `joint6` is the tool roll (the former `joint5`). Recordings remember their joint list, so a 5-DOF recording is not replayed on the 6-DOF arm.

```bash
REMIBOT_ARM=6dof python3 scripts/arm_config.py
REMIBOT_ARM=6dof ./start_kitchen_arm.sh mock
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=mock arm:=6dof
```

`gear_ratio` conversion formula (**division**, motor-side rotation amplitude < output-side, since the larger gear is on the motor side and the smaller gear is on the output side):

```
motor_target = direction × joint_target ÷ gear_ratio
```

### 4.2 Initialization / Calibration

| Script | Purpose |
|---|---|
| `motor_init.py` | Power-up sequence: register all motors → settle for 5s to confirm no unexpected motion → execute zero (current pose becomes the zero point) → set POSITION_PID mode and enable → publish `/arm/motors_ready` (transient_local QoS, so late-joining nodes still receive it). **The arm must be manually posed to the URDF zero position before running this.** |
| `passive_direction_check.py` | Zero-risk direction calibration: disables all joints at once → for each joint, the user manually rotates it by hand → reads the encoder change to determine direction (+1/-1) → writes back to `motor_config.yaml`. No active torque is ever output, so there's no risk of damaging the structure. |
| `direction_calibration.py` | **Legacy version** (actively sends small step commands to test direction), superseded by `passive_direction_check.py`, kept for reference only. |

### 4.3 Runtime Mapping Nodes

| Script | Purpose |
|---|---|
| `arm_joint_mapper.py` | Used in normal operation: subscribes to `/joint_states`, converts to motor commands per `motor_config.yaml`, publishes to `/md/motion_command`. Targets are hard-clamped against `JOINT_LIMITS` before publishing (clamped rather than dropped if out of range). |
| `arm_joint_mapper_filtered.py` | Whitelist-filtered version for isolating specific joints during testing (joints not in the whitelist receive no new commands and hold their zero position via their own PID). Currently whitelisted for all five axes. |
| `joint4_motor_mapper.py` | **Legacy version**, maps only joint4, superseded by `arm_joint_mapper.py`, kept for reference only. |
| `trajectory_bridge.py` | Implements a `FollowJointTrajectory` action server (`/arm_controller/follow_joint_trajectory`) that receives trajectory goals from MoveIt2's "Plan & Execute", interpolates points by timestamp, and publishes to `/joint_states` for `arm_joint_mapper*.py` to forward to the motors. The full trajectory is limit-checked before execution; if any waypoint is out of range, the whole goal is rejected. |
| `joy_arm_control.py` | Joystick control node. State machine: `IDLE` (preset poses: ×=Home, △=SafeHeight, □=PotAbove) ↔ `MANUAL` (per-joint joystick control at 20Hz, with deadzone and per-frame limit clamping) → `POT_ABOVE` (L1/R1 trigger a circular stirring trajectory) → `STIRRING`. Joystick targets are also delivered via the `FollowJointTrajectory` action to `trajectory_bridge.py`. **Note: pressing □ during STIRRING returns to POT_ABOVE, not directly to IDLE** — you need to exit POT_ABOVE first before navigating to other preset positions. |

### 4.4 Scene / Collision Objects

| Script | Purpose |
|---|---|
| `kitchen_scene.py` | Publishes kitchen scene collision objects (stove, wall, frying pan, cooking pot, pepper bottle, tool rack) to MoveIt2's `/planning_scene` topic, supporting self-collision/obstacle-avoidance planning. Coordinates are converted from a MATLAB coordinate frame to the ROS frame (180° rotation about Z, mm → m). |

### 4.5 Tuning / Diagnostic Tools

| Script | Purpose |
|---|---|
| `tune_motor.sh` | One-shot single-motor parameter test: cleans up leftover processes → (optionally) writes registers → starts md_node → registers/enables/sets mode → sends target command (the publishing process has a hard `timeout` backstop to prevent it from running longer than intended) → if a safety range is given, **monitors position in real time** and immediately halts and force-kills the publisher (via `pkill`) if it goes out of range → reads back final state → shuts down md_node. Parameters are in the motor's raw coordinate frame (not yet converted by `direction`/`gear_ratio`). |
| `tune_joint.sh` | A wrapper around `tune_motor.sh` using "joint-space language" (URDF-positive-direction radians). Automatically reads `direction`/`gear_ratio` from `motor_config.yaml` and converts before calling `tune_motor.sh`, avoiding manual sign errors. |
| `set_hardware_limits.py` | Converts each joint's `JOINT_LIMITS` (real joint-side limits) into motor-side coordinates and writes them to the MD controller's firmware-level `positionLimitMin/Max` registers, as a safety layer independent of the ROS software stack. Applies a 5% inward margin by default. If the computed lower/upper bound falls in the non-negative/non-positive range, it's forced further away from 0 (**known firmware quirk**: writing `positionLimitMin` as `0.0` or a very small positive value gets silently reset by the firmware to its default "disabled" value of near-infinity — it must be a negative number to actually take effect). Automatically `save`s and reads back to verify after writing; explicitly warns rather than assuming success if verification fails. Dry-run by default; requires `--apply` to actually write. |
| `gravity_model.py` | Offline gravity model: reads URDF masses, COMs and joint axes, takes joint angles by name and prints joint-side static holding torque (N*m) plus the actuator-side value from `motor_config.yaml` by virtual work. No ROS/CAN dependency; sends no commands. |
| `gravity_replay.py` | Replays a finished segment's `/md/joint_states` through the model and writes per-sample model torque, measured torque, residual and static-hold summaries (CSV + metadata). Procedure: [Handbook · Gravity compensation](https://peiyuwang1018.github.io/remibot/guides/gravity-compensation/). |

### 4.6 Launch Scripts

| Script | Purpose |
|---|---|
| `start_kitchen_arm.sh` / `start_remibot_system.sh` | One-click launch scripts (usage in Section 5 below). |

---

## 5. One-Click Launch

```bash
cd ~/kitchen_arm_ws/scripts
chmod +x start_kitchen_arm.sh
./start_kitchen_arm.sh
```

### Launch sequence

1. Starts `candle_ros2`'s `md_node` (background)
2. Prompts to confirm the arm (especially J4) has been posed to the **URDF zero position**; on confirmation, runs `motor_init.py` (blocks in foreground, then keeps running in the background — readiness is determined by polling `/arm/motors_ready` rather than waiting for the process to exit, since `motor_init.py` must keep running to maintain the transient_local topic)
3. Starts `arm_joint_mapper_filtered.py` (background)
4. Starts `trajectory_bridge.py` (background)
5. Starts MoveIt2 (`move_group` + RViz, sourced in a separate sub-shell for the `kitchen_arm_ws` environment to avoid conflicting with the main script's environment) — **required for the joystick's automatic/IDLE preset-pose mode to function**
6. Loads scene obstacles via `kitchen_scene.py`
7. Starts `ros2 run joy joy_node` (background)
8. Starts `joy_arm_control.py` in the foreground, printing the button map

Pressing `Ctrl+C` triggers a `trap cleanup` that shuts down all launched background processes (including `candle_container`, the mapper, the bridge, joy-related nodes, `move_group`, and `rviz2`).

### Joystick controls

| State | Button | Function |
|---|---|---|
| Any state | ○ | Toggle IDLE / MANUAL |
| IDLE | × | Go to Home pose |
| IDLE | △ | Go to Safe Height pose |
| IDLE | □ | Go to Pot-Above pose (enters POT_ABOVE) |
| MANUAL | Left stick left/right, up/down | joint1 / joint2 |
| MANUAL | Right stick up/down, left/right | joint3 / joint5 |
| MANUAL | L2 / R2 triggers | joint4 (differential control) |
| MANUAL, 6-DOF | Back paddles left / right | joint5 − / + (the right stick's left/right turns joint6, the tool roll) |
| MANUAL | PS | Switch the jog between joints and the tool (the console shows `Operation: MANUAL · TOOL JOG`) |
| MANUAL, tool jog | Left stick up/down | Tool forward / back (base frame, up to 5 cm/s) |
| MANUAL, tool jog | Left stick left/right | Yaw left / right (about the tool's own axis, up to 0.5 rad/s) |
| MANUAL, tool jog | D-pad up/down, left/right | Tool up/down, left/right (base frame, 3 cm/s; not below 2 cm under base_link) |
| MANUAL, tool jog | Right stick up/down, left/right | Pitch the tip up/down, roll about the gripper's pointing axis |
| MANUAL, tool jog | L2 / R2 (hold) | Open / close the gripper (up to 2 cm/s per finger; mock profile only, the arm has no gripper drive yet) |

The bindings are the table `TOOL_JOG_INPUTS` at the top of `remibot_console/cartesian_jog.py`. The tool jog solves the inverse kinematics every 50 ms with damped least squares on the arm's URDF: it slows down near singular poses, locks joints at their limits, keeps the joint speeds of the joint jog and never runs more than 0.15 rad ahead of the measured joints. On the five-axis arm it follows the commanded position first; rotations it cannot make are dropped. The gripper bindings are `GRIPPER_INPUTS` in `remibot_console/gripper_jog.py`.
| POT_ABOVE | L1 / R1 | Stir clockwise / counter-clockwise (enters STIRRING) |
| STIRRING | □ | Stop immediately, **returns to POT_ABOVE (not IDLE)** — take further action from POT_ABOVE before navigating to other preset positions |

---

## 6. Known Issues / TODO

- **Tracking accuracy**: The current sampled-trajectory + Position PID open-loop execution has limited tracking accuracy; some joints' PID gains are not yet fully tuned.
- **J4 vibration/noise**: Vibration/noise occurs at certain positions, related to static-friction threshold effects, gravity-compensation gain, and the recently added camera payload. Partially mitigated by increasing `motorVelPidKi` and introducing friction compensation (`motorStiction`), but not fully resolved — response is also less stable for small-amplitude movements.
- **Intermittent CANdle disconnects**: Occasional discover/registration failures, randomly dropping different motor IDs; confirmed unrelated to the motors themselves or their encoders/wiring. Once triggered a ROS2 process crash after extended continuous operation — **rebooting the computer resolved it**, but the root cause (likely accumulated system/connection state over a long session) remains unconfirmed.
- **Host-side debugging tooling**: Tuning currently relies heavily on manual CLI operations (`candletool` + various `tune_*.sh` scripts). Plan to build a GUI-based host monitor/debug assistant to lower the debugging barrier.
- **`joint5` at 2π**: the legacy `SAFE_JOINTS` preset and the old `prep` pose used `joint5 = 2π`. On 29–30 Nov 2026 J5 stopped near 5.97 rad and then ignored later commands, which suggests a drive position limit. `prep` now uses `joint5 = 0`. Read the J5 drive limits and errors (`candletool md -i 15 info`) before using J5 beyond ±π.

## 7. Branches and Releases

| Branch | What it holds | Rules |
| --- | --- | --- |
| `main` | The arm as it runs in the lab, currently the 5-DOF arm: ROS 2 workspace, operator console, drive scripts and tests. | The only long-lived code branch. Must pass the offline tests (`python3 -m pytest src/remibot_console/test`, one file at a time with ROS sourced). The lab PC runs `main` unless a task brief names another branch. |
| `sim/il` | Simulation and imitation learning in `sim/`: MuJoCo model of the six-axis arm with gripper, tasks, demonstrations, dataset conversion and evaluation. Pure Python with `uv`, no ROS; `sim/COLCON_IGNORE` keeps it out of `colcon build`. | Branched from `main`; merge `main` into it when `main` moves. Merged into `main` once the pipeline is stable. Task briefs live in `sim/tasks/`. |
| `feat/<topic>`, `fix/<topic>` | One change at a time, branched from `main`, or from `sim/il` for simulation work (for example `feat/wrist-camera`). | Merged back by fast-forward or pull request, then deleted. Record the commit ID of every experiment, because the branch name goes away. |
| `gh-pages` | The [lab handbook](https://peiyuwang1018.github.io/remibot/) and the dated work log; its own history, no code. | Edited in a separate worktree. |

Tags mark fixed points: `v0.x-…` for milestones (`v0.3-5dof-lift` is the course demo with the lift column), `hw-YYYY-MM-DD-…` for a commit verified on hardware, `archive/…` for work that is kept but not developed further, and `course-report-ss2026` for the first-semester report release.

Roadmap: the 5-DOF arm stays on `main` until the J2 actuator is replaced; then the 6-DOF upgrade continues on `main` in this repository (renamed from `kitchen_arm_ws` to `remibot` on 2026-11-30), with `v1.0-5dof` tagged before it and later 5-DOF fixes on `maint/5dof`. The local folder `~/kitchen_arm_ws` keeps its name.

History: on 2026-12-06 `main` was fast-forwarded to `feat/impedance-control` (which already contained `feat/gravity-compensation`) and both branches were deleted. Older handbook pages name them together with commit IDs; all those commits are on `main`.

See the handbook's [Git workflow](https://peiyuwang1018.github.io/remibot/guides/git-workflow/) page for the commands.

## 8. License

The code in this repository is released under the [MIT License](LICENSE), except `src/kitchen_arm_moveit_config`, which keeps the BSD license generated by the MoveIt Setup Assistant (see its `package.xml`). The [lab handbook](https://peiyuwang1018.github.io/remibot/) on the `gh-pages` branch is licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
