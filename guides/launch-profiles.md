---
layout: handbook
lang: en
translation_key: launch-profiles
title: Launch profiles
section: Robot reference
subgroup: system
nav_order: 3
permalink: /guides/launch-profiles/
legacy: launch-profiles
summary: Choose the process set for simulation, hardware inspection or the original kitchen demo.
---

**Remibot6 dual cameras.** On `feat/camera`, launch the physical and MuJoCo camera streams through `remibot_perception/cameras.launch.py`. The simulation defaults to DDS domain 46. [Camera launch commands](../dual-camera-perception/#launch)

## Profile reference

| Profile | What actually starts | When to use it |
| --- | --- | --- |
| `ui-dev` | Mock console, no CANdle | Learn the UI without hardware |
| `mock` | MoveIt fake hardware and RViz, the real state manager, `mock_drives.py` instead of the drives, operator console (since 4 Dec) | Practise the whole console session without the arm; see [The operator console](../operator-console/#mock) |
| `sim` | MoveIt fake hardware, joystick path, recorder and ROS console | Inspect planning and logging |
| `preview` | Falls back to fake hardware for control | UI preview, including the optional MuJoCo viewport |
| `hardware` | Physical CANdle, motor initialization, feedback, bridge, state manager, lift (removed in `main` since 30 Nov 2026) and console | Commissioned five-axis course apparatus |
| `arm-inspect` | CANdle and **motor initialization**, with no motion mapper | Hardware service session. Initialization zeros and enables the motors |
| `hardware-legacy` | CANdle, mapper, trajectory bridge and joystick, without the feedback bridge, recorder or state manager | Historical command path |
| `lift-only` | ROS console, recorder and joystick. Lift driver defaults to off | Historical isolated UI; deleted in `main` since 30 Nov 2026 |

## Before hardware bringup

An unqualified integrated launch defaults to `hardware`. The old initialization assumes the arm is already in its mechanical reference pose. For an existing live graph, the topic and action inspection commands in the [quick start](../quick-start/) are read-only. On the robot, use its actual ROS domain and source the installed CANdle workspace for custom motor message types. The current launch defaults to `~/motor_test_ws` for that separate workspace.


## Lift-free bringup check

**Status (2026-11-28):** committed ([`a8c2c03`](https://github.com/peiyuwang1018/remibot/tree/a8c2c03911006921fe8b5d53e94d7445f1a99f61)), offline tests pass (107 tests in a cloud workspace with ROS message stubs), **not verified on hardware**. The branch sits on `lab/gravity-compensation` and removes the lift driver, the `lift-only` profile, the `safe_lifting` pose and the `allow_uncalibrated` parameter. Layer 2 becomes:

`BOOT → WAITING_MANUAL_INIT → CALIBRATING → STOWED ⇄ READY`

**Enter Working** goes from `STOWED` to `READY` without motion; **Stow** returns home through `MOVING_TO_HOME`. Check the following in order before first use on the robot.

1. **Offline**: from the workspace root, after sourcing ROS and `install/setup.bash`, run `python3 -m unittest discover -s src/remibot_console/test -p "test_*.py"`. Expect all OK.
2. **Mock**: `./start_kitchen_arm.sh ui-dev`. Click Initialize → Zero → Enter Working → Enter Prep Pose → Stow. The state strip should read `MANUAL INIT → CALIB → STOWED → READY(IDLE) → PREP_POSE → MOV→HOME → STOWED`, with no LIFT state.
3. **Hardware, operator approval**: `./start_kitchen_arm.sh hardware`. tmux should no longer show a "Lift driver" pane. `ros2 topic echo /arm/feedback_status` should keep reporting `"state":"ok"`, and the console top bar shows `Feedback OK`. Repeat the sequence from step 2; after Stow the arm must reach home before `STOWED` appears.
4. **Feedback fault check (optional, operator's call)**: when the bridge reports missing axes, stale data or all-zero frames, the top bar and the System State → Feedback and Torque banner turn red and the τ meas column shows `--`. This is display only and gates no command; motion safety stays with the state machine and the drives.

| Observation | Next step |
| --- | --- |
| The state manager exits at start and mentions `poses.yaml` | This branch needs only `home`, `prep` and `over_pot`. Check for a stale install directory and rebuild with `colcon build` |
| State stays in `CALIBRATING` | `/arm/motors_ready` is not true; check the motor_init pane |
| After Stow the state stays in `MOV→HOME` or enters ESTOP | MoveIt or the trajectory bridge did not finish the home goal; check the state manager log |
| Top bar shows `Feedback partial` | `/joint_states` is fresh but `/arm/feedback_status` is absent: an older feedback bridge is running, or this is simulation |

**Fallback:** `git switch --detach v0.3-5dof-lift` (the course version with the lift) and rebuild. Recorded data is unaffected.

**Update (2026-11-30):** merged into `main`. On 29–30 Nov the flow `MANUAL INIT → CALIB → STOWED → READY → PREP_POSE → OVER_POT` ran on hardware without the lift; results of the Stow check and the feedback-loss check are not recorded yet.

[Profile definitions](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [Integrated launch](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [Motor initialization](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)


## Manual mode and ESTOP recovery

**Status (2026-11-30):** committed ([`add24c8`](https://github.com/peiyuwang1018/remibot/commit/add24c8eac663e9b58ef5f172f89cfb7fecb4cfe)), offline tests pass (131 tests in a cloud workspace with ROS message stubs), **not verified on hardware**.

**Manual mode (joystick jog).** After ○ switches to MANUAL, the sticks jog the joints directly (through `/arm/joint_targets`) while the system is `READY` and resting in `IDLE`, `PREP_POSE` or `OVER_POT`:

| Input | Joint | Full-stick speed |
| --- | --- | --- |
| Left stick left-right / up-down | J1 / J2 | 0.3 rad/s |
| Right stick up-down / left-right | J3 / J5 | 0.3 / 0.6 rad/s |
| L2 / R2 triggers | J4 positive / negative | 0.3 rad/s |

Targets stay within the joint limits and at most 0.15 rad ahead of the measured joint, so a blocked joint does not jump when the stick is released. The sticks do nothing while a MoveIt motion or stirring runs. Before 30 November, MANUAL only set a flag: no node read the sticks in the hardware profile.

**What ESTOP reset does.**

| ESTOP cause | Drive calibration | After Reset |
| --- | --- | --- |
| Planning failure, joystick Options, joystick heartbeat timeout, ... | still valid (the drives kept answering) | MoveIt plans home, `MOV→HOME` → `STOWED` |
| Drive feedback lost: power cut, CAN dropout, drive reboot | lost (encoder zero is gone) | back to `MANUAL INIT`: place the arm at the home markers and press Initialize |

A drive that stays silent on `/md/joint_states` (all-zero frame or missing) for more than 0.3 s counts as lost, and the ESTOP reason lists its ID. The need to re-initialise is also recorded when ESTOP is already latched (for example a planning failure followed by a power cut). Re-initialisation in `CALIBRATING` runs: a 2 s settle check (aborts if any drive moves more than 0.01 rad) → disable → zero → POSITION_PID → target 0 → enable → check every drive reads close to 0. A failure names the step in the ESTOP reason. The console ESTOP bar shows the reason, and the Reset button says what reset will do.

First hardware check (operator approval required):

1. Start normally, switch to MANUAL in READY, nudge the left stick: J1 turns slowly and stops on release.
2. In `OVER_POT`, press Options for ESTOP, then Reset: the arm plans home and ends in `STOWED`.
3. With the arm near home, switch the supply OUTPUT off for about 3 s and back on: ESTOP with `drive feedback lost` in the reason. Reset, place the arm at the home markers, press Initialize, keep still for 2 s: `STOWED` without any joint jumping.

| Symptom | Next step |
| --- | --- |
| ESTOP after Initialize, reason contains `candle_ros2 is not importable` | The state manager pane did not source `motor_test_ws`; restart with the new `start_kitchen_arm.sh` |
| Reason contains `moved ... during the settle check` | A drive moved during the settle check; steady the arm or rest it on the stops and retry |
| Reason contains `/md/zero success=[...]` | md_node refused to zero in this state; keep the log and fall back to a full restart |
| Sticks do nothing in manual mode | Check the header shows MANUAL, Layer 3 is IDLE / PREP_POSE / OVER_POT and no motion is running |

Stop the whole system with `bash scripts/stop_kitchen_arm.sh`. It ends the tmux session and leftover background processes such as `rsp.launch.py` and `robot_state_publisher`; `start_kitchen_arm.sh` now calls it before starting. Recordings now also contain `/rosout`, `/remibot/system_state` and the transition topics, so a planning failure can be explained afterwards.


## Console layout on the hardware profile (4 Dec)
{: #console}

Written 4 Dec after a review of the console, offline tests only. Applies to `--backend ros2_state` (hardware) and `--backend mock` (`ui-dev`); the simulation profiles (`--backend ros2`) keep the old layout.

| Problem | Change |
| --- | --- |
| The window could not be shorter than 1140 px, so on a 1080 px screen the bottom, including **Emergency Stop**, was cut off | Panels scroll instead of forcing height; the window now fits 658 px (1366 × 768 screens included) |
| Every Initialize, Enter Teaching or Start Recording needed a switch to the System State tab | **Next:** beside the state strip shows the actions valid right now (at most four, the first highlighted). Each one clicks the matching State Controls button, so the rules and dialogs stay the same |
| Two header bars (Runtime / I/O and System State) | One header: Feedback, ROS link, motors ready and joystick next to the title; World, HW, Home, Authority, Contact and the motor-mode selector are gone (they were not wired to the hardware) |
| The Workbench sliders, **Send Target**, waypoint **Preview (Sim)** and **Plan/Execute** sent goals straight to `/arm_controller/follow_joint_trajectory`, so on the hardware they moved the real arm within 1–2.5 s in any state, past the state manager, although labelled "Sim" | Left out on hardware; the tab is now **Joints and Scope** (joint table, pose, signal plot, view) |
| Homing, Tool, Control Source, Teaching Drag and the Motors and Tuning tab duplicated the state machine or only logged a TODO on ROS | Left out on hardware |
| State Controls: 16 buttons in one grid | Grouped: Start and stop, Drag teaching, Working poses, Tools |
| The arm was only visible in RViz; the console's **View** box (MuJoCo modes) needs an MJCF and MuJoCo, and three of its modes simulate an arm of their own. Streaming RViz screenshots is slow (whole window images over ROS) | **Arm (live)** above the state graph and in Joints and Scope: the URDF meshes, thinned to about 3 400 triangles, posed from the measured joint angles and drawn with QPainter (about 15 ms a frame, at most 15 frames a second, only when an angle moved by 0.1° or more). No RViz, MuJoCo or OpenGL. Drag to orbit, Shift-drag to pan, wheel to zoom, double-click to reset; the feedback verdict sits in its corner so a frozen picture is not mistaken for a live one |
| Tab order | System State (opens first), Trajectories, Trajectory Editor, Joints and Scope, Data Recorder (was History), Logs |

`--legacy-workbench` brings the old layout back.

<figure class="report-figure">
<a href="{{ '/assets/console-operator-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-operator-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The console in the operator layout at STOWED: one header with status pills and the state strip, and on its right Next: Enter Working State (highlighted) and Enter Teaching; below, the live 3D arm above the state graph, the tabs System State, Trajectories, Trajectory Editor, Joints and Scope, Data Recorder and Logs, the grouped State Controls, the feedback table, the state graph, and the emergency stop bar at the bottom."></a>
<figcaption>Operator layout at STOWED with the mock backend, joint angles from the mock (offline screenshot, 1600 × 900).</figcaption>
</figure>
