---
layout: handbook
lang: en
translation_key: gravity-compensation
title: Evaluate gravity compensation
nav_title: "Gravity compensation"
section: Practice
subgroup: methods
nav_order: 17
permalink: /guides/gravity-compensation/
summary: Check the sign and scale of the gravity torque with an offline model and static holds before any drive-level feedforward.
---

For an introduction to drive modes, gains and feedback torque, read [Actuator control modes](../mab-control-modes/#impedance).

## 0. Status

| Item | Status (2026-11-28) |
| --- | --- |
| Code | Committed as [`632f518`](https://github.com/peiyuwang1018/remibot/tree/632f5188f45251975741527275320ca295b33e4d), on top of the tracking change `9231eb9`; both are in `main` since 30 Nov 2026 |
| Offline tests | Passed in a cloud workspace (Python 3.13, no ROS): 27 new, plus the existing `test_recording_table` (3) and `test_arm_joint_mapper_filtered` (2). **Rerun on the lab PC** |
| Segment replay | Done for `f826956e` (2026-08-09) and `6f09b688` (2026-08-11); two runs on the same input give identical SHA-256 |
| Hardware | **Not verified.** Drive feedforward is **not implemented**; this branch sends no torque |
| One-command holding test (2026-12-02) | `scripts/gravity_hold_test.sh` on branch `feat/gravity-compensation` automates section 5. **First full hardware run on 2026-12-02**, results in [5.1](#first-result) |

The branch adds two offline tools, `scripts/gravity_model.py` and `scripts/gravity_replay.py`. Neither opens CAN or publishes topics.

The follow-up change [`a8c2c03`](https://github.com/peiyuwang1018/remibot/tree/a8c2c03911006921fe8b5d53e94d7445f1a99f61) removes the lift and wires the same model into the console: System State → **Feedback and Torque** shows τ meas, τ model, Δτ and a still-hold flag live, and the History tab starts and ends segments, saves notes and runs **Gravity replay**. All of this is in `main`. The console path ran on hardware on 29–30 Nov; see [Launch profiles · Lift-free bringup check](../launch-profiles/). The offline tools and commands are unchanged.

## 1. Two facts to settle first

**The baseline drive mode has no torque feedforward.** `motor_init.py` puts all five MD20 drives in `POSITION_PID`. According to the [MAB motion-mode documentation](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html), only Impedance mode (and Raw torque, its kP = kD = 0 case) adds `torque_ff` to the output. Position PID cascades a position loop into a velocity loop and has no feedforward input. A non-zero `target_torque` in `/md/motion_command` is therefore no evidence that feedforward is active on the baseline. Real feedforward needs a mode change and retuning, which is a separate design and authorisation (section 8).

**Static torque in the baseline mode already tests the model.** During a still hold in Position PID, the integrator ends up carrying gravity plus static friction. `/md/joint_states.effort` reports the drive output torque, and the August segments already contain `/md/joint_states`. The first step therefore leaves the drives alone and compares the model with measured holding torque.

## 2. Scope and conventions

| Item | Value |
| --- | --- |
| Hardware | Five-axis MAB MD20, base upright (`--base-rpy 0 0 0`), no gripper |
| URDF | Default `src/kitchen_arm.SLDASM/urdf/kitchen_arm.urdf` (SHA-256 prefix `435b604630b2`; moving mass 1.301 kg plus base_link 0.232 kg). `kitchen_arm.SLDASM.urdf` adds a 0.1 kg `tool_link` on link5 |
| Angles | rad in the URDF joint frame. `motor_init.py` zeroes the drives at the URDF zero pose |
| Torque | N·m. `tau_joint` is the joint-side holding torque `dV/dq`; positive acts along the positive joint direction |
| External transmission | Position: `q_act = direction × q_joint / gear_ratio`; virtual work gives `tau_act = direction × gear_ratio × tau_joint`. J4: `tau_act = −1.5 × tau_joint` |
| Open question | Whether MD20 `effort` is already scaled to the actuator output shaft (depends on the gear ratio and torque constant configured in the drive); see section 6 |

## 3. Sync the lab PC and verify offline

The lab PC is on `main @ a11ee42`, level with the remote. `data/recordings/` is ignored by git, so switching branches leaves it alone. Check for uncommitted work first; note it or commit it on its branch rather than resetting.

```bash
cd ~/kitchen_arm_ws
git status -sb
git fetch origin
git switch main
git pull --ff-only
git rev-parse HEAD            # expect 632f5188f45251975741527275320ca295b33e4d or later
source /opt/ros/humble/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

Run the tests from the workspace root:

```bash
python3 -m unittest discover -s src/remibot_console/test -p test_gravity_model.py -v
PYTHONPATH=src/remibot_console python3 -m unittest discover -s src/remibot_console/test -p test_recording_table.py -v
python3 -m unittest discover -s src/remibot_console/test -p test_arm_joint_mapper_filtered.py -v
python3 -m unittest discover -s src/remibot_console/test -p test_arm_feedback_bridge.py -v
```

| Expected | If it fails |
| --- | --- |
| 27 new tests OK. They include the single link (1 kg, 0.1 m, axis −y so a positive angle lifts the COM): +0.981 at horizontal zero, 0 vertical, −0.981 N·m flipped (tolerance 0.001); agreement with central differences of potential energy (steps 1e-4 and 1e-5) to 1e-6 N·m on 20 random and 4 named five-axis poses; zero torque on the vertical J1 axis; shuffled input matched by name; explicit errors for missing axes, NaN/inf and duplicate names | Check `git rev-parse HEAD` and the URDF hash, then which interpreter runs (`which python3`) |
| Existing regressions pass; the feedback-bridge test needs ROS sourced | If only an existing test fails, record the error: it concerns the environment or branch baseline, not this change |

Compute model torque for the named poses as a reference:

```bash
python3 scripts/gravity_model.py --poses src/remibot_bringup/config/poses.yaml
```

Expected excerpt (joint side / actuator side, N·m): `home` J2 +1.2001, J3 +0.7503, J4 +0.0716 / −0.1073; `prep` J2 +0.6127, J3 +0.7456, J4 +0.0716 / −0.1073; `over_pot` J2 −1.4981, J3 +0.6958. J1 and J5 are zero with the base upright. If the values differ, check the URDF path and hash in the first output line.

## 4. Replay existing segments

Also source the motor workspace so `candle_ros2/msg/MotionCmd` decodes. Without it the reference columns stay empty, but the torque comparison still runs.

```bash
source ~/motor_test_ws/install/setup.bash   # adjust to the lab PC's candle_ros2 workspace
read -r -p "Segment directory: " segment
/usr/bin/python3 scripts/gravity_replay.py "$segment"
/usr/bin/python3 scripts/gravity_replay.py "$segment" --output /tmp/gravity_rerun
sha256sum "$segment"/gravity/*.csv /tmp/gravity_rerun/*.csv
```

Outputs land in `<segment>/gravity/`: `gravity_replay.csv` (per sample: position, velocity, reference, model torque, measured torque, residual, valid flag and reason), `gravity_holds.csv` (mean and standard deviation per static-hold window) and `gravity_replay_meta.yaml` (segment ID, segment commit, URDF and motor_config hashes, thresholds, invalid-frame counts). The CSV hashes of the two runs must match.

**Reference reading: segment `2026-08-09T20-21-56_joy_f826956e` (recorded at `e6d01e0`)**

- Default thresholds: `samples=7677 valid=7576 holds=0 duplicate_frames=0 all_zero_frames=101`. The all-zero frames are at the end, after the drives stopped reporting. There are no hold windows because the joystick reference kept changing.
- In the quasi-static stretch at 24–66 s (all joints |v| < 0.05 rad/s), the pose is about `(0, 0.25, 0.79, 1.04, 0)`:

| Joint | Model N·m | Measured N·m (range of 2 s bin means) | First reading |
| --- | --- | --- | --- |
| J2 | +1.04 to +1.08 | +1.6 to +2.9 | Same sign; measured about 1.5–2.8× the model |
| J3 | +0.61 | +0.3 to +1.5 | Same sign; drifts within the friction band |
| J4 | −0.035 | −0.14 to +0.21 | Model is smaller than the friction band; inconclusive |

These come from teleoperation pauses, not a controlled trial. Treat them as hypotheses, not results.

| Observation | Interpretation and next step |
| --- | --- |
| `valid_samples` is 0, or many `missing=`/`stale=` | `/md/joint_states` lacks axes or stops. Check `message_counts` and `unknown_motor_ids`; names should be `Joint 11` or `11` |
| `all_zero_frames` > 0 | Drives disabled or not reporting; those frames are already invalid. Do not work around it with `--source parquet`: the feedback bridge republishes all-zero frames as 0 rad, which looks like a hold |
| Measured ≈ 0 near `home` while the model says ≈ 1.2 N·m | At zero the arm rests on its support rather than being held by the motors; exclude such windows |
| Measured and model have opposite signs on one axis | Check that axis's `direction` against the URDF axis with `scripts/passive_direction_check.py`; do not flip the model |
| Measured/model ratio is stable across poses but not 1 (the J2 first reading) | Three candidates: missing mass in the URDF (motors, cables, fasteners), `effort` not being output-shaft torque, or an extra load in the external transmission. Section 6 separates them |
| Large drift at one pose (the J3 first reading) | The Position PID integrator settles anywhere inside the friction band; use the two-sided approach in section 5 |
| `tau_meas` is empty with `--source parquet` | Expected: the feedback bridge does not forward effort. Use the default `md` source |

## 5. Hardware · Pose sweep in the baseline mode (operator approval)

### 5.0 One command (recommended)
{: #one-command}

`scripts/gravity_hold_test.sh` runs the two-sided method below automatically. It starts its own `md_node`, so **stop the console first** (`bash scripts/stop_kitchen_arm.sh`).

```bash
cd ~/kitchen_arm_ws
git fetch origin && git switch feat/gravity-compensation && git pull --ff-only
bash scripts/gravity_hold_test.sh --dry-run   # route and model torques, no hardware
bash scripts/gravity_hold_test.sh             # the real run, about 3 min
```

1. Power on with the arm resting on the home markers, work area clear, one hand on the supply OUTPUT key.
2. The script checks that the arm is still for 2 s, then asks for Enter. It zeroes all drives at home, holds 0 and enables (the same as `motor_init.py`).
3. It moves at up to 0.2 rad/s along the route in `scripts/gravity_hold_poses.yaml`: home → prep → turn J1 to 1.867 → reach out in three steps to `over_pot`. Each hold pose is approached once from above and once from below (J2–J4 offset by 0.08 rad), held 2 s to settle and recorded for 3 s.
4. It returns home the same way and asks for Enter before disabling.

On lost feedback, a tracking error above 0.3 rad for 1 s or a stall above 10 N·m, it holds the arm where it is. Enter then returns home slowly; Ctrl-C disables immediately (support the arm first).

**Reading the result** (`~/joint_tests/<time>_gravity_hold.txt`): per pose and joint it lists the model torque, the measured torque from above and below, their **mean** (gravity estimate) and **band** (half the difference, the static friction estimate). Per joint, **scale** is measured/model fitted over all poses.

| Result | Meaning | Next step |
| --- | --- | --- |
| J2 and J3 scale 0.8–1.2 | Model mass and centre of mass are right | Continue with friction identification |
| Scale clearly different from 1 but the same at every pose | Mass or effort scale off by a constant factor | Section 6 (known mass) decides which |
| Verdict `SIGN` | Joint direction or torque sign convention mismatch | Check `direction` in `motor_config.yaml` before anything else |
| Scale changes from pose to pose | Centre of mass in the wrong place, or friction dominates | Compare the band with the mean; correct the model (section 7) |
| J4 and J5 "scale not judged" | Their gravity load stays below 0.3 N·m on this route | Expected |

The manual procedure below does the same by hand and remains the fallback.

### 5.1 First result (2026-12-02)
{: #first-result}

The full write-up, with the method, a figure and the friction plan, is in the [gravity and friction report](../gravity-report/).

Run `2026-12-02T16-16-57` on the lab PC, all four poses, no abort. Mean of the two approach directions (N·m):

| Pose | J2 model | J2 measured | J3 model | J3 measured | J2 band | J3 band |
| --- | --- | --- | --- | --- | --- | --- |
| prep_turned | +0.61 | +1.11 | +0.75 | +0.91 | 1.35 | 0.41 |
| reach_33 | −0.06 | +0.13 | +0.75 | +0.94 | 0.58 | 0.52 |
| reach_67 | −0.79 | −0.95 | +0.73 | +0.99 | 0.60 | 0.46 |
| over_pot | −1.50 | −1.94 | +0.70 | +0.96 | 0.80 | 0.44 |

Conclusions:

1. **The model has the right shape.** The J2 mean follows the model through its sign change; a straight-line fit gives measured ≈ 1.45 × model + 0.22 N·m with residuals below 0.03 N·m. J3 is about 1.3 × model at every pose.
2. **The earlier "J2 holds 3.6 × the model at prep" was static friction**, not a model error: approaching prep from below gives +2.46 N·m (the earlier single-direction reading was 2.1–2.4), from above −0.24 N·m.
3. **Friction is as large as gravity**: band about 0.6–1.35 N·m on J2 and 0.45 N·m on J3. Friction identification is required before impedance control.
4. **Missing mass is the likely cause of the scale.** An extra point mass of about 0.4 kg on `link3` (0.04 m along its x axis) brings the RMS error over J2–J4 from 0.24 to 0.07 N·m. This is a hypothesis to confirm by weighing the forearm assembly or with the known-mass test (section 6), not a correction to apply yet.
5. **J1 held a constant +0.65 N·m** at J1 = 1.867 although it carries no gravity load. Either the position loop keeps the static friction from the J1 rotation, or a cable pulls on J1. Turning to 1.867 from the other side tells them apart (the sign flips only for friction).

### 5.2 Friction sweep (one command)
{: #friction-sweep}

`scripts/friction_sweep_test.sh` measures friction with constant-speed sweeps; the principle is in the [report, section 7](../gravity-report/#friction-plan). Same preparation as 5.0: console stopped, arm on the home markers, hand on the supply.

```bash
cd ~/kitchen_arm_ws
git pull --ff-only                                       # on feat/gravity-compensation
bash scripts/friction_sweep_test.sh --dry-run            # ranges, speeds, duration; no hardware
bash scripts/friction_sweep_test.sh --joints joint2      # first run: one joint, about 1.5 min
bash scripts/friction_sweep_test.sh                      # all joints, about 5 min
```

1. Startup is the same as the holding test: register the drives, check the arm is still, press Enter, zero at home, enable.
2. The arm goes home → prep → J1 to 1.867 at prep (the `base_pose`). Each joint in `order` then moves to the low end of its range and sweeps up and down once per speed (0.05 → 0.3 rad/s), pausing 1 s at each end, while the others hold. Ranges and speeds are in `scripts/friction_sweep.yaml`.
3. Back along the same route to home; press Enter to disable. Aborts behave as in 5.0.

**Preview in MoveIt first** when ranges change. With the arm not driven (`bash scripts/stop_kitchen_arm.sh`), start `ros2 launch kitchen_arm_moveit_config demo.launch.py`, optionally `python3 scripts/kitchen_scene.py`, then `bash scripts/sweep_preview.sh --joints joint3,joint4`. It asks MoveIt to validate every 0.01 rad of the path and animates it in RViz at 4 × speed; it refuses to run while md_node, the mapper or the trajectory bridge are up. Without ROS, `python3 scripts/sweep_collision_check.py` gives the minimum distance per link pair from the same meshes and SRDF. With the 2 Dec ranges the closest pair is link2–link4 at 34 mm (J3 = 0.20); cables and the gripper are not in the URDF and still need a look.

**Reading the report** (`~/joint_tests/<time>_friction_sweep.txt`), per joint:

| Line | Meaning |
| --- | --- |
| `f mean` per speed | (up − down)/2 over all angle bins; does not use the model |
| `f up`, `f down` | each direction against the URDF gravity; only as good as the model (J2/J3 are ~1.3 × the model) |
| `fit … F_c, F_v, R²` | Coulomb and viscous coefficients; R² near 1 means the linear model fits |
| `gravity over the sweep` | measured (up + down)/2 against the model, a second check of the missing mass |
| `reversal travel` | motor angle after a reversal until friction has swung 75 %; about 0.01 rad for a stiff joint, more on J1 because of the belt |

The J1 belt was re-tensioned on 2 Dec. The remaining reversal travel on every joint is mostly the actuator gearbox backlash plus compliance; the 0.1 rad left out after each reversal (`skip_travel`) is well above that.

### 5.3 Manual holding test (fallback)

No control code or parameter changes: `motor_init.py` stays in `POSITION_PID` and the mapper keeps `target_torque` at 0. The operator checks the physical emergency stop and the assembly (URDF, end effector and payload, base orientation, axis count) and sets reachable, collision-free poses and amplitudes.

**Suggested poses (to be confirmed on site).** J1 = J4 = J5 = 0, J3 = 0.785. J2 takes the values below. The model torque crosses zero between 0.6 and 1.2, which tests scale and sign at the same time:

| J2 rad | Model J2 | Model J3 | Model J4 (joint / actuator) |
| --- | --- | --- | --- |
| 0.30 | +0.911 | +0.705 | +0.047 / −0.071 |
| 0.60 | +0.383 | +0.754 | +0.064 / −0.096 |
| 0.90 | −0.178 | +0.735 | +0.075 / −0.113 |
| 1.20 | −0.724 | +0.651 | +0.080 / −0.119 |

Add the August reference pose `(0, 0.244, 0.785, 1.047, 0)` (the old `safe_lifting` in the main-branch `poses.yaml`; model J2 +1.081, J3 +0.610, J4 −0.036 / +0.054) to compare with the August data. Recompute model values for any pose changed on site with `gravity_model.py --q ...`.

**Per pose:**

1. Use the approved command path (GUI waypoint or trajectory bridge) to reach `target − 0.1 rad`, then start a segment: `ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'` (History → Start segment in the console does the same).
2. Command the target and hold still for ≥ 5 s (approach from below).
3. Command `target + 0.1 rad`, return to the target and hold ≥ 5 s (approach from above).
4. End the segment: `ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'`. Write the pose name in the segment's `metadata.yaml` `notes` or in the lab log (console: History → select the segment → Notes → Save notes). During the hold, the Feedback and Torque panel should show "Still hold: yes" under a `Feedback OK` banner.
5. Replay: `/usr/bin/python3 scripts/gravity_replay.py "$segment"`; expect `holds=2`.

**Readings and criteria (first draft, revise after the first round):**

- Gravity estimate: average of the two directional hold means. Static friction estimate: half their difference.
- For axes with |model| > 0.1 N·m, the estimate and the model have the same sign, and J2 changes sign between 0.6 and 1.2 rad.
- For each axis, check whether estimate/model is stable across poses. Log the ratio with the friction estimate.
- If the direction is wrong, or the arm oscillates or whines, the operator ends the trial and restores the baseline.

## 6. Hardware · Calibrate the effort scale with a known mass (approval required)

Goal: establish whether `effort` is output-side joint torque without relying on URDF masses. Hold and record at a pose with a well-defined horizontal lever (for example J2 = 0.6 in the table). Then hang a known mass m at a measured point on link3 and record again with the two-sided method from section 5.

```bash
# Example: 0.5 kg at (0.1, 0, 0) m in the link3 frame; use the actual point and mass
python3 scripts/gravity_model.py --q joint1=0,joint2=0.6,joint3=0.785,joint4=0,joint5=0 --payload link3:0.5:0.1,0,0
```

In this example the model predicts J2 +0.501 and J3 +1.236 N·m when loaded (+0.383 / +0.754 unloaded), so Δ = +0.117 / +0.482 N·m.

| Δmeasured / Δmodel | Conclusion | Next step |
| --- | --- | --- |
| About 1 | `effort` is output torque; the section 5 offset comes from missing URDF mass | Correct the mass parameters (section 7) |
| Proportional to a gear ratio or constant | `effort` is not output-side, or the drive's torque constant or gear ratio is misconfigured | Read and record that MD20's actuator configuration with the MAB tools; do not apply a hard-coded factor in ROS |
| Large and unstable | Friction or cable tension dominates | Use a larger mass, a longer hold or another pose |

## 7. Correct the model

Do not silently edit the SolidWorks-exported URDF. Represent missing lumped masses (for example the J3 motor mounted on link2) with `--payload link:mass:x,y,z`, and log where each parameter came from (scale, CAD or fit). A multi-pose least-squares identification tool is **not implemented yet**; add it once data from sections 5 and 6 exist.

## 8. Preconditions for drive feedforward (not authorised, not on this branch)

Consider this only when sections 5 and 6 give stable conclusions and the day's task explicitly authorises it. The operator and the responsible lead first confirm:

- After switching to Impedance mode, `kp`/`kd` must be retuned (`candle_ros2/msg/ImpedanceCmd`, including `max_output`); the Position PID gains do not carry over.
- Feedforward units and limits, and what the drive does on communication loss or node exit. The MAB motion-mode page does not cover a watchdog; check the CANdle-SDK and candle_ros2 versions on the lab PC separately (its feedback names use the `Joint 11` form).
- Off by default, with the existing Position PID launch kept as the baseline. Compare off and on with the same PID, payload and hold time, and analyse static offset, RMS, peak, vibration or saturation in the same window. Report no improvement percentage before measuring.

## 9. Recovery

The gravity model and replay change no control node, motor configuration or launch parameter. The course version with the lift is tagged `v0.3-5dof-lift`. Replay outputs live in each segment's `gravity/` subdirectory; they are local and can be deleted and regenerated at any time.

## 10. Evidence and logging

Keep for every trial: the segment directory (`segment.mcap`, `metadata.yaml`), the three `gravity/` outputs, the tested commit, the URDF and payload parameters, and the on-site assembly and emergency-stop notes. The lab log holds only the date, commit, segment ID, a one-line conclusion and a link to the relevant section here.

Code: [`gravity_model.py`](https://github.com/peiyuwang1018/remibot/blob/632f5188f45251975741527275320ca295b33e4d/scripts/gravity_model.py) · [`gravity_replay.py`](https://github.com/peiyuwang1018/remibot/blob/632f5188f45251975741527275320ca295b33e4d/scripts/gravity_replay.py) · [Tests](https://github.com/peiyuwang1018/remibot/blob/632f5188f45251975741527275320ca295b33e4d/src/remibot_console/test/test_gravity_model.py) · Related: [Diagnose joint tracking](../record-a-run/#diagnose-tracking) · [Record a run](../record-a-run/)
