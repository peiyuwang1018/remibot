---
layout: handbook
lang: en
translation_key: mab-control-modes
title: Actuator control modes
summary: The five-axis arm runs in position PID mode. This tutorial covers MD20 drive modes, J4 command mapping and gravity feedforward tests.
section: Practice
subgroup: hardware
nav_order: 12
permalink: /guides/mab-control-modes/
---

## 1. MD20 control modes
{: #modes}

| Mode | Input and control law | Use and tuning |
| --- | --- | --- |
| `POSITION_PID` | The outer position loop converts angle error into a speed reference. The inner velocity loop produces a torque demand. | Remibot’s five-axis tracking baseline. Validate the inner loop first, then measure position overshoot, settling time and steady error. |
| `VELOCITY_PID` | The drive follows a speed in rad/s by adjusting torque. | Characterise the speed loop on a constrained single axis. Watch speed error, oscillation and integral saturation. A sustained nonzero reference keeps the shaft moving. |
| `IMPEDANCE` | Reference angle, speed and feedforward torque drive a local spring–damper law. | Compliant holding and gravity feedforward. Vary stiffness, damping and model feedforward separately. |
| `RAW_TORQUE` | Track a torque demand in N·m. The system above the drive takes responsibility for joint position stability. | Single-axis torque experiments. A loaded arm needs an independent stabilisation and protection design. At zero commanded torque it can fall. |
| Position Profile / Velocity Profile | The drive interpolates positions under speed, acceleration and deceleration limits, or ramps between speeds under acceleration and deceleration limits. | Smooth single-axis transitions. Check configured limits and arrival time before tuning the underlying loop. Adding an independent profile to each axis can change the timing of a coordinated MoveIt trajectory. |
| `IDLE` | The runtime interface exposes an idle state. A gravity load needs independent support. | Unload the joint before releasing holding torque. Verify the physical stop separately. |

The MD20 supports both profile modes. The vendor’s ROS 2 node lists five strings for `/md/set_mode`: `IDLE`, `POSITION_PID`, `VELOCITY_PID`, `IMPEDANCE` and `RAW_TORQUE`. An unrecognised string selects IDLE and reports false for the affected drive. Check the installed service implementation before experimenting with mode names. [MD20 hardware](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/MD20.html) · [Drive modes and tuning](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html) · [ROS 2 MD node](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html)

## 2. Shoulder gravity torque
{: #gravity}

J2 rotates about a horizontal axis. When the combined centre of mass of the forearm and payload lies directly below the shoulder axis, their weight produces zero torque about that axis. As the arm extends forward, the horizontal moment arm increases and the shoulder must supply a continuous holding torque. For a single link, the required balancing torque has magnitude `m g l |sin(q)|`, with angle measured from vertically downward. For the real shoulder, include the masses and centres of mass of all downstream links and the payload. An ideally vertical base-yaw axis J1 has almost no gravity torque, a useful model check.

The five-axis arm holds position with cascaded PID. Position and velocity errors drive the feedback loops. Integral action can sustain holding torque after the error reaches zero. To measure the contribution of a gravity model, impedance mode accepts a separate feedforward torque while stiffness and damping stay fixed across trials.

## 3. Impedance control and gravity feedforward
{: #impedance}

In actuator-output coordinates, the local impedance controller requests the following torque before output limiting. Use rad, rad/s and N·m.

```text
τ = Kp × (q_ref − q) + Kd × (v_ref − v) + τ_ff
```

Set the position reference to the measured angle and the speed reference to zero. At rest both feedback terms vanish, yet the model can already supply the balancing torque through `τ_ff`. If the payload estimate is imperfect, stiffness restores the angle and damping opposes motion. Near static equilibrium without saturation, residual angle error is approximately the difference between required and predicted torque divided by stiffness, with all three quantities expressed at the same shaft.

MAB documents position and velocity targets for the cascaded position mode. Its impedance law explicitly adds the supplied torque. The presence of a `target_torque` field in a shared ROS message does not establish that every mode uses the field. Raw torque can also carry a model estimate, but then the host must provide posture feedback. On Remibot, retaining the drive’s local PD loop lets us test the PC’s gravity model separately. [Manufacturer’s controller equations and inputs](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html)

## 3.1 Switching modes safely
{: #switching}

Mode, impedance gains and torque limit are drive registers. `/md/set_mode` calls `setMotionMode`; `/md/impedance_command` writes `motorImpPidKp`, `motorImpPidKd` and `maxTorque`. md_node only writes them to RAM, so they last until the drives are power-cycled; only agreed safety settings such as the position limits are saved to flash.

**Observed on 2 Dec:** after `set_mode` on an enabled arm the drives' target position resets to 0, and a target equal to the previous write is not applied again (the md_node log had no failed writes). At the turned prep pose J1, whose target was constant, swung from 1.85 rad back to 0; J2–J4, whose targets changed every cycle, dipped and recovered within 40 ms.

Rules that follow:

1. **Choose the mode once, at home, while disabled.** After zeroing, the reset target 0 is where the arm already is. Enable afterwards.
2. **Never call `set_mode` while the arm is enabled and away from home.** Change stiffness by writing gains with the target at the current angle; return home before disabling or choosing another mode.
3. **Enable under a low torque ceiling** (feedforward + 0.6 N·m) and raise it only after the arm has held home for 0.5 s.
4. **Never send the same target twice in a row**; the bench scripts alternate it by 2e-5 rad.
5. **Restore `maxTorque`** after a test (the impedance test reads it before and writes it back), or power-cycle the drives.

## 4. J4 command mapping
{: #remibot}

The five-axis initialiser registers CAN IDs 11–15, checks that the drives have settled, zeroes them, selects `POSITION_PID` through `/md/set_mode`, enables the drives and publishes `/arm/motors_ready`. Once ready, the mapper converts `/arm/joint_targets` into `/md/motion_command`. It currently fills every `target_torque` entry with `0.0`. [Initialiser](https://github.com/peiyuwang1018/remibot/blob/9231eb9/scripts/motor_init.py) · [Mapper](https://github.com/peiyuwang1018/remibot/blob/9231eb9/scripts/arm_joint_mapper_filtered.py) · [Joint configuration](https://github.com/peiyuwang1018/remibot/blob/9231eb9/scripts/motor_config.yaml)

J4 uses CAN ID 14, direction −1 and an external transmission ratio of 1.5. The repository maps joint position `+0.30 rad` to actuator-output position `−0.20 rad`. If this mapping is verified on the physical transmission, conservation of work gives `τ_motor × dθ_motor = τ_joint × dq_joint`. In an ideal lossless transmission, joint balancing torque `+1 N·m` would require `−1.5 N·m` at the actuator output. This is a coordinate check. Measure the real zero, transmission efficiency and torque calibration. The internal reduction is already included at the actuator output.

## 5. ROS 2 commands and practice
{: #commands}

Source the lab environment on Ubuntu 22.04 with ROS 2 Humble. Interface inspection only requires the installed package. Service and topic inspection require the corresponding running nodes. The full arm launcher zeroes and enables drives, so it is unnecessary for inspecting message definitions.

```bash
source /opt/ros/humble/setup.bash
source ~/motor_test_ws/install/setup.bash
ros2 interface show candle_ros2/srv/SetMode
ros2 interface show candle_ros2/msg/MotionCmd
ros2 interface show candle_ros2/msg/ImpedanceCmd
ros2 service list -t | grep '/md/'
ros2 service type /md/set_mode
ros2 topic info -v /md/motion_command
ros2 topic echo --once /md/joint_states
ros2 topic hz /md/joint_states
```

Use `info -v` to identify command publishers, `echo` to inspect drive names and array lengths, and `hz` to check continuity. Press Ctrl+C to stop monitoring. A missing message definition points to the package or overlay path. If the type resolves but feedback is absent, check the node, its endpoints and drive registration.

**Motor-free exercise.** Source both setup files in two terminals on the same ROS domain. Listen on a lesson topic in A and send one frame in B. The driver subscribes to a separate topic.

```bash
# A
ros2 topic echo --once /remibot_lesson/example_command candle_ros2/msg/MotionCmd
```

```bash
# B
ros2 topic pub --once /remibot_lesson/example_command candle_ros2/msg/MotionCmd \
  '{device_ids: [14], target_position: [-0.20], target_velocity: [0.0], target_torque: [0.0]}'
```

Expect ID 14 and the three specified targets in A. A real mode change uses the `/md/set_mode` service. Pair each `device_ids` entry with a `mode` and inspect every `success` value in the response. The `/md/zero` and `/md/enable` services change the physical zero reference and permit drive output, respectively. [ROS messages and services](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html)

## 6. Bench tuning and evaluation
{: #bench-test}

1. **Check the model offline.** Verify link masses, centres of mass, joint signs and zeros against CAD/URDF. Record the payload separately. Evaluate the balancing torque `g(q)` at measured postures and document its sign convention. Check vertical and horizontal poses, near-zero gravity on J1, virtual work on J4, effort limits, feedback loss and timeout handling.
2. **Record a position-PID baseline.** Locate and verify the physical emergency stop first; its behaviour on the lab rig is still unconfirmed. Support the arm and verify travel limits and a single command publisher before a powered mode change. With the same load, pose and recording window, log dispatched and measured angles, speed, reported effort and timestamps. Judge the velocity loop by speed tracking and oscillation, and the position loop by sag, overshoot and settling time. Check saturation and recovery when integral action carries a load.
3. **Isolate impedance feedback.** Begin on a supported or constrained single axis. Align the reference with the measured angle at transition and start with zero feedforward. Vary stiffness to measure load deflection, then vary damping to measure ringing and settling. Excessive damping may also excite vibration. Position-loop gains and impedance gains have different meanings.
4. **Isolate gravity feedforward.** Use the same impedance gains, posture, support conditions and payload for A (feedforward off) and B (on). Full mechanical support allows a direction check but masks holding performance. Introduce a bounded fraction of the model torque gradually, logging the term and saturation flags. If sag worsens, motion is unexpected or oscillation develops, use the verified stop procedure and recheck signs and transmission mapping.
5. **Use the same metrics.** Compare mean signed steady angle error, peak error, settling time and trial-to-trial spread. A stationary arm still needs torque to support its weight. Look for reduced corrective feedback and sag; establish the meaning, units and calibration of reported effort before interpreting it. Errors that follow payload suggest mass or centre-of-mass mismatch. Errors confined to reversals call for a backlash or friction check.

The experiment branch already implements an offline gravity model and recording replay. Use the two-sided holds and known-mass calibration in [Evaluate gravity compensation](../gravity-compensation/) before moving on to the proposed impedance A/B test. Alongside the existing tracking recordings, log the active mode, gains, model revision and per-drive feedforward. Recheck inertial parameters and transmissions after the six-axis rebuild. [Record a run](../record-a-run/) · [Diagnose joint tracking](../tracking-diagnostics/)
