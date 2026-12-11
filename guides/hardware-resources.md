---
layout: handbook
lang: en
translation_key: hardware-resources
title: Hardware and documentation
nav_title: "Hardware & docs"
summary: Identify a joint actuator, find its controller manual and trace it to the ROS interface used on the bench.
section: Robot reference
subgroup: system
nav_order: 6
permalink: /guides/hardware-resources/
---

**Six-axis design update (11 Dec 2026):** See the [new electrical architecture](../electrical-architecture/) for the proposed 30 V single-chain supply, STM32 Nucleo, dual cameras and tactile acquisition. The Uno entry below describes the earlier bench baseline.

## Which actuator is on which joint?

The course report’s Table 7 is the design assignment for the five-axis arm. Table 14 and the [baseline mapping file](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_config.yaml) give the corresponding CAN addresses. Before reusing the table on a rebuilt arm, match the housing label, belt routing and saved calibration to that joint.

| Five-axis joint | MAB actuator and data sheet | CAN ID | Internal reducer | Rated / peak output torque |
| --- | --- | --- | --- | --- |
| J1 base yaw | [MA-p-45-36](https://www.mabrobotics.pl/product-page/ma-p-45-36) | 11 | 36:1 | 8 / 24 N·m |
| J2 shoulder pitch | [MA-p-45-36](https://www.mabrobotics.pl/product-page/ma-p-45-36) | 12 | 36:1 | 8 / 24 N·m |
| J3 elbow pitch | [MA-p-45-36](https://www.mabrobotics.pl/product-page/ma-p-45-36) | 13 | 36:1 | 8 / 24 N·m |
| J4 wrist pitch | [MA-p-45-10](https://www.mabrobotics.pl/product-page/ma-p-45-10) | 14 | 10:1 | 2.5 / 6.3 N·m |
| J5 wrist roll | [MA-p-40-10](https://www.mabrobotics.pl/product-page/ma-p-40-10) | 15 | 10:1 | 1.3 / 4.1 N·m |

The torque values are the manufacturer's actuator-output ratings. The ROS mapper already receives actuator-output angles, so its `gear_ratio` describes the **external transmission**. In the course configuration, J4 has ratio 1.5 and direction −1. Each product page also links the manufacturer's 3D model.

## Controller, bus and software

The five-axis bench uses **MD20** controllers. For the position PID baseline, impedance mode and gravity feedforward, see [Actuator control modes](../mab-control-modes/). The MAB documentation address contains the historical string `MD80`. Use the MD20 chapter for the controller fitted to this arm.

| What are you looking for? | Where to go |
| --- | --- |
| MD20 connectors, pinout and board specifications | [MD20 hardware manual](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/MD20.html) |
| Position PID, velocity and impedance modes | [MAB motion modes](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html) |
| Encoder calibration and stored parameters | [Configuration and calibration](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/config_calibration.html) |
| How the host reaches the CAN-FD bus | [CANdle adapter and HAT](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle/intro.html) |
| Vendor diagnostics and configuration utilities | [CANdleTool](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle-SDK/CANdleTool.html) |
| ROS interfaces and host dependencies | [candle_ros2 source and version guidance](https://github.com/mabrobotics/candle_ros2) · [MD node reference](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html) |

Record the driver revision from the lab PC alongside the firmware version. Upstream interfaces can change. Consult the [Remibot control architecture](../control-architecture/) for the topics used by the course checkout.

## Reading a drive with candletool
{: #candletool}

`candletool` is MAB's command-line tool for talking to a drive directly, for example to read its limits, temperatures and error registers:

```bash
candletool md -i 12 info
```

`-i 12` is the drive's CAN ID (first table on this page). The drive must be powered, otherwise it does not answer.

**"Resource busy … Segmentation fault".** The CANdle adapter (USB to CAN) can be used by only one program at a time. While the Remibot system runs, the ROS driver `candle_ros2` holds it, so `candletool` cannot open it and then crashes. The crash itself is harmless. Stop the system first:

```bash
bash ~/kitchen_arm_ws/scripts/stop_kitchen_arm.sh
pgrep -af candle
```

`pgrep -af candle` lists every running program whose command contains `candle`, one per line, with its process number first. **No output means nothing holds the adapter**, and `candletool` will work. If lines like `… candle_container` are still listed, close the tmux session that holds the panes and end the leftover processes, then check again:

```bash
tmux kill-session -t kitchen_arm
pkill -f candle_container
pgrep -af candle
```

Start the system again with `./start_kitchen_arm.sh` when you are done; never run `candletool` while the arm is being controlled.

**"Permission denied" when starting a script.** Typing the path of a script, such as `~/kitchen_arm_ws/scripts/stop_kitchen_arm.sh`, only works if the file is marked executable. Run it through `bash`, as above, and it works either way.

**What the readout tells you.** The `ERRORS` block lists the drive's error registers; `0x0 (OK)` means none is set. A power cycle clears them, so read the drive **before** switching it off if you want to know why it stopped. The MD20 on this arm has no output encoder (`auxiliary encoder: NONE`): after power-on its `position` counts from wherever the motor shaft stands, so the angle and the stored position limits only mean something after Initialize at the home markers.

## USB peripherals on the six-axis bench
{: #usb-peripherals}

The gripper and camera each have a USB connection to the Ubuntu 22.04 PC. The planned gripper serial bridge and the RealSense driver run on that host. CANdle serves the arm joints over a separate connection.

| Peripheral | PC interface | Bench check |
| --- | --- | --- |
| Uno-compatible board → PWM position servo | USB serial, owned by the proposed gripper ROS 2 node | Query `STATUS` in Serial Monitor, then jog the horn and check finger travel. [Servo wiring and test sketch](../gripper-servo/) |
| Microdia gripper RGB | USB 2.0, V4L2 capture node | Verified 1920×1080 MJPEG, 30 FPS, manual 10 ms exposure. [Operating profile and calibration](../dual-camera-perception/#calibration) |
| Intel RealSense D435i | One USB 3 data cable directly to the PC, with `realsense2_camera` | Check colour and depth frames separately. Enable gyro and accelerometer when collecting inertial data. [D435i reference](https://github.com/realsenseai/librealsense/blob/master/doc/d435i.md) · [Official ROS wrapper](https://github.com/realsenseai/realsense-ros) |

The Remibot6 dual-camera workflow uses the `feat/camera` Docker environment and the `remibot_perception` launch. Check the D435i USB speed with `lsusb -t` and follow the [dual-camera guide](../dual-camera-perception/#launch). The official RealSense wrapper below is a standalone diagnostic. Close whichever process owns the camera before switching drivers.

With Humble-compatible librealsense utilities and the ROS wrapper installed, connect the camera. Check its negotiated USB speed with `lsusb -t`. USB 3 commonly appears as `5000M`; if it shows `480M`, check the cable and port. Verify device discovery and start the camera driver:

```bash
lsusb -t
rs-enumerate-devices
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py enable_gyro:=true enable_accel:=true
```

In a second terminal with Humble sourced, run `ros2 topic list -t`. Open `ros2 run rqt_image_view rqt_image_view` and select the actual colour and depth topics in turn. Move an object and check that both views update. Copy a gyro or accelerometer topic name from the list and run `ros2 topic hz <topic-name>` to check continuous delivery. Record the camera serial number, topic names and observed rates.

## Planning, simulation and perception

| Resource | What it explains |
| --- | --- |
| [ROS 2 Humble](https://docs.ros.org/en/humble/) · [MoveIt 2 Humble](https://moveit.picknik.ai/humble/index.html) · [pick_ik](https://github.com/PickNikRobotics/pick_ik) | The lab PC environment, planning scene, trajectory action and inverse kinematics solver. |
| [Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox/) | The workspace and inverse-dynamics studies in report §4.1.2. |
| [RealSense D435i reference](https://github.com/realsenseai/librealsense/blob/master/doc/d435i.md) | The RGB-D camera named in the perception chapter (§6.1). The electronics chapter (§5.1) also uses the D435 family name. |
| [FlexiTac project and hardware guides](https://flexitac.github.io/) | Evaluated for the gripper and dropped on 6 Dec 2026 because of its manufacturing cost; the gripper uses thin-film force sensors for contact detection instead. The five-axis course demonstration used a kitchen tool. |

## Where to look in the report

Page numbers below are the numbers printed on the pages. The PDF viewer counts the cover as page 1.

| Topic | Printed pages |
| --- | --- |
| Motor selection, final joint assignment and belt drive | pp. 12–16, Table 7 and Figs. 6–8 |
| Arm electronics, CANdle and host computer | pp. 32–33, Figs. 30–31 |
| Control layers, trajectory scheduling and motor mapping | pp. 37–41, Table 14 |
| Bench commissioning and J4 actuator replacement | pp. 49–54, §7.1 |
| Original bibliography and control repository | pp. 66–67 and Appendix A.4, p. 95 |

[First-semester illustrated report](../semester-one/)
