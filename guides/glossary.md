---
layout: handbook
lang: en
translation_key: glossary
title: Glossary
nav_title: "Glossary"
section: Start here
nav_order: 4
permalink: /guides/glossary/
summary: The words the handbook, the console and the code use, with their Chinese equivalents and where each is explained.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>This page</strong>One line per term, as Remibot uses it, with the Chinese term the team uses and the chapter that explains it</li>
</ul>

State and topic names are written as the code writes them, so you can search for them in the source and in logs.

## States and poses
{: #states}

| Term | 中文 | Meaning | More |
| --- | --- | --- | --- |
| Layer 2 | 第 2 层 | The system state: `BOOT`, `WAITING_MANUAL_INIT`, `CALIBRATING`, `STOWED`, `MOVING_TO_HOME`, `READY`, `TEACH_ENTERING`, `TEACHING`, `TEACH_EXITING`, `EMERGENCY_STOP` | [Console](../operator-console/#frame) |
| Layer 3 | 第 3 层 | Inside `READY`, what the arm is doing: `IDLE`, `PREP_POSE`, `OVER_POT`, `STIRRING`, `REPLAYING` | [Console](../operator-console/#frame) |
| Stable / transitional state | 稳定 / 过渡状态 | A state the machine rests in, versus one it passes through while a motion runs. Mode changes and most buttons need a stable state | [Control architecture](../control-architecture/) |
| Home | 零位 | All joints at 0: the arm folded into its stow slot. Encoders are zeroed here | [Safety](../safety/#motion) |
| Home markers | 零位标记 | Marks on the rig that show where the arm rests at home before Initialize | [Safety](../safety/#before) |
| Prep pose | 准备姿态（prep） | The raised pose from which J1 may turn; teaching starts and replay runs from here | [Drag teaching](../drag-teaching/) |
| Over pot | 锅上方 | The stirring demo's pose above the cooktop | [Console](../operator-console/#system-state) |
| AUTO / MANUAL | 自动 / 手动 | AUTO: buttons and preset motions. MANUAL: the joystick jogs the joints | [Launch profiles](../launch-profiles/) |
| ESTOP | 急停 | Latched emergency stop; leaves only through the reset button | [Console](../operator-console/#estop) |
| Re-initialisation | 重新初始化 | Zeroing the drives again at the home markers after their calibration was lost | [Launch profiles](../launch-profiles/) |

## Hardware
{: #hardware}

| Term | 中文 | Meaning | More |
| --- | --- | --- | --- |
| Actuator | 执行器 | Motor, reducer, encoder and drive in one housing, for example the MA-p-45-36 at J1–J3 | [Hardware index](../hardware-resources/) |
| Drive | 驱动（驱动器） | The MD20 controller board inside each actuator, addressed by its CAN ID (11–15 for J1–J5) | [Hardware index](../hardware-resources/) |
| CANdle | CANdle | MAB's USB-to-CAN-FD adapter between the lab PC and the drives | [Hardware index](../hardware-resources/) |
| `candletool` | — | MAB's command-line tool for reading and configuring a single drive | [Reading a drive](../hardware-resources/#candletool) |
| Supply OUTPUT | 电源输出开关 | The bench supply's switch that cuts power to all drives at once | [Safety](../safety/#stop) |

## Software and ROS
{: #software}

| Term | 中文 | Meaning | More |
| --- | --- | --- | --- |
| Profile | 启动配置 | A named set of nodes started together: `hardware`, `mock`, `ui-dev`, … | [Launch profiles](../launch-profiles/) |
| Mock profile | mock 配置 | The real state manager and console on MoveIt's fake hardware; `mock_drives.py` stands in for the drives | [Quick start](../quick-start/) |
| Fake hardware | 虚拟硬件 | `mock_components/GenericSystem` in ros2_control: reports exactly the commanded joint positions | [Quick start](../quick-start/#install) |
| State manager | 状态管理器 | `system_state_manager`: the node that owns the state machine and decides every request | [Control architecture](../control-architecture/) |
| Console | 上位机控制台 | `kitchen_arm_gui`: the Qt window that sends requests and shows the state; it never commands the drives | [Console](../operator-console/) |
| `candle_ros2`, md_node | — | MAB's ROS 2 driver; exposes the drives as `/md/*` topics and services | [Actuator control modes](../mab-control-modes/) |
| Mapper | 映射器 | Turns joint targets (`/arm/joint_targets`) into drive commands (`/md/motion_command`) | [Actuator control modes](../mab-control-modes/#remibot) |
| Trajectory bridge | 轨迹桥 | Executes a `FollowJointTrajectory` goal on the real arm by streaming targets to the mapper | [Drag teaching](../drag-teaching/) |
| Teach controller | 示教控制器 | `teach_controller.py`: switches the drives to impedance and runs teaching | [Drag teaching](../drag-teaching/) |
| `move_group` | — | MoveIt's planning node; the state manager sends it goals on `/move_action` | [Motion planning](../motion-planning/) |
| pick_ik | — | The inverse-kinematics solver MoveIt uses for Remibot | [Inverse kinematics](../inverse-kinematics/#remibot) |
| ROS domain | ROS 域 | `ROS_DOMAIN_ID`: computers on the same network only see each other's nodes within the same domain | [Quick start](../quick-start/#start) |

## Control
{: #control}

| Term | 中文 | Meaning | More |
| --- | --- | --- | --- |
| POSITION_PID | 位置 PID 模式 | Drive mode that follows a position target with its own PID loop; the normal mode for motion | [Actuator control modes](../mab-control-modes/) |
| IMPEDANCE | 阻抗模式 | Drive mode that acts as a spring and damper around a target, plus a feedforward torque; used for teaching | [Impedance control](../impedance-control/) |
| Feedforward torque | 前馈力矩 | Torque added to the command in advance, here mainly the computed gravity torque | [Gravity and friction](../gravity-friction/) |
| Gravity compensation | 重力补偿 | Feeding forward the torque that holds each link up, so the arm feels weightless to the hand | [Gravity and friction](../gravity-friction/) |
| Friction band | 摩擦带 | The range of torque in which a joint does not move because static friction holds it | [Gravity and friction](../gravity-friction/) |
| `maxTorque` | 最大力矩 | A drive register that caps the output torque; written back when teaching ends | [Actuator control modes](../mab-control-modes/) |
| TOTG | — | Time-optimal trajectory generation: how MoveIt assigns times to a planned path | [Motion planning](../motion-planning/) |

## Teaching and data
{: #data}

| Term | 中文 | Meaning | More |
| --- | --- | --- | --- |
| Drag teaching | 拖动示教 | Moving the arm by hand while it records, then replaying the recording | [Drag teaching](../drag-teaching/) |
| Recording | 录制 | One taught motion, saved at 100 Hz as `teach_<date>_<time>.json` | [Drag teaching](../drag-teaching/) |
| Trajectory library | 轨迹库 | The list of recordings in the console's Trajectories tab | [Console](../operator-console/#trajectories) |
| Version | 版本 | An edited copy of a recording (`_v1`, `_v2`, …); the original is never changed | [Console](../operator-console/#editor) |
| Replay | 回放 | Playing a recording on the arm from PREP_POSE, slowed to the speed limits | [Drag teaching](../drag-teaching/) |
| Segment | 数据段 | A slice of the data recorder's MCAP files, cut by hand or around an event | [Record and check a run](../record-a-run/) |
