---
layout: handbook
lang: zh-CN
translation_key: glossary
title: 术语表
nav_title: "术语表"
section: Start here
nav_order: 4
permalink: /guides/glossary_CN/
summary: 手册、上位机和代码里用到的词，附英文原词，以及在哪一章讲解。
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本页</strong>每个术语一行：Remibot 里的含义、对应的英文，以及讲解它的章节</li>
</ul>

状态名和话题名按代码里的写法保留英文，方便在源码和日志里搜索。

## 状态与姿态
{: #states}

| 术语 | English | 含义 | 详见 |
| --- | --- | --- | --- |
| 第 2 层 | Layer 2 | 系统状态：`BOOT`、`WAITING_MANUAL_INIT`、`CALIBRATING`、`STOWED`、`MOVING_TO_HOME`、`READY`、`TEACH_ENTERING`、`TEACHING`、`TEACH_EXITING`、`EMERGENCY_STOP` | [上位机](../operator-console_CN/#frame) |
| 第 3 层 | Layer 3 | 在 `READY` 内部，机械臂正在做什么：`IDLE`、`PREP_POSE`、`OVER_POT`、`STIRRING`、`REPLAYING` | [上位机](../operator-console_CN/#frame) |
| 稳定 / 过渡状态 | Stable / transitional state | 状态机停留的状态，与运动执行过程中经过的状态相对。切换模式和大多数按钮都要求处在稳定状态 | [控制架构](../control-architecture_CN/) |
| 零位 | Home | 所有关节为 0：机械臂折叠在收纳槽里。编码器在这里置零 | [安全](../safety_CN/#motion) |
| 零位标记 | Home markers | 台架上的标记，Initialize 之前机械臂应停靠的位置 | [安全](../safety_CN/#before) |
| 准备姿态（prep） | Prep pose | 抬起的姿态，只有在这里 J1 才能转动；示教从这里开始，回放也从这里运行 | [拖动示教](../drag-teaching_CN/) |
| 锅上方 | Over pot | 搅拌演示中位于灶台上方的姿态 | [上位机](../operator-console_CN/#system-state) |
| 自动 / 手动 | AUTO / MANUAL | AUTO：按钮和预设动作。MANUAL：用手柄点动各关节 | [启动模式](../launch-profiles_CN/) |
| 急停 | ESTOP | 锁存的紧急停止，只能通过复位按钮解除 | [上位机](../operator-console_CN/#estop) |
| 重新初始化 | Re-initialisation | 驱动标定丢失后，在零位标记处重新置零 | [启动模式](../launch-profiles_CN/) |

## 硬件
{: #hardware}

| 术语 | English | 含义 | 详见 |
| --- | --- | --- | --- |
| 执行器 | Actuator | 电机、减速器、编码器和驱动装在同一个外壳里，例如 J1–J3 上的 MA-p-45-36 | [硬件索引](../hardware-resources_CN/) |
| 驱动（驱动器） | Drive | 每个执行器里的 MD20 控制板，用 CAN ID 区分（J1–J5 对应 11–15） | [硬件索引](../hardware-resources_CN/) |
| CANdle | CANdle | 实验室电脑与驱动之间的 MAB USB 转 CAN-FD 适配器 | [硬件索引](../hardware-resources_CN/) |
| `candletool` | — | MAB 的命令行工具，用来读取和配置单个驱动 | [读取驱动](../hardware-resources_CN/#candletool) |
| 电源输出开关 | Supply OUTPUT | 台式电源上一次切断所有驱动电源的开关 | [安全](../safety_CN/#stop) |

## 软件与 ROS
{: #software}

| 术语 | English | 含义 | 详见 |
| --- | --- | --- | --- |
| 启动配置 | Profile | 一组一起启动的节点，有名字：`hardware`、`mock`、`ui-dev`…… | [启动模式](../launch-profiles_CN/) |
| mock 配置 | Mock profile | 真实的状态管理器和上位机运行在 MoveIt 虚拟硬件上，由 `mock_drives.py` 代替驱动 | [快速开始](../quick-start_CN/) |
| 虚拟硬件 | Fake hardware | ros2_control 里的 `mock_components/GenericSystem`：原样报告收到的关节位置命令 | [快速开始](../quick-start_CN/#install) |
| 状态管理器 | State manager | `system_state_manager`：掌管状态机、对每个请求做决定的节点 | [控制架构](../control-architecture_CN/) |
| 上位机控制台 | Console | `kitchen_arm_gui`：发送请求、显示状态的 Qt 窗口；它从不直接给驱动下命令 | [上位机](../operator-console_CN/) |
| `candle_ros2`、md_node | — | MAB 的 ROS 2 驱动，把驱动器暴露为 `/md/*` 话题和服务 | [执行器控制模式](../mab-control-modes_CN/) |
| 映射器 | Mapper | 把关节目标（`/arm/joint_targets`）转换成驱动命令（`/md/motion_command`） | [执行器控制模式](../mab-control-modes_CN/#remibot) |
| 轨迹桥 | Trajectory bridge | 在实机上执行 `FollowJointTrajectory` 目标：把目标点连续发给映射器 | [拖动示教](../drag-teaching_CN/) |
| 示教控制器 | Teach controller | `teach_controller.py`：把驱动切到阻抗模式并运行示教 | [拖动示教](../drag-teaching_CN/) |
| `move_group` | — | MoveIt 的规划节点；状态管理器通过 `/move_action` 给它发目标 | [运动规划](../motion-planning_CN/) |
| pick_ik | — | MoveIt 为 Remibot 使用的逆运动学求解器 | [逆运动学](../inverse-kinematics_CN/#remibot) |
| ROS 域 | ROS domain | `ROS_DOMAIN_ID`：同一网络中的电脑，只有在同一个域里才能看到彼此的节点 | [快速开始](../quick-start_CN/#start) |

## 控制
{: #control}

| 术语 | English | 含义 | 详见 |
| --- | --- | --- | --- |
| 位置 PID 模式 | POSITION_PID | 驱动用自己的 PID 回路跟踪位置目标；运动时的常规模式 | [执行器控制模式](../mab-control-modes_CN/) |
| 阻抗模式 | IMPEDANCE | 驱动围绕目标位置表现为弹簧和阻尼，再加上一个前馈力矩；示教时使用 | [阻抗控制](../impedance-control_CN/) |
| 前馈力矩 | Feedforward torque | 预先加到命令里的力矩，这里主要是计算出的重力力矩 | [重力与摩擦](../gravity-friction_CN/) |
| 重力补偿 | Gravity compensation | 前馈每个连杆所需的支撑力矩，让机械臂在手里感觉没有重量 | [重力与摩擦](../gravity-friction_CN/) |
| 摩擦带 | Friction band | 静摩擦把关节卡住、关节不动的那段力矩范围 | [重力与摩擦](../gravity-friction_CN/) |
| 最大力矩 | `maxTorque` | 限制输出力矩的驱动寄存器；示教结束时会写回原值 | [执行器控制模式](../mab-control-modes_CN/) |
| TOTG | Time-optimal trajectory generation | MoveIt 为规划出的路径分配时间的方法 | [运动规划](../motion-planning_CN/) |

## 示教与数据
{: #data}

| 术语 | English | 含义 | 详见 |
| --- | --- | --- | --- |
| 拖动示教 | Drag teaching | 用手移动机械臂并录制，然后回放这段录制 | [拖动示教](../drag-teaching_CN/) |
| 录制 | Recording | 一段示教动作，以 100 Hz 保存为 `teach_<日期>_<时间>.json` | [拖动示教](../drag-teaching_CN/) |
| 轨迹库 | Trajectory library | 上位机 Trajectories 标签页里的录制列表 | [上位机](../operator-console_CN/#trajectories) |
| 版本 | Version | 录制的编辑副本（`_v1`、`_v2`……）；原录制从不改动 | [上位机](../operator-console_CN/#editor) |
| 回放 | Replay | 从 PREP_POSE 在机械臂上播放一段录制，速度按限制放慢 | [拖动示教](../drag-teaching_CN/) |
| 数据段 | Segment | 数据记录器 MCAP 文件中的一段，手动切分或围绕某个事件切分 | [记录与检查一次实验](../record-a-run_CN/) |
