---
layout: handbook
lang: zh-CN
translation_key: launch-profiles
title: 启动模式
section: Robot reference
subgroup: system
nav_order: 3
permalink: /guides/launch-profiles_CN/
legacy: launch-profiles
summary: 按仿真、实机检查或上学期的厨房演示选择要启动的进程。
---

**六轴双相机。** 在 `feat/camera` 上，实体双相机和 MuJoCo 相机都通过 `remibot_perception/cameras.launch.py` 启动。仿真默认使用 DDS 域 46。[双相机启动命令](../dual-camera-perception_CN/#launch)

## 各模式会启动什么？

| 模式 | 启动内容 | 典型用途 |
| --- | --- | --- |
| `ui-dev` | mock 控制台，无 CANdle | 离线熟悉界面 |
| `mock` | MoveIt 虚拟硬件和 RViz、真实的状态管理器、代替驱动的 `mock_drives.py`、操作员控制台（12 月 4 日起） | 不接机械臂练习完整的控制台流程；见[上位机控制台](../operator-console_CN/#mock) |
| `sim` | MoveIt 模拟硬件、手柄通路、记录器、ROS 控制台 | 检查规划和记录 |
| `preview` | 控制端回退到模拟硬件 | 预览界面，可选 MuJoCo 视窗 |
| `hardware` | 物理 CANdle、电机初始化、反馈与轨迹桥接、状态机、升降台（2026 年 11 月 30 日起 `main` 已移除）、控制台 | 已调试的五轴课程装置 |
| `arm-inspect` | CANdle 和**电机初始化**，没有运动映射节点 | 实机维护。初始化会置零并使能电机 |
| `hardware-legacy` | CANdle、运动映射、轨迹桥接、手柄 | 复查早期指令路径，缺少反馈桥、记录器和状态机 |
| `lift-only` | ROS 控制台、记录器和手柄，升降台驱动默认关闭 | 复查旧版升降台界面；2026 年 11 月 30 日起 `main` 已删除 |

## 启动实机前

集成启动文件默认使用 `hardware`。旧版初始化假定机械臂已经位于机械参考姿态。查看已有系统时，可以使用[快速开始](../quick-start_CN/)中的话题和动作查询命令。在实机上使用其实际 ROS 域，并加载安装 CANdle 自定义消息类型的工作空间。当前启动配置默认在 `~/motor_test_ws` 寻找这个独立工作空间。


## 无升降台分支的首次检查

**状态（2026-11-28）**：代码已提交（[`a8c2c03`](https://github.com/peiyuwang1018/remibot/tree/a8c2c03911006921fe8b5d53e94d7445f1a99f61)），离线测试通过（107 项，云端工作区，以 ROS 消息桩运行），**实机未验证**。本分支建在 `lab/gravity-compensation` 之上，移除了升降台驱动、`lift-only` 模式、`safe_lifting` 姿态和 `allow_uncalibrated` 参数。状态机第二层改为：

`BOOT → WAITING_MANUAL_INIT → CALIBRATING → STOWED ⇄ READY`

**Enter Working** 从 `STOWED` 直接进入 `READY`，不产生运动；**Stow** 先经 `MOVING_TO_HOME` 回到 home。第一次在实机上使用前，按下面的顺序检查。

1. **离线**：在工作区根目录运行 `python3 -m unittest discover -s src/remibot_console/test -p "test_*.py"`（先 source ROS 和 `install/setup.bash`）。预期全部 OK。
2. **Mock**：`./start_kitchen_arm.sh ui-dev`。依次点 Initialize → Zero → Enter Working → Enter Prep Pose → Stow。状态条应为 `MANUAL INIT → CALIB → STOWED → READY(IDLE) → PREP_POSE → MOV→HOME → STOWED`，不出现任何 LIFT 状态。
3. **实机，由操作员批准**：`./start_kitchen_arm.sh hardware`。tmux 中不应再有 "Lift driver" 窗格。`ros2 topic echo /arm/feedback_status` 应持续输出 `"state":"ok"`，控制台顶栏显示 `Feedback OK`。按第 2 步的顺序操作；Stow 时机械臂应回到 home 后才显示 `STOWED`。
4. **反馈异常检查（可选，操作员决定）**：反馈桥报告缺轴、陈旧或全零帧时，顶栏和 System State → Feedback and Torque 横幅变红，τ meas 列显示 `--`。这只是显示，不会拦截指令；运动保护仍由状态机和底层驱动负责。

| 现象 | 下一步 |
| --- | --- |
| state manager 启动即退出，提示 `poses.yaml` | 本分支只需要 `home`、`prep`、`over_pot`。检查是否用了旧的安装目录，重新 `colcon build` |
| 状态停在 `CALIBRATING` | `/arm/motors_ready` 未为 true，查看 motor_init 窗格 |
| Stow 后停在 `MOV→HOME` 或进入 ESTOP | MoveIt 或轨迹桥未完成 home 目标，查看 state manager 日志 |
| 顶栏 `Feedback partial` | `/joint_states` 新鲜但没有 `/arm/feedback_status`：运行的是旧反馈桥，或处于仿真 |

**回退**：`git switch --detach v0.3-5dof-lift`（带升降台的课程版本），重新编译。实验数据不受影响。

**更新（2026-11-30）**：已合入 `main`。11 月 29–30 日，`MANUAL INIT → CALIB → STOWED → READY → PREP_POSE → OVER_POT` 流程已在没有升降台的实机上运行；Stow 检查和反馈丢失检查的结果尚未记录。

[模式定义](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [集成启动文件](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [电机初始化](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)


## 手动模式与 ESTOP 恢复

**状态（2026-11-30）**：代码已提交（[`add24c8`](https://github.com/peiyuwang1018/remibot/commit/add24c8eac663e9b58ef5f172f89cfb7fecb4cfe)），离线测试通过（131 项，云端工作区，以 ROS 消息桩运行），**实机未验证**。

**手动模式（摇杆点动）。** 按 ○ 切到 MANUAL 后，只要处于 `READY` 且停在 `IDLE`、`PREP_POSE` 或 `OVER_POT`，摇杆就直接点动关节（经 `/arm/joint_targets`）：

| 输入 | 关节 | 满杆速度 |
| --- | --- | --- |
| 左摇杆 左右 / 上下 | J1 / J2 | 0.3 rad/s |
| 右摇杆 上下 / 左右 | J3 / J5 | 0.3 / 0.6 rad/s |
| L2 / R2 扳机 | J4 正 / 负 | 0.3 rad/s |

目标值限制在关节限位内，且最多领先实测位置 0.15 rad，所以关节被挡住时松手不会突然跳动。正在执行 MoveIt 动作或搅拌时摇杆无效。11 月 30 日之前的 MANUAL 只是改了一个标志位，hardware 模式下没有节点读摇杆。

**ESTOP 复位后会发生什么。**

| ESTOP 原因 | 驱动标定 | 按 Reset 后 |
| --- | --- | --- |
| 规划失败、手柄 Options、手柄心跳超时等 | 仍有效（驱动一直在应答） | 自动用 MoveIt 回 home，经 `MOV→HOME` 到 `STOWED` |
| 驱动反馈丢失：断电、CAN 掉线、驱动重启 | 失效（编码器零点丢了） | 回到 `MANUAL INIT`：手把机械臂放到 home 标记，按 Initialize |

驱动在 `/md/joint_states` 中静默（全零帧或缺失）超过 0.3 s 即判定反馈丢失，ESTOP 原因会写明哪些 ID。即使已经处于 ESTOP（例如先规划失败、再断电），也会记下需要重新初始化。重新初始化时 `CALIBRATING` 依次执行：静置 2 s 检查（任一电机动了超过 0.01 rad 就中止）→ disable → zero → POSITION_PID → 目标置 0 → enable → 确认各轴读数接近 0。失败时 ESTOP 原因会写明是哪一步。控制台 ESTOP 栏会直接显示原因，Reset 按钮会显示复位后要做什么。

实机首次检查（由操作员批准）：

1. 正常启动，READY 后切 MANUAL，轻推左摇杆：J1 应缓慢转动，松手即停。
2. 在 `OVER_POT` 按手柄 Options 触发 ESTOP，再点 Reset：机械臂应规划回 home，最终显示 `STOWED`。
3. 机械臂在 home 附近时，关掉电源 OUTPUT 约 3 s 再打开：应进入 ESTOP，原因含 `drive feedback lost`。点 Reset，把机械臂摆到 home 标记，按 Initialize，静置 2 s：应进入 `STOWED`，各轴不跳动。

| 现象 | 下一步 |
| --- | --- |
| Initialize 后 ESTOP，原因含 `candle_ros2 is not importable` | state manager 窗格没有 source `motor_test_ws`；用新的 `start_kitchen_arm.sh` 重启 |
| 原因含 `moved ... during the settle check` | 静置时有电机在动，扶稳或放到机械限位后重试 |
| 原因含 `/md/zero success=[...]` | md_node 拒绝在当前状态置零；记下日志，整套重启作为回退 |
| 手动模式推杆无反应 | 确认顶栏是 MANUAL、第三层是 IDLE / PREP_POSE / OVER_POT，且没有动作在执行 |

停止整套系统：`bash scripts/stop_kitchen_arm.sh`。它会结束 tmux 会话，以及 `rsp.launch.py`、`robot_state_publisher` 等残留的后台进程；`start_kitchen_arm.sh` 启动前也会先调用它。录制现在也会包含 `/rosout`、`/remibot/system_state` 和 transition 话题，事后可以复盘规划失败的原因。


## 实机模式下的上位机布局（12 月 4 日）
{: #console}

12 月 4 日对上位机做了一次交互检查后修改，只通过了离线测试。适用于 `--backend ros2_state`（实机）和 `--backend mock`（`ui-dev`）；仿真模式（`--backend ros2`）保持原布局。

| 问题 | 修改 |
| --- | --- |
| 窗口最矮只能到 1140 像素，在 1080 像素的屏幕上底部（包括 **Emergency Stop**）显示不全 | 各面板改为滚动而不是撑高窗口；窗口现在最矮 658 像素（1366 × 768 的屏幕也能放下） |
| 每次 Initialize、Enter Teaching 或 Start Recording 都要切到 System State 标签页 | 状态条右侧的 **Next:** 显示当前可用的操作（最多四个，第一个高亮）。每个按钮点击的是 State Controls 里对应的按钮，规则和确认对话框都不变 |
| 两条标题栏（Runtime / I/O 和 System State） | 合成一条：标题旁边是反馈、ROS 连接、电机就绪和手柄；World、HW、Home、Authority、Contact 和电机模式选择去掉了（它们没有接到实机） |
| Workbench 的滑块、**Send Target**、路点的 **Preview (Sim)** 和 **Plan/Execute** 直接向 `/arm_controller/follow_joint_trajectory` 发目标，所以在实机上任何状态下都会让真机在 1–2.5 秒内动过去，绕过状态管理器，尽管按钮写的是 “Sim” | 实机模式下不再显示；这个标签页改名为 **Joints and Scope**（关节表、位姿、曲线和视图） |
| Homing、Tool、Control Source、Teaching Drag 和 Motors and Tuning 标签页与状态机重复，或在 ROS 下只记一条 TODO | 实机模式下不再显示 |
| State Controls：16 个按钮挤在一个网格里 | 分组：启停、拖动示教、工作位姿、工具 |
| 机械臂只能在 RViz 里看到；上位机的 **View** 框（MuJoCo 几种模式）需要 MJCF 和 MuJoCo，其中三个模式模拟的是它自己的一台机械臂。把 RViz 截图通过 ROS 传过来很卡（每帧都是整窗口图像） | 状态图上方和 Joints and Scope 里新增 **Arm (live)**：用 URDF 网格（精简到约 3400 个三角形），按实测关节角摆姿态，用 QPainter 绘制（每帧约 15 ms，最多每秒 15 帧，只有某个角度变化 0.1° 以上才重画）。不需要 RViz、MuJoCo 或 OpenGL。拖动旋转，Shift 拖动平移，滚轮缩放，双击复位；角上显示反馈状态，免得把卡住的画面当成实时画面 |
| 标签页顺序 | System State（默认打开）、Trajectories、Trajectory Editor、Joints and Scope、Data Recorder（原 History）、Logs |

`--legacy-workbench` 可以恢复旧布局。

<figure class="report-figure">
<a href="{{ '/assets/console-operator-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-operator-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="STOWED 状态下的操作员布局：一条标题栏，包含状态标签和状态条，右侧是 Next: Enter Working State（高亮）和 Enter Teaching；下面是状态图上方的实时 3D 机械臂， System State、Trajectories、Trajectory Editor、Joints and Scope、Data Recorder 和 Logs 标签页，分组的 State Controls、反馈表、状态图，底部是急停栏。"></a>
<figcaption>mock 后端下 STOWED 状态的操作员布局，关节角来自 mock（离线截图，1600 × 900）。</figcaption>
</figure>
