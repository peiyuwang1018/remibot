---
layout: handbook
lang: zh-CN
translation_key: operator-console
title: 上位机控制台
nav_title: "上位机控制台"
section: Robot reference
subgroup: features
nav_order: 6.5
permalink: /guides/operator-console_CN/
summary: 通过状态管理器操作机械臂的 Qt 控制台：每个界面的用途和用法，一次从 Initialize 到 Shut Down 的完整流程，以及不接驱动也能完整练习的 mock 模式。
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本章内容</strong>控制台每个界面和按钮的作用、一次正常操作的顺序、急停和关机做了什么，以及怎样在 MoveIt 的虚拟硬件上把这些都练一遍。</li>
<li class="cm-code"><strong>相关代码</strong><code>src/remibot_console/kitchen_qt/</code>（控制台）、<code>remibot_console/system_state_manager.py</code>、<code>scripts/mock_drives.py</code>、<code>start_kitchen_arm.sh</code></li>
<li class="cm-next"><strong>下一章</strong><a href="../drag-teaching_CN/">拖动示教</a>：示教、录制和回放内部是怎么工作的</li>
</ul>

控制台（`kitchen_arm_gui`）是**系统状态管理器**之上的一个窗口。每个按钮只是发一条请求（`/remibot/transition_cmd`），由状态管理器决定：它检查当前状态、用 MoveIt 规划、给驱动下命令，再把结果报回来。控制台自己从不发送关节目标，所以按钮变灰表示在当前状态下这个请求会被拒绝，而不是功能缺失。本页截图来自 12 月 4 日控制台的 mock 后端（角度和录制是生成的，布局和按钮与实机一致）。

## 1. 启动
{: #start}

| 命令（在工作空间根目录） | 运行什么 | 用途 |
| --- | --- | --- |
| `./start_kitchen_arm.sh hardware` | CANdle、电机初始化、反馈桥、映射器、示教控制器、MoveIt、状态管理器、控制台 | 实机 |
| `./start_kitchen_arm.sh mock` | 带虚拟硬件和 RViz 的 MoveIt、真实的状态管理器、代替驱动的 `mock_drives.py`、控制台 | 不接机械臂练习完整流程（[第 4 节](#mock)） |
| `./start_kitchen_arm.sh ui-dev` | 只有控制台和它自带的 mock | 看界面布局，哪里都不会动 |

控制台在启动后约 18 s 打开（等待状态管理器）。命令前加 `REMIBOT_EDITOR=0` 可以不带 Trajectory Editor 标签页启动。在控制台里点 **Shut Down**，或运行 `bash scripts/stop_kitchen_arm.sh`，可以停止全部进程。

## 2. 始终可见的部分
{: #frame}

<figure class="report-figure">
<a href="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="STOWED 状态下的控制台：顶部是状态标签和紫色的 SIMULATION no drives，状态条中 STOWED 高亮，Next 给出 Enter Working State 和 Enter Teaching；System State 标签页里有 State Controls、Feedback and Torque、实时三维机械臂和状态图；底部是急停栏。"></a>
<figcaption>STOWED：Initialize 之后通常的起点。Next 给出 Enter Working State 和 Enter Teaching。</figcaption>
</figure>

| 部分 | 显示什么 | 怎么用 |
| --- | --- | --- |
| 状态标签（左上） | **Feedback**（反馈桥给出的驱动反馈判断）、ROS 连接、**Motors Ready**、手柄 | 实机上 Initialize 之前这四项都应正常。*Feedback N/A* 表示没有运行反馈桥（mock 中正常） |
| **SIMULATION · no drives**（紫色，右上） | 控制台背后没有驱动时出现：mock 配置或 `ui-dev` | 如果没有这个标签，按钮会让真实机械臂运动 |
| **● REC m:ss** | 示教录制进行中时闪烁，显示已录时长 | 在任何标签页都能看到 |
| Operation / TOOL | 每种模式一个颜色：**AUTO** 蓝（按钮和预设动作），**MANUAL · JOINT JOG** 琥珀（摇杆控制单个关节），**MANUAL · TOOL JOG** 青绿（摇杆控制夹爪，见[末端点动](../tool-jog_CN/)）；点动后多一个橙色的 **Jogged off …**；当前工具 | 在 State Controls 中切换，只在稳定状态下可切；PS 切换点动方式。3D 机械臂视图右上角用同样的颜色 |
| 状态条 | 第 2 层（BOOT … ESTOP），在 READY 下还有第 3 层（IDLE、PREP_POSE、…、REPLAYING）和正在执行的阶段 | 高亮的格子就是状态机当前所在；鼠标悬停有说明 |
| **Next:** | 当前可执行的动作（最多四个），常用的那个是蓝色 | 点它等于点 State Controls 里对应的按钮，对话框也一样，所以正常操作不用切标签页 |
| 急停栏（底部） | ESTOP CLEAR，或 EMERGENCY STOP ACTIVE 及原因 | **Emergency Stop** 在任何状态都有效；见 [3.6 节](#estop) |

## 3. 各个界面
{: #screens}

### 3.1 System State：操作机械臂
{: #system-state}

**用途：**从 Initialize 到 Shut Down 的所有状态切换，以及快速查看反馈。

**左侧：***State Controls*，按功能分组。只有状态机会接受的按钮才可点（除注明外都要求 AUTO）：

| 分组 | 按钮 | 可用于 | 作用 |
| --- | --- | --- | --- |
| Start and stop | Initialize System | WAITING_MANUAL_INIT | 打开置零对话框：把机械臂放在零位标记处，再点 **Zero** |
| | Enter Working State | STOWED | 离开零位，进入 READY（IDLE） |
| | Stow | READY（回放中除外） | 回零位，进入 STOWED |
| | Shut Down（红色边框） | STOWED、BOOT、MANUAL INIT、ESTOP；READY 下的 IDLE 或 PREP_POSE | 先确认；从 READY 会先收回，再停止所有进程 |
| | Toggle AUTO/MANUAL | STOWED；READY 下的 IDLE、PREP_POSE、OVER_POT | MANUAL：用摇杆和扳机点动关节（[手柄](#joystick)） |
| Drag teaching | Enter / Exit Teaching | STOWED / TEACHING | 见[拖动示教](../drag-teaching_CN/) |
| | Start / Stop Recording | TEACHING | 录制中显示红色边框 |
| | Replay Latest | READY 下的 PREP_POSE | 回放最新一条录制；其他录制在 Trajectories 标签页回放 |
| Working poses | Enter Prep Pose → Go to Over Pot → Start Stirring | READY 下的 IDLE → PREP_POSE → OVER_POT | 演示动作序列；Stop Stirring 在当前这一圈结束后停 |

按钮下方那一行显示状态管理器的回复（"Accepted: …" 或 "Rejected: …"）。*Feedback and Torque* 列出关节角、速度、实测力矩和模型力矩。

**右侧：***Arm (live)*，用实测关节角摆出的 URDF 机械臂（拖动旋转，Shift 拖动平移，滚轮缩放，双击复位）；下面是第 2 层的 *State Graph*，当前状态有框。

### 3.2 示教时的 System State
{: #teaching}

<figure class="report-figure">
<a href="{{ '/assets/console-teaching-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-teaching-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="录制中的 TEACHING 状态：顶部显示 REC 0:02，状态条和状态图中 TEACHING 高亮，Next 给出 Exit Teaching 和 Stop Recording（红色边框）；State Controls 中只有这两个按钮可点。"></a>
<figcaption>示教并正在录制：除了 Exit Teaching、Stop Recording 和 Emergency Stop，其他都被锁住。</figcaption>
</figure>

**用法：**在 STOWED 点 **Enter Teaching**（Next 或 State Controls 都可以）。机械臂经零位到 prep，状态变为 TEACHING，之后用手移动它。点 **Start Recording**，演示动作，再点 **Stop Recording**：Trajectories 标签页会选中新文件并请你起标题。**Exit Teaching** 让机械臂回到零位、进入 STOWED。手柄：**Share** 进入和退出示教，**L1** 开始和停止录制。

### 3.3 Trajectories：录制库和回放
{: #trajectories}

<figure class="report-figure">
<a href="{{ '/assets/console-replay-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-replay-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="回放中的 Trajectories 标签页：左边是录制列表；右边是选中录制的标题、说明、id、时长、数据通道和回放时长估计，J1 到 J5 角度曲线上有一条竖直游标停在 38.4 s 中的 10.1 s；下方按钮为 Title and Description、Edit Trajectory、Move to Trash、Preview in RViz 和 Replay。状态条显示 REPLAYING，阶段 REPLAY RUN。"></a>
<figcaption>回放中：游标按回放的实际节奏扫过录制曲线（这里是 38.4 s 中的 10.1 s，已按速度上限放慢）。</figcaption>
</figure>

**用途：**查找、命名和回放录制（以及编辑后的版本）。

**用法：**

1. 在列表中选一条录制（最新的在最上面）。右侧显示详细信息、五个关节角随时间的曲线，*Replay* 一行给出按速度上限放慢后回放需要多长时间。
2. **Title and Description…** 起名；录制数据本身从不改动。**Move to Trash…** 把文件移到 `~/remibot_teach/.trash/`（可以再移回来）。
3. **Preview in RViz** 在 MoveIt 窗口里播放一遍，机械臂不动；任何状态下都可以用。
4. 把机械臂移到 PREP_POSE（AUTO），点 **Replay**：转 J1、接近起点、运行、退回、回到 prep。阶段显示在状态条上，游标跟着运行。
5. **Edit Trajectory…** 在编辑器中打开它。

### 3.4 Trajectory Editor：把录制整理成新版本
{: #editor}

<figure class="report-figure">
<a href="{{ '/assets/console-editor-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-editor-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="Trajectory Editor：J1 到 J5 五条通道，时间轴 24 s，选中了 9.5 到 14.5 s，下方有 Keep Only Selection、Cut Out Selection 和 Clear；右侧是 Shorten Pauses、Smooth、Set Speed、Freeze Joint 工具，编辑列表中有 Smooth（sigma 50 ms），结果显示该版本回放需要 43.1 s，下面是各关节范围、峰值速度和加速度表，以及检查结果 Within the drive limits, no jumps, ends at rest。"></a>
<figcaption>Smooth 之后，选中 9.5–14.5 s 准备裁剪或剪掉。右下角的检查结果决定这个版本能否保存。</figcaption>
</figure>

**用途：**把录制裁到有用的部分、去掉停顿、平滑、改速度、让某个关节保持不动。原录制从不改动；保存时在录制库里写入 `<录制>_v1`、`_v2`……

**用法：**在顶部选一条录制并点 **Open**。在通道上拖动选择一段时间，然后点 **Keep Only Selection**（保留这段）或 **Cut Out Selection**（剪掉这段）。右侧的工具作用于整条轨迹。每次编辑都会加入列表（**Undo Last**、**Reset**）；灰线是上一次编辑前的轨迹。*Result* 下面是回放时长、各关节范围、峰值速度和加速度，以及检查结果（驱动限位、跳变、首尾是否静止）。依次 **Check Self-Collision**、**Preview in RViz**，再填标题保存。细节和限制见[拖动示教第 6 节](../drag-teaching_CN/#editor)。

### 3.5 Joints and Scope、Data Recorder、Logs
{: #other-tabs}

<figure class="report-figure">
<a href="{{ '/assets/console-scope-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-scope-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="Joints and Scope 标签页：每个关节的电流、角度、速度、温度和故障，末端位置和姿态，信号选择为 Current；右侧是 J1 到 J5 的滚动曲线和实时三维机械臂。"></a>
<figcaption>Joints and Scope（数值来自控制台自带的 mock，电流和温度也是它编的）。</figcaption>
</figure>

| 标签页 | 用途 | 用法 |
| --- | --- | --- |
| **Joints and Scope** | 观察驱动：每个关节的电流、角度、速度、温度和故障，末端位姿（xyz、rpy），以及滚动曲线 | 在表格下方选择要画的信号。只读：这里没有任何东西会给机械臂下命令 |
| **Data Recorder** | `data_recorder` 写到 `data/recordings/` 的运行记录（MCAP，包含所有 `/md/*` 话题、关节状态、目标、手柄和状态消息） | **Start segment** / **End segment** 手动切分；选中一条记录可查看 `metadata.yaml`、写备注、**Analyze** 或 **Gravity replay**（离线脚本）。**Replay to ROS** 会把整个 bag 重新发布到 ROS 图上，包括 `/md/motion_command` 和 `/remibot/transition_cmd`：只能在实机系统停止时使用 |
| **Logs** | 控制台报告的所有内容（请求、回复、警告）及时间 | **Clear Log** 清空显示；状态管理器自己的日志在它的 tmux 窗格里 |

### 3.6 急停与复位
{: #estop}

<figure class="report-figure">
<a href="{{ '/assets/console-estop-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-estop-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="EMERGENCY_STOP 状态：底部栏红色 EMERGENCY STOP ACTIVE，Emergency Stop 按钮变灰，琥珀色的 Reset (re-init at home markers) 可点，Next 中也给出这个复位；State Controls 中只有 Shut Down 可点。"></a>
<figcaption>急停已锁存。Next 给出复位按钮，按钮文字说明复位后会发生什么。</figcaption>
</figure>

**Emergency Stop**（右下角，或手柄上的 **Options**）在任何状态都会锁存急停：正在执行的运动被取消，示教中则用刚性弹簧保持机械臂。底部栏变红并显示原因（例如某个驱动丢失）。琥珀色复位按钮说明接下来会做什么：

- **Reset (arm moves home)**：驱动保留了标定；MoveIt 规划机械臂回零位。
- **Reset (re-init at home markers)**：标定已失效（驱动掉线或示教出错）；把机械臂放到零位标记处，再 **Initialize**，重新置零并使能驱动。

急停中可以在警告后 **Shut Down**：驱动会被释放，所以先托住机械臂。

### 3.7 手柄
{: #joystick}

手柄发送的请求和按钮相同，状态管理器按同样的规则处理。点上方的模式查看该模式下每个键的作用；“全部键位”表列出所有模式和代码里的常量。末端点动的细节见[末端点动](../tool-jog_CN/)。

{% include joystick.html %}

## 4. Mock 模式：不接驱动使用完整控制台
{: #mock}

`./start_kitchen_arm.sh mock`（或 `ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=mock`）让控制台和**真实的**状态管理器运行在 MoveIt 的虚拟硬件上。每个按钮的行为都和实机一样，只是动的是 RViz 里的机械臂。被替换的只有驱动，由 `scripts/mock_drives.py` 代替：

| 实机上 | mock 中 |
| --- | --- |
| `motor_init` 在编码器初始化后报告 motors ready | `mock_drives.py` 在收到虚拟硬件的 `/joint_states` 后报告 ready |
| 状态管理器监视 `/md/joint_states`，发现掉线的驱动 | 关闭（`simulated_drives:=true`）；不会有驱动丢失 |
| 示教控制器：IMPEDANCE，用手拖动 | 服务接口相同；机械臂在虚拟控制器上经零位到 prep，之后用 RViz 的 MotionPlanning 面板移动它（拖动交互标记，**Plan & Execute**）；录制以 100 Hz 采样 `/joint_states` |
| MANUAL 下手柄点动经过关节映射器 | 直接转发给虚拟控制器 |
| 录制保存在 `~/remibot_teach/` | 保存在 `~/remibot_teach_mock/`（可用 `REMIBOT_TEACH_DIR` 修改），所以 mock 的文件不会出现在实机录制库里 |

**没有模拟的：**力矩（没有 τ meas，没有重力下垂，录制中没有力矩）、跟踪误差、驱动故障、反馈桥（显示 *Feedback N/A* 是正常的）。顶部始终显示 **SIMULATION · no drives**。mock 只需要编译好的 `kitchen_arm_ws`，不用 `motor_test_ws` 和 CANdle。

**在 mock 中走一遍**（约 5 分钟）：

1. `./start_kitchen_arm.sh mock`，等控制台和 RViz 打开。
2. **Initialize System** → **Zero**。状态经 CALIBRATING 到 STOWED。
3. **Enter Teaching**。RViz 中机械臂经零位到 prep，状态变为 TEACHING。
4. **Start Recording**。在 RViz 中把交互标记拖到可达的位置，**Plan & Execute**；重复两三次。**Stop Recording** 并起标题。
5. **Exit Teaching**（回零位，STOWED）→ **Enter Working State** → **Enter Prep Pose**。
6. Trajectories 标签页：选中这条录制，**Preview in RViz**，然后 **Replay**。看状态条上的阶段和曲线上的游标。
7. 可选：**Edit Trajectory…**，Shorten Pauses，保存一个版本并回放。
8. 回放时按 **Emergency Stop**，再复位，看恢复过程。
9. **Shut Down**：机械臂收回，然后所有窗格关闭。

## 5. 代码位置
{: #code}

| 文件 | 作用 |
| --- | --- |
| `kitchen_qt/ui/main_window.py` | 窗口、标签页、顶部栏 |
| `kitchen_qt/ui/system_state_panels.py` | State Controls、Next、REC 指示、急停栏 |
| `kitchen_qt/ui/trajectory_library_panel.py`、`trajectory_editor_panel.py` | Trajectories 和编辑器标签页 |
| `kitchen_qt/ui/widgets/arm_view.py` | Arm (live) |
| `kitchen_qt/backend/ros2_state_driver.py` | 向状态管理器发请求、接收状态 |
| `remibot_console/system_state_manager.py` | 做决定的状态机 |
| `scripts/mock_drives.py` | mock 配置中代替驱动的节点 |
