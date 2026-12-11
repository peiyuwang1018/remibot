# Kitchen Arm Workspace

基于 MAB Robotics MD80 系列执行器搭建的 5-DOF 串联机械臂（Remibot 项目），实现了从 **MoveIt2 轨迹规划** 到 **实体机械臂电机指令** 的完整闭环控制链路，并支持手柄（joystick）手动控制。

---

## 1. 硬件环境

| 部件 | 说明 |
|---|---|
| 执行器 | MAB Robotics MD80 系列（J1~J3: `MA-p-45-36_KV80`，J4: `MA-p-45-10_KV75`，J5: `MA-p-40_10_K170`） |
| 通信适配器 | CANdle（USB 转 CAN FD） |
| 电源管理 | MAB PDS（Power Distribution System，含 CTRL / Power Stage 模块） |
| CAN 总线 | 电机之间菊花链连接，CAN 与电源共用同一根线缆（PDS Power Stage 输出口除外，该口仅走电源，不走 CAN，需要焊接 CAN bridge 才能让 CAN 信号通过） |

电机 CAN ID 分配：`joint1=11, joint2=12, joint3=13, joint4=14, joint5=15`，详见 `scripts/motor_config.yaml`。

---

## 2. 软件环境

- **系统**：Ubuntu 22.04
- **ROS 版本**：ROS 2 Humble
- **工具链**：
  - `candletool`：MAB 官方命令行工具，用于电机 CAN ID 配置、PID 寄存器读写、固件层限位设置、故障诊断
  - `candle_ros2`：MAB 官方 ROS2 驱动包，提供 `/md/*` 系列话题与服务，桥接 CANdle 硬件与 ROS2
  - **MoveIt2**：需要运行 `move_group`。注意：手柄的自动模式（IDLE 状态下的预设姿态 ×/△/□，走的是 MoveGroup 的 action/service）**必须依赖 `move_group` 正在运行才能生效**；手动模式（MANUAL 状态，摇杆直接经由 `trajectory_bridge.py` 控制关节）则不依赖 MoveIt2。

### 工作区（Workspace）

本仓库包含两个逻辑上独立的 ROS2 工作区内容：

| 工作区 | 作用 | 关键包 |
|---|---|---|
| `motor_test_ws`（不在本仓库内，需单独 clone/编译） | 提供底层电机驱动 | `candle_ros2` |
| `kitchen_arm_ws`（本仓库） | 机械臂 URDF、MoveIt2 配置、控制脚本 | `kitchen_arm`、`kitchen_arm_moveit_config`、`remibot_bringup`、`remibot_console`、`trac_ik_kinematics_plugin`、`trac_ik_lib` |

> ⚠️ 运行脚本前需要分别 `source` 两个工作区的 `install/setup.bash`。

### 主要依赖

- `rclpy`（ROS2 Python 客户端库）
- `moveit2`（`move_group`、`moveit_msgs`）
- `sensor_msgs`、`control_msgs`（`FollowJointTrajectory` action）
- `trac_ik_kinematics_plugin`（逆运动学求解器）
- `pyyaml`（脚本读取 `motor_config.yaml`）
- `ros2 joy`（手柄驱动）

### Remibot6 双相机感知架构

`feat/camera` 基于已有的六轴 Remibot6 描述和 MoveIt 配置。固定的
RealSense D435i 提供眼在手外（Eye-to-Hand）RGB-D 视角，夹爪上的 Microdia
提供眼在手上（Eye-in-Hand）RGB 视角。两路相机均支持独立调试和 ROS 2 Humble 接入。

```mermaid
flowchart LR
    D435i["D435i · 外部 RGB-D"] --> RGBD["perception/ · RGB-D、红外与点云"]
    Microdia["Microdia · 夹爪 RGB"] --> Gripper["gripper_camera/ · V4L2 与标定"]
    RGBD --> ROS["remibot_perception · ROS 2 接口"]
    Gripper --> ROS
    URDF["Remibot6 URDF 与 CAD 网格"] --> MuJoCo["MuJoCo · 虚拟相机与关节状态"]
    MuJoCo --> ROS
    URDF --> RSP["robot_state_publisher"]
    ROS -->|"/joint_states · 仿真"| RSP
    RSP --> RViz["RViz"]
    ROS --> Topics["图像、CameraInfo、点云与时间戳"]
    ROS --> CameraTF["相机 TF 与视锥"]
    Topics --> Preview["Qt 实时预览"]
    CameraTF --> RViz
```

| 模块 | 职责 |
|---|---|
| `perception/` | D435i 采集与 SDK 对齐，主动双目和红外预览，Open3D 点云及深度与几何评估。 |
| `gripper_camera/` | V4L2 稳定设备识别，已验证的 1080p MJPEG 工作配置，对焦评估，以及针孔与鱼眼模型的留出集比较。 |
| `src/remibot_perception/` | 实体和仿真相机的 ROS 2 发布，时间戳与近似同步，光学坐标 TF，虚拟安装评估与可视化启动。 |
| `src/remibot_description/`、`src/remibot6_moveit_config/` | 现有的六轴机器人描述与 MoveIt 配置。机械臂连杆 TF 由 robot state publisher 根据 `/joint_states` 发布。 |

实体相机保留设备源时间戳，两路 RGB 按 ROS 时间近似配对。仿真中的相机与关节状态
共用一个时钟，默认使用 DDS 域 46，名义 TF 查看模式默认使用域 47。
实体相机安装 TF 需要显式提供实测外参。Microdia 在提供匹配的内参前发布未标定的 CameraInfo。

**快速启动。** ROS 命令需在已编译 `remibot_perception` 并加载环境的 Humble
工作区执行。打开 ROS 实体相机前，先关闭占用同一设备的独立查看器。
[Docker 配置与 ROS 编译命令](docs/ros_camera_integration.md#launch)

```bash
./scripts/run_gripper_camera.sh                         # 独立夹爪相机查看器
ros2 launch remibot_perception cameras.launch.py         # 实体双相机
ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=frames rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=evaluate
```

- D435i 工具。[Docker 与 USB 配置](docs/realsense_docker.md)、[RGB-D 和红外预览](docs/rgbd_perception.md)、[点云查看器](docs/point_cloud.md)、[深度评估](docs/depth_evaluation.md)。
- Microdia 工具。[工作参数、对焦评估与内参标定](docs/gripper_camera.md)。
- ROS 话题、坐标系、运行模式和测试结果。[ROS 相机集成指南](docs/ros_camera_integration.md)、[仿真安装视角](docs/assets/remibot6-camera-mounts.png)。

**验证范围。** 已验证实体双相机 ROS 发布和 MuJoCo 视角。D435i 在重开时出现 USB 错误，
优化后的对齐路径尚待实机复测。实体手眼标定和 Microdia 的实体内参标定仍待完成。

---

## 3. 目录结构

```
kitchen_arm_ws/
├── src/                        # ROS2 功能包源码（URDF、MoveIt配置等）
│   ├── remibot_console/        # Qt 操作台与 ROS2 渲染节点
│   ├── remibot_bringup/        # 操作台/系统集成启动包
│   ├── kitchen_arm.SLDASM/     # 五轴 URDF 与网格（包名 kitchen_arm）
│   ├── kitchen_arm_moveit_config/  # 五轴 MoveIt 配置
│   ├── remibot_description/    # 六轴 URDF 与网格（含夹爪）
│   ├── remibot_perception/     # Remibot6 实体和仿真相机启动
│   └── remibot6_moveit_config/ # 六轴 MoveIt 配置
├── perception/                 # D435i 采集与几何工具
├── gripper_camera/             # Microdia 采集与标定工具
├── scripts/                    # 本项目的核心控制/调试脚本（见下方详细说明）
├── build/ install/ log/        # colcon 编译产物（已在 .gitignore 中排除）
├── start_kitchen_arm.sh        # 一键启动脚本
└── start_remibot_system.sh     # 一键启动脚本（备用/早期版本）
```

### Qt 操作台

GUI 的唯一源码现在位于本仓库的
`src/remibot_console/kitchen_qt/`。原独立仓库
`peiyuwang1018/remibot-console` 已归档为只读状态，后续不再在其中进行开发。

构建并独立启动 GUI：

```bash
cd ~/kitchen_arm_ws
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash

# 不连接 ROS graph 或实体硬件，单独开发 GUI
ros2 run remibot_console kitchen_arm_gui --backend mock

# 连接本工作区实际使用的 ROS2 话题和 action
ros2 run remibot_console kitchen_arm_gui --backend ros2
```

内嵌 MuJoCo 视口是可选功能。只有需要 3D 渲染时，才从工作区根目录安装：

```bash
/usr/bin/python3 -m pip install --user -r requirements-mujoco.txt
```

ROS2 launch 使用系统解释器（`/usr/bin/python3`）启动操作台，因此 MuJoCo
必须安装到该解释器环境中，不能只安装在 Conda 或其他虚拟环境里。未安装该可选包时，
操作台仍可使用 fallback 可视化。

### Profiles（启动配置）

profile 用于按当前运行或调试任务选择一整套进程。`hardware` profile 会启动 state manager；
其他 profile 继续保持各自的隔离行为。五轴基线没有升降柱，任何 profile 都不再启动升降驱动。

| Profile | 适用场景 |
|---|---|
| `hardware` | 完整演示链路：ROS2 状态 GUI、state manager、录制、手柄、MoveIt 与 CANdle 实体机械臂。 |
| `sim` | 不连接 CANdle，使用 MoveIt fake hardware 和 ROS2 GUI 做仿真。 |
| `arm-inspect` | 启动 CANdle、电机初始化和只读 ROS2 GUI，不启动运动 mapper，用于硬件检查。 |
| `ui-dev` | 无 ROS graph、无硬件的纯 mock GUI 与状态流程开发模式。 |
| `hardware-legacy` | 不启动 GUI 和 recorder，保留原有硬件、MoveIt 与手柄链路。 |
| `preview` | 预览栈；MuJoCo 控制桥当前为占位，会警告并回退到 MoveIt fake hardware。 |

用 tmux 启动各 profile：

```bash
./start_kitchen_arm.sh hardware
./start_kitchen_arm.sh sim
./start_kitchen_arm.sh arm-inspect
./start_kitchen_arm.sh ui-dev
./start_kitchen_arm.sh hardware-legacy
./start_kitchen_arm.sh preview
```

也可以通过 ROS2 launch 选择，并用单个 `start_*` 参数覆盖 profile 默认值：

```bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=ui-dev
ros2 launch remibot_bringup kitchen_arm_system.launch.py \
  profile:=hardware start_recorder:=false
```

`ui-dev` 不需要机械臂硬件；只要在 Ubuntu 机器上编译本工作区并安装 GUI 依赖即可运行。
它默认打开 **System State** 页签，状态变化完全由内部 mock driver 驱动，不会向实体机械臂
发指令。状态图使用 `QWebEngineView` 软件渲染；为规避 QtWebEngine 的 GPU 兼容性与合成
问题，默认禁用 GPU 加速。launch 文件、tmux 启动脚本和 GUI entry point 都会自动设置
相同的软件渲染环境，无需用户手动输入环境变量。

### Demo Setup（演示配置）

实体演示使用真实状态后端，因此需要 motor workspace、五轴机械臂和手柄。状态机第二层为

`BOOT → WAITING_MANUAL_INIT → CALIBRATING → STOWED ⇄ READY`

手动初始化时机械臂位于 URDF home 姿态并完成编码器归零，因此校准结束即进入 `STOWED`
（机械臂在 home，READY 子状态禁用）。**Enter Working** 直接进入 `READY`，不产生运动；
**Stow** 先经 `MOVING_TO_HOME` 回到 home 再进入 `STOWED`。搅拌中请求 Stow 会等当前一圈
结束再执行。`poses.yaml` 只定义 `home`、`prep` 和 `over_pot`。

修改姿态后重新编译，确保 install 目录中的配置同步更新：

```bash
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
source ~/motor_test_ws/install/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

用 tmux 启动完整演示：

```bash
./start_kitchen_arm.sh hardware
```

也可以直接启动同一个 ROS2 profile：

```bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=hardware
```

操作流程应为 **Initialize → Enter Working → Prep → Over Pot → Stir → Stow**。
state manager 会在电机、MoveIt 和手柄依赖之后启动，GUI 使用 `--backend ros2_state`。
现场可用以下话题确认系统状态与实测反馈健康：

```bash
ros2 topic echo /remibot/system_state
ros2 topic echo /arm/feedback_status
```

`arm_feedback_bridge.py` 会在 `/joint_states` 中发布关节侧力矩
（`tau_joint = direction × tau_act / gear_ratio`），并在 `/arm/feedback_status` 发布 JSON
健康摘要（`ok`、`missing`、`stale`、`all_zero`）。操作台在 **System State → Feedback and
Torque** 中同时显示二者和离线重力模型的保持力矩；**History** 页可开始/结束录制片段、
保存片段备注并运行 `gravity_replay.py`。原演示走查与 ESTOP 行为见
[`docs/iteration3b_demo_summary.md`](docs/iteration3b_demo_summary.md)，其中的升降步骤已不适用。

### 数据录制

集成 launch 默认启动事件驱动的数据记录器。可用 launch 参数按次关闭：

```bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py start_recorder:=true
# 本次启动不录制：
ros2 launch remibot_bringup kitchen_arm_system.launch.py start_recorder:=false
```

`start_kitchen_arm.sh` 也会在第九个 tmux 窗格启动记录器。若只需单独运行记录器，
并指定输出目录：

```bash
ros2 run remibot_console data_recorder --ros-args \
  -p output_dir:=$HOME/kitchen_arm_ws/data/recordings
```

录制前安装 MCAP storage plugin 和分析依赖：

```bash
sudo apt install ros-humble-rosbag2-storage-mcap
/usr/bin/python3 -m pip install --user -r src/remibot_console/requirements.txt
```

记录器只在轨迹执行、连续手柄操作或手动分段期间写盘，空闲时不持续录制。每个完成的
分段位于 `data/recordings/`，包含 `segment.mcap`（ROS2 主真值）、
`segment.parquet`（关节状态表格）和 `metadata.yaml`。手动分段可调用
`/remibot/recording/start_segment` 和 `/remibot/recording/end_segment`
（`std_srvs/srv/Trigger`）。

用 ROS2 所在的系统 Python 离线分析一个分段：

```bash
/usr/bin/python3 scripts/analyze_run.py \
  data/recordings/<分段目录>
```

命令会输出逐关节统计，并生成 `q_ref_vs_actual.png` 和 `effort.png`。GUI 中可打开
**History** 页签，选择分段后使用 **Analyze** 或 **Replay to ROS**；回放直接委托给
`ros2 bag play`，**Stop replay** 会终止该子进程。本轮不在 MuJoCo 视口内做内联回放。

存储增长主要取决于运行时发现的 `/md/*` 话题频率和消息大小。可先按每个实际录制小时
约 **100 MB–1 GB** 预留空间，再根据实体系统的话题组合实测调整，并手动管理保留策略。
记录器空闲时不写盘，也不会自动删除旧数据。

---

## 4. 脚本说明（`scripts/` 目录）

### 4.1 配置文件

| 文件 | 作用 |
|---|---|
| `motor_config.yaml` | 五轴：每个关节的电机 ID、减速比（`gear_ratio`）、方向（`direction`）和关节限位，以及这台机械臂的 URDF、MoveIt 包和姿态文件。所有控制脚本和操作台的数据来源 |
| `motor_config_6dof.yaml` | 六轴（含夹爪）的同一份表。joint5、joint6 的 ID 和方向标注为待实机确认；joint5 范围 ±52.5°（机械限位），joint6 暂定 ±180° |
| `arm_config.py` | 读取所选的文件。`python3 scripts/arm_config.py` 打印当前机械臂 |
| `impedance_test_6dof.yaml`、`gravity_hold_poses_6dof.yaml` | 拖动示教参数和保持力矩测试姿态的六轴版本，自动选用 |

**五轴还是六轴。** `REMIBOT_ARM=5dof`（默认）或 `REMIBOT_ARM=6dof` 为所有脚本、状态管理器和操作台选择机械臂；`REMIBOT_MOTOR_CONFIG=<文件>` 优先于它。launch 文件用参数 `arm:=6dof`，`start_kitchen_arm.sh` 读取 `REMIBOT_ARM`，二者都会把选择传给启动的每个进程。关节名仍是 `joint1`…`jointN`：六轴上 `joint5` 是新增的腕部关节，`joint6` 是工具滚转（原来的 `joint5`）。录制文件记录了关节列表，五轴的录制不会在六轴上回放。

```bash
REMIBOT_ARM=6dof python3 scripts/arm_config.py
REMIBOT_ARM=6dof ./start_kitchen_arm.sh mock
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=mock arm:=6dof
```

`gear_ratio` 换算公式（**除法**，电机侧转动幅度 < 输出侧，因大齿轮在电机侧、小齿轮在输出侧）：

```
motor_target = direction × joint_target ÷ gear_ratio
```

### 4.2 初始化 / 标定

| 脚本 | 作用 |
|---|---|
| `motor_init.py` | 上电流程：注册全部电机 → 静置 5 秒确认无意外移动 → 执行 zero（以当前姿态为零点）→ 设置 POSITION_PID 模式并使能 → 发布 `/arm/motors_ready`（transient_local QoS，保证后启动的节点也能收到）。**运行前必须先手动把机械臂摆到 URDF 零位姿态**。 |
| `passive_direction_check.py` | 零风险的方向标定工具：一次性禁用全部关节 → 逐个关节让用户用手转动 → 读取编码器变化判断方向（+1/-1）→ 写回 `motor_config.yaml`。全程电机不主动出力，不存在撞坏结构的风险。 |
| `direction_calibration.py` | **早期版本**（主动小步进发指令测试方向），已被 `passive_direction_check.py` 取代，仅作参考保留。 |

### 4.3 运行时映射节点

| 脚本 | 作用 |
|---|---|
| `arm_joint_mapper.py` | 正式运行用：订阅 `/joint_states`，按 `motor_config.yaml` 换算成电机指令，发布到 `/md/motion_command`。发布前用 `JOINT_LIMITS` 做硬裁剪（超限则钳位而非丢弃指令）。 |
| `arm_joint_mapper_filtered.py` | 带白名单过滤的版本，用于隔离测试指定关节（未在白名单中的关节不会收到新指令，保持 zero 位置由自身 PID 稳定持位）。当前白名单为全部五轴。 |
| `joint4_motor_mapper.py` | **早期版本**，仅映射单个 joint4，已被 `arm_joint_mapper.py` 取代，仅作参考保留。 |
| `trajectory_bridge.py` | 实现 `FollowJointTrajectory` action server（`/arm_controller/follow_joint_trajectory`），承接 MoveIt2「Plan & Execute」发出的轨迹目标，按时间戳逐点插值并发布到 `/joint_states`，供 `arm_joint_mapper*.py` 转发给电机。执行前对整条轨迹做限位预检查，任意路点超限则整体拒绝执行。 |
| `joy_arm_control.py` | 手柄控制节点。状态机：`IDLE`（预设姿态：×=Home，△=SafeHeight，□=PotAbove）↔ `MANUAL`（摇杆逐关节控制，20Hz，带死区与逐帧限位裁剪）→ `POT_ABOVE`（L1/R1 触发圆形搅拌轨迹）→ `STIRRING`。手柄发出的目标同样经由 `FollowJointTrajectory` action 送达 `trajectory_bridge.py`。**注意：搅拌过程中按 □ 是回到 POT_ABOVE，而不是直接回 IDLE**——需要先从 POT_ABOVE 退出，才能前往其他预设位置。 |

### 4.4 场景 / 碰撞体

| 脚本 | 作用 |
|---|---|
| `kitchen_scene.py` | 向 MoveIt2 的 `/planning_scene` 话题发布厨房场景碰撞体（炉灶、墙、平底锅、汤锅、调料瓶、工具架），支撑 MoveIt2 的自碰撞/避障规划。坐标从 MATLAB 坐标系换算到 ROS 坐标系（绕 Z 轴旋转 180°，单位 mm → m）。 |

### 4.5 调参 / 诊断工具

| 脚本 | 作用 |
|---|---|
| `tune_motor.sh` | 一键式单电机参数测试：清理残留进程 → （可选）写寄存器 → 启动 md_node → 注册/使能/设模式 → 发送目标指令（**发布进程带 `timeout` 硬性兜底**，避免测试实际运行时间超出预期）→ 若指定安全范围则**实时监控**位置，越界立即刹停并调用 `pkill` 强制清理发布进程 → 读取最终状态 → 关闭 md_node。参数为电机原始（未经 `direction`/`gear_ratio` 转换的）坐标系。 |
| `tune_joint.sh` | `tune_motor.sh` 的封装，使用「关节语言」（URDF 正方向的弧度值），自动从 `motor_config.yaml` 读取 `direction`/`gear_ratio` 做换算后再调用 `tune_motor.sh`，避免手动心算符号出错。 |
| `set_hardware_limits.py` | 将 `motor_config.yaml` 中各关节的 `JOINT_LIMITS`（关节侧真实限位）换算为电机侧坐标，写入 MD 控制器固件层 `positionLimitMin/Max` 寄存器，作为独立于 ROS 软件层的最后一道安全防线。默认收紧 5% 余量。写入下限/上限若落在非负/非正区间会被强制推离 0（**已知固件行为**：`positionLimitMin` 写成 `0.0` 或极小正值会被固件当作"禁用限位"的特殊值静默重置为默认无限大，必须写成负数才能真正生效）。写入后自动 `save` 并读回验证，验证失败会明确报警而非假设成功。默认 dry-run，需加 `--apply` 才真正写入。 |
| `gravity_model.py` | 离线重力模型：读 URDF 质量/质心/关节轴，按关节名输入角度，输出关节侧静态保持力矩（N·m）及按 `motor_config.yaml` 虚功换算的执行器侧力矩。无 ROS/CAN 依赖，不下发任何指令。 |
| `gravity_replay.py` | 用已完成片段的 `/md/joint_states` 回放重力模型，输出逐帧模型力矩、实测力矩、残差和静止保持窗口汇总（CSV + 元数据）。调试流程见[手册 · 重力补偿评估](https://peiyuwang1018.github.io/remibot/guides/gravity-compensation_CN/)。 |

### 4.6 启动脚本

| 脚本 | 作用 |
|---|---|
| `start_kitchen_arm.sh` / `start_remibot_system.sh` | 一键启动脚本（用法见下方第 5 节）。 |

---

## 5. 一键启动使用方法

```bash
cd ~/kitchen_arm_ws/scripts
chmod +x start_kitchen_arm.sh
./start_kitchen_arm.sh
```

### 启动流程

1. 启动 `candle_ros2` 的 `md_node`（后台）
2. 提示确认机械臂（尤其 J4）已摆放到 **URDF 零位姿态**，确认后运行 `motor_init.py`（前台阻塞，完成后自动转后台常驻，用轮询 `/arm/motors_ready` 判断是否就绪，而非等待进程退出——`motor_init.py` 本身会持续运行以维持 transient_local 话题）
3. 启动 `arm_joint_mapper_filtered.py`（后台）
4. 启动 `trajectory_bridge.py`（后台）
5. 启动 MoveIt2（`move_group` + RViz，独立子 shell 中单独 source `kitchen_arm_ws` 环境，避免与主脚本环境冲突）——**手柄的自动模式/IDLE 预设姿态功能必须依赖这一步**
6. 加载 `kitchen_scene.py` 场景障碍物
7. 启动 `ros2 run joy joy_node`（后台）
8. 前台启动 `joy_arm_control.py`，打印手柄按键提示

按 `Ctrl+C` 会触发 `trap cleanup`，自动清理全部已启动的后台进程（包括 `candle_container`、mapper、bridge、joy 相关节点、`move_group`、`rviz2`）。

### 手柄按键

| 状态 | 按键 | 功能 |
|---|---|---|
| 任意状态 | ○ | 切换 IDLE / MANUAL |
| IDLE | × | 回 Home 姿态 |
| IDLE | △ | 去安全高度姿态 |
| IDLE | □ | 去锅上方（进入 POT_ABOVE） |
| MANUAL | 左摇杆左右 / 上下 | joint1 / joint2 |
| MANUAL | 右摇杆上下 / 左右 | joint3 / joint5 |
| MANUAL | L2 / R2 扳机 | joint4（差分控制） |
| MANUAL，六轴 | 背键 左 / 右 | joint5 − / +（右摇杆左右控制 joint6，即工具滚转） |
| MANUAL | PS | 在关节点动和末端点动之间切换（上位机显示 `Operation: MANUAL · TOOL JOG`） |
| MANUAL，末端点动 | 左摇杆 上下 | 末端前进 / 后退（底座坐标，最快 5 cm/s） |
| MANUAL，末端点动 | 左摇杆 左右 | 偏航（绕末端自身的轴，最快 0.5 rad/s） |
| MANUAL，末端点动 | 方向键 上下 / 左右 | 末端上升/下降、左移/右移（底座坐标，3 cm/s；不低于 base_link 以下 2 cm） |
| MANUAL，末端点动 | 右摇杆 上下 / 左右 | 俯仰（抬起/压低夹爪前端）/ 绕夹爪指向轴滚转 |
| MANUAL，末端点动 | L2 / R2（按住） | 张开 / 闭合夹爪（每个手指最快 2 cm/s；目前只在 mock 中有效，实机还没有夹爪驱动） |

键位是 `remibot_console/cartesian_jog.py` 开头的 `TOOL_JOG_INPUTS` 表。末端点动每 50 ms 用机械臂的 URDF 做一次阻尼最小二乘逆解：靠近奇异位形时减速，关节到限位时锁住该关节，关节速度上限与关节点动相同，目标不超前实测关节 0.15 rad。五轴上优先保证位置，做不到的转动会被舍弃。夹爪的键位是 `remibot_console/gripper_jog.py` 里的 `GRIPPER_INPUTS`。
| POT_ABOVE | L1 / R1 | 顺 / 逆时针搅拌（进入 STIRRING） |
| STIRRING | □ | 立即停止，**回到 POT_ABOVE（不是直接回 IDLE）**——需要从 POT_ABOVE 再进行下一步操作，才能前往其他预设位置 |

---

## 6. 已知问题 / TODO

- **跟踪精度**：当前基于采样点 + Position PID 的开环执行方式，跟踪精度有限，部分关节 PID 尚未完全调好。
- **J4 异响**：在特定位置区间存在震动/异响，与静摩擦临界点、抗重力增益、摄像头新增负载等因素相关，已通过增大 `motorVelPidKi`、引入摩擦补偿（`motorStiction`）部分缓解，但尚未彻底解决，且小幅度位移时响应不够稳定。
- **CANdle 间歇性掉线**：偶发 discover/注册失败，随机丢失不同电机 ID，目前确认与电机本体、编码器、接线均无关；曾在系统长时间连续运行后触发 ROS2 进程崩溃，**重启电脑后问题消失**，怀疑与系统层面资源/连接状态长时间累积有关，尚无根本性结论。
- **上位机调试工具**：目前调参高度依赖手动命令行操作（`candletool` + 各类 `tune_*.sh`），计划开发图形化的上位机 monitor/调试助手，降低调试门槛。
- **`joint5` 为 2π**：旧的 `SAFE_JOINTS` 预设和原来的 `prep` 姿态都使用 `joint5 = 2π`。2026 年 11 月 29–30 日，J5 停在约 5.97 rad，之后不再响应指令，疑似驱动位置限位。`prep` 已改为 `joint5 = 0`。让 J5 超出 ±π 之前，先读出 J5 驱动的限位和错误（`candletool md -i 15 info`）。

## 7. 分支与版本

| 分支 | 内容 | 规则 |
| --- | --- | --- |
| `main` | 实验室里正在运行的机械臂，目前是 5-DOF：ROS 2 工作空间、上位机、驱动脚本和测试。 | 唯一长期存在的代码分支。必须通过离线测试（source ROS 后，逐个文件运行 `python3 -m pytest src/remibot_console/test`）。除非任务说明另有指定，实验室电脑都跑 `main`。 |
| `sim/il` | `sim/` 里的仿真与模仿学习：带夹爪的六轴机械臂 MuJoCo 模型、任务、示范、数据集转换和评估。纯 Python，用 `uv` 管理，不依赖 ROS；`sim/COLCON_IGNORE` 让 `colcon build` 跳过它。 | 从 `main` 拉出；`main` 有更新时把 `main` 合并进来。流程稳定后合入 `main`。任务说明放在 `sim/tasks/`。 |
| `feat/<主题>`、`fix/<主题>` | 一次只做一项改动，从 `main` 拉出；仿真相关的从 `sim/il` 拉出（例如 `feat/wrist-camera`）。 | 快进合并或通过 PR 合回后删除。每次实验都要记下提交号，因为分支名之后会消失。 |
| `gh-pages` | [实验室手册](https://peiyuwang1018.github.io/remibot/)和按日期记录的工作日志；独立历史，不含代码。 | 在单独的 worktree 里编辑。 |

标签标记固定版本：`v0.x-…` 为里程碑（`v0.3-5dof-lift` 是带升降柱的课程演示版本），`hw-YYYY-MM-DD-…` 为实机验证过的提交，`archive/…` 为保留但不再开发的工作，`course-report-ss2026` 为第一学期报告的发布版本。

路线：J2 执行器更换之前，`main` 保持 5-DOF；之后 6-DOF 升级在本仓库的 `main` 上继续（仓库已于 2026-11-30 由 `kitchen_arm_ws` 改名为 `remibot`），升级前先打 `v1.0-5dof` 标签，5-DOF 的后续修复放在 `maint/5dof`。本地文件夹 `~/kitchen_arm_ws` 名字不变。

历史：2026-12-06，`main` 快进到 `feat/impedance-control`（它已包含 `feat/gravity-compensation` 的全部提交），两个分支随后删除。手册旧页面里提到这两个分支时都附有提交号，这些提交都在 `main` 上。

具体命令见手册的 [Git 工作流](https://peiyuwang1018.github.io/remibot/guides/git-workflow_CN/)。

## 8. 许可证

本仓库的代码采用 [MIT 许可证](LICENSE)；`src/kitchen_arm_moveit_config` 除外，它保留 MoveIt Setup Assistant 生成时的 BSD 许可证（见其 `package.xml`）。`gh-pages` 分支上的[实验手册](https://peiyuwang1018.github.io/remibot/)采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/deed.zh-hans) 许可。
