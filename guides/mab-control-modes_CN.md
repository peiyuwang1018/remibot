---
layout: handbook
lang: zh-CN
translation_key: mab-control-modes
title: 执行器控制模式
summary: 五轴 Remibot 使用位置 PID。本文列出 MD20 的控制模式、J4 指令换算和重力前馈的调试方法。
section: Practice
subgroup: hardware
nav_order: 12
permalink: /guides/mab-control-modes_CN/
---

## 1. MD20 模式解析
{: #modes}

| 模式 | 输入与控制过程 | 常见用途与调试重点 |
| --- | --- | --- |
| `POSITION_PID` 位置级联 | 外环把角度误差换成目标速度，内环把速度误差换成力矩。 | 五轴 Remibot 的轨迹跟踪基线。先验证速度内环，再看位置阶跃的超调、稳态误差与整定时间。 |
| `VELOCITY_PID` 速度环 | 输入速度（rad/s），驱动器调整力矩跟踪它。 | 在受约束的单轴上辨识速度响应。观察速度误差、振荡、积分饱和。持续给非零速度会持续运动。 |
| `IMPEDANCE` 阻抗 PD | 输入角度、速度和前馈力矩。位置误差乘刚度，速度误差乘阻尼，两项和前馈相加。 | 柔顺持姿、带重力前馈的跟踪。分别调整刚度、阻尼和重力模型，通过固定其中两项看清第三项。 |
| `RAW_TORQUE` 力矩 | 输入力矩（N·m）；驱动器调节输出力矩，关节位置稳定由上层负责。 | 可用于单轴力矩实验；带负载机械臂需要独立的姿态稳定与保护设计。零力矩也可能让臂下落。 |
| Position Profile / Velocity Profile | 驱动器按速度、加减速约束生成局部位置过渡，或按加减速约束生成速度斜坡。 | 单轴点到点、平滑加减速。先检查限幅与到达时间，再调底层环路。MoveIt 已给出有时间戳的多轴轨迹时，叠加独立轮廓会改变各轴到达时间。 |
| `IDLE` 空闲 | 运行接口提供的空闲状态，不能依靠它持续抵消重力。 | 固定负载后才能卸去保持力。实体急停的功能另行验证。 |

MD20 硬件支持两种 Profile。厂商 ROS 2 文档为 `/md/set_mode` 列出五个字符串：`IDLE`、`POSITION_PID`、`VELOCITY_PID`、`IMPEDANCE`、`RAW_TORQUE`。未识别的字符串会使相应轴进入 IDLE，并返回 `success=false`。用安装版本的服务实现核对支持范围，不要在承重关节上试猜模式名。[MD20 板卡](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/MD20.html) · [运动控制与调参](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html) · [ROS 2 MD 节点](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html)

## 2. 肩关节重力矩
{: #gravity}

J2 的轴线水平。当前臂和末端负载的合质心位于肩轴正下方时，它们对肩轴的重力矩为零。向前伸臂时，水平力臂增大，肩关节需要持续输出力矩来维持姿态。单杆近似下，若角度从竖直向下量起，所需平衡力矩的大小是 `m g l |sin(q)|`。计算 J2 的总重力矩时，需要计入各下游连杆和末端载荷。理想竖直的底座偏航轴 J1 对重力几乎不敏感，适合做模型自检。

五轴 Remibot 用位置 PID 持姿。角度和速度误差驱动反馈环，积分项在误差归零后仍可维持输出。要单独测量重力模型的作用，可以用阻抗模式显式输入前馈力矩，并在对照实验中保持刚度和阻尼不变。

## 3. 阻抗控制与重力前馈
{: #impedance}

在驱动器输出轴坐标下，阻抗环的限幅前力矩如下。角度用 rad、角速度用 rad/s、力矩用 N·m。

```text
τ = Kp × (q_ref − q) + Kd × (v_ref − v) + τ_ff
```

做静态持姿时，令目标角等于当前角、目标速度为零。此刻若轴静止，两个反馈项都为零，但模型仍可以通过 `τ_ff` 给出平衡重力的力矩。后续如果有载荷误差，刚度负责把关节拉回目标，阻尼负责抑制运动。近似静止且未饱和时，剩余角度误差约为“真实平衡力矩与模型前馈之差 ÷ 刚度”，两种力矩和刚度都必须表达在同一个轴坐标系。

MAB 为位置级联列出的外部目标是位置和速度，而阻抗环明确接受叠加的力矩前馈。ROS 消息里有 `target_torque` 字段，不能由此推断每种模式都会使用它。纯力矩模式也能发出模型力矩，却需要上位机自行提供姿态反馈。对目前的 Remibot，保留驱动器本地 PD、由 PC 计算随姿态变化的前馈，便于先单独验证重力模型。[厂商控制方程与模式输入](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html)

## 3.1 安全地切换模式
{: #switching}

模式、阻抗增益和力矩上限都是驱动寄存器。`/md/set_mode` 调用 `setMotionMode`；`/md/impedance_command` 写入 `motorImpPidKp`、`motorImpPidKd` 和 `maxTorque`。md_node 只写到 RAM，所以这些值会保留到驱动断电重启；只有确认过的安全设置（如位置限位）才保存到 flash。

**12 月 2 日实测：** 在使能状态下调用 `set_mode` 后，驱动的目标位置会复位为 0，而与上一次写入相同的目标不会被再次应用（md_node 日志中没有写入失败）。在转过 J1 的 prep 处，目标恒定的 J1 从 1.85 rad 甩回 0；目标每个周期都在变的 J2–J4 先下沉，40 ms 内恢复。

由此得出的规则：

1. **模式只在 home、失能状态下选定一次。** 置零之后，复位的目标 0 就是机械臂当前位置。之后再使能。
2. **机械臂使能且不在 home 时，绝不调用 `set_mode`。** 改变刚度靠写增益并把目标设为当前角度；失能或换模式之前先回 home。
3. **在低力矩上限下使能**（前馈 + 0.6 N·m），机械臂在 home 稳定 0.5 秒后再放开上限。
4. **不要连续两次发送相同的目标**；台架脚本会让目标交替偏移 2e-5 rad。
5. 测试结束后**恢复 `maxTorque`**（阻抗测试会在开始前读取、结束时写回），或者让驱动断电重启。

## 4. J4 指令映射
{: #remibot}

五轴初始化脚本注册 CAN ID 11–15，检查静置、清零，调用 `/md/set_mode` 选择 `POSITION_PID`，然后使能并发布 `/arm/motors_ready`。映射器收到就绪信号后，才把 `/arm/joint_targets` 转换为 `/md/motion_command`。当前映射器给每台驱动器的 `target_torque` 都填 `0.0`。[初始化脚本](https://github.com/peiyuwang1018/remibot/blob/9231eb9/scripts/motor_init.py) · [映射器](https://github.com/peiyuwang1018/remibot/blob/9231eb9/scripts/arm_joint_mapper_filtered.py) · [关节配置](https://github.com/peiyuwang1018/remibot/blob/9231eb9/scripts/motor_config.yaml)

J4 的 CAN ID 为 14，方向为 −1，外部传动比为 1.5。按仓库的位置映射，关节 `+0.30 rad` 对应执行器输出 `−0.20 rad`。若已确认该实物映射，按虚功守恒 `τ_motor × dθ_motor = τ_joint × dq_joint`，理想无损条件下关节平衡力矩 `+1 N·m` 应换成执行器输出 `−1.5 N·m`。这是检查符号、量纲的纸上算例；实际传动效率、零位和力矩标定还要测量。执行器内部减速比已包含在输出端定义中。

## 5. ROS 2 指令与练习
{: #commands}

在 Ubuntu 22.04 / ROS 2 Humble 终端加载环境。前三条 ROS 查询可用来确认本机消息与服务类型；服务及话题端点的查询需要相应节点正在运行。仅为查看消息定义时，无需启动会清零与使能的整臂启动程序。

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

`info -v` 可以查谁在发命令。用 `echo` 看反馈的轴名和数组长度，用 `hz` 看反馈流是否持续；按 Ctrl+C 结束。若 `interface show` 找不到类型，先查驱动工作空间的安装路径。若能看到类型却收不到数据，再查节点、话题端点和设备注册状态。

**无电机练习。** 两个终端都执行上面的两个 `source`。在终端 A 监听练习话题，在终端 B 发送一帧；两个终端使用同一个 ROS 域。该话题独立于驱动器订阅的 `/md/motion_command`。

```bash
# A
ros2 topic echo --once /remibot_lesson/example_command candle_ros2/msg/MotionCmd
```

```bash
# B
ros2 topic pub --once /remibot_lesson/example_command candle_ros2/msg/MotionCmd \
  '{device_ids: [14], target_position: [-0.20], target_velocity: [0.0], target_torque: [0.0]}'
```

A 应收到 ID 14 和上述三个目标值。真实切换模式走服务 `/md/set_mode`，请求中的 `device_ids` 和 `mode` 逐轴配对，响应里的 `success` 也要逐项检查。`/md/zero` 改写零位，`/md/enable` 允许驱动器输出。它们都具有实机效果。[消息和服务索引](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html)

## 6. 台架调试与评估
{: #bench-test}

1. **离线模型检查。** 从 CAD/URDF 核对质量、质心、关节正向与零位，工具载荷单独记录。用实测姿态计算抵消重力所需的 `g(q)`，明确模型中重力项的符号定义。用竖直与水平构型、J1 接近零、J4 虚功算例检查结果，再检查限幅、失去反馈和超时的处理。
2. **记录位置 PID 基线。** 实体急停的位置与动作仍待实验室确认。实机切模式之前，先确认其作用，安装机械支撑，核对限位和单一指令源。在相同载荷与姿态保持固定时窗，记录下发与实测角度、速度、反馈 effort 和时间戳。速度环看速度跟踪和振荡，位置环看下垂、超调与整定时间。用积分消除误差时，同时查看饱和和松开负载后的恢复。
3. **单独验证阻抗反馈。** 先在支撑或受约束的单轴上试验，切换时将目标对齐实测角，前馈从零开始。改变刚度时观察同一负载造成的偏移，改变阻尼时观察回稳时间和振铃。过大的阻尼也可能激发振动。两套模式的增益含义不同，不能照搬 PID 数值。
4. **前馈开关对照。** 在相同的阻抗增益、姿态、支撑条件和载荷下分别记录 A（前馈关）与 B（前馈开）。支撑若承担全部重量，只能检验指令方向，不能检验实际的持姿改善。按已验证的轴限幅缓慢引入比例化的 `g(q)`，记录前馈本身及饱和标志。若下垂加重、出现非预期运动或振荡，按已验证的停机流程结束，复查符号与传动映射。
5. **误差与重复性。** 比较稳定时窗内的平均带符号角误差、峰值误差、整定时间和重复试验离散度。相同载荷静止时，总支撑力矩依然存在；补偿成功的证据是反馈纠偏需求和下垂减小。先确认驱动所报 effort 的单位与估算方式，再解释它。若误差随夹爪载荷改变，检查质量与质心；若只在换向时突变，另查间隙与摩擦。

现有实验分支已实现离线模型和历史数据回放。先用[重力补偿评估](../gravity-compensation_CN/)里的双向逼近持姿和砝码标定核对模型，再考虑阻抗前馈 A/B。上述在线对照仍是拟议的台架实验。现有五轴记录器可作为起点；模式、刚度、阻尼、模型版本与逐轴前馈应随实验另行记录。重新装配六轴后要用新构型重新核对惯性参数和外部传动。[记录实验](../record-a-run_CN/) · [关节跟踪排错](../tracking-diagnostics_CN/)
