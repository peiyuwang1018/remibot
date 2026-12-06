---
layout: handbook
lang: zh-CN
translation_key: gravity-compensation
title: 重力补偿评估
section: Practice
subgroup: methods
nav_order: 17
permalink: /guides/gravity-compensation_CN/
summary: 先用离线模型和静止保持数据核对重力矩的符号与尺度，再决定是否在驱动层接入前馈。
---

模式、增益与反馈力矩的含义可先读[执行器控制模式](../mab-control-modes_CN/#impedance)。

## 0. 当前状态

| 项目 | 状态（2026-11-28） |
| --- | --- |
| 代码 | 已提交为 [`632f518`](https://github.com/peiyuwang1018/remibot/tree/632f5188f45251975741527275320ca295b33e4d)，建在跟踪记录改动 `9231eb9` 之上；两者自 2026 年 11 月 30 日起都在 `main` 中 |
| 离线测试 | 在云端工作区通过（Python 3.13，无 ROS）：新增 27 项，原有 `test_recording_table` 3 项、`test_arm_joint_mapper_filtered` 2 项。**待在实验机上重跑** |
| 历史片段回放 | 已对 `f826956e`（2026-08-09）与 `6f09b688`（2026-08-11）完成；同一输入两次输出的 SHA-256 一致 |
| 实机 | **未验证**。驱动前馈**未实现**，本分支不会下发任何力矩 |
| 一键保持力矩测试（2026-12-02） | `feat/gravity-compensation` 分支上的 `scripts/gravity_hold_test.sh` 把第 5 节自动化。**2026-12-02 已在实机上完整运行**，结果见 [5.1](#first-result) |

本分支只新增离线工具：`scripts/gravity_model.py` 和 `scripts/gravity_replay.py`。两者都不打开 CAN，也不发布话题。

后续改动 [`a8c2c03`](https://github.com/peiyuwang1018/remibot/tree/a8c2c03911006921fe8b5d53e94d7445f1a99f61) 在此基础上去掉了升降台，并把同一模型接进控制台：System State → **Feedback and Torque** 实时显示 τ meas、τ model、Δτ 和"静止保持"标志；History 页可以开始/结束片段、写备注、运行 **Gravity replay**。这些都已在 `main` 中，控制台流程已于 11 月 29–30 日在实机上运行，见[启动模式 · 无升降台分支的首次检查](../launch-profiles_CN/)。离线工具和命令不变。

## 1. 先确认的两个事实

**基线驱动模式不接受力矩前馈。** `motor_init.py` 把五个 MD20 设成 `POSITION_PID`。根据 [MAB 运动模式文档](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html)，只有 Impedance（及其 kP = kD = 0 的 Raw torque 特例）会把 `torque_ff` 加到输出上；Position PID 是位置环串速度环，没有前馈输入。因此在基线上给 `/md/motion_command.target_torque` 填值，不能当作"前馈已生效"的证据。要做真正的前馈，必须切换控制模式并重新调参，这需要单独设计和授权（见第 8 节）。

**基线模式下的静态力矩已经可以检验模型。** 在 Position PID 下静止保持时，积分项最终承担重力矩和静摩擦。`/md/joint_states.effort` 记录的是驱动输出力矩，而 8 月的片段已经录到 `/md/joint_states`。所以第一步不用改驱动：先把模型与静止保持时的实测力矩对齐。

## 2. 适用版本与约定

| 项目 | 取值 |
| --- | --- |
| 实物 | 五轴 MAB MD20，底座竖直（`--base-rpy 0 0 0`），无夹爪 |
| URDF | 默认 `src/kitchen_arm.SLDASM/urdf/kitchen_arm.urdf`（SHA-256 前 12 位 `435b604630b2`，运动部件质量 1.301 kg + base_link 0.232 kg）。`kitchen_arm.SLDASM.urdf` 在 link5 多一个 0.1 kg 的 `tool_link` |
| 角度 | rad，URDF 关节系。`motor_init.py` 在 URDF 零位上电归零 |
| 力矩 | N·m。`tau_joint` 为关节输出侧保持力矩 `dV/dq`，正值沿关节正方向 |
| 外部传动 | 位置：`q_act = direction × q_joint / gear_ratio`；由虚功得 `tau_act = direction × gear_ratio × tau_joint`。J4：`tau_act = −1.5 × tau_joint` |
| 待核实 | MD20 回报的 `effort` 是否已经换算到执行器输出轴（取决于驱动内配置的减速比和力矩常数），见第 6 节 |

## 3. 在实验机上同步并做离线验证

实验机当前在 `main @ a11ee42`，与远端一致。`data/recordings/` 不受 git 管理，切换分支不会动它。先看有没有未提交改动；如果有，先记下来或提交到原分支，不要用 `reset`。

```bash
cd ~/kitchen_arm_ws
git status -sb
git fetch origin
git switch main
git pull --ff-only
git rev-parse HEAD            # 预期 632f5188f45251975741527275320ca295b33e4d 或更新
source /opt/ros/humble/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

在工作区根目录运行测试：

```bash
python3 -m unittest discover -s src/remibot_console/test -p test_gravity_model.py -v
PYTHONPATH=src/remibot_console python3 -m unittest discover -s src/remibot_console/test -p test_recording_table.py -v
python3 -m unittest discover -s src/remibot_console/test -p test_arm_joint_mapper_filtered.py -v
python3 -m unittest discover -s src/remibot_console/test -p test_arm_feedback_bridge.py -v
```

| 预期 | 失败时 |
| --- | --- |
| 新测试 27 项 OK，其中包括：单连杆（1 kg、0.1 m，轴 −y 使正角抬升质心）水平零位 +0.981、竖直 0、翻转 −0.981 N·m（容差 0.001）；五轴 20 个随机姿态加 4 个命名姿态上，与势能中心差分（步长 1e-4 和 1e-5）一致到 1e-6 N·m；J1 竖直轴的重力矩为 0；乱序输入按名字对应；缺轴、NaN/inf、重复名都会明确报错 | 先查 `git rev-parse HEAD` 和 URDF 哈希，再查是不是用了别的 Python（`which python3`） |
| 原有回归照常通过；反馈桥测试需要先 source ROS | 原有测试失败而新测试通过：说明是环境或分支基线的问题，与本改动无关，记下报错再继续 |

计算命名姿态的模型力矩，作为对照基准：

```bash
python3 scripts/gravity_model.py --poses src/remibot_bringup/config/poses.yaml
```

预期（节选，关节侧 / 执行器侧，N·m）：`home` J2 +1.2001、J3 +0.7503、J4 +0.0716 / −0.1073；`prep` J2 +0.6127、J3 +0.7456、J4 +0.0716 / −0.1073；`over_pot` J2 −1.4981、J3 +0.6958。J1 和 J5 在底座竖直时为 0。数值不一致时，先查 URDF 路径和哈希（输出首行）。

## 4. 回放已有片段

同时 source 电机工作区，以便解码 `candle_ros2/msg/MotionCmd`。如果解码不了，参考列会留空，但力矩对比照常进行。

```bash
source ~/motor_test_ws/install/setup.bash   # 按实验机实际的 candle_ros2 工作区调整
read -r -p "Segment directory: " segment
/usr/bin/python3 scripts/gravity_replay.py "$segment"
/usr/bin/python3 scripts/gravity_replay.py "$segment" --output /tmp/gravity_rerun
sha256sum "$segment"/gravity/*.csv /tmp/gravity_rerun/*.csv
```

输出写到 `<片段>/gravity/`：`gravity_replay.csv`（逐帧：位置、速度、参考、模型力矩、实测力矩、残差、有效标志与原因）、`gravity_holds.csv`（每个静止保持窗口的均值与标准差）和 `gravity_replay_meta.yaml`（片段 ID、片段提交号、URDF 与 motor_config 哈希、阈值、各类无效帧计数）。两次运行的两组 CSV 哈希必须一致。

**参考读数：片段 `2026-08-09T20-21-56_joy_f826956e`（录制时提交 `e6d01e0`）**

- 默认阈值：`samples=7677 valid=7576 holds=0 duplicate_frames=0 all_zero_frames=101`。全零帧出现在片段末尾，因为驱动已停止上报。没有保持窗口，是因为手柄遥操作期间参考值一直在变。
- 在 24–66 s 的准静态段（所有关节 |v| < 0.05 rad/s），姿态约为 `(0, 0.25, 0.79, 1.04, 0)`：

| 关节 | 模型 N·m | 实测 N·m（2 s 分段均值的范围） | 初读 |
| --- | --- | --- | --- |
| J2 | +1.04 ~ +1.08 | +1.6 ~ +2.9 | 符号一致，实测约为模型的 1.5–2.8 倍 |
| J3 | +0.61 | +0.3 ~ +1.5 | 符号一致，在摩擦带内漂移 |
| J4 | −0.035 | −0.14 ~ +0.21 | 模型值小于摩擦带，无法判断 |

这些是遥操作间隙的数据，不是受控试验，只能作为假设，不能当结论。

| 看到的现象 | 判断与下一步 |
| --- | --- |
| `valid_samples` 为 0，或 `missing=`/`stale=` 大量出现 | 片段里 `/md/joint_states` 缺轴或中断。核对 `message_counts` 和 `unknown_motor_ids`；名字格式应为 `Joint 11` 或 `11` |
| `all_zero_frames` > 0 | 驱动停用或没有上报，这些帧已经标为无效。不要用 `--source parquet` 绕过：反馈桥会把全零帧当成 0 rad 继续发布，看起来就像一次"保持" |
| `home` 附近实测约为 0，模型约 1.2 N·m | 零位时机械臂搁在支撑上，不是由电机托住的，这类窗口排除 |
| 某轴实测与模型符号相反 | 用 `scripts/passive_direction_check.py` 核对该轴 `direction` 与 URDF 轴向，不要直接改模型符号 |
| 实测/模型在不同姿态下比值稳定但不为 1（J2 的初读如此） | 三种来源：URDF 缺质量（电机、线缆、紧固件）、`effort` 不是输出轴力矩、外部传动有附加负载。用第 6 节砝码试验区分 |
| 同一姿态下实测漂移大（J3 的初读如此） | Position PID 积分项会停在摩擦带内任意一点，改用第 5 节的双向逼近 |
| `--source parquet` 时 `tau_meas` 全空 | 正常：反馈桥不转发 effort。用默认的 `md` 源 |

## 5. 实机 · 基线模式姿态扫描（需操作员批准）

### 5.0 一键测试（推荐）
{: #one-command}

`scripts/gravity_hold_test.sh` 会自动完成下面的双向测量。它自己启动 `md_node`，所以**先关掉控制台**（`bash scripts/stop_kitchen_arm.sh`）。

```bash
cd ~/kitchen_arm_ws
git fetch origin && git switch feat/gravity-compensation && git pull --ff-only
bash scripts/gravity_hold_test.sh --dry-run   # 只打印路线和模型力矩，不动硬件
bash scripts/gravity_hold_test.sh             # 正式运行，约 3 分钟
```

1. 上电前把机械臂放在 home 标记上，工作区清空，一只手放在电源 OUTPUT 键旁。
2. 脚本先确认机械臂静止 2 秒，然后等你按回车；随后在 home 处把所有电机置零、目标设为 0 并使能（与 `motor_init.py` 相同）。
3. 以不超过 0.2 rad/s 的速度沿 `scripts/gravity_hold_poses.yaml` 里的路线运动：home → prep → J1 转到 1.867 → 分三步伸到 `over_pot`。每个保持姿态各从上方和下方接近一次（J2–J4 偏移 0.08 rad），停稳 2 秒后记录 3 秒。
4. 沿原路回到 home，按回车后失能。

出现反馈丢失、跟踪误差超过 0.3 rad 持续 1 秒、或力矩超过 10 N·m 卡住时，脚本会把机械臂保持在原地。这时按回车会慢慢回到 home；按 Ctrl-C 则立即失能（先托住机械臂）。

**怎么看结果**（`~/joint_tests/<时间>_gravity_hold.txt`）：每个姿态、每个关节列出模型力矩、从上方和从下方测得的力矩，两者的**平均值**（重力估计）和**半差**（静摩擦估计，表中为 band）。每个关节的 **scale** 是在所有姿态上拟合出的"实测 / 模型"比例。

| 结果 | 含义 | 下一步 |
| --- | --- | --- |
| J2、J3 的 scale 在 0.8–1.2 | 模型的质量和重心是对的 | 继续做摩擦辨识 |
| scale 明显不是 1，但各姿态一致 | 质量或力矩尺度差一个固定倍数 | 用第 6 节的已知砝码判断是哪一个 |
| 出现 `SIGN` | 关节方向或力矩符号约定不一致 | 先检查 `motor_config.yaml` 里的 `direction` |
| scale 随姿态变化 | 重心位置不对，或摩擦占主导 | 对比 band 和平均值；按第 7 节修正模型 |
| J4、J5 显示 "scale not judged" | 这条路线上它们的重力负载都低于 0.3 N·m | 正常 |

下面的手动步骤做的是同一件事，作为备用方案保留。

### 5.1 第一次结果（2026-12-02）
{: #first-result}

完整的说明，包括原理、图和摩擦辨识计划，见[重力与摩擦实验报告](../gravity-report_CN/)。

实验机上的运行 `2026-12-02T16-16-57`，四个姿态全部完成，没有中止。下表为两个接近方向的平均值（N·m）：

| 姿态 | J2 模型 | J2 实测 | J3 模型 | J3 实测 | J2 band | J3 band |
| --- | --- | --- | --- | --- | --- | --- |
| prep_turned | +0.61 | +1.11 | +0.75 | +0.91 | 1.35 | 0.41 |
| reach_33 | −0.06 | +0.13 | +0.75 | +0.94 | 0.58 | 0.52 |
| reach_67 | −0.79 | −0.95 | +0.73 | +0.99 | 0.60 | 0.46 |
| over_pot | −1.50 | −1.94 | +0.70 | +0.96 | 0.80 | 0.44 |

结论：

1. **模型的形状是对的。** J2 的平均值跟着模型一起过零变号；直线拟合得到 实测 ≈ 1.45 × 模型 + 0.22 N·m，残差小于 0.03 N·m。J3 在各姿态都约为模型的 1.3 倍。
2. **之前"J2 在 prep 的保持力矩是模型的 3.6 倍"来自静摩擦**，不是模型错误：从下方接近 prep 得到 +2.46 N·m（之前单方向测得 2.1–2.4），从上方接近只有 −0.24 N·m。
3. **摩擦和重力一样大**：J2 的 band 约 0.6–1.35 N·m，J3 约 0.45 N·m。做阻抗控制之前必须先辨识摩擦。
4. **比例偏大很可能是模型少了质量。** 在 `link3` 上（沿其 x 轴 0.04 m 处）加一个约 0.4 kg 的质点，J2–J4 的均方根误差从 0.24 降到 0.07 N·m。这是待验证的假设：先称一下小臂组件，或用第 6 节的已知砝码测试确认，暂不直接改模型。
5. **J1 在 1.867 处一直保持 +0.65 N·m**，但它不承受重力。可能是位置环保留了 J1 转动时的静摩擦，也可能是线缆在拉 J1。从另一侧转到 1.867 就能区分：只有摩擦会让符号反过来。

### 5.2 摩擦扫描（一键）
{: #friction-sweep}

`scripts/friction_sweep_test.sh` 用匀速扫描测摩擦，原理见[报告第 7 节](../gravity-report_CN/#friction-plan)。准备和 5.0 一样：关掉控制台，机械臂放在 home 标记上，手放在电源旁。

```bash
cd ~/kitchen_arm_ws
git pull --ff-only                                       # 在 feat/gravity-compensation 上
bash scripts/friction_sweep_test.sh --dry-run            # 只打印范围、速度和时长，不动硬件
bash scripts/friction_sweep_test.sh --joints joint2      # 第一次：只测一个关节，约 1.5 分钟
bash scripts/friction_sweep_test.sh                      # 全部关节，约 5 分钟
```

1. 启动和保持测试相同：注册驱动、确认静止、按回车、在 home 置零并使能。
2. 机械臂走 home → prep → 在 prep 把 J1 转到 1.867（即 `base_pose`）。然后按 `order` 依次测每个关节：先到范围下端，每个速度（0.05 → 0.3 rad/s）上下各扫一趟，两端各停 1 秒，其余关节保持不动。范围和速度在 `scripts/friction_sweep.yaml` 里。
3. 沿原路回到 home，按回车失能。中止时的处理和 5.0 相同。

**改了范围先在 MoveIt 里预演。** 机械臂不驱动（`bash scripts/stop_kitchen_arm.sh`），启动 `ros2 launch kitchen_arm_moveit_config demo.launch.py`，可选再运行 `python3 scripts/kitchen_scene.py`，然后 `bash scripts/sweep_preview.sh --joints joint3,joint4`。它让 MoveIt 对路径上每 0.01 rad 做一次碰撞检查，并在 RViz 里以 4 倍速播放；md_node、映射器或轨迹桥在运行时会拒绝执行。没有 ROS 时，`python3 scripts/sweep_collision_check.py` 用同样的网格和 SRDF 给出每对连杆的最小距离。按 12 月 2 日的范围，最近的是 link2–link4，34 mm（J3 = 0.20）；线缆和夹爪不在 URDF 里，仍需目视确认。

**怎么看报告**（`~/joint_tests/<时间>_friction_sweep.txt`），每个关节：

| 行 | 含义 |
| --- | --- |
| 各速度的 `f mean` | 所有角度区间上的 (上行 − 下行)/2，不依赖模型 |
| `f up`、`f down` | 两个方向分别减去 URDF 重力；准确度取决于模型（J2/J3 约为模型的 1.3 倍） |
| `fit … F_c, F_v, R²` | 库仑和黏滞系数；R² 接近 1 说明线性模型合适 |
| `gravity over the sweep` | 实测 (上行 + 下行)/2 与模型之比，可以再次检验缺失质量 |
| `reversal travel` | 反向后摩擦摆过 75% 所需的电机转角；刚性好的关节约 0.01 rad，J1 因为皮带会更大 |

J1 皮带已于 12 月 2 日重新张紧。每个关节剩下的反向行程主要是执行器减速器的间隙加柔性；每次反向后不参与拟合的 0.1 rad（`skip_travel`）远大于它。

### 5.3 手动保持测试（备用）

这一步不改任何控制代码和参数：`motor_init.py` 仍是 `POSITION_PID`，映射器仍把 `target_torque` 填 0。由现场操作员核实实体急停、装配状态（URDF、末端与载荷、底座朝向、轴数），并确定可达且无碰撞的姿态与幅度。

**建议的姿态（由现场确认后再用）。** J1 = J4 = J5 = 0，J3 = 0.785。J2 取以下值，模型力矩会在 0.6 与 1.2 之间过零，可以同时检验尺度和符号：

| J2 rad | 模型 J2 | 模型 J3 | 模型 J4（关节 / 执行器） |
| --- | --- | --- | --- |
| 0.30 | +0.911 | +0.705 | +0.047 / −0.071 |
| 0.60 | +0.383 | +0.754 | +0.064 / −0.096 |
| 0.90 | −0.178 | +0.735 | +0.075 / −0.113 |
| 1.20 | −0.724 | +0.651 | +0.080 / −0.119 |

另加 8 月对照姿态 `(0, 0.244, 0.785, 1.047, 0)`（主线 `poses.yaml` 中的旧 `safe_lifting`，模型值 J2 +1.081、J3 +0.610、J4 −0.036 / +0.054），可以和 8 月数据对照。可用 `gravity_model.py --q ...` 为现场改过的姿态重新算模型值。

**每个姿态的做法：**

1. 用现场批准的方式（GUI 路点或轨迹桥）先下发 `目标 − 0.1 rad`，到位后开片段：`ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'`（也可以在控制台点 History → Start segment）。
2. 下发目标，静止保持 ≥ 5 s（从下方逼近）。
3. 下发 `目标 + 0.1 rad`，再回到目标并保持 ≥ 5 s（从上方逼近）。
4. 关片段：`ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'`，在片段 `metadata.yaml` 的 `notes` 里写姿态名，或记到实验日志里（控制台：History → 选中片段 → Notes → Save notes）。保持期间可以看 Feedback and Torque 面板，确认"Still hold: yes"且横幅为 `Feedback OK`。
5. 回放：`/usr/bin/python3 scripts/gravity_replay.py "$segment"`，预期 `holds=2`。

**读数与判据（初版，第一轮数据后修订）：**

- 重力矩估计取两个方向保持均值的平均；静摩擦估计取两者之差的一半。
- 对 |模型| > 0.1 N·m 的轴：估计值与模型同号；J2 的过零点在 0.6 到 1.2 rad 之间。
- 对同一轴，各姿态下"估计/模型"的比值是否稳定，把这个比值和摩擦估计一起填进日志。
- 方向异常、振荡或啸叫时，由现场人员终止试次并恢复基线。

## 6. 实机 · 已知砝码标定 effort 尺度（需批准）

目的：在不依赖 URDF 质量的情况下，确认 `effort` 是不是关节输出侧力矩。在一个水平力臂明确的姿态（例如上表 J2 = 0.6）静止保持并记录；然后在 link3 上一个量过位置的点挂已知质量 m，按第 5 节的双向方法再记录一次。

```bash
# 以 0.5 kg、link3 系 (0.1, 0, 0) m 为例；按实际挂点和质量填写
python3 scripts/gravity_model.py --q joint1=0,joint2=0.6,joint3=0.785,joint4=0,joint5=0 --payload link3:0.5:0.1,0,0
```

在这个例子里，模型预测加载后的值为 J2 +0.501、J3 +1.236 N·m（不加载时为 +0.383 / +0.754），也就是 Δ = +0.117 / +0.482 N·m。

| Δ实测 / Δ模型 | 结论 | 下一步 |
| --- | --- | --- |
| 约 1 | `effort` 是输出轴力矩，第 5 节的偏差来自 URDF 缺质量 | 第 7 节修正质量参数 |
| 与某个减速比或常数成比例 | `effort` 不在输出侧，或者驱动里的力矩常数/减速比配置不对 | 用 MAB 工具读出该 MD20 的执行器配置并记录，不要在 ROS 侧硬乘系数 |
| 差异大且不稳定 | 摩擦或线缆拉力占主导 | 增大砝码、延长保持时间，或者换一个姿态 |

## 7. 修正模型

对 SolidWorks 导出的 URDF 不做隐式修改。先用 `--payload link:mass:x,y,z` 表示缺失的集中质量（例如安装在 link2 上的 J3 电机），并在日志里写明参数来源（称重、CAD 或拟合）。多姿态最小二乘辨识工具**尚未实现**，等第 5、6 节的数据到齐后再加。

## 8. 驱动前馈的前置条件（未授权，不在本分支）

只有在第 5、6 节的结论稳定、并且当天明确授权时才考虑。需要先由操作员和负责人确认：

- 切换到 Impedance 模式后，`kp`/`kd` 要重新整定（`candle_ros2/msg/ImpedanceCmd`，包括 `max_output`），Position PID 的增益不能直接沿用。
- 前馈单位与限幅、通信中断或节点退出时驱动怎么动作。MAB 运动模式页没有写看门狗；实验机上 CANdle-SDK 和 candle_ros2 的版本要单独核对（它的反馈名字是 `Joint 11` 格式）。
- 默认关闭，并保留现有的 Position PID 启动方式作为基线。开启与关闭的对照沿用相同的 PID、负载与保持时长，在同一分析窗口里比较静态偏差、RMS、峰值、振动或饱和。实测之前不写改善百分比。

## 9. 恢复与回退

重力模型和回放没有修改控制节点、电机配置或启动参数。带升降台的课程版本打了标签 `v0.3-5dof-lift`。回放输出都在各片段的 `gravity/` 子目录里，属于本地数据，可以随时删除后重新生成。

## 10. 证据与记录

每次试验保留：片段目录（`segment.mcap`、`metadata.yaml`）、`gravity/` 三个输出文件、被测提交号、URDF 与 payload 参数，以及现场的装配与急停记录。工作日志只写日期、提交号、片段 ID、结论一句话，并链接到本页的相应小节。

代码：[`gravity_model.py`](https://github.com/peiyuwang1018/remibot/blob/632f5188f45251975741527275320ca295b33e4d/scripts/gravity_model.py) · [`gravity_replay.py`](https://github.com/peiyuwang1018/remibot/blob/632f5188f45251975741527275320ca295b33e4d/scripts/gravity_replay.py) · [测试](https://github.com/peiyuwang1018/remibot/blob/632f5188f45251975741527275320ca295b33e4d/src/remibot_console/test/test_gravity_model.py) · 相关页：[关节跟踪排错](../record-a-run_CN/#diagnose-tracking) · [记录一次实验](../record-a-run_CN/)
