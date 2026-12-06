---
layout: handbook
lang: zh-CN
translation_key: record-a-run
title: 记录与检查一次实验
nav_title: 记录与检查一次实验
section: Practice
subgroup: methods
nav_order: 14
permalink: /guides/record-a-run_CN/
legacy: record-a-run
summary: 录一个数据片段、看懂它的文件、用已知输入验证记录器，并把跟踪误差追到源头。
---

这一页走完从一次运行到可信数据的整条路：录片段（1），看懂片段里有什么（2），用已知输入证明记录器没问题（3），目标和实测对不上时找出问题在哪一环（4）。

## 1. 录一个片段
{: #record}

`sim` 和 `hardware` 模式会自动启动记录器。在相同 ROS 域中加载环境，**开始动作前**手动开启片段，观察到结果后再关闭。如果服务提示已有活动片段，先查看是谁触发了记录。轨迹状态和手柄活动也可能触发分段。

```bash
ros2 service list -t
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
```

执行练习或观察经批准的实机试次，然后关闭片段并列出最新的目录：

```bash
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
ls -dt ~/kitchen_arm_ws/data/recordings/*/
```

## 2. 看懂片段
{: #analyze-the-segment}

在工作空间根目录运行下面的命令，输入刚刚结束的片段目录：

```bash
read -r -p "Completed segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| 文件 | 内容与检查方法 |
| --- | --- |
| `segment.mcap` | 片段内收到的关节状态、手柄、动作状态、就绪标志和发现的 `/md/*` 消息。在元数据中查看实际录到的话题。 |
| `segment.parquet` | 每帧的关节位置、速度、力矩列，相对到达时间和就绪标志；有跟踪改动时还有 `joint1_ref` 等参考列。反馈桥提供位置和速度；缺失的力矩记为 NaN。 |
| `metadata.yaml` | 片段标识、触发源、时间范围、观测到的话题，以及可用时的 Git 提交号。 |
| `q_ref_vs_actual.png` | 离线分析生成。先核对图例和样本数，再解读跟踪误差。 |

分析器按**实测减目标**计算误差，输出 RMS、最大绝对误差和末 0.5 秒平均误差，支持新旧五轴表格和六轴表格。

## 3. 用已知输入验证记录器
{: #check-the-recorder}

[跟踪记录改动](https://github.com/peiyuwang1018/remibot/commit/9231eb90d6a22f7e29b56e5553780359792787f4)把已下发的关节目标写进 MCAP，并在每行实测数据中保存片段内最近一次收到的目标。参考值留空表示当前片段还没有收到对应关节的目标。该话题位于 CAN 映射上游，编码器响应和物理任务结果需要另外检查。

解读实机数据之前，先用两条合成消息验证记录器本身。这一步不需要驱动，也不需要机械臂。

**准备两个终端。** **两边都**加载 Humble 和工作空间，选择同一个空闲的本地 ROS 域：

```bash
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
```

**终端 A · 只启动记录器**，输入重映射到测试专用话题：

```bash
ros2 run remibot_console data_recorder --ros-args -p arm_dof:=6 \
  -p output_dir:="$PWD/data/recordings" \
  -r /arm/joint_targets:=/handbook_test/targets \
  -r /joint_states:=/handbook_test/measured
```

**终端 B · 发一个目标和一个实测样本。** 确认开始和结束服务都返回成功。

```bash
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
ros2 topic pub --once /handbook_test/targets sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.20]}"
ros2 topic pub --once /handbook_test/measured sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.15]}"
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
```

**预期结果。** 按第 2 节分析新片段：第六轴目标 0.20 rad，实测 0.15 rad，RMS 误差 0.05 rad，其他关节没有读数。片段中第一条目标之前到达的实测行，参考列为空。如果不对，先检查加载的工作空间、分支和话题名，再去解读任何实机数据。五轴实机使用默认的 `arm_dof:=5`。

## 4. 关节跟踪排错
{: #diagnose-tracking}

适用于两个常见现象：保持姿态时有下垂，或录完后图里只有实测曲线。

### 确认目标和反馈分别从哪里来

在实验室 PC 上打开与当前会话处于同一 ROS 域的终端。下面的命令只观察已经运行的系统。

```bash
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
git status -sb
git rev-parse HEAD
ros2 topic info /arm/joint_targets --verbose
ros2 topic info /joint_states --verbose
ros2 service list -t | grep /remibot/recording
```

核对发布者的节点名。自定义轨迹桥发布的 `/arm/joint_targets` 位于 CAN 映射上游。五轴实机模式下，反馈桥把编码器数据发布到 `/joint_states`。若还有仿真或关节状态 GUI 发布同一话题，先记下来：单看发布者数量无法判断某个样本从哪来。

### 对照目标和实测

现场批准的实机试次要记下机械版本、末端工具与载荷、底座朝向、PID 配置和提交号。先开片段，再下发首个目标；最后一段保持结束后再关片段。比较两组设置时复用姿态、载荷与保持时间，每次只改一个因素。

| 看到的现象 | 下一步检查 |
| --- | --- |
| 只有实测曲线 | 片段时间、目标话题的发布者、关节名和参考列的有效样本数。 |
| 目标仍在下发，实测中断 | CANdle 回读和反馈桥的缺轴、陈旧告警，保留最后一个有效样本的时间。 |
| 运动方向相反或幅度成比例异常 | 关节正方向、外部传动比和实际位移。五轴基线的 J4 有独立的符号与传动比。 |
| 保持时仍有偏差 | 参考值恒定、速度已稳定，然后对照不同姿态与载荷。摩擦、带张紧和标定都会影响结果。 |
| 力矩列为空 | 反馈源是否真的提供 effort。缺测值不能作为力矩证据。 |

只有末 0.5 秒确实处在静止保持时，才能把它的平均误差解释为静态偏差。

### 单独采集一段原始数据

需要独立于片段记录器的目标–实测数据时，在运行中的实机系统上用 `ros2 bag` 直接录这两个话题。自定义轨迹桥位于 CANdle 通路，仿真里的假控制器可能使用其他话题。

```bash
ros2 bag record -o "tracking_$(date +%Y%m%d_%H%M%S)" /arm/joint_targets /joint_states
```

稳定之后按 Ctrl-C 停止。

## 5. 记下来

片段、元数据、图表和被测提交号放在一起保存。同一诊断可以复现时，补进本页或单写一页，列明现象、适用版本、命令、预期输出、失败分支与恢复办法；工作日志写日期、提交号、片段编号，并链接到对应流程。没验证过的步骤要写明。

[记录器](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/data_recorder.py) · [分析脚本](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/analyze_run.py) · [ROS 2 MCAP 的依赖与安装说明](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/README.md)
