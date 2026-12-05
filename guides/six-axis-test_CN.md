---
layout: handbook
lang: zh-CN
translation_key: six-axis-test
title: 六轴记录器测试
section: Practice
subgroup: methods
nav_order: 16
permalink: /guides/six-axis-test_CN/
legacy: tracking-recordings-on-the-development-branch
summary: 在实验室电脑上发送合成 ROS 消息，检查能否还原一个已知的跟踪误差。
---

[跟踪记录改动](https://github.com/peiyuwang1018/remibot/commit/9231eb90d6a22f7e29b56e5553780359792787f4)把已下发的关节目标写进 MCAP，并在每行实测数据中保存片段内最近一次收到的目标，如 `joint1_ref`。参考值留空表示当前片段还没有收到对应关节的目标。该话题位于 CAN 映射上游；实际编码器响应和物理任务结果需要分别检查。

使用开始、结束服务和[片段分析命令](../record-a-run_CN/#analyze-the-segment)。第一个目标前开启片段，待响应稳定后关闭。分析器支持新旧五轴表格和六轴表格。

## 准备两个终端

在 Ubuntu 电脑上打开两个 Bash 终端，切到已构建的测试分支。**两边都**加载 Humble 和工作空间，选择同一个空闲的本地 ROS 域。本测试只需记录器。

```bash
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
```

## 终端 A · 启动记录器

单独运行记录器，把它的输入重映射到测试专用话题。

```bash
ros2 run remibot_console data_recorder --ros-args -p arm_dof:=6 \
  -p output_dir:="$PWD/data/recordings" \
  -r /arm/joint_targets:=/handbook_test/targets \
  -r /joint_states:=/handbook_test/measured
```

## 终端 B · 发布测试样本

向上述话题分别发送一个带关节名的目标和实测样本。确认开始和结束服务都返回成功。

```bash
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
ros2 topic pub --once /handbook_test/targets sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.20]}"
ros2 topic pub --once /handbook_test/measured sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.15]}"
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
```

## 预期结果

分析新片段。第六轴的目标应为 0.20 rad，实测值为 0.15 rad，这一个样本的均方根误差应为 0.05 rad，其他关节没有读数。五轴实机使用默认的 `arm_dof:=5`。实际六轴系统还需要腕部模型和经过核对的驱动映射。
