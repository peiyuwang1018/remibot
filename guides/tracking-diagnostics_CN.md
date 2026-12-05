---
layout: handbook
lang: zh-CN
translation_key: tracking-diagnostics
title: 关节跟踪排错
section: Practice
subgroup: methods
nav_order: 15
permalink: /guides/tracking-diagnostics_CN/
summary: 从 ROS 话题追踪到录制片段，逐步定位参考值缺失、反馈异常和静态偏差。
---

## 1. 确认目标和反馈分别从哪里来

适用于两个常见现象：保持姿态时有下垂，或录完后图里只有实测曲线。跟踪分支按关节名记录最近一次下发的目标。在实验室 PC 上打开与当前会话处于同一 ROS 域的终端。下面的命令用于观察已经运行的系统。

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

核对发布者的节点名。自定义轨迹桥发布的 `/arm/joint_targets` 位于 CAN 映射上游。五轴实机模式下，反馈桥把编码器数据发布到 `/joint_states`。若还有仿真或关节状态 GUI 发布同一话题，先记录数据来源。单看发布者数量无法辨认实测样本。

## 2. 用已知输入验证记录器

运行[隔离的六轴记录器练习](../six-axis-test_CN/)。它使用独立 ROS 域和重映射话题。向 joint6 依次发送 0.20 rad 目标与 0.15 rad 实测值，预期 RMS 误差为 0.05 rad。新片段中第一条目标之前的实测行，参考列应为空。练习若失败，先检查加载的工作空间、分支及话题名。

## 3. 对照目标和实测

现场批准的实机试次应记下机械版本、末端工具与载荷、底座朝向、PID 配置和提交号。先开片段，再下发首个目标；最后一段保持结束后再关片段。比较两组设置时复用姿态、载荷与保持时间，每次只改变一个因素。[记录指南](../record-a-run_CN/)给出了开始和结束服务的命令。

```bash
read -r -p "Segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| 看到的现象 | 下一步检查 |
| --- | --- |
| 只有实测曲线 | 核对片段时间、目标话题的发布者、关节名和参考列的有效样本数。 |
| 目标仍在下发，实测中断 | 查看 CANdle 回读和反馈桥的缺轴、陈旧告警，保留最后一个有效样本的时间。 |
| 运动方向相反或幅度成比例异常 | 核对关节正方向、外部传动比和实际位移。五轴基线的 J4 有独立的符号与传动比。 |
| 保持时仍有偏差 | 核对参考值恒定、速度已稳定，然后对照不同姿态与载荷。摩擦、带张紧和标定都会影响结果。 |
| 力矩列为空 | 查看反馈源是否真的提供 effort。缺测值不能作为力矩证据。 |

分析器按**实测减目标**计算误差，输出 RMS、最大绝对误差和末 0.5 秒平均误差。先确认这 0.5 秒确实在静止保持，再把最后一个量解释为静态偏差。保留该片段、元数据、图表及被测提交号。

## 4. 将结果整理成可复用流程

同一故障的诊断可以复现时，更新本页或单写专题，列明现象、适用版本、命令、预期输出、失败分支与恢复办法。工作日志只需写日期、提交号、片段编号，并链接到对应流程。仍待实验的步骤要写明验证状态。
