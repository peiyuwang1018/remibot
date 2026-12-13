---
layout: handbook
lang: zh-CN
translation_key: experiment-roadmap
title: 实验路线图
section: Project
subgroup: current
nav_order: 20
permalink: /guides/experiment-roadmap_CN/
legacy: experiment-roadmap
summary: 从五轴基线出发，实机和仿真两条线并行，记录通往第一个学习策略和学期演示的每一步及其验收依据。
---

每个里程碑写明它要解决什么问题、验收时要拿出哪些证据，以及看板上对应的任务。点路线图上的节点可以跳到对应里程碑。

{% include roadmap.html %}

### 双相机感知路线图

| 阶段 | 状态 |
| --- | --- |
| 0 — 初步相机评估 | 已完成 |
| 1.0 — C++ 可组合感知 | 软件已完成 |
| 1.1 — 数据路径优化 | 软件已完成 |
| 1.2 — 可靠性与恢复 | 软件已完成 |
| 1.3 — 实机验收 | 待开展 |
| 2 — 光学与安装优化 | 已规划 |
| 3 — 仿真与真实相机模型一致性 | 已规划 |
| 4 — 机器人实机集成 | 已规划 |
| 5 — 手眼标定 | 已规划 |
| 6 — 视觉操作与具身 AI | 已规划 |

1.3 阶段在静态台架上验证双相机吞吐、原生 MJPEG 的解码兼容性及带宽、USB 重插恢复、长时间运行和实际曝光同步。镜头对焦调整、全视场标定、相机实物安装、相机到机器人外参与最终抓取精度列入后续工作。[双相机指南](../dual-camera-perception_CN/#checks)
