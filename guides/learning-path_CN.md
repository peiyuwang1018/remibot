---
layout: handbook
lang: zh-CN
translation_key: learning-path
title: 学习路线
nav_title: "学习路线"
section: Start here
nav_order: 0
permalink: /guides/learning-path_CN/
summary: 从第一次接触到做实验的三个等级。每一级先要会什么、按什么顺序读哪些章节，以及怎样判断可以进入下一级。
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本页</strong>根据你想用 Remibot 做什么，决定从哪里开始；以及手册怎样标注运行环境、风险等级和关节。</li>
<li class="cm-next"><strong>第一步</strong><a href="../quick-start_CN/">快速开始</a>：在笔记本上跑起整个控制台，不需要机械臂</li>
</ul>

Remibot 是一台由 MAB 执行器驱动的五轴机械臂，软件基于 ROS 2 Humble、MoveIt 和一个 Qt 上位机。大部分内容不需要机械臂就能学：**mock 配置**让真实的状态机和上位机运行在 MoveIt 的虚拟硬件上。等你清楚每个按钮做什么之后，再上实机。

路线分三级。每一级最后都有一个可以独立完成的检查点；通过了，就进入下一级。

## 第 1 级：操作员
{: #operator}

**学完能够**启动系统，完成一次从 Initialize 到 Shut Down 的操作，示教并回放一段动作，并在急停后恢复。

**先要会**

| 内容 | 达到什么程度 | 去哪里学 |
| --- | --- | --- |
| Linux 终端 | 在文件夹之间切换、运行脚本、看懂报错、复制命令 | [Ubuntu：命令行入门](https://ubuntu.com/tutorials/command-line-for-beginners) |
| tmux | 在启动脚本打开的各个窗格之间切换 | [tmux 入门](https://github.com/tmux/tmux/wiki/Getting-Started) |
| ROS 2 是什么 | 知道节点之间通过话题传消息，`source …/setup.bash` 让一个工作空间可用 | [ROS 2 Humble 教程](https://docs.ros.org/en/humble/Tutorials.html)的前三页 |

**按这个顺序读**

1. [快速开始](../quick-start_CN/) <span class="env mock">mock</span>
2. [安全与实验室规则](../safety_CN/)
3. [上位机控制台](../operator-console_CN/) <span class="env mock">mock</span>
4. [启动模式](../launch-profiles_CN/)
5. [拖动示教](../drag-teaching_CN/) <span class="env hw">实机</span>
6. 遇到问题时查[排障](../troubleshooting_CN/)和[术语表](../glossary_CN/)

**检查点。**在 mock 中独立完成：Initialize，在 RViz 里示教并录制一段动作，从 PREP_POSE 回放，回放中触发急停，复位，关机。然后向别人讲清楚为什么 J1 只能在 prep 转动，以及两种急停复位按钮有什么区别。之后第一次上实机，请一位操作过的人在旁边。

## 第 2 级：开发者
{: #developer}

**学完能够**读懂并修改各个节点，添加一个姿态或状态，并在改动上实机之前完成测试。

**先要会**

| 内容 | 达到什么程度 | 去哪里学 |
| --- | --- | --- |
| Python | 读懂类、dataclass 和测试；会运行 `pytest` | 任何 Python 课程；然后看 `src/remibot_console/test/` 里的测试 |
| Git | 建分支、提交、拉取、解决小冲突 | 本手册的 [Git 工作流](../git-workflow_CN/) |
| ROS 2 | 节点、话题、服务、动作、参数、launch 文件、`colcon build` | [ROS 2 Humble 教程](https://docs.ros.org/en/humble/Tutorials.html)中的 *Beginner: CLI tools* 和 *Beginner: Client libraries* |
| URDF 与 TF | 读懂连杆–关节树和坐标系之间的变换 | ROS 2 教程中的 *Intermediate: URDF* 和 *Intermediate: tf2* |
| MoveIt | 在 RViz 中规划和执行，读懂一个 `moveit_config` 包 | [MoveIt Humble 入门](https://moveit.picknik.ai/humble/doc/tutorials/getting_started/getting_started.html) |

**按这个顺序读**

1. [控制架构](../control-architecture_CN/)：哪个节点负责什么
2. [系统图](../system-atlas_CN/)和[硬件与文档索引](../hardware-resources_CN/)
3. [执行器控制模式](../mab-control-modes_CN/)：驱动收到命令后做什么
4. [MoveIt 运动规划](../motion-planning_CN/)
5. [记录与检查一次实验](../record-a-run_CN/)：留下之后能分析的数据
6. [Git 工作流](../git-workflow_CN/)：从 Mac 到实验室电脑再回来

**检查点。**在一个分支上做一个小改动（比如新增一个命名姿态），运行离线测试（source ROS 后执行 `python3 -m pytest src/remibot_console/test`），在 mock 中试一遍，并记下你测试的 commit。如果你能讲清楚从点击 **Replay** 到发出第一条 `/md/motion_command` 之间发生了什么，整个系统就在你脑子里了。

## 第 3 级：研究者
{: #researcher}

**学完能够**在机械臂上设计测量，为测到的东西建模，并改变机械臂的控制方式。

**先要会**

| 内容 | 达到什么程度 | 去哪里学 |
| --- | --- | --- |
| 线性代数 | 矩阵、旋转、最小二乘 | 任何大一课程 |
| 刚体运动学 | 坐标系、旋转矩阵、正运动学、雅可比矩阵 | Lynch 与 Park 的 [*Modern Robotics*](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) 第 2–6 章（有免费预印版和视频） |
| 动力学与控制 | 重力力矩、摩擦、PID、弹簧–阻尼律 | *Modern Robotics* 第 8 章和第 11 章 |
| 测量 | 采样率、噪声、为什么要重复试验 | 本手册的实验报告 |

**按这个顺序读**

1. [逆运动学](../inverse-kinematics_CN/)
2. [重力与摩擦补偿](../gravity-friction_CN/)
3. [MAB 驱动上的阻抗控制](../impedance-control_CN/)
4. [重力补偿方法](../gravity-compensation_CN/)和[重力实验报告](../gravity-report_CN/)
5. [示教报告](../teach-report_CN/)和[跟踪诊断](../record-a-run_CN/#diagnose-tracking)
6. [实验路线图](../experiment-roadmap_CN/)

**检查点。**从某份报告里选一项测量，按同样的步骤在机械臂上重做一遍，把你的数字和报告里的对比。一个对不上但解释清楚了的结果，比碰巧对上的结果更有价值。

## 怎样读这本手册
{: #conventions}

同一个标记在每一页都表示同一件事。

**在哪里运行。**正文里用标签，命令块上方用一行说明：

<p class="run hw"><span>实验室电脑 · 实机</span> 真实的机械臂会动</p>

```bash
./start_kitchen_arm.sh hardware
```

| 标记 | 含义 |
| --- | --- |
| <span class="env hw">实机</span> | 真实的机械臂和驱动。先读[安全与实验室规则](../safety_CN/) |
| <span class="env mock">mock</span> | 上位机和状态管理器运行在 MoveIt 虚拟硬件上，没有任何实物在动 |
| <span class="env sim">仿真</span> | 物理仿真 |
| <span class="env mac">不需要机器人</span> | 文档、分析或测试；任何电脑都可以 |

**有多重要。**

> 可能伤到人或损坏机械臂的事。
{: .danger}

> 可能让你丢掉一个结果或一个下午的事。
{: .caution}

> 一条捷径。
{: .tip}

> 一般性的方法在这台机械臂上是怎样实现的，以及该读哪个文件。
{: .remibot}

**关节。**<span class="jt j1">J1</span> 底座偏航，<span class="jt j2">J2</span> 肩，<span class="jt j3">J3</span> 肘，<span class="jt j4">J4</span> 腕俯仰，<span class="jt j5">J5</span> 腕旋转。颜色与上位机曲线和轨迹编辑器中的一致。

页面顶部的**章节卡片**说明：先要知道什么、本页讲什么、代码在哪里、下一步去哪里。代码节选上方的**来源标签**写明文件名，并链接到节选所取自的那个 commit。
