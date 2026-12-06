---
layout: handbook
lang: en
translation_key: learning-path
title: Learning path
nav_title: "Learning path"
section: Start here
nav_order: 0
permalink: /guides/learning-path/
summary: Three levels from first contact to experiments. For each, what you should know first, which chapters to read in which order, and how you know you are ready for the next.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>This page</strong>Where to start, depending on what you want to do with Remibot, and how the handbook marks environments, risks and joints.</li>
<li class="cm-next"><strong>First step</strong><a href="../quick-start/">Quick start</a>: the whole console on a laptop, no arm needed</li>
</ul>

Remibot is a five-axis arm driven by MAB actuators, run through ROS 2 Humble, MoveIt and a Qt console. Most of what you need can be learnt without the arm: the **mock profile** runs the real state machine and console on MoveIt's fake hardware. The arm itself comes last, once you know what every button does.

The path has three levels. Each one ends with a checkpoint you can do on your own; when you pass it, move on.

## Level 1: operator
{: #operator}

**You will be able to** start the system, run a session from Initialize to Shut Down, teach and replay a motion, and recover from an emergency stop.

**Know first**

| Topic | Enough to | Where to learn it |
| --- | --- | --- |
| Linux terminal | Move between folders, run a script, read an error message, copy a command | [Ubuntu: the command line for beginners](https://ubuntu.com/tutorials/command-line-for-beginners) |
| tmux | Switch between the panes the start script opens | [tmux: getting started](https://github.com/tmux/tmux/wiki/Getting-Started) |
| What ROS 2 is | Know that nodes exchange messages on topics, and that `source …/setup.bash` makes a workspace visible | The first three pages of the [ROS 2 Humble tutorials](https://docs.ros.org/en/humble/Tutorials.html) |

**Read in this order**

1. [Quick start](../quick-start/) <span class="env mock">mock</span>
2. [Safety and lab rules](../safety/)
3. [The operator console](../operator-console/) <span class="env mock">mock</span>
4. [Launch profiles](../launch-profiles/)
5. [Drag teaching](../drag-teaching/) <span class="env hw">hardware</span>
6. [Troubleshooting](../troubleshooting/) and the [glossary](../glossary/), when something is unclear

**Checkpoint.** In mock, alone: Initialize, teach and record a motion in RViz, replay it from PREP_POSE, trigger an emergency stop during the replay, reset, shut down. Then explain to someone else why J1 may only turn at prep, and what the two ESTOP reset buttons do differently. After that, your first session on the arm is with someone who has run it before.

## Level 2: developer
{: #developer}

**You will be able to** read and change the nodes, add a pose or a state, and test a change before it reaches the arm.

**Know first**

| Topic | Enough to | Where to learn it |
| --- | --- | --- |
| Python | Read classes, dataclasses and tests; run `pytest` | Any Python course; then the tests in `src/remibot_console/test/` |
| Git | Branch, commit, pull, resolve a small conflict | [Git workflow](../git-workflow/) in this handbook |
| ROS 2 | Nodes, topics, services, actions, parameters, launch files, `colcon build` | [ROS 2 Humble tutorials](https://docs.ros.org/en/humble/Tutorials.html): *Beginner: CLI tools* and *Beginner: Client libraries* |
| URDF and TF | Read a link–joint tree and the transforms between frames | ROS 2 tutorials, *Intermediate: URDF* and *Intermediate: tf2* |
| MoveIt | Plan and execute in RViz, read a `moveit_config` package | [MoveIt Humble: getting started](https://moveit.picknik.ai/humble/doc/tutorials/getting_started/getting_started.html) |

**Read in this order**

1. [Control architecture](../control-architecture/): which node owns what
2. [System diagrams](../system-atlas/) and [hardware and document index](../hardware-resources/)
3. [Actuator control modes](../mab-control-modes/): what the drives do with a command
4. [Motion planning in MoveIt](../motion-planning/)
5. [Record and check a run](../record-a-run/): data you can analyse later
6. [Git workflow](../git-workflow/): Mac to lab PC and back

**Checkpoint.** Make a small change on a branch (for example a new named pose), run the offline tests (`python3 -m pytest src/remibot_console/test` with ROS sourced), try it in mock, and write down the commit you tested. If you can explain what happens between a click on **Replay** and the first `/md/motion_command`, you have the system in your head.

## Level 3: researcher
{: #researcher}

**You will be able to** design a measurement on the arm, model what you measure, and change how the arm is controlled.

**Know first**

| Topic | Enough to | Where to learn it |
| --- | --- | --- |
| Linear algebra | Matrices, rotations, least squares | Any first-year course |
| Rigid-body kinematics | Frames, rotation matrices, forward kinematics, the Jacobian | Lynch and Park, [*Modern Robotics*](https://hades.mech.northwestern.edu/index.php/Modern_Robotics), chapters 2–6 (free preprint and videos) |
| Dynamics and control | Gravity torque, friction, PID, the spring–damper law | *Modern Robotics*, chapters 8 and 11 |
| Measurement | Sample rates, noise, why repeated trials matter | The experiment reports in this handbook |

**Read in this order**

1. [Inverse kinematics](../inverse-kinematics/)
2. [Gravity and friction compensation](../gravity-friction/)
3. [Impedance control on MAB drives](../impedance-control/)
4. [Gravity compensation method](../gravity-compensation/) and [gravity report](../gravity-report/)
5. [Teach report](../teach-report/) and [tracking diagnostics](../record-a-run/#diagnose-tracking)
6. [Experiment roadmap](../experiment-roadmap/)

**Checkpoint.** Pick one measurement from a report, repeat it on the arm with the same procedure, and compare your numbers with the published ones. A result that differs, explained, is worth more than one that matches by luck.

## Reading this handbook
{: #conventions}

The same marks mean the same thing on every page.

**Where something runs.** A badge in the text, or a label above a command block:

<p class="run hw"><span>Lab PC · hardware</span> the real arm moves</p>

```bash
./start_kitchen_arm.sh hardware
```

| Mark | Meaning |
| --- | --- |
| <span class="env hw">hardware</span> | The real arm and drives. Read [Safety and lab rules](../safety/) first |
| <span class="env mock">mock</span> | The console and state manager on MoveIt's fake hardware; nothing physical moves |
| <span class="env sim">simulation</span> | A physics simulation |
| <span class="env mac">no robot</span> | Documentation, analysis or tests; any computer |

**How much it matters.**

> Something that can hurt a person or damage the arm.
{: .danger}

> Something that can cost a result or an afternoon.
{: .caution}

> A shortcut.
{: .tip}

> How the general idea is realised on this arm, with the file to read.
{: .remibot}

**Joints.** <span class="jt j1">J1</span> base yaw, <span class="jt j2">J2</span> shoulder, <span class="jt j3">J3</span> elbow, <span class="jt j4">J4</span> wrist pitch, <span class="jt j5">J5</span> wrist roll. The colours are those of the console's plots and the trajectory editor.

**Chapter cards** at the top of a page: what to know first, what the page covers, where the code is, and where to go next. **Source labels** above code excerpts name the file and link to the exact commit the excerpt was taken from.
