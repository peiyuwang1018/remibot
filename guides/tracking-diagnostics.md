---
layout: handbook
lang: en
translation_key: tracking-diagnostics
title: Diagnose joint tracking
section: Practice
subgroup: methods
nav_order: 15
permalink: /guides/tracking-diagnostics/
summary: Trace a missing or biased measurement from ROS topics to an experiment segment.
---

## 1. Identify the data path

Use this procedure when the arm appears to sag at a held pose, or a recording appears to contain only measured positions. The tracking branch records the latest dispatched target by joint name. On the lab PC, open a terminal in the same ROS domain as the session being observed. These checks inspect an existing session.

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

Identify the publishers by node name. The custom trajectory bridge publishes `/arm/joint_targets`, upstream of CAN mapping. In the five-axis hardware profile the feedback bridge publishes measured `/joint_states`. Record any other publisher, especially a simulator or joint-state GUI. A publisher count alone cannot establish the origin of a sample.

## 2. Check the recorder with known inputs

Follow the [isolated recorder exercise](../six-axis-test/). It uses a separate ROS domain and remapped topics. A 0.20 rad target followed by a 0.15 rad measurement on joint6 should produce an RMS error of 0.05 rad. A measurement before the first target in a new segment has an empty reference. If the exercise fails, check the sourced overlay, branch and topic names before interpreting a physical run.

## 3. Compare reference and measurement

For an operator-approved bench run, record the arm revision, attachment and payload, base orientation, PID configuration and software commit. Start a segment before the first target and close it after the final hold. Repeat a comparison at the same poses with the same load and change one setting at a time. The [recording guide](../record-a-run/) gives the service calls.

```bash
read -r -p "Segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| Observation | Check next |
| --- | --- |
| Only actual position is visible | Check the segment interval, target publisher, matching joint names and nonempty reference samples. |
| Feedback stops while commands continue | Check CANdle feedback and the bridge warning for incomplete or stale joints. Retain the last valid timestamp. |
| Motion looks mirrored or scaled | Compare the configured axis sign and external ratio with measured motion. J4 has a distinct sign and ratio in the five-axis map. |
| Error persists through the hold | Check that the reference is constant and velocity has settled. Compare changes with pose and payload. Friction, belt tension and calibration can also contribute. |
| Effort is empty | Inspect whether the source actually provides effort. A missing sample cannot support a torque claim. |

The analyzer computes error as **measured minus reference**. It reports RMS, peak absolute error and mean error in the last 0.5 s. Interpret the last value as static bias only if those samples cover a steady hold. Preserve the segment, metadata and plot with the tested commit.

## 4. Turn the result into documentation

For a repeatable diagnosis, update this page or add a topic-specific guide with the symptom, setup, commands, expected output, failure branches and recovery. Add the date, commit, segment ID and a link to the procedure to the work log. Record untested steps explicitly.
