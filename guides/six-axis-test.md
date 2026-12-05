---
layout: handbook
lang: en
translation_key: six-axis-test
title: Six-axis recorder test
section: Practice
subgroup: methods
nav_order: 16
permalink: /guides/six-axis-test/
legacy: tracking-recordings-on-the-development-branch
summary: Verify a known tracking error with synthetic ROS messages on the lab PC.
---

The [tracking recording change](https://github.com/peiyuwang1018/remibot/commit/9231eb90d6a22f7e29b56e5553780359792787f4) adds the arm's dispatched joint targets to MCAP and writes the latest target observed within the segment to each measured row (`joint1_ref` and so on). A blank reference means the recorder has not seen a target for that joint in this segment. The command topic is upstream of the CAN mapper. Encoder feedback and physical task success still need separate checks.

Use the start/end services and [segment analysis command](../record-a-run/#analyze-the-segment). Open a manual segment before the first goal and leave it open for settling. The analyzer reads five- and six-joint tables, including older five-axis segments.

## Prepare both terminals

To test a six-axis recording on the Ubuntu PC without starting a driver, use two Bash terminals. In **both**, work from the updated branch, source Humble and the built workspace, then set the same unused local ROS domain:

```bash
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
```

## Terminal A · Start the recorder

Run only the recorder. Remap its inputs to dedicated test topic names.

```bash
ros2 run remibot_console data_recorder --ros-args -p arm_dof:=6 \
  -p output_dir:="$PWD/data/recordings" \
  -r /arm/joint_targets:=/handbook_test/targets \
  -r /joint_states:=/handbook_test/measured
```

## Terminal B · Send test samples

Send two labeled synthetic messages on those test topics. Check that the start and end services each return success.

```bash
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
ros2 topic pub --once /handbook_test/targets sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.20]}"
ros2 topic pub --once /handbook_test/measured sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.15]}"
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
```

## Expected result

Analyze the new segment. For this injected sample, joint 6 should have a target of 0.20 rad, a measured value of 0.15 rad and an RMS error of 0.05 rad. The other joint readings are missing. The five-axis bench uses the default `arm_dof:=5`. Hardware commissioning still requires the wrist model and verified drive mapping.
