---
layout: handbook
lang: en
translation_key: record-a-run
title: Record and check a run
nav_title: Record and check a run
section: Practice
subgroup: methods
nav_order: 14
permalink: /guides/record-a-run/
legacy: record-a-run
summary: Record a segment, read its files, check the recorder with known inputs and trace a tracking error back to its source.
---

One page for the whole path from a run on the arm to data you can trust: record a segment (1), read what it contains (2), prove the recorder right with a known input (3), and when target and measurement disagree, find out where (4).

## 1. Record a segment
{: #record}

The recorder starts automatically in the `sim` and `hardware` profiles. In a sourced terminal on the same domain, open a manual segment **before** the activity begins, run or observe it, and end the segment after the outcome. If start reports an active segment, check which activity already owns the recording. The current recorder may also segment on trajectory status or joystick activity.

```bash
ros2 service list -t
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
```

Perform the exercise or observe the approved lab run, then close the segment and list the newest directories:

```bash
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
ls -dt ~/kitchen_arm_ws/data/recordings/*/
```

## 2. Read the segment
{: #analyze-the-segment}

From the workspace root, enter the directory of the segment you just ended:

```bash
read -r -p "Completed segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| File | Meaning and checks |
| --- | --- |
| `segment.mcap` | Serialized joint states, joystick, action status, ready flag and discovered `/md/*` messages received during the segment. Check the actual topics in the metadata. |
| `segment.parquet` | Joint position, velocity and effort columns per frame, arrival-relative time and readiness; with the tracking change also `joint1_ref` and so on. The feedback bridge supplies position and velocity. Unavailable effort becomes NaN. |
| `metadata.yaml` | Segment identifier, trigger, time span, observed topics and Git SHA when available. |
| `q_ref_vs_actual.png` | Offline analyzer output. Inspect the legend and sample counts before interpreting tracking error. |

The analyzer computes error as **measured minus reference** and reports RMS, peak absolute error and the mean error over the last 0.5 s. It reads five- and six-joint tables, including older five-axis segments.

## 3. Check the recorder with known inputs
{: #check-the-recorder}

The [tracking recording change](https://github.com/peiyuwang1018/remibot/commit/9231eb90d6a22f7e29b56e5553780359792787f4) adds the dispatched joint targets to MCAP and writes the latest target seen within the segment to each measured row. A blank reference means the recorder has not yet seen a target for that joint in this segment. The command topic is upstream of the CAN mapper, so encoder feedback and physical task success still need separate checks.

Before reading anything into a physical run, check the recorder itself with two synthetic messages. This needs no driver and no arm.

**Prepare two terminals.** In **both**, source Humble and the built workspace and set the same unused local ROS domain:

```bash
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
```

**Terminal A · start only the recorder**, with its inputs remapped to test topics:

```bash
ros2 run remibot_console data_recorder --ros-args -p arm_dof:=6 \
  -p output_dir:="$PWD/data/recordings" \
  -r /arm/joint_targets:=/handbook_test/targets \
  -r /joint_states:=/handbook_test/measured
```

**Terminal B · send one target and one measurement.** Check that the start and end services both return success.

```bash
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
ros2 topic pub --once /handbook_test/targets sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.20]}"
ros2 topic pub --once /handbook_test/measured sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.15]}"
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
```

**Expected result.** Analyze the new segment as in section 2. Joint 6 should show a target of 0.20 rad, a measurement of 0.15 rad and an RMS error of 0.05 rad; the other joints have no readings. A measurement that arrives before the first target in a segment has an empty reference. If this fails, check the sourced overlay, the branch and the topic names before interpreting any physical run. The five-axis bench uses the default `arm_dof:=5`.

## 4. Diagnose tracking
{: #diagnose-tracking}

Use this when the arm appears to sag at a held pose, or a recording seems to contain only measured positions.

### Identify the data path

On the lab PC, open a terminal in the same ROS domain as the session being observed. These commands only inspect a running system.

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

Identify the publishers by node name. The custom trajectory bridge publishes `/arm/joint_targets`, upstream of CAN mapping. In the five-axis hardware profile the feedback bridge publishes the measured `/joint_states`. Note any other publisher, especially a simulator or a joint-state GUI: a publisher count alone cannot tell you where a sample came from.

### Compare reference and measurement

For an operator-approved bench run, record the arm revision, attachment and payload, base orientation, PID configuration and software commit. Open the segment before the first target and close it after the final hold. Repeat comparisons at the same poses with the same load, and change one setting at a time.

| Observation | Check next |
| --- | --- |
| Only actual position is visible | Segment interval, target publisher, matching joint names and nonempty reference samples. |
| Feedback stops while commands continue | CANdle feedback and the bridge warning for incomplete or stale joints. Keep the last valid timestamp. |
| Motion looks mirrored or scaled | Configured axis sign and external ratio against the measured motion. J4 has its own sign and ratio in the five-axis map. |
| Error persists through the hold | That the reference is constant and velocity has settled; then compare across poses and payloads. Friction, belt tension and calibration also contribute. |
| Effort is empty | Whether the source provides effort at all. A missing sample cannot support a torque claim. |

Read the last-0.5 s mean as a static bias only if those samples cover a steady hold.

### Capture a raw trace

For a target–measurement trace independent of the segment recorder, record both topics from a running hardware graph with `ros2 bag`. The custom trajectory bridge runs on the CANdle path; fake controllers in simulation can expose different topics.

```bash
ros2 bag record -o "tracking_$(date +%Y%m%d_%H%M%S)" /arm/joint_targets /joint_states
```

Stop it with Ctrl-C after the settling interval.

## 5. Write it down

Keep the segment, metadata and plot together with the tested commit. When a diagnosis becomes repeatable, add it here or as its own page with symptom, setup, commands, expected output, failure branches and recovery, and put the date, commit, segment ID and a link to the procedure in the work log. Mark untested steps as such.

[Recorder](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/data_recorder.py) · [Analysis script](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/analyze_run.py) · [ROS 2 MCAP dependency and installation notes](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/README.md)
