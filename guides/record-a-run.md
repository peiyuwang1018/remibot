---
layout: handbook
lang: en
translation_key: record-a-run
title: Record a run
section: Practice
subgroup: methods
nav_order: 14
permalink: /guides/record-a-run/
legacy: record-a-run
summary: Capture a run, find its files and interpret the joint plots.
---

## Start and end a segment

The recorder starts automatically in the `sim` and `hardware` profiles. In a sourced terminal on the same domain, open a manual segment **before** beginning an activity, and end it after the observed outcome. If start reports an active segment, check which activity already owns the recording. The current recorder may also segment on trajectory status or joystick activity.

```bash
ros2 service list -t
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
# Perform the isolated simulation exercise or observe an approved lab run.
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
ls -dt ~/kitchen_arm_ws/data/recordings/*/
```

## Analyze the segment

Use the directory for the segment you just ended. From the workspace root:

```bash
read -r -p "Completed segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| File | Meaning and checks |
| --- | --- |
| `segment.mcap` | Serialized joint states, joystick, action status, ready flag and discovered `/md/*` messages received during the segment. Check actual topics in metadata. |
| `segment.parquet` | Five joint position, velocity and effort columns per frame, arrival-relative time and readiness. The feedback bridge supplies position and velocity. Unavailable effort becomes NaN. |
| `metadata.yaml` | Segment identifier, trigger, time span, observed topics and Git SHA when available. |
| `q_ref_vs_actual.png` | Offline analyzer output. With default recorder subscriptions the desired series may be absent. Inspect the legend and sample counts before interpreting tracking error. |

## Capture a tracking trace

For a **diagnostic target–measurement trace today**, observe an already running hardware graph with both topics present. This will record to a new directory, independently of the segment analyzer. The custom trajectory bridge runs on the CANdle path. Fake controllers can expose different topics in simulation.

```bash
ros2 topic info /arm/joint_targets --verbose
ros2 topic info /joint_states --verbose
ros2 bag record -o "tracking_$(date +%Y%m%d_%H%M%S)" /arm/joint_targets /joint_states
# Stop the recorder with Ctrl-C after the settling interval.
```

[Recorder](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/data_recorder.py) · [Analysis script](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/analyze_run.py) · [ROS 2 MCAP dependency and installation notes](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/README.md)
