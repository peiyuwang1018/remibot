---
layout: handbook
lang: zh-CN
translation_key: record-a-run
title: 记录一次实验
section: Practice
subgroup: methods
nav_order: 14
permalink: /guides/record-a-run_CN/
legacy: record-a-run
summary: 开始和结束一个数据片段，找到输出文件，并判断关节跟踪图能说明什么。
---

## 开始和结束片段

`sim` 和 `hardware` 模式会自动启动记录器。在相同 ROS 域中加载环境，**开始动作前**手动开启片段，观察到动作结果后再关闭。如果服务提示已有活动片段，先查看当前是谁触发了记录。轨迹状态和手柄活动也可能触发分段。

```bash
ros2 service list -t
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
# Perform the isolated simulation exercise or observe an approved lab run.
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
ls -dt ~/kitchen_arm_ws/data/recordings/*/
```

## 分析片段
{: #analyze-the-segment}

在工作空间根目录运行下面的命令，输入刚刚结束的片段目录。

```bash
read -r -p "Completed segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| 文件 | 内容与检查方法 |
| --- | --- |
| `segment.mcap` | 记录收到的关节状态、手柄、动作状态、就绪标志和发现的 `/md/*` 消息。在元数据中查看实际录到的话题。 |
| `segment.parquet` | 五轴基线每帧包含关节位置、速度、力矩列，以及相对到达时间和就绪标志。反馈桥提供位置和速度；缺失的力矩记为 NaN。 |
| `metadata.yaml` | 片段标识、触发源、时间范围、观测到的话题，以及可用时的 Git 提交号。 |
| `q_ref_vs_actual.png` | 离线分析生成。基线记录器的默认订阅可能没有目标值，应先核对图例和样本数，再解读跟踪误差。 |

## 单独采集一段跟踪数据

在已运行的实机系统上，先确认目标和反馈话题都有发布者。下面的命令将它们独立记录到新目录。自定义轨迹桥位于 CANdle 通路，仿真控制器可能使用其他话题。

```bash
ros2 topic info /arm/joint_targets --verbose
ros2 topic info /joint_states --verbose
ros2 bag record -o "tracking_$(date +%Y%m%d_%H%M%S)" /arm/joint_targets /joint_states
# Stop the recorder with Ctrl-C after the settling interval.
```

[记录器](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/data_recorder.py) · [分析脚本](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/analyze_run.py) · [ROS 2 MCAP 的依赖与安装说明](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/README.md)
