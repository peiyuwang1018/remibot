---
layout: handbook
lang: zh-CN
translation_key: hardware-resources
title: 硬件与文档索引
summary: 从某个关节出发，找到执行器参数、驱动器手册及实验室实际使用的 ROS 接口。
section: Robot reference
subgroup: system
nav_order: 6
permalink: /guides/hardware-resources_CN/
---

**六轴设计更新（2026-12-11）：** 最新 30 V 单链供电、STM32 Nucleo、双相机和触觉采集见[总体电气架构](../electrical-architecture_CN/)。下方 Uno 条目为此前台架基线。

## 每个关节用了哪款电机？

下表按五轴课设报告的表 7 整理执行器选型，CAN 地址来自表 14 和[五轴基线映射文件](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_config.yaml)。对照改装后的实物时，请逐轴核对外壳标签、同步带走向和保存的标定值。

| 五轴关节 | MAB 执行器与产品资料 | CAN ID | 内置减速比 | 额定 / 峰值输出力矩 |
| --- | --- | --- | --- | --- |
| J1 底座偏航 | [MA-p-45-36](https://www.mabrobotics.pl/product-page/ma-p-45-36) | 11 | 36:1 | 8 / 24 N·m |
| J2 肩部俯仰 | [MA-p-45-36](https://www.mabrobotics.pl/product-page/ma-p-45-36) | 12 | 36:1 | 8 / 24 N·m |
| J3 肘部俯仰 | [MA-p-45-36](https://www.mabrobotics.pl/product-page/ma-p-45-36) | 13 | 36:1 | 8 / 24 N·m |
| J4 腕部俯仰 | [MA-p-45-10](https://www.mabrobotics.pl/product-page/ma-p-45-10) | 14 | 10:1 | 2.5 / 6.3 N·m |
| J5 腕部滚转 | [MA-p-40-10](https://www.mabrobotics.pl/product-page/ma-p-40-10) | 15 | 10:1 | 1.3 / 4.1 N·m |

表内力矩是厂商给出的执行器输出端指标。ROS 映射器接收的角度已经是执行器输出角，因此 `motor_config.yaml` 的 `gear_ratio` 表示**外部传动比**。例如五轴基线中 J4 的外部传动比为 1.5，方向为 −1。产品页还提供厂商的 3D 模型入口。

## 驱动器、CAN 总线和 ROS

五轴实机使用 **MD20** 驱动器。想知道五轴为什么用位置 PID、重力前馈又该选什么模式，可先读[执行器控制模式](../mab-control-modes_CN/)。MAB 文档的网址保留了历史名称 `MD80`，查本机板卡应进入 MD20 章节。

| 要查什么 | 资料入口 |
| --- | --- |
| MD20 接口、引脚和板卡规格 | [MD20 硬件手册](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/MD20.html) |
| 位置 PID、速度和阻抗模式 | [MAB 运动控制模式](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html) |
| 编码器标定和已保存的参数 | [配置与标定](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/config_calibration.html) |
| 上位机如何接入 CAN-FD 总线 | [CANdle 适配器与 HAT](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle/intro.html) |
| 厂商的诊断和配置工具 | [CANdleTool](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle-SDK/CANdleTool.html) |
| ROS 消息、服务和主机依赖 | [candle_ros2 源码与版本说明](https://github.com/mabrobotics/candle_ros2) · [MD 节点文档](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html) |

做实验时一并记录实验室电脑上的 ROS 驱动版本和板卡固件版本。厂商接口会随版本变化，五轴课设实际接入的话题可对照[控制架构](../control-architecture_CN/)。

## 用 candletool 读驱动
{: #candletool}

`candletool` 是 MAB 的命令行工具，可以直接和驱动通信，例如读取限位、温度和错误寄存器：

```bash
candletool md -i 12 info
```

`-i 12` 是驱动的 CAN ID（见本页第一张表）。驱动必须上电，否则不会应答。

**"Resource busy … Segmentation fault"。** CANdle 适配器（USB 转 CAN）同一时间只能被一个程序使用。Remibot 系统运行时，ROS 驱动 `candle_ros2` 占着它，`candletool` 打不开就会崩溃。崩溃本身没有危害。先停掉系统：

```bash
bash ~/kitchen_arm_ws/scripts/stop_kitchen_arm.sh
pgrep -af candle
```

`pgrep -af candle` 会列出命令里带 `candle` 的所有正在运行的程序，一行一个，开头是进程号。**没有输出就说明没有程序占着适配器**，`candletool` 可以用了。如果还有 `… candle_container` 这样的行，就关掉放各个窗格的 tmux 会话，结束残留进程，然后再检查一次：

```bash
tmux kill-session -t kitchen_arm
pkill -f candle_container
pgrep -af candle
```

用完后用 `./start_kitchen_arm.sh` 重新启动系统；不要在机械臂受控运动时运行 `candletool`。

**启动脚本时提示 "Permission denied"。** 直接输入脚本路径（例如 `~/kitchen_arm_ws/scripts/stop_kitchen_arm.sh`）运行，要求这个文件有可执行权限。像上面那样用 `bash` 运行，有没有权限都能用。

**读数说明了什么。** `ERRORS` 部分列出驱动的错误寄存器，`0x0 (OK)` 表示没有错误。断电会清空这些寄存器，所以想知道驱动为什么停下，要在**断电之前**读。这台臂上的 MD20 没有输出端编码器（`auxiliary encoder: NONE`）：上电后 `position` 从电机轴当时停的位置算起，所以角度和驱动里存的位置限位只有在 home 标记处 Initialize 之后才有意义。

## 六轴台架的 USB 外设
{: #usb-peripherals}

夹爪和相机各占用上位机的一条 USB 连接。夹爪串口桥与 RealSense 驱动都运行在 Ubuntu 22.04 PC 上，CANdle 另接机械臂关节总线。

| 外设 | PC 端接口 | 台架检查 |
| --- | --- | --- |
| Arduino Uno 兼容板 → PWM 位置舵机 | USB 串口，规划由夹爪 ROS 2 节点独占 | 用串口监视器查询 `STATUS`，核对 Uno 回执后再测试摇臂和两指。[舵机接线与测试程序](../gripper-servo_CN/) |
| Microdia 夹爪 RGB | USB 2.0，V4L2 视频采集 | 已验证 1920×1080 MJPEG、30 FPS、手动曝光 10 ms。[工作配置和标定工具](../dual-camera-perception_CN/#calibration) |
| Intel RealSense D435i | 单条 USB 3 数据线直连上位机，使用 `realsense2_camera` | 分别检查彩色图、深度图；需要惯性数据时启用陀螺仪和加速度计。[D435i 资料](https://github.com/realsenseai/librealsense/blob/master/doc/d435i.md) · [官方 ROS 驱动](https://github.com/realsenseai/realsense-ros) |

Remibot6 的双相机工作流使用 `feat/camera` 的 Docker 环境与 `remibot_perception`。先用 `lsusb -t` 核对 D435i 的 USB 速率，再按[双相机指南](../dual-camera-perception_CN/#launch)启动。下方官方 RealSense 驱动命令适合单独诊断。切换驱动前，先关闭占用同一设备的进程。

安装与 Humble 匹配的 librealsense 工具和 ROS 驱动后，连接相机。用 `lsusb -t` 检查 USB 协商速率，USB 3 常见显示为 `5000M`；若为 `480M`，检查线缆及端口。用以下命令分别验证设备发现和数据发布。

```bash
lsusb -t
rs-enumerate-devices
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py enable_gyro:=true enable_accel:=true
```

在第二个已加载 Humble 环境的终端执行 `ros2 topic list -t`。用 `ros2 run rqt_image_view rqt_image_view` 分别选择实际的彩色、深度话题，移动一个物体并确认两路画面都更新。从列表复制陀螺仪或加速度计的话题名，用 `ros2 topic hz <话题名>` 检查连续到帧。验收时记录相机序列号、实际话题名和观测频率。

## 规划、仿真和感知

| 资料 | 适用场景 |
| --- | --- |
| [ROS 2 Humble](https://docs.ros.org/en/humble/) · [MoveIt 2 Humble](https://moveit.picknik.ai/humble/index.html) · [pick_ik](https://github.com/PickNikRobotics/pick_ik) | 查实验室软件环境、规划场景、轨迹动作接口和逆运动学求解器。 |
| [Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox/) | 复查报告 §4.1.2 的工作空间和逆动力学计算。 |
| [RealSense D435i 文档](https://github.com/realsenseai/librealsense/blob/master/doc/d435i.md) | 查感知章节 §6.1 使用的 RGB-D 相机。电子系统章节 §5.1 也使用了 D435 系列名称。 |
| [FlexiTac 项目和硬件教程](https://flexitac.github.io/) | 曾作为夹爪触觉方案评估，2026 年 12 月 6 日因制造成本放弃；夹爪改用薄膜压力传感器做触碰检测。五轴课设演示使用的是厨房工具。 |

## 怎样回查原报告？

以下采用报告**印刷页码**。PDF 阅读器把封面计为第 1 页，因此阅读器页码比印刷页码大 1。

| 内容 | 报告位置 |
| --- | --- |
| 电机选型、各轴型号、同步带传动 | 第 12–16 页，表 7、图 6–8 |
| 机械臂电子系统、CANdle 和上位机 | 第 32–33 页，图 30–31 |
| 控制分层、轨迹调度和电机映射 | 第 37–41 页，表 14 |
| 实机调试、J4 执行器换件 | 第 49–54 页，§7.1 |
| 原始参考文献与控制代码仓库 | 第 66–67 页、附录 A.4 第 95 页 |

[第一学期图文报告](../semester-one_CN/)
