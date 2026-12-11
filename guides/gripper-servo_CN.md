---
layout: handbook
lang: zh-CN
translation_key: gripper-servo
title: 夹爪舵机台架测试（Arduino Uno）
nav_title: "夹爪舵机（Arduino）"
summary: 给三线舵机接线，用串口点动摇臂，再用卡尺标定两指开度。
section: Practice
subgroup: hardware
nav_order: 13
permalink: /guides/gripper-servo_CN/
---

**集成更新（2026-12-11）：** 六轴方案现选用 STM32 Nucleo 代替 Arduino Uno，舵机由外部 12 V → 5 V 降压模块直接供电。详见[六轴电气架构](../electrical-architecture_CN/#communication)。下文 Uno 流程保留为历史独立台架测试，不是新版接线或固件。

[夹爪](../gripper_CN/)用一个位置舵机驱动两个手指。舵盘上的摇臂充当曲柄，连杆推动滑块，将舵机转角转换为两指的开合。台架测试只需要夹爪这一路，机械臂可以保持断电。

## 1. 接线与供电
{: #wiring}

准备 Uno R3 兼容板、USB **数据线**、三线位置舵机和稳压电源。本例按经典 ATmega328P 版 Uno 编写。采购或接线时核对板卡丝印、舵机型号与插头定义。连续旋转舵机用脉宽控制转速，不适用这套开度标定。

<figure class="report-figure">
<a href="{{ '/assets/gripper-wiring-uno_CN.svg' | relative_url }}"><img src="{{ '/assets/gripper-wiring-uno_CN.svg' | relative_url }}" width="1080" height="600" style="height:auto" alt="俯视的 Arduino Uno R3，USB 线连到电脑；数字排针上的 D9 接舵机信号线，13 号引脚旁的 GND 接到共地点，舵机地线和台式电源负极也接到这里；电源正极接舵机 V+；Uno 的 5V 引脚标注为不给舵机供电。"></a>
<figcaption>Uno R3 按板框和排针位置等比例绘制。Uno 只用到两个引脚：数字排针上的 <b>~9</b>，以及 13 号引脚旁的 <b>GND</b>（任何一个 GND 都可以）。线色只是常见配色，并不通用，以舵机手册为准。点图可放大。</figcaption>
</figure>

| 从 | 接到 | 用途 |
| --- | --- | --- |
| 上位机 USB | Uno USB | 给板卡供电，上传程序，收发串口命令 |
| Uno D9 | 舵机 SIG | 输出舵机位置控制脉冲 |
| 稳压电源正极 | 舵机 V+ | 只给舵机供电 |
| 稳压电源负极 | 舵机 GND、Uno GND | 电流经舵机地线回到电源，Uno 共享信号参考地 |

断电接线。按舵机手册设置电压，并按堵转电流核对电源及导线的容量。舵机正极与 **Uno 5V 引脚、机械臂 24 V 母线均保持断开**。初次上电前拆下摇臂或松开连杆，让输出轴可以自由转动。[Uno R3 引脚图](https://docs.arduino.cc/hardware/uno-rev3/) · [Arduino 舵机供电说明](https://docs.arduino.cc/learn/electronics/servo-motors/)

## 2. 上传台架程序
{: #sketch}

<a href="../examples/gripper_bench/gripper_bench.ino" download>下载 gripper_bench.ino</a>。把文件放入同名目录 `gripper_bench/`，用 Arduino IDE 打开。插入 Uno，在开发板管理器中安装 **Arduino AVR Boards**，选择 **Arduino Uno** 和实际新出现的串口。在库管理器安装 Arduino 的 **Servo** 库，然后编译并上传。上传期间舵机电源保持关闭。

程序上电后 D9 保持低电平。收到 `CENTER` 才输出约 20 ms 一帧的位置脉冲。示例以 **1500 µs** 为中心，每次点动 **10 µs**，仅接受 **1450–1550 µs**。试验前核对实物手册支持这个中心、帧周期及范围。这是空载测试窗口，夹爪的全开、全闭脉宽需要实测。[Servo 库接口](https://github.com/arduino-libraries/Servo/blob/master/docs/api.md)

<details markdown="1">
<summary>查看完整测试代码</summary>

{% highlight cpp %}{% include_relative examples/gripper_bench/gripper_bench.ino %}{% endhighlight %}

</details>

编译验证使用 `arduino:avr:uno`、Arduino AVR Boards 1.8.8 与 Servo 1.3.0。实机开度和舵机供电参数留给本次台架标定。

## 3. 空载点动
{: #jog}

1. 打开 IDE 串口监视器，选择 **115200 baud**、换行符 **Newline**。每次发送一行。输入 `STATUS` 应收到 `OFF`；打开串口如果触发板卡复位，还能看到 `READY`。
2. 确认舵机已卸载，接通舵机电源，依次发送下表命令。用输出轴上的标记观察小角度转动，观察后再发下一条。
3. 连续点动到设定边界时，下一次同向点动应回 `ERR LIMIT`，并保持前一指令。发 `OFF` 后再发 `+` 应回 `ERR CENTER_FIRST`。听到持续嗡鸣、出现卡滞或板子反复复位，立即切断舵机电源。

| 发送 | 预期回执 | 观察 |
| --- | --- | --- |
| `CENTER` | `PULSE_US 1500` | 输出轴移向电气中位 |
| `+` | `PULSE_US 1510` | 向一个方向点动一步 |
| `-` | `PULSE_US 1500` | 回到上一步的目标 |
| `OFF` | `OFF` | D9 停止输出脉冲，外部电源仍然接通 |

`PULSE_US` 只回报程序设定的脉宽。三线接口没有返回轴角、夹持力或指距。串口断开后，如果板卡仍供电且没有复位，最后一次脉冲指令可以继续保持；拆装前请关闭舵机电源并断开 USB。

## 4. 两指开度标定
{: #calibration}

1. 空载执行 `CENTER`，等输出轴稳定后切断电源并断开 USB。将两指放在行程中段，按这个姿态装上摇臂和连杆。手动检查两侧滑块是否顺畅，手指退出机构后再上电。
2. 从中位单步点动，记录增加脉宽时两指是张开还是闭合。每次停稳后用卡尺测量两指内表面间距，分别从张开和闭合两个方向接近同一个目标，比较回差。
3. 只有确认当前行程仍有机械余量后，才逐步调整程序里的 `kMinUs` 和 `kMaxUs`。工作端点应留在机械硬限位以内，避开曲柄死点。保留“脉宽 → 实测开度”的标定表；曲柄滑块的位移随转角变化，用一个固定的毫米/微秒比例可能会失准。

| 舵机型号 / 电压 | 指令脉宽 (µs) | 接近方向 | 实测指距 (mm) | 卡滞 / 回差 |
| --- | --- | --- | --- | --- |
|  | 1500 | 从张开侧 |  |  |
|  | 1500 | 从闭合侧 |  |  |

## 5. ROS 接入与排错
{: #bridge}

规划中的夹爪节点运行在 Ubuntu 22.04 PC 上，独占 Uno 的 USB 串口。上层可以给目标开度，节点查标定表并限幅，再交给固件执行。此处下载的程序只接受台架点动命令。接入 ROS 时要约定绝对目标命令、掉线策略及恢复条件，分开记录目标开度、串口回执和独立测得的开度。D435i 用另一条 USB 3 数据线直连同一台 PC。[六轴电气图](../system-atlas_CN/) · [D435i 上位机检查](../hardware-resources_CN/#usb-peripherals)

| 现象 | 定位方法 |
| --- | --- |
| Ubuntu 找不到串口 | 插拔 Uno，对照 `lsusb` 与 `ls -l /dev/serial/by-id/`。部分兼容板只有 `/dev/ttyUSB*` 或 `/dev/ttyACM*`，检查数据线和设备权限。 |
| 上传失败或收不到回执 | 关闭占用同一端口的 ROS 节点或串口监视器。重新打开端口后发 `STATUS`，核对波特率和行结束符。 |
| 有回执，舵机不动 | 先看回执脉宽是否变化。断电核对 SIG/D9 与共地，检查舵机电源端的电压。可以卸下连杆复测，区分电气故障和机构卡滞。 |
