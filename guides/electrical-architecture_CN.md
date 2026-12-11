---
layout: handbook
lang: zh-CN
translation_key: electrical-architecture
title: 六轴机械臂电气架构
nav_title: "电气架构"
summary: 30 V 单链供电、双相机 USB 接口、STM32 Nucleo 舵机控制与 12 路触觉采集。
section: Robot reference
subgroup: system
nav_order: 6.1
permalink: /guides/electrical-architecture_CN/
---

**设计基线 — 2026 年 12 月 11 日。** 本页记录六轴台面 Remibot 当前讨论确定的总体架构，不代表已完成实物验证或安全认证的施工接线图。原先三组电机供电和 Uno 集成方案由本方案替代；五轴报告及 Uno 台架教程作为历史记录保留。

<figure class="report-figure">
<a href="{{ '/assets/electrical-architecture-2026-12-11_CN.svg' | relative_url }}"><img src="{{ '/assets/electrical-architecture-2026-12-11_CN.svg' | relative_url }}" width="1200" height="760" style="height:auto" alt="30 V 实验室稳压源接 MAB PDS；六轴单链供电；12 V 转 5 V 降压模块直接供给舵机和 Nucleo；Nucleo 提供 3.3 V 触觉激励并采集十二路 ADC；独立供电的 Ubuntu 电脑通过 USB 连接两台相机、CANdle 和 Nucleo。"></a>
<figcaption>六轴总体电气架构建议方案。动力、辅助电源、数据及安全线路分开绘制；点击放大。实际接线前需核对地线及引脚。</figcaption>
</figure>

## 1. 电源分配
{: #power}

| 电源来源 | 负载 | 设计参数与用途 |
| --- | --- | --- |
| 实验室可调直流稳压源 | MAB PDS 输入 | 30 V DC；10 A 为上一代实验电源铭牌容量假设，不是调试时的限流设定值 |
| PDS PS | J1–J6，单条菊花链 | 30 V 标称；PS 为动力配电模块，不进行电压转换 |
| PDS IC | 外部 DC/DC 降压模块 | 隔离 12 V 输出，具体功率待核对 |
| 12 V → 5 V DC/DC | STM32 Nucleo 外部供电输入 | 5 V，需按具体板型配置供电选择 |
| 同一降压模块，独立支路 | 位置舵机 V+ | **直接供给 5 V，不经过 STM32** |
| Nucleo 板载 3.3 V 稳压输出 | 触觉分压网络 | 3.3 V 激励，共用模拟地 |
| 独立供电 Ubuntu 电脑 | D435i、夹爪 RGB 相机 | USB 供电；PDS 的 12 V 不接电脑电源输入 |

PDS 的 CTRL 负责监控和管理，PS 负责动力配电，IC 负责隔离辅助电源。可能安装的 BR 制动模块需要通过丝印进一步确认，并核对再生能量处理能力。30 V 是设计工作点，并非整机已经在该电压完成测试的证明。

### 六轴单链容量校核

物理线束为 PDS → J1 → J2 → J3 → J4 → J5 → J6，电气本质为所有驱动器并联取电。团队提出的每轴 **0.5 A 峰值** 暂作设计输入，必须确认它是直流母线电流（不是相电流），并通过多关节同时带载运动验证。

| 线束段 | 按每轴 0.5 A 峰值估算的下游电流之和 |
| --- | ---: |
| PDS → J1 | 3.0 A |
| J1 → J2 | 2.5 A |
| J2 → J3 | 2.0 A |
| J3 → J4 | 1.5 A |
| J4 → J5 | 1.0 A |
| J5 → J6 | 0.5 A |

假设六轴同时达到上述峰值，动力功率为 30 V × 3 A = 90 W，不含辅助电源和转换损耗。之前讨论的连接器单触点 3.1 A 为待核对的目录额定值，并不是整条线束的允许电流。3 A 相对 3.1 A 仅约 3% 余量，不能据此认定单链安全。须核对实际连接器、接触件、线径、PCB 贯通电流、温度降额、浪涌和再生电流。如果实测工况或降额后的容量不能满足安全余量，应恢复分组供电。电源 10 A 限流也无法单独保护额定电流更低的下游连接器。

## 2. 通信与控制
{: #communication}

| 链路 | 接口 | 功能 |
| --- | --- | --- |
| Ubuntu 电脑 ↔ CANdle | USB 数据 | 上位机与 CAN-FD 接口 |
| CANdle ↔ PDS CTRL ↔ J1–J6 | 单条线型 CAN-FD 总线 | 关节命令、状态反馈、电源监控；核对物理两端终端匹配 |
| Ubuntu 电脑 ↔ Intel RealSense D435i | USB 3.x | 固定场景相机（Eye-to-Hand），RGB、Depth、可选 IMU |
| Ubuntu 电脑 ↔ 夹爪 RGB 相机（Microdia，具体型号待确认） | USB 2.0（以实物支持为准） | Eye-in-Hand 近距离 RGB 图像 |
| Ubuntu 电脑 ↔ STM32 Nucleo | USB Serial / 虚拟串口 | 夹爪命令和触觉数据，计划通过 ROS 2 bridge 集成 |
| Nucleo → 位置舵机 SIG | 定时器 PWM | 位置/开度命令，核对舵机信号电平和脉宽 |
| 触觉网络 → Nucleo | 12 路独立 ADC 输入 | 各 Taxel 模拟采样 |

两台相机和 Nucleo 都直接连接电脑，不经过 CANdle。CANdle 的具体版本与供电按[厂家手册](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle/intro.html)核对。CAN-H/CAN-L 应构成连续线型总线，分支尽量短，核对两端终端电阻和独立 CAN ID。关节线束可同时承载动力和 CAN，但两者的电气功能不同。

本方案计划从降压模块向 Nucleo 提供 5 V，须核对具体板型外部供电跳线/选择器及 USB VBUS 隔离，避免向电脑反灌；也可以在板型允许时改用 USB 单独给 MCU 供电，舵机仍由降压模块直接供电。舵机与 Nucleo 共地，舵机回流直接回到降压模块，不经过 MCU 地线走线。实际接线前需验证舵机是否支持 5 V、堵转电流、降压模块容量及 3.3 V PWM 兼容性。

## 3. 夹爪触觉
{: #tactile}

两根手指各布置 6 个 Velostat 压阻式 Taxel，共 12 个独立模拟通道。初始参考电阻取 10 kΩ，后续根据实测阻值范围调整。以下电路重复 12 次：

```text
Nucleo 3.3 V ── Velostat Taxel ──●── 10 kΩ ── 模拟 GND
                                │
                                └── ADC 通道（0–3.3 V）
```

12 个 Taxel 共用 3.3 V 激励与模拟地，各分压中点独立连接 ADC。ADC 输入不能超出板型允许范围。目前不计划使用 MUX 或独立 Reading Board。理想低阻极限下，12 个 10 kΩ 电阻从 3.3 V 取电合计最多约 3.96 mA（不含板上其他负载）。需要核对具体 Nucleo 型号的 12 个可用 ADC 引脚、USB/UART 与 PWM 引脚冲突、ADC 参考电压、采样时间、滤波与标定。**触觉网络不能接到 5 V。**

计划由 MCU 扫描通道、添加时间戳，通过串口上传 12 个采样值。标定前只能将其作为接触/相对压力信号，不能当作经过验证的力测量。ROS 2 topic 名称、数据协议、采样频率、舵机通信超时保护仍待实现。

## 4. 调试与安全验证
{: #validation}

- 识别实物 PDS 的 PS/IC/BR 模块及引脚，核对过压阈值、浪涌、再生制动和电源限流。实验室电源可能无法吸收回馈能量。
- 检查关节连接器、线束与应力释放。在多关节带载、加速及减速过程中记录直流母线峰值/RMS 电流与温度，根据降额后容量确认单链方案。
- 确认 12 V → 5 V 降压模块和线束能承受舵机堵转电流及 MCU 负载，验证 PWM 稳定性和 MCU 无掉电重启。
- 逐个及同时验证 USB 设备，记录相机序列号、实际 USB 速率、时间戳；完成 Eye-to-Hand 与 Eye-in-Hand 外参标定。
- 用已知阻值验证各 ADC，再逐个标定 Taxel，并测试舵机运动时的干扰。
- 独立于 ROS 和普通 MCU 软件设计、验证硬件停止回路。PDS 安全输入不等于已认证 STO；须考虑重力下落、夹爪断电或保持策略、重启互锁及适当过流保护。不能在缺少机械支撑的重力负载状态下仅靠切断电源完成安全调试。

相关文档：[硬件与文档索引](../hardware-resources_CN/) · [控制架构](../control-architecture_CN/) · [夹爪](../gripper_CN/) · [历史 Uno 舵机台架教程](../gripper-servo_CN/) · [安全](../safety_CN/) · [MAB PDS 手册](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/PDS/intro.html)。
