---
layout: handbook
lang: zh-CN
translation_key: gripper-servo
title: Arduino Uno 夹爪舵机
nav_title: "夹爪舵机（Arduino）"
summary: 给三线舵机接线，用串口点动摇臂，再用卡尺标定两指开度。
section: Learning
subgroup: hardware
nav_order: 13
permalink: /guides/gripper-servo_CN/
widget: gripper-viewer
---

六轴夹爪方案用一个位置舵机驱动两个手指。舵盘上的摇臂充当曲柄，连杆推动滑块，将舵机转角转换为两指的开合。台架测试只需要夹爪这一路，机械臂可以保持断电。

## 1. 接线与供电
{: #wiring}

准备 Uno R3 兼容板、USB **数据线**、三线位置舵机和稳压电源。本例按经典 ATmega328P 版 Uno 编写。采购或接线时核对板卡丝印、舵机型号与插头定义。连续旋转舵机用脉宽控制转速，不适用这套开度标定。

<figure class="report-figure">
<a href="{{ '/assets/gripper-wiring.svg' | relative_url }}"><img src="{{ '/assets/gripper-wiring.svg' | relative_url }}" width="800" height="310" style="height:auto" alt="接线图：PC 经 USB 连 Uno，D9 连舵机 SIG，独立电源正极连 V+，Uno、舵机与电源负极在黑点处共地。"></a>
<figcaption>黑点是共地点。图中按端子功能排布，实物插头的引脚顺序和线色以舵机手册为准。点图可放大。</figcaption>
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

## 6. 机械设计（2026-12-05）
{: #cad}

Peiyu 在 12 月 5 日完成了夹爪 CAD（12 月 4 日完成约 95%，最后补上的是短连杆铰接处的轴系）。设计沿用上文的方案：中间壳体里的一个位置舵机通过曲柄和两根短连杆同时驱动两个手指（近景图中两指之间的圆形零件是连杆的端部），手指在两条平行的直线导轨上滑动。手指是带加强筋的打印外壳，夹持面上有垫片（渲染图中为琥珀色）。

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1920" height="1080" aria-label="完成的夹爪 CAD：俯视和轴测的边线、隐藏线与着色显示，爆炸图，手指在直线导轨上，然后是装在机械臂上的夹爪" poster="{{ '/assets/gripper-cad-2026-12-05.jpg' | relative_url }}">
      <source src="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}">12 月 5 日夹爪 CAD</a>
    </video>
  </div>
  <figcaption><b>12 月 5 日完成的夹爪 CAD。</b>俯视和轴测两个视角（边线、隐藏线、着色），按装配顺序炸开的爆炸图，手指与两条直线导轨，然后是装在机械臂上的夹爪。01–05、07、08 由 Fusion 截图剪辑，06 爆炸图由导出的 STEP 渲染；18 秒，无声音。</figcaption>
</figure>

下面是同一份 STEP 模型，可以旋转、拆开。整个夹爪共 110 个零件：33 个设计件和外购件，77 个螺钉和螺母。四个铰点各由一个轴肩螺钉（MSB04-10）、一个推力轴承（5909K1）和一个铜衬套组成；在零件清单里悬停对应的行就能找到它们。

<figure class="tfig gview-fig">
  <div class="gview" data-model="{{ '/assets/gripper-model' | relative_url }}"></div>
  <figcaption><b>夹爪模型，12 月 5 日。</b>用按钮或滑条把它炸开。零件按装配顺序依次拆下：先是螺钉，然后是手臂转接件、手指、曲柄和带铰点的连杆、滑块连接件，最后滑块沿导轨滑出。几何来自 Fusion 导出的 STEP（1.6 MB），滚动到这里时才加载。</figcaption>
</figure>

<figure class="report-figure">
<a href="{{ '/assets/gripper-cad-2026-12-04-arm.png' | relative_url }}"><img src="{{ '/assets/gripper-cad-2026-12-04-arm.png' | relative_url }}" width="1097" height="812" style="height:auto" alt="五轴机械臂装上夹爪的渲染图：底座、肩部、带同步带传动的大臂、腕部执行器，以及朝左的双指夹爪。"></a>
<figcaption>装在机械臂上的夹爪（CAD，12 月 4 日）。</figcaption>
</figure>

<figure class="report-figure">
<a href="{{ '/assets/gripper-cad-2026-12-04-front.png' | relative_url }}"><img src="{{ '/assets/gripper-cad-2026-12-04-front.png' | relative_url }}" width="771" height="644" style="height:auto" alt="从腕部一侧看夹爪的近景渲染：中间壳体顶部是舵机，前面是圆形的腕部接口，两个手指装在滑块上，沿两条平行直线导轨运动。"></a>
<figcaption>从腕部一侧看：中间壳体、舵机和两条导轨。</figcaption>
</figure>

<figure class="report-figure">
<a href="{{ '/assets/gripper-cad-2026-12-04-side.png' | relative_url }}"><img src="{{ '/assets/gripper-cad-2026-12-04-side.png' | relative_url }}" width="630" height="494" style="height:auto" alt="从前方看两个手指的近景渲染：黑色带加强筋的手指结构和琥珀色垫片，装在两条直线导轨的滑块上。"></a>
<figcaption>两个手指及夹持垫片。</figcaption>
</figure>

| 项目 | 状态 |
| --- | --- |
| 整体 CAD | 已完成（12 月 5 日） |
| 短连杆铰接处的轴系 | 已画完（12 月 5 日）；12 月 4 日时唯一未完成的部分 |
| 打印 | 设计定型后（看板项 *打印夹爪零件*） |
| 台架测试 | 零件打印后按本页第 1–4 节进行 |
