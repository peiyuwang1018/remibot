---
layout: handbook
lang: en
translation_key: gripper-servo
title: Gripper servo bench test (Arduino Uno)
nav_title: "Gripper servo (Arduino)"
summary: Wire a three-wire servo, jog the horn over USB serial and calibrate the gap between the fingers.
section: Practice
subgroup: hardware
nav_order: 13
permalink: /guides/gripper-servo/
---

**Integration update (11 Dec 2026):** The six-axis design now selects STM32 Nucleo rather than Arduino Uno; the servo is supplied directly by the external 12 V → 5 V buck converter. See [Six-axis electrical architecture](../electrical-architecture/#communication). The Uno procedure below is retained as a historical standalone bench test, not the new wiring or firmware.

The [gripper](../gripper/) uses one positional servo for both fingers. The horn acts as a crank and the connecting rod turns its rotation into slider travel. The arm can stay powered down throughout this bench test.

## 1. Wiring and power
{: #wiring}

Use an Uno R3-compatible board, a USB **data cable**, a three-wire positional servo and a regulated supply. The sketch targets the classic ATmega328P Uno. Check the board markings, servo model and connector pinout. Continuous-rotation servos interpret pulse width as speed and cannot use this opening calibration.

<figure class="report-figure">
<a href="{{ '/assets/gripper-wiring-uno.svg' | relative_url }}"><img src="{{ '/assets/gripper-wiring-uno.svg' | relative_url }}" width="1080" height="600" style="height:auto" alt="Arduino Uno R3 seen from above with the USB cable to the PC; pin D9 on the digital header wired to the servo signal lead, the GND pin next to pin 13 wired to a common ground node that also takes the servo ground and the bench supply negative; the supply positive goes to the servo V+ lead; the Uno 5V pin is marked as not for the servo."></a>
<figcaption>The Uno R3 is drawn to scale from its board outline and header positions. Only two Uno pins are used: <b>~9</b> on the digital header and the <b>GND</b> next to pin 13 (any GND pin works). Lead colours are typical, not universal: check the servo datasheet. Select the figure to enlarge it.</figcaption>
</figure>

| From | To | Purpose |
| --- | --- | --- |
| PC USB | Uno USB | Board power, sketch upload and serial data |
| Uno D9 | Servo SIG | Position command pulses |
| Regulated supply positive | Servo V+ | Servo power only |
| Regulated supply negative | Servo GND and Uno GND | Servo current returns to the supply. The Uno shares the signal reference. |

Wire with power disconnected. Set the supply voltage to the servo rating and size the supply and wiring for the specified stall current. Keep servo V+ separate from **both the Uno 5V pin and the arm’s 24 V bus**. Remove the horn or disconnect the rod so the shaft can turn freely on first power-up. [Uno R3 pinout](https://docs.arduino.cc/hardware/uno-rev3/) · [Arduino servo power guide](https://docs.arduino.cc/learn/electronics/servo-motors/)

## 2. Bench sketch
{: #sketch}

<a href="../examples/gripper_bench/gripper_bench.ino" download>Download gripper_bench.ino</a>. Place it in a folder named `gripper_bench/` and open it in Arduino IDE. Connect the Uno, install **Arduino AVR Boards** in Boards Manager, select **Arduino Uno** and choose the port that appeared. Install Arduino’s **Servo** library in Library Manager, then verify and upload. Leave the servo supply off during upload.

On reset D9 stays low. Only `CENTER` starts the pulse train, with a frame of about 20 ms. The example centres at **1500 µs** and jogs in **10 µs** steps within **1450–1550 µs**. Check the actual servo’s centre, frame period and supported pulse range before running it. This small window is for unloaded tests. Measure working endpoints on the assembled gripper. [Servo library API](https://github.com/arduino-libraries/Servo/blob/master/docs/api.md)

<details markdown="1">
<summary>View the complete sketch</summary>

{% highlight cpp %}{% include_relative examples/gripper_bench/gripper_bench.ino %}{% endhighlight %}

</details>

Build verified for `arduino:avr:uno` with Arduino AVR Boards 1.8.8 and Servo 1.3.0. Working gaps and supply settings still need to be established on the actual bench.

## 3. Unloaded jog test
{: #jog}

1. Open Serial Monitor at **115200 baud** with **Newline** selected. Send one command per line. `STATUS` should return `OFF`. If opening the port resets the board, it also prints `READY`.
2. With the linkage disconnected, switch on the servo supply. Send the commands below one at a time. Use a mark on the shaft to see the small changes in position.
3. Jog to the configured boundary. One more step in the same direction should return `ERR LIMIT` and hold the last command. After `OFF`, a `+` should return `ERR CENTER_FIRST`. Cut servo power if the shaft binds, the servo buzzes continuously or the board keeps resetting.

| Send | Expected reply | Observe |
| --- | --- | --- |
| `CENTER` | `PULSE_US 1500` | Shaft moves toward electrical centre |
| `+` | `PULSE_US 1510` | One jog in one direction |
| `-` | `PULSE_US 1500` | Return to the previous target |
| `OFF` | `OFF` | Pulses stop on D9. The external supply remains live. |

`PULSE_US` reports the pulse requested by the sketch. The three-wire connection gives no shaft angle, gripping force or finger-gap feedback. Closing serial can leave the last pulse active while the board stays powered without resetting. Switch off servo power and disconnect USB before handling the linkage.

## 4. Finger-gap calibration
{: #calibration}

1. Send `CENTER` with the shaft free. Once it settles, switch off power and unplug USB. Place both fingers near mid-travel and fit the horn and rod in that position. Check that both sliders move freely and clear your hands before powering up.
2. Jog from centre and note whether increasing pulse width opens or closes the fingers. At each settled position, use calipers to measure the inside gap. Approach the same command once from each direction to see backlash.
3. Widen `kMinUs` and `kMaxUs` gradually only after checking remaining travel. Keep working endpoints clear of hard stops and crank dead centres. Save the pulse-to-gap table. Slider travel changes with crank angle, so a single millimetres-per-microsecond scale can give a poor fit.

| Servo model / voltage | Command (µs) | Approach | Measured gap (mm) | Binding / backlash |
| --- | --- | --- | --- | --- |
|  | 1500 | From open |  |  |
|  | 1500 | From closed |  |  |

## 5. ROS integration and fault isolation
{: #bridge}

The planned gripper node runs on the Ubuntu 22.04 PC and owns the Uno’s USB serial port. It can map a requested opening through the calibration table and enforce limits before sending a firmware command. The downloadable sketch accepts bench jog commands only. Define an absolute-target command, disconnect behaviour and recovery conditions when implementing the bridge. Log requested gap, serial acknowledgement and independently measured gap separately. The D435i connects to the same PC through its own USB 3 cable. [Six-axis diagrams](../system-atlas/) · [D435i host checks](../hardware-resources/#usb-peripherals)

| Symptom | Check |
| --- | --- |
| No serial port on Ubuntu | Compare `lsusb` and `ls -l /dev/serial/by-id/` before and after plugging in the Uno. Some clones expose only `/dev/ttyUSB*` or `/dev/ttyACM*`. Check the data cable and device permissions. |
| Upload fails or no reply | Close the ROS node or serial monitor holding the port. Reopen the port, send `STATUS`, and check baud rate and line ending. |
| Replies arrive but the shaft stays still | Check that the reported pulse changes. With power off, verify SIG/D9 and common ground. Check voltage at the servo supply. Repeat unloaded to isolate a jammed linkage. |
