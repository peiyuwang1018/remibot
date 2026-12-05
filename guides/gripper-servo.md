---
layout: handbook
lang: en
translation_key: gripper-servo
title: Arduino Uno gripper servo
nav_title: "Gripper servo (Arduino)"
summary: Wire a three-wire servo, jog the horn over USB serial and calibrate the gap between the fingers.
section: Learning
subgroup: hardware
nav_order: 13
permalink: /guides/gripper-servo/
widget: gripper-viewer
---

The six-axis gripper design uses one positional servo for both fingers. The horn acts as a crank and the connecting rod turns its rotation into slider travel. The arm can stay powered down throughout this bench test.

## 1. Wiring and power
{: #wiring}

Use an Uno R3-compatible board, a USB **data cable**, a three-wire positional servo and a regulated supply. The sketch targets the classic ATmega328P Uno. Check the board markings, servo model and connector pinout. Continuous-rotation servos interpret pulse width as speed and cannot use this opening calibration.

<figure class="report-figure">
<a href="{{ '/assets/gripper-wiring.svg' | relative_url }}"><img src="{{ '/assets/gripper-wiring.svg' | relative_url }}" width="800" height="310" style="height:auto" alt="PC USB to Uno, D9 to servo signal, external supply positive to servo V+, and one shared ground between supply, servo and Uno."></a>
<figcaption>The dot marks the common ground. Terminal positions in this schematic show electrical function. Use the servo datasheet for connector order and wire colours. Select the figure to enlarge it.</figcaption>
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

## 6. Mechanical design (5 Dec 2026)
{: #cad}

Peiyu finished the gripper CAD on 5 Dec (about 95 % on 4 Dec; the pin joints of the short connecting rods were the last part). The design follows the plan above: one positional servo in the central housing drives both fingers through a crank and two short connecting rods (the round parts between the fingers in the close-ups are the rod ends), and the fingers ride on two parallel linear guides. The fingers are ribbed printed shells with pads on the gripping faces (amber in the renders).

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1920" height="1080" aria-label="The finished gripper CAD: edges, hidden lines and shaded views from above and at an angle, an exploded view, the fingers on their linear guides, then the gripper on the arm" poster="{{ '/assets/gripper-cad-2026-12-05.jpg' | relative_url }}">
      <source src="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}">Gripper CAD, 5 Dec</a>
    </video>
  </div>
  <figcaption><b>The finished gripper CAD, 5 Dec.</b> From above and at an angle (edges, hidden lines, shaded), an exploded view in assembly order, the fingers on their two linear guides, then the gripper on the arm. Steps 01–05, 07 and 08 are cut from Fusion screenshots; the exploded view (06) is rendered from the STEP export. 18 s, no sound.</figcaption>
</figure>

The same STEP export can be turned and taken apart below. It has 110 parts: 33 designed or bought parts and 77 screws and nuts. Each of the four pin joints is a shoulder screw (MSB04-10) with a thrust bearing (5909K1) and a bronze bushing; hover their rows in the parts list to find them.

<figure class="tfig gview-fig">
  <div class="gview" data-model="{{ '/assets/gripper-model' | relative_url }}"></div>
  <figcaption><b>Gripper model, 5 Dec.</b> Explode it with the button or the slider. The parts come off in assembly order: screws, arm connector, fingers, crank and linkage with the pin joints, slider connectors, and last the carriages slide off the rails. Geometry from the Fusion STEP export (1.6 MB), loaded when you scroll here.</figcaption>
</figure>

<figure class="report-figure">
<a href="{{ '/assets/gripper-cad-2026-12-04-arm.png' | relative_url }}"><img src="{{ '/assets/gripper-cad-2026-12-04-arm.png' | relative_url }}" width="1097" height="812" style="height:auto" alt="Render of the five-axis arm with the gripper mounted at the wrist: base, shoulder, upper arm with belt drive, wrist actuator and the two-finger gripper pointing to the left."></a>
<figcaption>The gripper on the arm (CAD, 4 Dec).</figcaption>
</figure>

<figure class="report-figure">
<a href="{{ '/assets/gripper-cad-2026-12-04-front.png' | relative_url }}"><img src="{{ '/assets/gripper-cad-2026-12-04-front.png' | relative_url }}" width="771" height="644" style="height:auto" alt="Close-up render of the gripper from the wrist side: the central housing with the servo on top and the round wrist interface, two fingers on carriages running along two parallel linear guide rails."></a>
<figcaption>Gripper from the wrist side: central housing, servo and the two guide rails.</figcaption>
</figure>

<figure class="report-figure">
<a href="{{ '/assets/gripper-cad-2026-12-04-side.png' | relative_url }}"><img src="{{ '/assets/gripper-cad-2026-12-04-side.png' | relative_url }}" width="630" height="494" style="height:auto" alt="Close-up render of the two fingers from the front: ribbed black finger structures with amber pads, mounted on carriages of the two linear guides."></a>
<figcaption>The two fingers with their pads.</figcaption>
</figure>

| Item | Status |
| --- | --- |
| Overall CAD | complete (5 Dec) |
| Pin joints of the short connecting rods | drawn (5 Dec); the last open item on 4 Dec |
| Printing | after the design is frozen (board item *Print gripper components*) |
| Bench test | sections 1–4 of this page once the parts are printed |
