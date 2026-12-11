---
layout: handbook
lang: en
translation_key: electrical-architecture
title: Six-axis electrical architecture
nav_title: "Electrical architecture"
summary: Proposed 30 V single-chain power distribution, dual-camera USB interfaces, STM32 Nucleo servo control and 12-channel tactile acquisition.
section: Robot reference
subgroup: system
nav_order: 6.1
permalink: /guides/electrical-architecture/
---

**Design baseline — 11 Dec 2026.** This is the agreed architecture for the six-axis tabletop Remibot, not an as-built or safety-certified wiring drawing. It supersedes the earlier *proposal* for three motor power branches and the Uno-based integration proposal; the original five-axis report and Uno bench tutorial remain historical references.

<figure class="report-figure">
<a href="{{ '/assets/electrical-architecture-2026-12-11.svg' | relative_url }}"><img src="{{ '/assets/electrical-architecture-2026-12-11.svg' | relative_url }}" width="1200" height="760" style="height:auto" alt="30 V bench supply feeds MAB PDS; one joint power daisy chain, 12 to 5 V converter directly supplies the servo and Nucleo, Nucleo supplies 3.3 V tactile excitation and reads twelve ADC inputs. Independent Ubuntu PC connects cameras, CANdle and Nucleo by USB."></a>
<figcaption>Proposed six-axis electrical architecture. Power, data and safety paths are shown separately; select the figure to enlarge it. Grounds and pin assignments must be verified before wiring.</figcaption>
</figure>

## 1. Power distribution
{: #power}

| Source | Destination | Design value / role |
| --- | --- | --- |
| Adjustable laboratory DC supply | MAB PDS input | 30 V DC; 10 A nameplate assumption inherited from the earlier bench supply, not the commissioning current-limit setting |
| PDS PS | J1–J6 through one power daisy chain | 30 V nominal; PS switches/distributes the bus rather than regulating it |
| PDS IC | External buck converter | Isolated 12 V output, module rating to verify |
| 12 V → 5 V buck converter | STM32 Nucleo external supply input | 5 V, subject to board-specific power-source selection |
| Same buck converter, separate branch | Positional servo V+ | 5 V directly from the converter, **not through the Nucleo** |
| Nucleo regulated 3.3 V rail | Tactile voltage-divider network | 3.3 V excitation; share analog ground |
| Ubuntu PC, independently powered | D435i and wrist RGB camera | USB bus power; no connection from PDS 12 V to PC power input |

The PDS CTRL handles supervision and control. The PS board distributes the motor voltage; the IC board supplies isolated auxiliary power. A possible BR braking module must be identified from its markings and its regenerative-energy handling checked. The 30 V setting is a proposed operating point, not evidence that the full assembled system has been tested at 30 V.

### Joint chain capacity

The physical cable runs PDS → J1 → J2 → J3 → J4 → J5 → J6. Electrically all drives are in parallel across the same DC bus. The stated **0.5 A peak per joint** is a design input reported by the team; it must be confirmed as DC-bus current (not phase current) under simultaneous loaded motion.

| Segment | Sum of downstream peaks, assuming 0.5 A per joint |
| --- | ---: |
| PDS → J1 | 3.0 A |
| J1 → J2 | 2.5 A |
| J2 → J3 | 2.0 A |
| J3 → J4 | 1.5 A |
| J4 → J5 | 1.0 A |
| J5 → J6 | 0.5 A |

Joint-chain power at this assumed simultaneous peak is 30 V × 3 A = 90 W, excluding auxiliary power and conversion losses. The previously discussed 3.1 A connector-contact figure is a provisional catalog value, not an approved harness rating. A 3 A load leaves very little margin (about 3% against 3.1 A). Do not conclude that the chain is safe solely from this estimate. Verify the exact connector, mating contact, wire gauge, PCB pass-through rating, temperature derating, inrush and regenerative current. If the measured envelope or derated limit does not support a single chain with margin, revert to split power feeds. A 10 A supply limit does not protect a lower-rated downstream connector by itself.

## 2. Communication and control
{: #communication}

| Link | Interface | Function |
| --- | --- | --- |
| Ubuntu PC ↔ CANdle | USB data | Host interface to CAN-FD |
| CANdle ↔ PDS CTRL ↔ J1–J6 | One linear CAN-FD bus | Joint commands, drive feedback, PDS supervision; verify two physical end terminations |
| Ubuntu PC ↔ Intel RealSense D435i | USB 3.x | Fixed scene camera (eye-to-hand): RGB, depth, optional IMU |
| Ubuntu PC ↔ wrist RGB camera (Microdia, model to verify) | USB 2.0, if supported by the actual camera | Eye-in-hand close-up RGB stream |
| Ubuntu PC ↔ STM32 Nucleo | USB serial / virtual COM port | Gripper command and tactile samples; proposed ROS 2 bridge |
| Nucleo → positional servo SIG | Timer PWM | Position/opening command; check servo signal-level and pulse requirements |
| Tactile network → Nucleo | 12 analog ADC inputs | Independent taxel measurements |

The cameras and Nucleo have their own USB connections to the PC, not through CANdle. Confirm the adapter revision and power wiring from the [CANdle manual](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle/intro.html). Keep CAN-H/CAN-L as a continuous linear bus with short stubs; verify termination at the actual endpoints and unique drive IDs. The CAN-FD and power conductors may share the joint harness but have different electrical functions.

The Nucleo uses the buck's 5 V output in the proposed wiring. Verify the exact board's external-power jumper/selector and USB VBUS isolation to prevent backfeeding the host; alternatively use USB-only board power if compatible, while retaining the independent servo power branch. The servo and Nucleo share a signal reference (GND); route servo return current directly to the buck, not through MCU ground traces. Verify servo operation at 5 V, stall current, converter rating and PWM compatibility with 3.3 V logic before energizing.

## 3. Tactile fingers
{: #tactile}

Two fingers, six Velostat resistive taxels per finger, twelve independent analog channels. Each taxel uses an initial 10 kΩ reference resistor; tune it from the measured resistance range. The proposed circuit is repeated twelve times:

```text
Nucleo 3.3 V ── Velostat taxel ──●── 10 kΩ ── analog GND
                                │
                                └── ADC channel (0–3.3 V)
```

All taxels share the regulated 3.3 V excitation and analog ground, but each divider midpoint has its own ADC channel. The ADC input voltage must stay within the board's specified limits. No multiplexer or separate reading board is planned. At the ideal low-resistance limit, twelve 10 kΩ resistors draw at most approximately 3.96 mA from 3.3 V; this excludes other board loads. Confirm twelve available ADC-capable pins, conflicts with USB/UART and PWM, ADC reference, sampling time, filtering, and calibration on the specific Nucleo variant. Do not connect the tactile excitation to 5 V.

The proposed firmware timestamps/scans the channels and sends twelve values to the host via serial. Tactile readings indicate contact/relative pressure until calibrated; they are not yet a validated force measurement. ROS 2 topic names, packet format, sample rate and servo watchdog behaviour are implementation tasks, not existing interfaces.

## 4. Commissioning and open safety items
{: #validation}

- Identify the actual PDS PS/IC/BR modules and connector pinouts. Verify overvoltage threshold, inrush, regeneration handling and supply current limit. The bench supply may not absorb regenerated energy.
- Inspect and strain-relieve every joint connector. Measure peak and RMS DC-bus current and temperature during loaded simultaneous motion, including acceleration and deceleration; validate the single-chain decision against the derated ratings.
- Confirm the 12 V/5 V converter and wiring can supply the servo's measured or specified stall current plus MCU load; verify that PWM remains stable and the MCU does not brown out.
- Verify each USB device independently, then together; record camera serial numbers, negotiated USB speeds and timestamps. Calibrate eye-to-hand and eye-in-hand extrinsics.
- Check every ADC channel with known resistances, then calibrate taxels independently and test interference while the servo moves.
- Design and validate the hardware stop path independently of ROS and ordinary MCU software. PDS safety inputs alone do not establish certified STO. Prevent unexpected gravity-driven motion and address servo power isolation/retention, restart interlocking and appropriate overcurrent protection. Do not commission unsupported gravity-loaded joints by simply cutting power.

Related: [Hardware and documentation](../hardware-resources/) · [Control architecture](../control-architecture/) · [Gripper](../gripper/) · [Historical Uno servo bench test](../gripper-servo/) · [Safety](../safety/) · [MAB PDS manual](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/PDS/intro.html).
