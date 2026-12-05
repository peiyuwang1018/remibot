---
layout: handbook
lang: en
translation_key: teach-report
title: Drag teaching on the arm (3 Dec 2026)
nav_title: "Drag teaching (3 Dec)"
section: Experiments
nav_order: 19
permalink: /guides/teach-report/
summary: Three drag-teaching runs on the five-axis arm through the console. J3 went limp at its drive's position limit, and J2's drive dropped off and reset in the middle of a drag. Timeline, evidence, what the software did, and what is still open.
---

## 0. Summary
{: #summary}

| Item | Result |
| --- | --- |
| Question | Does drag teaching from the console work on the real arm: enter, drag, record, exit? |
| Code | Branch `feat/impedance-control`: `ebaf2d1` at the start, then `01160b2` (launcher), `6ede610` and `e0d3214` (ranges), `55a2581` (Shut Down button, light theme, degrees) |
| Run 1 (14:30) | Entry, drag, recording and exit worked. The drag ranges were too tight |
| Run 2 (15:13) | J3 touched the position limit stored in its drive. From then on the drive ignored every command and only braked; Exit Teaching ended in ESTOP. Fixed: the ranges now stay inside the drive limits |
| Run 3 (15:32) | **J2's drive (ID 12) stopped answering for 5.7 s and came back reset.** J2 fell forward; the supply was cut by hand. Cause of the reset still open |
| Same state twice | After the limit (J3) and after the reset (J2), the drive applied no torque of its own and braked at about 12 N·m per rad/s. That is why both joints crept slowly in one direction and could hardly be pulled back by hand |
| Software gaps | A drive that answers but ignores its commands goes unnoticed. When one drive is lost, the teach controller stops publishing, so the other joints are not held |
| Procedure guide | [Drag teaching](../drag-teaching/), test record in section 4 |

## 1. What drag mode does
{: #setup}

All five drives run in IMPEDANCE mode. While dragging, the spring stiffness K is 0 on J1–J4, and the drive only adds a feedforward torque: the gravity model, plus 70 % of the measured Coulomb friction in the direction of motion, plus a damping term. Past the end of a joint's range a soft wall pushes back. Past the wall, or faster than `max_speed` (0.8 rad/s on J2 and J3), the controller *catches* the arm: a stiff spring holds every joint for 1.5 s, then drag resumes. Settings: `scripts/impedance_test.yaml`.

## 2. Run 1 (14:30)
{: #run1}

Everything worked, but the drag box from the 2 Dec bench test was too small: in the 69 s recording `teach_20261203_143319`, J2 was against its wall for 36 s and was caught five times, J3 five times, J4 twice. The ranges were widened using a self-collision scan of the URDF meshes, with J4's lower end following J3.

## 3. Run 2 (15:13): J3 limp at its drive limit
{: #run2}

Symptoms: J3 "stopped moving" and could hardly be pulled back by hand, J2 got hard to drag, and Exit Teaching ended in ESTOP with `tracking error … rad`.

1. At 40 s, J3 reached +2.127 rad. That is the position limit `set_hardware_limits.py` writes into the drive (95 % of the software band). The widened range had put J3's wall at 2.10 and its catch point at 2.16, beyond that limit.
2. From then on drive 13 still answered on the bus but no longer executed any command. Before 40.1 s its measured torque followed the commanded feedforward (fit: 0.95 × command, R² 0.79). From 40.2 s to the end of the run it followed only the speed, −11.6 N·m per rad/s, with 0.05 × command (R² 0.92). At 40.3 s, standing still, it gave 0.02 N·m where 0.59 was commanded, and the 25 N·m/rad catch spring at 43.3 s had no effect. J3 therefore sank under gravity until the braking plus friction balanced its weight, at a steady 0.03–0.04 rad/s, went through its lower wall down to 0.006 rad, and resisted the hand just as strongly when pulled back.
3. Below its catch point, J3 was re-caught every 1.5 s, and each catch also holds J2. That was "J2 hard to drag".
4. On exit, J3 could not follow the return path. The 0.3 rad tracking check held the arm and the state manager latched ESTOP.

Reading the drive after the run (`candletool md -i 13 info`) confirmed the stored limits, −0.01 to 2.12745 rad. It showed no error, but it was read after the supply had been switched off, which clears the error registers. MAB's documentation lists `ERROR_POSITION_OUTSIDE_LIMITS` but does not say what the drive does when it is set; this run shows it: it stops executing commands and brakes (section 4.2 for the braking).

**Fix (`e0d3214`).** Every drag range plus its catch margin must stay 0.03 rad inside the drive limits; this is checked when the settings load. J3 0.20–2.00, J4 −1.65–1.00. A catch that does not bring the joint back now holds the arm and names the joint, instead of catching again and again.

## 4. Run 3 (15:32): J2's drive reset during a drag
{: #run3}

Recording `teach_20261203_153209`. Times below are seconds from the start of that recording.

### 4.1 Timeline
{: #timeline}

| Time (s) | What happened |
| --- | --- |
| 116.5–118.0 | A catch held J2 at 0.857 rad for 1.5 s, then released it back to drag (K = 0) |
| 118.0–118.6 | J2, J3 and J4 moved forward together, J2 at a steady 0.58 rad/s. Drive 12's measured torque still matched the command |
| **118.61** | **Last answer from drive 12**: J2 at 1.096 rad, −0.8 N·m (limit 2.55 rad, torque clamp 6 N·m). `candle_md_node` then logged "Failed to set Motion Command for drive with ID: 12" 15 times |
| 118.97 | State manager: drive 12 silent for more than 0.3 s → ESTOP |
| 119.02 | HOLD requested. It never reached the drives (section 4.4) |
| 119.23 | Teach controller: feedback lost → FAULT |
| **124.31** | **Drive 12 answered again, with its position restarted at about 0.175 rad** (one motor turn, 2π/36) instead of continuing from 1.096. The drive had lost power or reset |
| 124–136 | J2 sank forward at 0.10–0.15 rad/s with no command from us |
| ~141 | Supply cut by hand |
{: .test-record}

<figure class="report-figure">
<a href="{{ '/assets/j2-drive-reset-2026-12-03.svg' | relative_url }}"><img src="{{ '/assets/j2-drive-reset-2026-12-03.svg' | relative_url }}" width="800" height="540" style="height:auto" alt="Three panels over 114 to 142 s. J2 angle rises to 1.10 rad, then a grey gap from 118.61 to 124.31 s with no data, then a dashed line starting near 0.18 rad and climbing to 0.98 rad. J2 speed reaches 0.58 rad/s just before the gap and stays at 0 to 0.15 rad/s afterwards. J2 torque follows the commanded feedforward before the gap; afterwards it is negative while the joint moves, between −1 and −2 N·m, and near zero once it stops."></a>
<figcaption>J2 around the drop. Grey: drive 12 silent. Dashed: after the reset, measured from a new zero, so the angle is not comparable with the solid part. Orange: commanded feedforward torque (no commands were sent after 118.9 s).</figcaption>
</figure>

### 4.2 Evidence
{: #evidence}

- **It was a reset, not a short CAN dropout.** A drive that only loses CAN keeps counting its position. Drive 12 came back counting from near zero. The MD20 on this arm has no output encoder (`auxiliary encoder: NONE`), so after any power-on or reset its position counts from where the motor shaft happens to stand. J2's zero is lost until the next Initialize at the home markers.
- **The drive was working normally until its last frame.** Measured torque followed the command, including the friction term switching sign. There was no high current: 0.8 N·m on the joint is about 0.2 A in the motor.
- **After the reset the drive gave no torque of its own.** From 124 s, J2's torque is proportional to its speed, −11.9 N·m per rad/s (fit over 938 samples), the same as J3 in run 2 (−11.6). This is what a motor does when its windings are shorted: the back-EMF drives a current that brakes it. An estimate from the drive's own data (torque constant 0.11 N·m/A, phase resistance 1.8 Ω, ×36² through the gearbox) gives 9–13 N·m per rad/s. So J2 sank slowly instead of falling freely, and pulling it back at 0.2 rad/s already takes about 2.4 N·m on top of gravity and friction.
- **The bus was not congested before the drop.** `md_node` talks to the drives one after another, each read and write waiting for its answer. Its timer asks for 200 Hz, but the loop measured 73 Hz in both runs (median 13.7 ms, 99 % below 20 ms, longest 23 ms), steady and without spikes up to the last frame of drive 12. Once a drive is silent every exchange with it waits for a timeout and the loop stretches to about 52 ms (about 210 ms with all five silent): slower updates for the healthy drives are a consequence of a lost drive, not its cause. The drives' CAN watchdog is 100 ms, so two silent drives at once would come close to it.
- **Only drive 12 dropped, once.** The other four drives answered throughout, and there was no earlier warning for drive 12 in the whole recording.

**Readback after the power cycle** (`candletool md -i 12 info`, 15:52): every error field 0x0 (encoder, calibration, bridge, hardware, communication, motion), MOSFET 34 °C, motor 29 °C, CAN watchdog 100 ms, limits −0.03 / 2.55 rad, firmware v2.5.4. This does not clear the drive: a power cycle also clears its error registers, so any record of the event was already gone.

### 4.3 Possible causes
{: #causes}

| Cause | Fits the data? | How to check |
| --- | --- | --- |
| Shared power or CAN wiring | Unlikely: the other four drives stayed up | — |
| Drive 12's own connectors or their solder joints | Possible, if the break only reaches drive 12 | Inspect; gently move the cable while the drive is powered and idle |
| Short in J2's motor phase wires | Possible only as a short: an open phase would cost torque, not reset the drive. The current stayed low to the last frame | Supply off: phase-to-phase resistance (three equal values) and phase-to-housing (open), while moving the cable through J2's range |
| Drive 12 itself (supply stage, firmware) | Possible | Swap test, or ask MAB about resets with firmware v2.5.4 |

A useful test once the wiring has been measured: hold the arm, drive J2 slowly through its whole range in position mode, and watch whether drive 12 drops at the same angle again.

### 4.4 What the software did
{: #software}

The protections worked as designed: drive silent for 0.3 s → ESTOP, and the reset path requires a new Initialize. In run 2 they could not have fired: drive 13 kept answering, only it no longer obeyed. They could not stop J2: when its drive does not answer, nothing can hold it except hardware.

**The gap.** When any drive goes silent, the teach controller stops publishing altogether. The HOLD requested at 119.02 s was never sent, so J1, J3 and J4 kept executing the last drag command (K = 0 plus a fixed gravity torque) for the 22 s until the supply was cut. Those joints were effectively not held. Fix (written 3 Dec evening, offline tests only): as soon as one drive is lost, the remaining joints are held with the stiff spring at their last measured position and that command keeps being sent ([Drag teaching, safety rule 6](../drag-teaching/#safety)).

**Second gap: a drive that answers but does not obey.** The measured torque is the drive's own output, so it should equal the control law (feedforward + K × position error − D × speed) whatever the hand does. A residual above a few tenths of a N·m that lasts 0.3 s means the drive is not executing its commands; it would have flagged J3 at 40.3 s. The same check now runs in the teach controller and is treated like a lost drive (written 3 Dec evening, not yet on the arm).

### 4.5 The same reset again (16:35)
{: #second-reset}

Session `2026-12-03T16-26-44`, recording `teach_20261203_163559`. Drive 12 went silent at 16:35:58.66 and answered again 1.8 s later with its position restarted near zero: the same reset. It again came during a drag with J2 moving forward:

| | Run 3 (15:32) | 16:35 |
| --- | --- | --- |
| J2 at the last frame | 1.096 rad | 1.159 rad |
| J2 speed | +0.58 rad/s | +0.50 rad/s |
| J2 torque | −0.8 N·m | −0.7 N·m |
| Bus loop before the drop | steady, 13–20 ms | steady, 13–20 ms (one 42 ms gap at the drop) |
| Back after | 5.7 s | 1.8 s |
{: .test-record}

Both resets happened at nearly the same J2 angle, moving forward. The arm passed J2 = 1.10 rad forward at similar speeds 40 times in the three recordings, so the angle alone does not trigger it. It does point to something mechanical that is strained in that part of J2's range, such as the cable from drive 12 to drive 13, which crosses J2, or drive 12's connectors. The bus runs 11 → 12 → 13 → 14 → 15 and only drive 12 reset, so a break in the shared line is still unlikely.

**Check:** supply on, stack stopped (drives idle and braking), move J2 slowly by hand through 0.9–1.3 rad while watching drive 12 (`watch -n 0.5 candletool md -i 12 info`) and the cable at drive 12. Then measure J2's phase wires as in section 4.3.

### 4.6 Two false stops in the same session
{: #false-stops}

- **16:31:36, "joint3 did not follow the catch".** J3 was caught below its range and the hand then lifted it to 0.238 rad, past the 0.200 target. The check measured distance from the target in both directions. It now counts only the shortfall towards the target.
- **16:32:28, "joint2 moved 0.039 rad right after set_mode POSITION_PID".** At the end of the exit the stiff spring left J2 at +0.040 rad, held there by static friction (30 N·m/rad × 0.04 rad = 1.2 N·m, inside J2's friction band). The watch compared J2 with home, not with where it was when the mode changed. It now compares with the position at the moment of `set_mode`.

Both drives obeyed their commands throughout (measured torque within 0.2 N·m of the control law). Fixed in the teach controller with offline tests; not yet on the arm.

## 5. Why a fast drag stalls
{: #fast-drag}

The operator noticed that dragging J2 or J3 quickly makes the arm stick for a moment, and that the unpowered arm does the same.

- **Powered:** above 0.8 rad/s on J2 or J3 the controller catches the arm for 1.5 s. That is the stall. Run 3 had six catches.
- **Unpowered:** a motor turned by hand acts as a generator, and its windings brake it. The braking torque at the joint grows with the square of the gear ratio, so the 36:1 J2 and J3 brake about 13 times harder than the 10:1 wrist joints (36² / 10²). The −11.6 and −11.9 N·m per rad/s measured on the idle J3 and J2 above are this effect.

Two options for the powered case, decided after the J2 question is closed: raise `max_speed` on J2/J3 to 1.2 rad/s, or replace the hard speed catch with damping that grows with speed.

## 6. Next steps
{: #next}

1. Measure J2's phase wires and drive 12's connectors (section 4.3); repeat the slow full-range move. *5 Dec: windings fine, but drive 12's 3.3 V rail is shorted to ground; see the [drive 12 diagnosis](../drive12-report/).*
2. Try the lost-drive handling on the arm (written, offline tests pass): hold the remaining joints when a drive is lost, and treat a drive whose torque does not follow the control law as lost.
3. Initialize at the home markers before the next run (J2's zero is lost).
4. Still untested from the [test record](../drag-teaching/#test): ESTOP while teaching, replay, Shut Down on the arm, the MoveIt TOTG warning.
