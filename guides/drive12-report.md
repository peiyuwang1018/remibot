---
layout: handbook
lang: en
translation_key: drive12-report
title: Drive 12 (J2) failure diagnosis (5 Dec 2026)
nav_title: "Drive 12 diagnosis (5 Dec)"
section: Experiments
nav_order: 19.5
permalink: /guides/drive12-report/
summary: "J2's drive (MAB MD20, CAN ID 12) is dark and missing from the bus. Measurements on 5 Dec show a healthy motor and healthy 12 V and 5 V rails on the drive board, but the microcontroller's 3.3 V rail is shorted to ground. MAB's assessment (8 Dec): overvoltage on the DC bus from regenerative braking, as the arm runs on a 24 V lab supply that cannot take energy back. What was measured, what it shows, and what has to change before a new drive goes in."
---

## 0. Summary
{: #summary}

| Item | Result |
| --- | --- |
| Symptom | Drive 12 (J2) does not answer on the CAN bus, also after a power cycle, and its status LED is dark. Drives 11, 13, 14 and 15 answer |
| History | Reset twice during forward drags of J2 on 3 Dec ([report](../teach-report/#run3)); gone from the bus since the evening of 4 Dec |
| Motor | Phase-to-phase resistance 2.0–2.2 Ω on all three pairs: windings symmetric, no open phase |
| Board | No burn marks. Supply reaches the board; the 12 V and 5 V rails are present |
| **Fault** | **The 3.3 V rail is shorted to ground**: 0 V at the capacitor next to the microcontroller and at all four test pads with the supply on, and a few tenths of an ohm to ground with the supply off. The microcontroller (STM32G474) has no supply, which explains the dark LED and the silent drive |
| **Cause (MAB, 8 Dec)** | **Overvoltage on the DC bus.** The damage (most likely a destroyed microcontroller) matches MAB's overvoltage destructive tests: the bus went above the 48 V maximum input. The drives brake regeneratively and push the energy back into the bus; the arm runs on a 24 V lab supply without PDS or brake resistor, which cannot take that energy, so the bus voltage rises. Fast braking of J2 with the arm's inertia during drag teaching fits ([section 5](#causes)) |
| Consequence | Before any drive is powered for motion again, the bus needs a way to absorb regenerated energy ([section 6](#next)); then repair or replacement by MAB. The other four drives shared the bus and are at the same risk. Five-axis tests stay paused; software work continues in the mock profile |

## 1. Background
{: #background}

- **3 Dec, 15:32 and 16:35.** During forward drags of J2 through about 1.1 rad, drive 12 stopped answering for 5.7 s and 1.8 s and came back with its position counter restarted, so it had reset. The bus was steady before each drop and only drive 12 was affected. Details and the list of possible causes: [drag-teaching report, section 4](../teach-report/#run3).
- **4 Dec, evening.** Drive 12 went silent again. After a full power cycle a bus scan listed only 11, 13, 14 and 15; drive 13 still answered, so the CAN chain through drive 12 worked. The idle supply current rose from 0.16 A to 0.20 A while drive 12 was missing. Five-axis tests were paused.

## 2. Measurements on 5 Dec
{: #measurements}

| Step | Conditions | Result |
| --- | --- | --- |
| Motor phase-to-phase resistance | supply off; multimeter, test-lead resistance not subtracted | 2.0–2.2 Ω on all three pairs (drive's own motor data: 1.8 Ω) |
| Status LED of drive 12 | supply on | dark |
| Visual inspection of the drive board | cover removed | no burn marks or discoloration |
| Voltage across C2 | supply on, probes on both ends of the capacitor | 12 V |
| Voltage across C1 | same | 4.9 V |
| Voltage across C4 | same | 0 V |
| P1–P4 and both ends of C4 | supply on, reference: the ground end of C1 | 0 V everywhere |
| 3.3 V rail to ground | supply off, ohmmeter between the ground end of C1 and C4 | a few tenths of an ohm once the reading settled: a dead short (a healthy rail reads hundreds of ohms or more) |
{: .test-record}

Measuring across a capacitor gives the voltage of the rail it decouples without a separate ground lead: most small capacitors on such a board sit between one supply rail and ground. The ground end of C1 is the end on which the black probe read +4.9 V.

## 3. The board
{: #board}

<figure class="report-figure">
<a href="{{ '/assets/drive12-board-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/drive12-board-2026-12-05.jpg' | relative_url }}" width="1100" height="1201" style="height:auto" alt="Photo of drive 12's round green board inside J2's housing, with four marks: 1, the supply leads soldered at the top edge under a blob of hot glue; 2, the square microcontroller in the middle; 3, a small round black inductor above it; 4, the three motor phase wires soldered at the left edge. A grey frame around the microcontroller area marks the detail shown in figure 2."></a>
<figcaption><b>Drive 12 with its cover removed (MAB MD20).</b> 1: supply leads, soldered under hot glue. 2: microcontroller STM32G474 (marking legible). 3: inductor of the 5 V step-down converter, with C1 beside it. 4: motor phase wires. Grey frame: detail in figure 2. Parts other than the microcontroller are identified by their appearance; there is no schematic.</figcaption>
</figure>

## 4. Supply rails
{: #rails}

<figure class="report-figure">
<a href="{{ '/assets/drive12-rails-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/drive12-rails-2026-12-05.jpg' | relative_url }}" width="1000" height="1000" style="height:auto" alt="Close-up of the area around the microcontroller with measured voltages: C2 12 V and C1 4.9 V in green; C4 next to the microcontroller 0 V and the four gold test pads P1 to P4 0 V in red; C3 grey, not measured."></a>
<figcaption><b>Measured rail voltages, supply on.</b> Green: present. Red: 0 V. Grey: not measured. C4 sits next to the microcontroller and is most likely one of its 3.3 V decoupling capacitors; P1–P4 are most likely the programming and test pads, of which one would normally carry 3.3 V.</figcaption>
</figure>

The chain from the input to the microcontroller works up to 5 V and stops there:

| Rail | Measured at | Value | State |
| --- | --- | --- | --- |
| Supply input | (inferred from the rails below) | present | ok |
| 12 V, probably for the gate drivers | C2 | 12 V | ok |
| 5 V from the step-down converter | C1 | 4.9 V | ok |
| 3.3 V for the microcontroller | C4, P1–P4 | 0 V; 0.x Ω to ground | **shorted** |
{: .notation}

What this rules out and what it does not:

- **Ruled out for the present state:** an open motor phase, a broken supply lead to the board, a dead step-down converter. The supply reaches the board, so the leads under the hot glue are not why the drive is dark now.
- **Decided:** the 3.3 V rail is shorted to ground. The regulator may well be intact; it cannot raise a rail that reads a few tenths of an ohm. The higher idle current since 4 Dec (+0.04 A) fits a regulator working into a short at its current limit, but that is an interpretation, not a measurement.
- **Not yet known:** which part is shorted. Candidates are the parts on the 3.3 V rail: the microcontroller, the CAN transceiver, or one of the small ceramic decoupling capacitors. Ceramic capacitors crack when the board is bent or shaken and then short, often intermittently at first.
- **Not explained:** why the drive reset twice during forward drags on 3 Dec, and how the 3.3 V part was damaged. Possible causes in [section 5](#causes).

## 5. Possible causes
{: #causes}

**Update 8 Dec.** MAB's electronics team recognised the damage pattern from their overvoltage destructive tests, which moves hypothesis 4 from *unlikely* to the leading explanation; our estimate that had ruled it out was wrong (below). We also confirmed that the arm has never been connected to a PDS: it runs from a 24 V lab supply, although the lab owns a complete PDS set; it was never integrated because it seemed to have problems last semester. Hypotheses 1 and 2 may still have contributed, but they are no longer needed to explain the failure.

The rest of this section is inference from the history of the arm; none of it has been measured yet.

Three facts single out J2. Its leads carry the most strain: the cables from the base cross the shoulder, which turns with the whole arm hanging from it, and the cable from drive 12 to drive 13 crosses J2 as well. It is the only joint whose leads were reworked: after the CAN break of 29 Nov, traced to the J2 port under cable pull, the leads were soldered directly to the board and covered with hot glue (mark 1 in figure 1), which leaves the joints under load and out of sight. And it moved the most during drag teaching: J2 was dragged fastest, triggered most catches, and fell once on 3 Dec when the supply was cut by hand.

<div class="hypo-list">
<div class="hypo"><div class="hypo-head"><span class="hypo-n">1</span><span class="hypo-title">Reworked leads that open intermittently under strain, most likely the ground lead</span><span class="hypo-meter" aria-label="Plausibility: possible contributor"><i class="on"></i><i class="on"></i><i></i><i></i><em>contributor?</em></span></div><div class="hypo-body"><div><span class="hypo-k">Explains</span>why only J2; the CAN break at the J2 port on 29 Nov; resets at the same J2 angle on 3 Dec; why only the 3.3 V parts failed (below)</div><div><span class="hypo-k">Does not explain</span>—</div></div></div>
<div class="hypo"><div class="hypo-head"><span class="hypo-n">2</span><span class="hypo-title">A cracked ceramic capacitor, or solder debris from the rework, on the 3.3 V rail</span><span class="hypo-meter" aria-label="Plausibility: possible contributor"><i class="on"></i><i class="on"></i><i></i><i></i><em>contributor?</em></span></div><div class="hypo-body"><div><span class="hypo-k">Explains</span>resets during motion that later became a permanent short</div><div><span class="hypo-k">Does not explain</span>why the resets came at the same angle</div></div></div>
<div class="hypo"><div class="hypo-head"><span class="hypo-n">3</span><span class="hypo-title">Electrostatic discharge during drag teaching</span><span class="hypo-meter" aria-label="Plausibility: low"><i class="on"></i><i class="on"></i><i></i><i></i><em>low</em></span></div><div class="hypo-body"><div><span class="hypo-k">Explains</span>a failed CAN transceiver, which typically shorts its supply</div><div><span class="hypo-k">Does not explain</span>why J2, why that angle</div></div></div>
<div class="hypo"><div class="hypo-head"><span class="hypo-n">4</span><span class="hypo-title">Regenerative braking pumps the DC bus above 48 V (lab supply, no brake resistor)</span><span class="hypo-meter" aria-label="Plausibility: highest (MAB, 8 Dec)"><i class="on"></i><i class="on"></i><i class="on"></i><i class="on"></i><em>highest (MAB)</em></span></div><div class="hypo-body"><div><span class="hypo-k">Explains</span>the damage pattern (as in MAB's overvoltage tests); why J2, the joint that brakes the most energy; why during drags and catches; the resets on 3 Dec as earlier, smaller overshoots</div><div><span class="hypo-k">Does not explain</span>— (the bus voltage was never measured)</div></div></div>
</div>

**Why hypothesis 1 would hit the 3.3 V parts.** If the drive's supply lead opens for a moment, the microcontroller loses power and resets, as seen on 3 Dec. If it is the **ground** lead that opens while the CAN lines still connect drive 12 to its neighbours, the board's ground floats up and its supply current looks for another way back to the supply. The way available is through the CAN interface: the transceiver and the protection diodes of the microcontroller's pins, all on the 3.3 V side. The 12 V and 5 V stages are not in that path. Each time the contact closes again, the drive is in effect plugged in live, which adds voltage spikes. Repeated, this would end with a damaged 3.3 V part and a shorted rail, which is what was found.

**Hypothesis 2** is the classic failure of ceramic capacitors on a board that is flexed or shaken: a crack that first shorts now and then, resetting the microcontroller each time, and later for good. Solder balls or wire strands left from the rework and moving with the joint would behave the same way.

**Hypothesis 4, and why we first ruled it out.** Our first estimate said: back-driven at 36:1 and the joint speeds seen, J2's motor generates only a few volts to about ten volts, far below 24 V, and an overvoltage would first damage the 12 V and 5 V stages. Both arguments were wrong. The first considers only a motor turning a passive drive. An MD drive brakes actively: its inverter works as a boost converter and pushes the kinetic and potential energy of the arm back into the DC bus whatever the back-EMF; [MAB's safety page](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/safety.html) describes this recuperation and warns that it can be dangerous in systems not prepared for it. The second was a guess; MAB's destructive tests show the microcontroller failing.

Where the energy goes: a lab supply delivers current but cannot take any back (one quadrant), so regenerated energy can only charge the bus capacitors, and their voltage rises. Raising a capacitance *C* from 24 to 48 V takes ½*C*(48² − 24²) = 864 *C* J; with a few hundred microfarads on the bus (assumed, not known) that is a few tenths of a joule. Catching the arm after it has dropped 0.1 m returns about 1.5 J of potential energy alone. During drag teaching the controller caught J2 many times, and once after a fall on 3 Dec ([report](../teach-report/#run3)), so one catch is enough. MAB's safety page names three remedies for supply-powered systems: a two-quadrant supply, a voltage chopper, or a PDS with its brake resistor module.

## 6. Next steps
{: #next}

0. **Bus protection first (8 Dec).** No drive is powered for motion again until the DC bus can absorb regenerated energy. The lab owns a complete PDS set, so the plan is to check that it works (it seemed to have problems last semester) and connect the arm through it, with the brake resistor module on the power stage's BR port (the other options would be a two-quadrant supply or a voltage chopper). Until then no drag teaching, no impedance mode and no fast stops. Ask MAB which option suits five drives on a 24 V lab supply, and whether the drives log overvoltage events that would show whether drives 11, 13, 14 and 15 were also exposed. After fitting it, watch the bus voltage with an oscilloscope during a catch.
1. **MAB.** (Done 7 Dec; answer 8 Dec: overvoltage, see the summary.) Send this report with the 3 Dec timeline: two resets during motion, then missing from the bus with a higher idle current; windings fine; 12 V and 5 V present; 3.3 V rail shorted to ground (a few tenths of an ohm). Firmware v2.5.4. Ask for repair or replacement, and whether they have seen 3.3 V shorts on the MD20.
2. **Cheap checks before the drive goes to MAB** (supply off):
   - Loosen the hot glue over the leads with isopropyl alcohol and inspect every joint under a magnifier for cracks; look around the microcontroller for solder balls or wire strands. A cracked ground joint would make hypothesis 1 very likely.
   - Measure the resistance between drive 12's ground and drive 13's ground while turning J2 slowly through its range. It should stay near 0 Ω; any jump marks the break.
   - Check whether the CAN connector carries a ground pin; this decides how current would flow if the supply ground opened.
3. **Finding the shorted part** is MAB's job and needs care: the usual method feeds a current-limited supply into the rail and looks for the part that warms up. A replaced microcontroller would also need MAB's firmware and calibration.
4. **Before fitting a repaired or new drive:** replace the soldered leads at J2 with proper connectors, or re-solder them with real strain relief and enough cable slack across the joint, so that the next drive is not exposed to the same interruptions. Check drive 13's leads too, since its cable also crosses J2. Avoid cutting the supply while the arm is moving.
5. **Do not** connect a programmer to the test pads to erase or flash the microcontroller: that would remove MAB's firmware and calibration. A read-only connection test is possible once 3.3 V is back, but is better left to MAB.
6. Five-axis tests stay paused. The mock profile runs the console, MoveIt and the teach controller without drives.
