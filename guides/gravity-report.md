---
layout: handbook
lang: en
translation_key: gravity-report
title: Gravity and friction report (2 Dec 2026)
nav_title: "Gravity & friction (2 Dec)"
section: Experiments
nav_order: 18
permalink: /guides/gravity-report/
summary: How the gravity model and the two-sided holding test work, what the first hardware run showed, how friction became visible, and the plan for friction identification and impedance control.
---

## 0. Summary
{: #summary}

| Item | Result |
| --- | --- |
| Question | Does the URDF gravity model predict the torque the arm needs to hold still, and what else is in that torque? |
| Experiment | `scripts/gravity_hold_test.sh`, run `2026-12-02T16-16-57`, four poses from prep to over_pot, each approached from above and from below |
| Code | Branch `feat/gravity-compensation`, commits `4e72261` (test) and `c8dd1f8` (Ctrl-C and registration fixes); model in `scripts/gravity_model.py` since `632f518` |
| Gravity | Shape correct. J2: measured ≈ 1.45 × model + 0.22 N·m (residual < 0.03 N·m). J3 ≈ 1.3 × model |
| Friction | Static friction of 0.6–1.35 N·m on J2 and about 0.45 N·m on J3, the same size as gravity |
| Earlier puzzle | “J2 holds 3.6 × the model at prep” was static friction from a single approach direction |
| Next | Confirm the missing mass, identify friction with velocity sweeps, then impedance mode with gravity and friction feedforward |

## 1. What the drives measure
{: #measurement}

All five joints run in the MD drives' `POSITION_PID` mode. In a hold, the position and velocity loops raise the motor current until the joint stops moving. The drive reports that output as torque in `/md/joint_states.effort`: q-axis current × motor torque constant × the actuator's internal gear ratio, i.e. on the actuator output. This estimate ignores gearbox efficiency; a commonly quoted accuracy for current-based torque is about 5 %.

`motor_config.yaml` maps actuator values to the URDF joint:

```
q_actuator  = direction · q_joint / gear_ratio
tau_joint   = direction · tau_actuator / gear_ratio
```

Only J4 has an external ratio (1.5) and direction −1. All numbers in this report are joint side.

## 2. The gravity model
{: #model}

`scripts/gravity_model.py` uses only the Python standard library, so it runs on the lab PC, the Mac and in tests without ROS.

1. **Parse the URDF.** For every link: mass and centre of mass (`<inertial>`); for every joint: parent, child, origin (xyz, rpy) and axis. Fixed joints are folded into their parent.
2. **Forward kinematics.** For given joint angles it chains the origin transforms and the joint rotations (axis–angle) from `base_link` outwards. That yields each joint's origin `o_j` and axis `z_j`, and each link's centre of mass `c_i`, all in the base frame.
3. **Holding torque.** Joint *j* carries every link *i* behind it (its subtree). Each such mass pulls with force `m_i · g` at `c_i`, which produces a torque about the joint axis. The motor must supply the opposite torque:

   ```
   tau_j = − Σ_{i ∈ subtree(j)}  m_i · ( z_j × (c_i − o_j) ) · g        with g = (0, 0, −9.81) m/s²
   ```

   This is the static part of the robot's equation of motion, `τ = M(q)q̈ + C(q,q̇)q̇ + g(q) + τ_f`, with q̈ = q̇ = 0 and without friction. It equals the gradient of the potential energy, `g(q) = ∂V/∂q`; the offline tests check exactly that with central differences.
4. **Payloads.** `--payload link:mass:x,y,z` adds a point mass to any link, which section 5 uses to test the missing-mass hypothesis.

The current URDF has 1.53 kg in total (1.30 kg moving). J1 has a vertical axis, so its gravity torque is always 0; J4 and J5 carry little load.

## 3. The two-sided holding test
{: #method}

### Why one hold is not enough

A gearbox holds a load by friction as well as by the motor. When the joint is at rest, any motor torque inside a band around gravity keeps it still:

```
g(q) − F_s  ≤  tau_measured  ≤  g(q) + F_s        (F_s: static friction)
```

Where inside the band the drive ends up depends on how the joint arrived. Coming from **above** (moving in −q), friction opposes the motion and helps the motor, so the joint stops near `g − F_s`. Coming from **below**, it stops near `g + F_s`. One hold therefore measures gravity plus an unknown share of friction.

### What the script does

`scripts/gravity_hold_test.py` approaches every hold pose twice and takes

```
gravity estimate  = (tau_from_above + tau_from_below) / 2
friction band     = |tau_from_below − tau_from_above| / 2
```

The mean is unbiased if friction is symmetric. The band is a lower bound for F_s, because the controller may settle inside the band before reaching its edge.

The run, in order:

1. Starts `md_node`, registers drives 11–15 (up to three attempts), checks for 2 s that the arm rests, and after the operator's Enter zeroes all drives at the home markers, sets `POSITION_PID`, commands 0 and enables. This is the same as `motor_init.py`.
2. Moves along `scripts/gravity_hold_poses.yaml`: home → prep → turn J1 at prep (the only pose where J1 may turn safely) → reach towards over_pot in three steps. Each move follows a cosine profile, so velocity starts and ends at zero and peaks at 0.2 rad/s.
3. For each hold pose: move to pose + 0.08 rad on J2–J4, return, wait 2 s, average 3 s; then the same from −0.08 rad.
4. Returns the same way and disables after a second Enter.
5. Fits, per joint, `scale = Σ(mean · model) / Σ(model²)` (least squares through the origin) and reports the mean band.

Safety: it aborts on lost feedback (0.3 s), a tracking error above 0.3 rad for 1 s, or a stall above 10 N·m. The arm is then held in place, and the operator chooses between a slow return home and disabling. The pure parts (route, profile, statistics) have 11 offline tests, and a simulated `md_node` ran the whole sequence including an abort.

## 4. Results
{: #results}

<figure class="report-figure">
<a href="{{ '/assets/gravity-hold-2026-12-02.svg' | relative_url }}"><img src="{{ '/assets/gravity-hold-2026-12-02.svg' | relative_url }}" width="800" height="350" style="height:auto" alt="Two panels. J2: the URDF model falls from +0.61 to −1.50 N·m across the four poses; measured means follow it from +1.11 to −1.94 N·m, with ranges of 1.2 to 2.7 N·m between the two approaches. J3: model about 0.73 N·m everywhere, measured means about 0.95 N·m, ranges about 0.9 N·m."></a>
<figcaption>Holding torque per pose. Blue: URDF model. Orange dots: mean of both approach directions. Light bars: from-above to from-below value; half their length is the friction band.</figcaption>
</figure>

| Pose | J2 model | J2 from above | J2 from below | J2 mean | J2 band | J3 model | J3 mean | J3 band |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| prep_turned | +0.61 | −0.24 | +2.46 | +1.11 | 1.35 | +0.75 | +0.91 | 0.41 |
| reach_33 | −0.06 | −0.45 | +0.71 | +0.13 | 0.58 | +0.75 | +0.94 | 0.52 |
| reach_67 | −0.79 | −1.55 | −0.35 | −0.95 | 0.60 | +0.73 | +0.99 | 0.46 |
| over_pot | −1.50 | −2.75 | −1.14 | −1.94 | 0.80 | +0.70 | +0.96 | 0.44 |

J4 stayed within ±0.1 N·m of its small model value. J5 read 0. J1 read a constant +0.65 N·m in all eight holds (section 6).

## 5. Gravity: what fits and what is missing
{: #gravity}

**Shape.** A straight line through the four J2 means gives `measured ≈ 1.45 · model + 0.22 N·m` with residuals below 0.03 N·m. The measured torque changes sign where the model does, between prep and reach_33. Joint axes, directions and the arrangement of the masses are therefore right; the magnitude is too small.

**Scale.** J3 is about 1.3 × the model at every pose. Its model torque hardly changes along this route, so its scale and an offset cannot be separated from these four poses.

**Missing-mass hypothesis.** A grid search over one extra point mass (link, mass, position) finds that **0.4 kg on `link3` at x = 0.04 m** brings the RMS error over J2–J4 from 0.24 to 0.07 N·m. Cables, connectors, screws, motor housings and the end piece can easily add that much to the forearm. Two other explanations remain open: a torque scale error in the drives, and the 0.22 N·m offset on J2, for example from cable tension. They are separated by:

- weighing the forearm assembly and comparing it with the URDF masses of `link3` to `link5`;
- the known-mass test in section 6 of [Evaluate gravity compensation](../gravity-compensation/): a known mass at a known point must change the torque by the model's Δ, independent of the URDF.

Until one of them confirms it, the URDF stays unchanged.

## 6. How the friction became visible
{: #friction-seen}

Three observations, all in the same run:

1. **The two approaches disagree by far more than noise.** At prep J2 held −0.24 N·m from above and +2.46 N·m from below, at the same commanded angle. Gravity is the same in both holds, so the 2.7 N·m difference can only come from friction (band 1.35 N·m).
2. **It explains the earlier puzzle.** On 29 Nov J2 held 2.1–2.4 N·m at prep after the move up from home, which is an approach from below. That was gravity plus static friction, not 3.6 × gravity.
3. **J1 holds torque without gravity load.** J1 turned from 0 to 1.867 and then held a constant +0.65 N·m while the other joints moved. Its axis is vertical, so either the position loop kept the friction from that rotation, or a cable pulls. Approaching 1.867 from the other side separates them: only friction changes sign.

**J1 also has visible backlash** (reported by the operator on 2 Dec): its timing belt is not tensioned well enough. The motor encoder cannot see it, because the drives have no output encoder. Backlash itself transmits no torque, so the constant 0.65 N·m is more likely bearing or belt friction, or a cable. J1 is the joint most exposed to backlash, since no gravity load presses its gears to one side; 1° of play is about 9 mm at 0.5 m radius. It can be measured without extra sensors: hold J1 enabled, move the arm by hand and measure the play at a known radius, or reverse J1 during the friction sweep and read the motor angle over which the torque stays near zero. **Update, 2 Dec afternoon:** the operator re-tensioned the belt and the play is much smaller. Each actuator's own gearbox still has a little backlash; the friction sweep reports it on every joint as part of the reversal travel.

The bands (J2 0.6–1.35 N·m, J3 about 0.45 N·m, J4 about 0.05 N·m) are as large as the gravity torques. Gravity compensation alone will therefore not make the arm feel light.

## 7. Plan: friction identification
{: #friction-plan}

**Model per joint and direction**

```
tau_f(v) = F_c · tanh(v / v_ε) + F_v · v  [+ (F_s − F_c) · exp(−(v / v_s)²) · tanh(v / v_ε)]
```

`F_c` Coulomb friction, `F_v` viscous coefficient, optional Stribeck term for the low-speed rise to `F_s`. `tanh(v / v_ε)` with v_ε ≈ 0.02 rad/s replaces the sign function, so the feedforward does not chatter around zero speed. The parameters are fitted separately for positive and negative motion, because gearboxes are often asymmetric.

**Experiment (one joint at a time, others held)**

1. Hold all joints at prep turned.
2. Move the tested joint at a constant speed across a range around prep (J2 0.25–0.75, J3 0.20–0.70, J4 −0.30–0.40, J1 1.567–2.167 rad), up and back down, at 0.05, 0.1, 0.2 and 0.3 rad/s.
3. Keep only the constant-speed middle of each pass and record q, q̇ and torque at 100 Hz. The first 0.1 rad after each reversal is also left out: there the torque is still swinging from one friction side to the other (compliance, and on J1 the belt backlash).

**Analysis without trusting the model.** At the same angle q and speed v, the up and down passes see the same gravity and opposite friction:

```
g(q)    ≈ (tau_up(q) + tau_down(q)) / 2
tau_f(v) ≈ (tau_up(q) − tau_down(q)) / 2
```

The first line gives a dense gravity curve along the sweep, a second check of the model and of the mass correction. The second line gives friction against speed, from which `F_c` and `F_v` (and `F_s`) are fitted by least squares. Inertia drops out because the speed is constant.

**Script:** `scripts/friction_sweep_test.sh` on `feat/gravity-compensation`, built like the holding test; settings in `scripts/friction_sweep.yaml`, run time about 5 min. Per joint the report gives friction at each speed, the fit `F_c + F_v·v` for the mean and (using the URDF model) for each direction, the gravity scale over the sweep, and the **reversal travel**: the motor angle after a reversal until the friction has swung 75 % of the way. A stiff joint shows about 0.01 rad; J1's backlash adds to it. Offline tests and a simulated run with known friction (J2 F_c 0.9, F_v 2.0, gravity × 1.3; J1 with 0.06 rad take-up) recovered the values within 0.03 N·m and 0.1 N·m·s/rad. How to run it: [gravity guide, 5.2](../gravity-compensation/#friction-sweep).

### 7.1 First sweep: J2 (2 Dec, 16:47)
{: #first-sweep}

Run `2026-12-02T16-47-16`, J2 from 0.25 to 0.75 rad, no abort.

| Speed (rad/s) | 0.05 | 0.10 | 0.20 | 0.30 |
| --- | --- | --- | --- | --- |
| Friction, mean of both directions (N·m) | 0.96 | 0.86 | 0.90 | 0.94 |

1. **J2 friction is almost pure Coulomb friction, F_c ≈ 0.9 N·m.** It does not grow with speed between 0.05 and 0.3 rad/s (fitted F_v 0.05 N·m·s/rad). The low R² (0.02) only says the line is flat, not that the fit is bad. The value agrees with the 0.6–1.35 N·m band from the holding test.
2. **Gravity along the sweep was 1.86 × the model.** The holding-test fit (measured ≈ 1.45 × model + 0.22 N·m) predicts 1.82 for this range, so the two tests agree. The ratio grows where the model torque gets small, which points to an offset of about 0.2 N·m besides the scale.
3. **The per-direction values (1.44 up, 0.47 down) are not real asymmetry.** They subtract the URDF gravity, which is too small here; they become meaningful once the model is corrected.
4. **Reversal travel 0.001 rad, not trustworthy yet.** J1, which carries no gravity, also gave 0.000 rad in the next run, so the metric itself does not work on real data (see 7.2); it says nothing about backlash yet.
5. At 0.3 rad/s only 3 angle bins overlapped. A wider J2 range would give more points if the cables allow it.

The run for all joints right after it stopped before enabling: `add_mds` missed two of five drives three times in a row, a different pair each time. Registration now asks again only for the missing drives, up to 10 times (commit c457d1a).

### 7.2 J3, J4 and J1 (2 Dec, 17:18)
{: #sweep-all}

Run `2026-12-02T17-18-25`, after a MoveIt preview of the J3/J4 paths (no self-collision; closest link2–link4 at 34 mm). No abort; registration needed two attempts.

| Joint | Friction at 0.05 / 0.1 / 0.2 / 0.3 rad/s (N·m) | F_c (N·m) | F_v (N·m·s/rad) | Gravity, measured / model |
| --- | --- | --- | --- | --- |
| J1 | 0.53 / 0.49 / 0.50 / 0.53 | 0.51 | ≈ 0 | no load |
| J2 (7.1) | 0.96 / 0.86 / 0.90 / 0.94 | 0.91 | ≈ 0 | 1.86 (≈ 1.45 × model + 0.22) |
| J3 | 0.43 / 0.38 / 0.39 / 0.40 | 0.41 | ≈ 0 | 1.31 |
| J4 | 0.08 / 0.08 / 0.07 / 0.08 | 0.08 | ≈ 0 | load < 0.3 N·m |

1. **All four joints have Coulomb friction only** in 0.05–0.3 rad/s; no fitted viscous term exceeds ±0.05 N·m·s/rad. The friction feedforward reduces to one constant per joint: `tau_f = F_c · tanh(v / v_ε)`.
2. **J3 gravity is 1.31 × the model**, the same as in the holding test (about 1.3). Two independent tests now give the same scale for J3.
3. **J1's 0.65 N·m hold from the holding test is most likely static friction.** It is a little above J1's Coulomb friction of 0.51 N·m, as static friction usually is, so a cable is no longer needed to explain it.
4. **Reversal travel reads 0.000 rad on J1 and J3.** J1 has no gravity load and visible play before tensioning, so a value of zero means the metric is not measuring what it should; the CSV is needed to see how torque and motor angle behave at the reversals. Until then there is no backlash number.
5. The per-direction values (J3 0.65 up, 0.16 down) again come from the too-small URDF gravity, not from asymmetric friction.
6. J5 has not been swept yet.

## 8. Plan: compensation and impedance control
{: #compensation}

In the MD drives' `IMPEDANCE` mode the drive computes, internally and at a high rate:

```
tau = K_p · (q_target − q) + K_d · (v_target − v) + tau_ff
```

The PC only needs to update `tau_ff` (the `target_torque` field in `/md/motion_command`, converted to actuator side with `direction · gear_ratio`) at about 100 Hz:

```
tau_ff = ĝ(q) + α · tau_f(v_target)        (α ≈ 0.7–0.8 at first)
```

Gravity changes slowly with q, so 100 Hz updates are enough. Friction feedforward uses the commanded speed and is scaled below 1, so it can never drive the joint by itself.

**Steps on hardware, one joint first (J2), with the others in POSITION_PID:**

1. IMPEDANCE with the current stiffness and `tau_ff` at 50 %, then 100 %: the steady-state error in a hold must shrink.
2. Lower `K_p` step by step: the joint must stay in place on gravity feedforward alone.
3. `K_p = 0`, small `K_d`: drag teaching. The joint floats and follows a light push.
4. Repeat for J3 and J4, then all joints together.

### 8.1 Results: gravity feedforward in IMPEDANCE (2 Dec)
{: #impedance-results}

`scripts/impedance_test.sh` holds the turned prep pose with a stiff spring (J2 30, J3 25 N·m/rad) and dithers the target by ±0.05 rad at 0.25 Hz, so friction acts both ways and averages out, as in the holding test. With feedforward off the mean spring torque is the true gravity; with it on, what is left is the model error.

| Run | Model | J2 measured / model | J3 measured / model | Compensated (J2 / J3) |
| --- | --- | --- | --- | --- |
| 18:03 | URDF + 0.4 kg on link3 | 1.05 | 1.17 | 98 % / 95 % |
| 18:07 | same | 1.18 | 1.04 | 88 % / 90 % |
| 18:16 | same | 1.08 | 1.12 | 85 % / 90 % |
| 18:23 | × 1.10 (J2), × 1.11 (J3) | 0.96 | 0.99 | 97 % / 98 % |
| 18:39 | same | 1.01 | 0.94 | 100 % / 95 % |
| 18:50 | same | 1.03 | 0.97 | 99 % / 92 % |
| 19:02 | same | 0.99 | 0.92 | 99 % / 97 % |
| 19:11 | × 1.10 (J2), × 1.05 (J3) | 0.96 | 1.04 | 95 % / 97 % |
| 19:19 | same | 1.01 | 1.05 | 96 % / 96 % |

The method repeats to about ±0.15 N·m. Measured over all runs the point-mass model needs a factor of about 1.10 on J2 and 1.05–1.09 on J3, the values now in `scripts/impedance_test.yaml`.

The first run (17:41) never reached stage A: switching to IMPEDANCE at the prep pose reset every drive's target to 0 and J1 swung back from 1.85 rad. Since then the mode is chosen once, at home; see [Actuator control modes, 3.1](../mab-control-modes/#switching).

### 8.2 Results: drag teaching tuning (2 Dec)
{: #drag-tuning}

Stage B sets K = 0 on the free joints, feeds forward gravity plus a fraction of the Coulomb friction, and adds damping.

| Run | Free joints | Change before the run | Operator's impression | Finding |
| --- | --- | --- | --- | --- |
| 18:07 | J2, J3 | first drag, damping J2 2.0 / J3 1.2, 50 % friction | forearm smooth, then "cannot push" | released arm stays put (no drift within 1 mrad); "cannot push" was the catch at the range end |
| 18:16 | J2, J3 | absolute ranges, J3 ≥ 0.20 | lifting slightly easier than pushing down | model about 10 % low on J3: it resists lifting and pulls down |
| 18:23 | J2, J3 | gravity scale, soft walls | J2 down heavier than up | drive output = feedforward − D·v within 0.1 N·m; J2 had the most damping and leftover friction |
| 18:39 | J2, J3 | J2 damping 1.5, friction 70 % | J3 ideal, J2 good; sticks when starting upwards | breakaway friction: compensation is zero at rest |
| 18:50 | J1–J4 | eps 0.05 → 0.03 | J2 nearly usable | velocity noise flipped the compensation at rest (J2 ±0.35 N·m) |
| 19:02 | J1–J4 | 0.02 rad/s deadband, J1 range ±2.60 | J4 tried | J3 scale too high (1.11 → 1.05), J4 range widened |
| 19:11 | J1–J4 | — | J1 and J4 smooth | J4 caught at 0.83 rad/s: per-joint speed limits |
| 19:19 | J1–J4 | 0.2 N·m, 25 Hz torque dither on J2 | J2 strange | dither below breakaway friction does nothing useful; not adopted |

Final five-axis settings: damping 1.0 / 1.5 / 1.2 / 0.3, 70 % Coulomb compensation with eps 0.03 and a 0.02 rad/s deadband, soft walls of 10 N·m/rad, J1–J4 free and J5 held. The remaining shortcoming is J2's breakaway friction, which cannot be anticipated without a joint torque sensor. The console integration is described in [Drag teaching in the console](../drag-teaching/).

## 9. Next steps
{: #next}

| Step | Who / where | Done when |
| --- | --- | --- |
| Repeat today's run twice | Lab PC | Means and bands agree within about 0.1 N·m |
| J1 torque | Lab PC | Approach 1.867 from the other side; sign flips → friction, otherwise cable |
| Missing mass | Weighing or known-mass test | Confirmed or rejected; URDF or payload updated |
| Tension the J1 timing belt (done 2 Dec; small gearbox backlash remains) | Lab, mechanical | Play at the arm tip no longer visible; measure it with J1 held |
| Friction sweep script | Mac, `feat/gravity-compensation` | Done: 13 offline tests and a simulated run pass (2 Dec) |
| Friction identification | Lab PC | `F_c`, `F_v` per joint and direction, recorded in this handbook |
| Impedance with feedforward | New branch `feat/impedance-control` | Drag teaching on J2, then all joints; tag `hw-…` |

Related: [Evaluate gravity compensation](../gravity-compensation/) (procedure and safety), [Actuator control modes](../mab-control-modes/) (POSITION_PID and IMPEDANCE), [project board](../project-board/) (log entry of 2 Dec).
