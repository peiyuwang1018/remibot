---
layout: handbook
lang: en
translation_key: impedance-control
title: Impedance control on MAB drives
nav_title: "Impedance control"
summary: From the spring–damper law to soft holding and drag teaching on Remibot. What the MD20 computes, what the host adds, how gains pass through a transmission, and how to switch modes without a jump.
featured: true
section: Learning
subgroup: principles
math: true
nav_order: 11
permalink: /guides/impedance-control/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Prerequisites</strong><a href="../gravity-friction/">Gravity and friction compensation</a>; a second-order system (natural frequency, damping ratio).</li>
<li class="cm-learn"><strong>You will learn</strong>Impedance and admittance, the closed-loop behaviour of a joint-space impedance controller, passivity, and how Remibot implements it.</li>
<li class="cm-code"><strong>Code</strong><code>scripts/impedance_test.py</code>, <code>teach_controller.py</code>, <code>impedance_test.yaml</code></li>
<li class="cm-next"><strong>Related</strong><a href="../mab-control-modes/">Actuator control modes</a> · <a href="../drag-teaching/">Drag teaching in the console</a></li>
</ul>

A position controller is built to make the error zero whatever happens. Push on a joint in `POSITION_PID` and the drive raises its torque until the joint is back, up to its current limit. That is the right behaviour for tracking a trajectory in free space and the wrong one for contact: a stiff arm that touches a table, a pot or a person generates whatever force it takes to reach a target that is slightly too far.

Impedance control specifies something else: how much the joint is allowed to give way, and how much it resists motion, when an external force acts on it. With low stiffness the arm becomes compliant; with zero stiffness and a good gravity model it floats and can be guided by hand. This chapter derives the law, analyses it, and follows it through Remibot's code down to the drive registers.

## 1. Impedance and admittance
{: #concepts}

For a mechanical port with velocity $$v$$ and force $$F$$, an *impedance* maps motion to force, $$F = Z(v)$$, and an *admittance* maps force to motion, $$v = Y(F)$$. The idea, due to Hogan (1985), is that a manipulator in contact should not be given a position or a force alone but a dynamic relation between the two, because the environment determines the other one.

The two are implemented with opposite causality:

| | Impedance control | Admittance control |
| --- | --- | --- |
| Measures | motion (position, velocity) | force (F/T sensor or joint torque) |
| Commands | torque | position or velocity |
| Needs | a backdrivable joint with torque control | a stiff, accurate position loop |
| Good at | soft contact, low stiffness, hand guiding | high stiffness, precise positioning; can be sluggish in free space |
| Typical hardware | quasi-direct-drive or low-ratio actuators, torque-sensing arms | industrial arms with a wrist force sensor |
{: .notation}

Remibot's MAB actuators are low-ratio and backdrivable, and the drive closes a current loop, so impedance control is the natural choice. There is no force sensor, so admittance control is not possible without new hardware.

## 2. The joint-space impedance law
{: #law}

The target behaviour for a single joint is a mass–spring–damper driven by the external torque:

$$
m_d\,\ddot e + d_d\,\dot e + k_d\,e = \tau_{\text{ext}}, \qquad e = q - q_t. \tag{4.1}
$$

Shaping the inertia $$m_d$$ requires measuring $$\tau_{\text{ext}}$$, which we cannot. Keeping the robot's own inertia and shaping only stiffness and damping needs no force measurement. The control law for all joints is

<div class="key-eq" markdown="1">

$$
\boldsymbol\tau = \mathbf K(\mathbf q_t - \mathbf q) + \mathbf D(\dot{\mathbf q}_t - \dot{\mathbf q}) + \hat{\mathbf g}(\mathbf q) + \hat{\boldsymbol\tau}_f(\dot{\mathbf q}), \tag{4.2}
$$

with diagonal, positive semi-definite stiffness $$\mathbf K$$ and positive definite damping $$\mathbf D$$. The last two terms are the feedforward of the previous chapter.
</div>

Substitute (4.2) into the equation of motion (3.1). With a fixed target ($$\dot{\mathbf q}_t = 0$$) and $$\mathbf e = \mathbf q - \mathbf q_t$$:

$$
\mathbf M(\mathbf q)\ddot{\mathbf e} + \big(\mathbf C + \mathbf D\big)\dot{\mathbf e} + \mathbf K\mathbf e = \boldsymbol\tau_{\text{ext}} + \underbrace{(\hat{\mathbf g} - \mathbf g)}_{\text{model error}} + \underbrace{(\hat{\boldsymbol\tau}_f - \boldsymbol\tau_f)}_{\text{friction residual}}. \tag{4.3}
$$

The joint now behaves like its own inertia attached to a spring $$\mathbf K$$ and a damper $$\mathbf D$$. The two model errors act as extra external torques. At rest with no external force, the joint settles where the spring balances them:

$$
\mathbf e_{ss} = \mathbf K^{-1}\big(\hat{\mathbf g} - \mathbf g + \boldsymbol\tau_{f,\text{rest}}\big). \tag{4.4}
$$

Equation (4.4) explains why the gravity model matters more as the arm gets softer. With J2's stage-A stiffness of 30 N·m/rad, a 0.1 N·m model error moves the joint by 3 mrad. With $$K = 0$$ there is no spring at all: a model error becomes a net torque that accelerates the joint until static friction stops it. That is the "drift" test of the drag runs: a released arm must stay where it was let go.

### Cartesian impedance
{: #cartesian}

The same idea can be stated at the tool. With a desired pose $$\mathbf x_d$$, Cartesian stiffness $$\mathbf K_x$$ and damping $$\mathbf D_x$$, the wrench $$\mathbf F = \mathbf K_x(\mathbf x_d - \mathbf x) - \mathbf D_x\dot{\mathbf x}$$ is mapped to joint torques by the Jacobian transpose, $$\boldsymbol\tau = \mathbf J\T\mathbf F + \hat{\mathbf g}$$. This lets you make the tool soft vertically and stiff sideways, which is what a stirring or wiping task needs. It requires the Jacobian at control rate and a sensible stiffness in all six directions; a five-axis arm can only realise five of them (see [Inverse kinematics](../inverse-kinematics/)). Remibot uses joint-space impedance for now.

## 3. Stability: why the law is safe
{: #passivity}

Take the energy of the closed loop (4.3), assuming perfect gravity compensation:

$$
H = \tfrac12\,\dot{\mathbf q}\T\mathbf M(\mathbf q)\dot{\mathbf q} + \tfrac12\,\mathbf e\T\mathbf K\mathbf e \;\ge 0. \tag{4.5}
$$

Its rate of change, using the property that $$\dot{\mathbf M} - 2\mathbf C$$ is skew-symmetric, is

<div class="key-eq" markdown="1">

$$
\dot H = \dot{\mathbf q}\T\boldsymbol\tau_{\text{ext}} - \dot{\mathbf q}\T\mathbf D\dot{\mathbf q} - \dot{\mathbf q}\T\big(\boldsymbol\tau_f - \hat{\boldsymbol\tau}_f\big) \;\le\; \dot{\mathbf q}\T\boldsymbol\tau_{\text{ext}}. \tag{4.6}
$$

The stored energy grows at most by the work the environment does on the arm: the controlled joint is *passive*.
</div>

Passivity is the property that makes impedance control safe in contact. A passive system coupled to any passive environment (a hand, a table, a spring) stays stable, whatever the environment's stiffness. The inequality in (4.6) needs two conditions:

1. **$$\mathbf D$$ positive.** Damping removes energy whenever the joint moves.
2. **Friction compensation below the real friction.** The last term of (4.6) is non-positive only if $$\boldsymbol\tau_f - \hat{\boldsymbol\tau}_f$$ has the same sign as $$\dot{\mathbf q}$$. That is the condition $$\alpha < 1$$ from [section 7 of the previous chapter](../gravity-friction/#compensation), now with a proof.

A gravity model error is a different kind of violation: a constant torque is not passive with respect to a fixed point, so with $$\mathbf K = 0$$ it can do unbounded work as the joint drifts. In practice it is bounded by the range limits and the speed catch (section 7).

Two things the continuous-time analysis does not show: time delay and sampling. A damper evaluated with a delay of $$T$$ behaves, at frequency $$\omega$$, like a damper plus a phase lag of $$\omega T$$, and above some frequency it injects energy. This is why the impedance law should run inside the drive, close to the encoder, and not on the host across ROS and CAN.

## 4. A single joint, quantitatively
{: #one-dof}

For one joint with inertia $$I$$ about its axis, (4.3) without disturbances is a damped oscillator:

$$
\omega_n = \sqrt{K/I}, \qquad \zeta = \frac{D}{2\sqrt{K I}}, \qquad e_{ss} = \frac{\tau}{K}\ \text{for a constant torque } \tau. \tag{4.7}
$$

For J2 at prep, the link inertia about the J2 axis computed from the URDF inertia tensors and the fitted 0.4 kg is $$I \approx 0.052\ \text{kg·m}^2$$ (the reflected rotor inertia is not included, so the real value is somewhat larger). With the stage-A gains $$K = 30$$ N·m/rad and $$D = 1.5$$ N·m·s/rad, $$\omega_n \approx 24$$ rad/s (3.8 Hz) and $$\zeta \approx 0.60$$.

<figure class="tfig">
<img src="{{ '/assets/tutorials/impedance-response.svg' | relative_url }}" alt="Left: J2 deflection after a 1 N·m step for D = 0.3, 1.5 and 3.0, settling at 33 mrad; the lowest damping rings for several cycles, the highest creeps up without overshoot. Right: steady drag speed against hand torque for J1 to J4, each a straight line that starts after the leftover friction, with horizontal lines at the speed catch limits.">
<figcaption><b>Figure 1.</b> Left: equation (4.3) for J2 with \(K = 30\) and three dampings, simulated with the URDF inertia. Every curve ends at \(\tau/K = 33\) mrad; damping decides how it gets there. Right: in drag mode (\(K = 0\)) a constant hand torque gives a constant speed, equation (4.9c). The lines start where the hand overcomes the uncompensated 30 % of Coulomb friction; their slope is \(1/D\).</figcaption>
</figure>

## 5. What the MD20 computes
{: #drive}

MAB documents the drive's impedance controller as a PD law with torque feedforward, evaluated at 40 kHz and clamped to the configured output limit:

```c
c->output = c->setTorque + c->kp * (c->positionTarget - position) + c->kd * (c->velocityTarget - velocity);
c->output = mab_commons_range(c->output, -c->outputMax, c->outputMax);
```

This is (4.2) with the gravity and friction terms supplied as `setTorque`. The output goes to the current loop, whose bandwidth is a drive setting rather than a user gain. The split between drive and host is therefore:

| Runs where | Rate | Computes |
| --- | --- | --- |
| MD20 drive | 40 kHz | $$K(q_t - q) + D(v_t - v) + \tau_{\text{ff}}$$, clamp, current loop |
| Host PC (`teach_controller.py`) | 100 Hz | $$q_t$$, $$\tau_{\text{ff}} = \hat g + \hat\tau_f + \tau_{\text{wall}}$$, safety logic |
{: .notation}

The host's 100 Hz only has to follow the slowly changing feedforward and target; stiffness and damping act at the drive's rate. On the ROS side, md_node exposes two inputs:

- `/md/motion_command` (`MotionCmd`): `target_position`, `target_velocity`, `target_torque` per drive, sent every cycle.
- `/md/impedance_command` (`ImpedanceCmd`): `kp`, `kd`, `max_output`, written to the registers `motorImpPidKp`, `motorImpPidKd` and `maxTorque`. These live in RAM and are lost when the drive is power-cycled; the host sends them only when the gains change.

<figure class="tfig">
<img src="{{ '/assets/tutorials/impedance-architecture.svg' | relative_url }}" alt="Block diagram. Host PC at 100 Hz computes gravity, friction and wall torques, sums and clamps them and converts to actuator side. Two ROS topics carry targets and gains through md_node to the MD20 drive, where the impedance PD runs at 40 kHz, followed by the current loop and the actuator output. Feedback returns through /md/joint_states.">
<figcaption><b>Figure 2.</b> Where each part of (4.2) is computed on Remibot. The host never closes a feedback loop over ROS; it sends targets, feedforward and gains.</figcaption>
</figure>

## 6. Joint side and actuator side
{: #transmission}

The drive works in actuator coordinates; the model and the configuration file work in joint coordinates. With a transmission ratio $$g$$ and direction $$d = \pm1$$ (J4: $$g = 1.5$$, $$d = -1$$; all others $$g = 1$$, $$d = +1$$),

$$
q_j = d\,g\,q_a. \tag{4.8a}
$$

Power is the same on both sides of an ideal transmission, $$\tau_a\dot q_a = \tau_j\dot q_j$$, so $$\tau_a = d\,g\,\tau_j$$. A spring on the actuator side, $$\tau_a = K_a(q_{a,t} - q_a)$$, seen from the joint is

$$
\tau_j = \frac{\tau_a}{d g} = \frac{K_a}{d g}\cdot\frac{q_{j,t} - q_j}{d g} = \frac{K_a}{g^2}\,(q_{j,t} - q_j),
$$

so the drive must be given

$$
K_a = g^2 K_j,\qquad D_a = g^2 D_j,\qquad \lvert\tau_a\rvert_{\max} = g\,\lvert\tau_j\rvert_{\max}. \tag{4.8b}
$$

The sign $$d$$ appears twice and cancels; the ratio appears squared, as for reflected inertia. Forgetting the square on J4 would make its spring 2.25 times too soft.

<p class="src"><span>scripts/impedance_test.py · (4.8)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/impedance_test.py#L125-L139">L125–139 ↗</a></p>

```python
def actuator_gains(motors: list, K, D, max_torque) -> tuple:
    """Joint-side K, D, torque limit -> actuator-side kp, kd, max_output."""
    kp = [k * m["g"] ** 2 for k, m in zip(K, motors)]
    kd = [c * m["g"] ** 2 for c, m in zip(D, motors)]
    limit = [t * m["g"] for t, m in zip(max_torque, motors)]
    return kp, kd, limit

def to_actuator(motors: list, q=None, tau=None) -> list:
    if q is not None:
        return [m["d"] * v / m["g"] for m, v in zip(motors, q)]      # q_a = d q_j / g
    return [m["d"] * m["g"] * v for m, v in zip(motors, tau)]      # tau_a = d g tau_j
```

## 7. Two ways Remibot uses the law
{: #use}

### 7.1 Stiff hold: measuring the model error
{: #stage-a}

In stage A of `impedance_test.sh` the joints are stiff ($$\mathbf K$$ = 20, 30, 25, 8, 4 N·m/rad) and the targets of J2–J4 move slowly around the pose, $$q_t(t) = q_0 + a\sin(2\pi f t)$$ with $$a = 0.05$$ rad and $$f = 0.25$$ Hz. During each half period the joint moves in one direction, so friction acts with one sign, and over a full period its contributions cancel. The spring torque averaged over whole periods, written $$\langle\cdot\rangle$$, is then

$$
\big\langle K(q_t - q)\big\rangle = \big\langle g(\mathbf q)\big\rangle - \big\langle \hat g(\mathbf q)\big\rangle, \tag{4.9a}
$$

the model error in N·m. Running the same window with the feedforward off gives $$\langle g\rangle$$ itself, so the fraction compensated is $$\langle\hat g\rangle/\langle g\rangle$$. The runs of 2 December reached 95–100 % on J2 and J3 after the scale factors of [section 4 of the previous chapter](../gravity-friction/#model-error) ([report, 8.1](../gravity-report/#impedance-results)).

### 7.2 Drag: zero stiffness
{: #drag}

For drag teaching the free joints have $$K = 0$$ and the target follows the measured angle. Equation (4.3) for one joint becomes

$$
I\,\ddot q + D\,\dot q = \tau_{\text{hand}} - (1-\alpha)F_c\operatorname{sgn}(\dot q) + (\hat g - g). \tag{4.9b}
$$

Under a steady push the joint accelerates for a time of order $$I/D$$ (about 35 ms on J2, 12 ms on J3) and then moves at

<div class="key-eq" markdown="1">

$$
\dot q_{ss} = \frac{\lvert\tau_{\text{hand}}\rvert - (1-\alpha)F_c}{D}\,\operatorname{sgn}(\tau_{\text{hand}}). \tag{4.9c}
$$

The leftover friction sets how hard you must push before anything moves; the damping sets how fast it then goes.
</div>

This is Figure 1, right. It also gives a rule for tuning: lower $$D$$ makes a joint feel lighter, but the same push then reaches a higher speed, and the arm keeps moving longer after the hand lets go. The final values (J1–J4: 1.0, 1.5, 1.2, 0.3) were reached over eight runs ([report, 8.2](../gravity-report/#drag-tuning)). J2 has the largest damping and the largest leftover friction (0.27 N·m), which is why it remains the heaviest joint.

Because the free joints have no spring, three safety terms replace it:

$$
\tau_{\text{wall},j} = \begin{cases} k_w\,(q_{\min} - q_j) & q_j < q_{\min}\\ k_w\,(q_{\max} - q_j) & q_j > q_{\max}\\ 0 & \text{otherwise}\end{cases}, \qquad k_w = 10\ \text{N·m/rad}, \tag{4.10}
$$

a soft wall that pushes back once a joint passes its range end, and two hard checks: a joint more than 0.06 rad past its range, or faster than its speed limit (0.8 rad/s for J1–J3, 1.5 for J4), is *caught*. The controller then switches that tick to the stiff hold gains with the target at the current angle, so the spring term starts at zero and the joint is not jerked, and blends the target back inside the range over a fixed time before drag resumes. J5 keeps $$K = 4$$ throughout; nothing is mounted on its output yet.

<p class="src"><span>scripts/teach_controller.py · one drag tick</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L337-L354">L337–354 ↗</a></p>

```python
def _tick_drag(self, now, q, dq) -> Output:
    drag = self.cfg["drag"]
    self._record(now, q)
    k = it.outside_range(q, it.widen(drag["range"], drag["margin"]))
    over = [abs(v) - m for v, m in zip(dq, drag["max_speed"])]
    f = max(range(5), key=lambda i: over[i])
    if k >= 0 or over[f] > 0:                                   # catch
        self._catch_from = q
        self._catch_to = clamp_to_ranges(q, drag["range"])
        self._go("CATCH", now, ...)
        return Output(target=q, tau=tuple(self.g_hat(q)), gains=self._hold_gains())
    wall = [w if kk == 0 else 0.0 for w, kk in zip(it.wall_torque(q, drag["range"], drag["wall"]), drag["K"])]  # (4.10)
    fric = it.friction_ff(dq, self.cfg["friction"], self.cfg["eps"], drag["alpha"], self.cfg["deadband"])
    tau = it.clamp([a + b + c for a, b, c in zip(self.g_hat(q), fric, wall)], self.cfg["max_torque"])
    anchor = self.cfg["pose"]
    target = tuple(a if kk == 0 else b for a, b, kk in zip(q, anchor, drag["K"]))   # free joints: q_t = q
    return Output(target=target, tau=tuple(tau))
```

The ROS node turns each `Output` into messages; gains are published only when they change:

<p class="src"><span>scripts/teach_controller.py · node tick</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L504-L520">L504–520 ↗</a></p>

```python
out = self.core.tick(time.monotonic(), self.q, self.dq, self.fresh())
if out.gains is not None:
    K, D, limit = out.gains
    kp, kd, mx = it.actuator_gains(motors, K, D, limit)                 # (4.8b)
    ...
    self.gains_pub.publish(msg)                                          # /md/impedance_command
if out.target is not None:
    self.flip = -self.flip                                               # never repeat a target
    cmd.target_position = [float(v + self.flip * it.JITTER) for v in it.to_actuator(motors, q=out.target)]
    cmd.target_velocity = [0.0] * 5
    cmd.target_torque = [float(v) for v in it.to_actuator(motors, tau=out.tau)]
    self.motion_pub.publish(cmd)                                         # /md/motion_command
```

## 8. Switching modes without a jump
{: #switching}

A controller switch is safe if the torque before and after is the same; this is called bumpless transfer. For (4.2) it means choosing, at the instant of the switch, $$q_t = q$$ and $$\tau_{\text{ff}} = \hat g(\mathbf q)$$: both PD terms are zero and the drive outputs the holding torque it was already producing in position mode.

The MD20 adds two behaviours that the law does not show, both observed on 2 December ([Actuator control modes, 3.1](../mab-control-modes/#switching)):

1. `/md/set_mode` on an enabled drive resets its position target to 0, the zeroing pose.
2. A target equal to the previous one is not applied again.

At the turned prep pose J1's target was constant, so after the switch the drive kept the reset target 0 and J1 swung back from 1.85 rad. The rules that followed are built into `teach_controller.py`:

- The mode is chosen **once, at home**, where the reset target 0 is the current pose. The arm then moves to the teaching pose under impedance with the stiff hold gains, and returns home before leaving.
- The target never repeats: an alternating offset of $$2\times10^{-5}$$ rad is added every cycle.
- The drive is enabled under a **low torque ceiling**, $$\lvert\tau_{\text{ff}}\rvert + 0.6$$ N·m per joint, and the full limit is restored only after the arm has held home within 0.03 rad for 0.5 s. An unexpected jump during the switch can then produce at most 0.6 N·m more than gravity needs.

## 9. Limits and where to go next
{: #limits}

- **No torque sensing.** The drive's torque comes from motor current; external forces are not measured. Breakaway friction can therefore not be anticipated, and inertia cannot be shaped. A joint torque sensor or a wrist force/torque sensor would make both possible and would allow admittance control.
- **Reflected inertia and gearbox friction** set a floor on how light the arm can feel. Even with perfect models, the hand accelerates the rotor through the gearbox.
- **Cartesian impedance** for the six-axis arm, with stiffness specified at the tool (soft along the stirring direction, stiff across it), needs $$\mathbf J(\mathbf q)$$ at control rate. That is the natural point to adopt Pinocchio.
- **Variable impedance**: changing $$\mathbf K$$ during a task (stiff in free space, soft at contact) keeps passivity only if the change is slow or energy-bounded; see Ferraguti et al. below.

## 10. Exercises
{: #exercises}

1. Using (4.7), how large must $$D$$ be for J3 ($$I \approx 0.014$$ kg·m² at prep) to be critically damped with $$K = 25$$ N·m/rad? Compare with the configured 1.0.
2. A J4 stiffness of 8 N·m/rad on the joint side: what value does the drive's `kp` register receive?
3. With $$K = 0$$, $$D = 1.5$$ and $$\alpha = 0.7$$, how hard must you push J2 to move it at 0.3 rad/s? What changes if the real $$F_c$$ is 0.8 N·m instead of 0.91?
4. Show that a gravity model that is 10 % too large on J3 makes the released forearm drift upwards, not downwards. Which test in the drag log showed the opposite case?
5. Explain why the catch uses the stiff hold gains with $$q_t = q$$ instead of jumping the target directly to the range end.

## References
{: #references}

- N. Hogan, "Impedance control: an approach to manipulation, parts I–III", *ASME Journal of Dynamic Systems, Measurement, and Control* 107(1), 1985.
- B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009, ch. 9 (force control).
- K. M. Lynch, F. C. Park, *Modern Robotics*, 2017, ch. 11.6–11.7 (impedance and admittance control).
- A. Albu-Schäffer, C. Ott, G. Hirzinger, "A unified passivity-based control framework for position, torque and impedance control of flexible joint robots", *International Journal of Robotics Research* 26(1), 2007.
- F. Ferraguti, C. Secchi, C. Fantuzzi, "A tank-based approach to impedance control with variable stiffness", *IEEE ICRA*, 2013.
- [MAB MD drive modes and controller equations](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html) · [md_node ROS 2 interface](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html)
