---
layout: handbook
lang: en
translation_key: inverse-kinematics
title: Inverse kinematics
summary: From joint angles to the tool pose and back. Forward kinematics, the Jacobian, analytical and numerical IK, optimisation- and learning-based solvers, what a five-axis arm cannot reach, and how MoveIt's IK plugin is set up on Remibot.
featured: true
section: Learning
subgroup: principles
math: true
nav_order: 8
permalink: /guides/inverse-kinematics/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Prerequisites</strong>Homogeneous transforms, the cross product, a little linear algebra (least squares, SVD). This is the first chapter of the series.</li>
<li class="cm-learn"><strong>You will learn</strong>Why IK can have zero, one or several solutions, how to solve Remibot's IK in closed form, how numerical solvers work and fail, and what pick_ik does.</li>
<li class="cm-code"><strong>Code</strong><code>kinematics.yaml</code>, <code>joy_arm_control.py</code>, an analytical solver in this chapter</li>
<li class="cm-next"><strong>Next chapter</strong><a href="../motion-planning/">Motion planning in MoveIt</a></li>
</ul>

Every task is specified where the tool is: above the pot, at the screw, 5 cm to the left. Every motor is commanded in joint angles. Inverse kinematics (IK) is the translation between the two, and most "the arm cannot get there" errors in a robot stack are IK errors: either there is no solution, or the solver did not find the one that exists.

## 1. Forward kinematics
{: #fk}

Forward kinematics (FK) maps joint angles to the pose of a frame on the robot, here the origin and orientation of `link5`:

$$
\mathbf T_{05}(\mathbf q) = \prod_{i=1}^{5}\mathbf T_{\text{origin},i}\,\begin{pmatrix}\mathbf R(\mathbf a_i, q_i) & \mathbf 0\\ \mathbf 0\T & 1\end{pmatrix} = \begin{pmatrix}\mathbf R(\mathbf q) & \mathbf p(\mathbf q)\\ \mathbf 0\T & 1\end{pmatrix}. \tag{1.1}
$$

The same chain of transforms comes back in [the gravity model](../gravity-friction/#implementation), two chapters later. FK is always unique and cheap. The inverse is neither.

Remibot's five joints have a simple structure, shown in Figure 1: J1 turns the whole arm about the vertical axis (yaw); J2, J3 and J4 are pitch joints with parallel horizontal axes; J5 rolls the tool about its own axis. All link offsets lie in one plane through the J1 axis, so the arm is a planar three-link arm on a turntable with a roll joint at the end.

<figure class="tfig">
<img src="{{ '/assets/tutorials/kinematic-structure.svg' | relative_url }}" alt="Left: side view of Remibot at the prep pose with joints J1 to J5, the link lengths 0.240, 0.180 and 0.035 m, the 0.065 m base height and the tool axis. Right: top view with the arm plane through the J1 axis at azimuth psi, a target point, a green tool direction inside the plane marked reachable and a red one leaving the plane marked no exact solution.">
<figcaption><b>Figure 1.</b> Kinematic structure from the URDF. Left: in the arm plane, the upper arm (\(\ell_2\)) leans back at \(q_2 = 0\) and the forearm (\(\ell_3\)) points forward. Right: seen from above, everything lies in the vertical plane at azimuth \(\psi\); a tool direction that leaves that plane cannot be reached exactly.</figcaption>
</figure>

| Symbol | Meaning | Value from `kitchen_arm.urdf` |
| --- | --- | --- |
| $$h$$ | height of J2 above the base | 0.065 m |
| $$\ell_2,\ \beta_2$$ | J2 → J3 length and angle at $$q_2 = 0$$ | 0.240 m, 155.0° |
| $$\ell_3,\ \beta_3$$ | J3 → J4 length and angle at $$q_3 = 0$$ | 0.180 m, −13.3° |
| $$\ell_4$$ | J4 → J5 (link5 origin) | 0.035 m |
| $$\psi$$ | azimuth of the arm plane | $$\psi = -q_1$$ (J1 turns about $$-z$$) |
| $$\phi$$ | tool pitch in the plane, up positive | $$\phi = -q_2 + q_3 + q_4$$ |
{: .notation}

In the arm plane, with $$r$$ the horizontal distance from the J1 axis:

$$
\begin{aligned}
r &= \ell_2\cos(\beta_2 - q_2) + \ell_3\cos(\beta_3 - q_2 + q_3) + \ell_4\cos\phi,\\
z &= h + \ell_2\sin(\beta_2 - q_2) + \ell_3\sin(\beta_3 - q_2 + q_3) + \ell_4\sin\phi,
\end{aligned}
\qquad (x, y) = r\,(\cos\psi, \sin\psi). \tag{1.2}
$$

Check: at home ($$\mathbf q = 0$$) this gives $$(r, z) = (-0.007, 0.125)$$ m, which is the home position `joy_arm_control.py` read from `tf2_echo`.

## 2. What IK has to solve, and why a five-axis arm cannot do everything
{: #counting}

A pose in space has six degrees of freedom: three for position and three for orientation. Remibot has five joints. Counting alone says that a general pose has no solution; the set of poses the arm can reach exactly is five-dimensional.

For Remibot the missing direction can be named. Since every point of the arm lies in the vertical plane at azimuth $$\psi$$, so does the tool axis $$\hat{\mathbf x}_5$$. A target pose $$(\mathbf p_d, \mathbf R_d)$$ is reachable only if its tool axis has no component normal to the plane through the J1 axis and $$\mathbf p_d$$:

<div class="key-eq" markdown="1">

$$
\hat{\mathbf x}_{5,d}\cdot\hat{\mathbf n}(\psi_d) = 0, \qquad \hat{\mathbf n}(\psi) = (-\sin\psi,\ \cos\psi,\ 0),\quad \psi_d = \operatorname{atan2}(p_{d,y}, p_{d,x}). \tag{1.3}
$$

The tool can point up, down or anywhere in between, and can roll freely about its axis, but it cannot point sideways out of the arm plane.
</div>

A grasp pose from a perception pipeline, or an end-effector command from a learned policy, usually ignores (1.3). It then has to be projected onto the reachable set (keep the position, rotate the tool axis into the plane) or solved approximately. The stirring task in `joy_arm_control.py` works because its tool points straight down, which lies in every vertical plane.

Where (1.3) holds there can still be several solutions, and the count changes across the workspace:

- **Two azimuths.** The arm can face the target ($$\psi$$) or turn away and reach backwards over the top ($$\psi + \pi$$).
- **Two elbows.** For a given wrist point, the upper arm and forearm can bend either way.
- **Joint limits** remove most of the four. At the stirring pose, $$\mathbf p = (-0.088, -0.240, 0.220)$$ m with the tool down, all four exist mathematically and exactly one, $$\mathbf q = (110.1°, 84.3°, 85.9°, -91.6°, 110.1°)$$, lies within the URDF limits.

## 3. Closed-form IK for Remibot
{: #analytic}

Because of the planar structure, the five equations decouple into a turntable, a two-link planar arm and two angle sums. Given $$\mathbf p_d$$ and $$\mathbf R_d$$ with tool axis $$\mathbf a = \mathbf R_d\hat{\mathbf x}$$:

1. **Arm plane.** $$\psi = \operatorname{atan2}(p_y, p_x)$$ (or $$\psi + \pi$$), $$q_1 = -\psi$$. Check (1.3).
2. **Tool pitch.** With $$\hat{\mathbf e}_r = (\cos\psi, \sin\psi, 0)$$: $$r = \mathbf p\cdot\hat{\mathbf e}_r$$, $$\phi = \operatorname{atan2}(a_z, \mathbf a\cdot\hat{\mathbf e}_r)$$.
3. **Wrist point.** Step back along the tool by $$\ell_4$$, relative to J2:

   $$
   \mathbf w = \big(r - \ell_4\cos\phi,\ \ z - \ell_4\sin\phi - h\big). \tag{1.4}
   $$

4. **Elbow.** The distance $$\lvert\mathbf w\rvert$$ fixes the angle $$\gamma$$ between upper arm and forearm by the law of cosines; $$\gamma$$ and $$-\gamma$$ are the two elbows:

   $$
   \cos\gamma = \frac{\lvert\mathbf w\rvert^2 - \ell_2^2 - \ell_3^2}{2\,\ell_2\ell_3}, \qquad q_3 = \gamma - \beta_3 + \beta_2. \tag{1.5}
   $$

   If $$\lvert\cos\gamma\rvert > 1$$, the wrist point is out of reach.
5. **Shoulder.** The upper arm points at $$\operatorname{atan2}(w_z, w_r)$$ minus the angle the forearm adds:

   $$
   q_2 = \beta_2 - \operatorname{atan2}(w_z, w_r) + \operatorname{atan2}\big(\ell_3\sin\gamma,\ \ell_2 + \ell_3\cos\gamma\big). \tag{1.6}
   $$

6. **Wrist pitch.** From $$\phi = -q_2 + q_3 + q_4$$: $$q_4 = \phi + q_2 - q_3$$.
7. **Roll.** After J1–J4 the tool frame is $$\mathbf R_z(-q_1)\mathbf R_y(-\phi)$$. What remains of $$\mathbf R_d$$ is a rotation about the tool axis, and J5 (which turns about $$-x$$) must supply it: with $$\mathbf N = \big(\mathbf R_z(-q_1)\mathbf R_y(-\phi)\big)\T\mathbf R_d$$, $$q_5 = -\operatorname{atan2}(N_{32}, N_{22})$$.

The whole solver is 40 lines. It is not in the repository; it is here to make the structure concrete and to serve as a reference for testing MoveIt's numerical solver.

<p class="src"><span>tutorial code · closed-form IK for the five-axis arm</span><span>checked against URDF FK on 3000 random poses, worst residual 2·10⁻¹³</span></p>

```python
import math
import numpy as np

H = 0.065
L2, B2 = math.hypot(-0.21751, 0.10143), math.atan2(0.10143, -0.21751)     # 0.240 m, 155.0 deg
L3, B3 = math.hypot(0.17517, -0.041428), math.atan2(-0.041428, 0.17517)   # 0.180 m, -13.3 deg
L4 = 0.035

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def ik(p, R, plane_tol=1e-6):
    """All joint solutions that put link5 at position p (3,) with orientation R (3x3)."""
    a = R[:, 0]                                         # tool axis
    solutions = []
    for psi in (math.atan2(p[1], p[0]), math.atan2(p[1], p[0]) + math.pi):
        e_r = np.array([math.cos(psi), math.sin(psi), 0.0])
        e_n = np.array([-math.sin(psi), math.cos(psi), 0.0])
        if abs(a @ e_n) > plane_tol:                    # (1.3)
            continue
        r, z = p @ e_r, p[2]
        phi = math.atan2(a[2], a @ e_r)
        w = np.array([r - L4 * math.cos(phi), z - L4 * math.sin(phi) - H])    # (1.4)
        c = (w @ w - L2**2 - L3**2) / (2 * L2 * L3)      # (1.5)
        if abs(c) > 1:
            continue
        for gamma in (math.acos(c), -math.acos(c)):
            q3 = wrap(gamma - B3 + B2)
            q2 = wrap(B2 - math.atan2(w[1], w[0]) + math.atan2(L3 * math.sin(gamma), L2 + L3 * math.cos(gamma)))  # (1.6)
            q4 = wrap(phi + q2 - q3)
            q1 = wrap(-psi)
            solutions.append([q1, q2, q3, q4, roll_from(q1, phi, R)])
    return solutions

def roll_from(q1, phi, R):
    c1, s1, cp, sp = math.cos(q1), math.sin(q1), math.cos(phi), math.sin(phi)
    Rz = np.array([[c1, s1, 0], [-s1, c1, 0], [0, 0, 1]])     # J1: q1 about -z
    Ry = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])     # J2..J4: phi about -y
    N = (Rz @ Ry).T @ R                                       # a pure roll about x remains
    return -math.atan2(N[2, 1], N[1, 1])
```

A closed-form solver returns every solution, exactly and in microseconds, and says why there is none. Industrial six-axis arms with a spherical wrist are usually solved this way. Tools such as IKFast generate such solvers automatically from a URDF; IKFast's `TranslationDirection5D` type covers exactly the "position plus tool direction" problem of a five-axis arm.

## 4. The workspace depends on the orientation you ask for
{: #workspace}

Figure 2 shows where link5 can be, under the URDF joint limits, for two required tool pitches. Asking for a vertical tool removes a large part of the region reachable with a horizontal one, and the regions overlap only partly. A target can therefore be "in the workspace" for one orientation and outside it for another. When a pose goal fails, check the orientation before suspecting the solver.

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/workspace-pitch.svg' | relative_url }}" alt="Two overlapping regions in the r-z plane. Blue: positions of link5 reachable with the tool horizontal, a crescent from about r = -0.2 to 0.42 m and up to 0.45 m high. Orange: positions reachable with the tool pointing down, a smaller crescent lower down. Markers for home, prep and the stirring pose.">
<figcaption><b>Figure 2.</b> Positions of the link5 origin in the arm plane that satisfy the joint limits for a horizontal tool (blue) and a downward tool (orange). Collisions are ignored; anything below \(z = 0\) is inside the table. Home lies on the edge of the horizontal set; the stirring pose is inside the downward set.</figcaption>
</figure>

## 5. Differential kinematics and singularities
{: #jacobian}

Numerical IK works with velocities. The geometric Jacobian $$\mathbf J(\mathbf q)\in\R^{6\times5}$$ maps joint velocities to the tool's linear and angular velocity:

$$
\begin{pmatrix}\dot{\mathbf p}\\ \boldsymbol\omega\end{pmatrix} = \mathbf J(\mathbf q)\,\dot{\mathbf q}, \qquad \mathbf J_i = \begin{pmatrix}\mathbf z_i\times(\mathbf p - \mathbf o_i)\\ \mathbf z_i\end{pmatrix}\ \text{for a revolute joint } i. \tag{1.7}
$$

Keep the column $$\mathbf z_i\times(\mathbf p - \mathbf o_i)$$ in mind: it is the velocity of a point when one joint turns, and the same expression gives the gravity torque in equation (3.4) of [Gravity and friction compensation](../gravity-friction/#gravity).

The singular value decomposition $$\mathbf J = \mathbf U\boldsymbol\Sigma\mathbf V\T$$ tells how well the arm can move in each direction: a small singular value $$\sigma_k$$ means that a large joint velocity is needed to move the tool along $$\mathbf u_k$$. At a singularity some $$\sigma_k = 0$$. Remibot has two kinds:

- **Tool point on the J1 axis** ($$r = 0$$): turning J1 does not move the point, and the azimuth in step 1 of section 3 is undefined. Home is close to this: link5 is 7 mm from the axis, and the smallest singular value of the position Jacobian is 0.007 m/rad there, against 0.061 at prep and 0.144 at the stirring pose.
- **Arm stretched or folded** ($$\gamma = 0$$ or $$\pi$$ in (1.5)): the two elbow solutions merge and the wrist point cannot move along the arm.

Seen from the Jacobian, the five-axis limitation of section 2 is the fact that $$\mathbf J$$ has at most rank 5: one direction of tool motion, the sideways tilt of the tool axis, is never available.

## 6. Numerical IK
{: #numerical}

When no closed form is available, IK is solved as a root-finding or minimisation problem. Define the pose error at the current guess $$\mathbf q_k$$,

$$
\mathbf e(\mathbf q_k) = \begin{pmatrix}\mathbf p_d - \mathbf p(\mathbf q_k)\\ \log\big(\mathbf R_d\,\mathbf R(\mathbf q_k)\T\big)^{\vee}\end{pmatrix}\in\R^6, \tag{1.8}
$$

where $$\log(\cdot)^\vee$$ turns the remaining rotation into an axis–angle vector. Linearising $$\mathbf e(\mathbf q_k + \Delta\mathbf q)\approx\mathbf e - \mathbf J\Delta\mathbf q$$ gives the iteration family:

| Method | Step $$\Delta\mathbf q$$ | Behaviour |
| --- | --- | --- |
| Jacobian transpose | $$\alpha\,\mathbf J\T\mathbf e$$ | simple, robust, slow near the goal |
| Gauss–Newton (pseudo-inverse) | $$\mathbf J^{+}\mathbf e = (\mathbf J\T\mathbf J)^{-1}\mathbf J\T\mathbf e$$ | fast near the goal; steps explode near a singularity |
| Damped least squares (Levenberg–Marquardt) | $$(\mathbf J\T\mathbf J + \lambda^2\mathbf I)^{-1}\mathbf J\T\mathbf e$$ | bounded steps; slightly slower convergence |
{: .notation}

For Remibot, $$\mathbf J\T\mathbf J$$ is $$5\times5$$, and $$\mathbf J^+\mathbf e$$ is the least-squares step. If the target violates (1.3), the iteration converges to the joint angles whose pose is closest to it in the metric of (1.8). How position error trades against orientation error then depends on the relative weights of the two parts of $$\mathbf e$$, which is exactly the role of `position_scale` and `rotation_scale` in pick_ik.

In SVD form, the damped step multiplies each error component along $$\mathbf u_k$$ by $$\sigma_k/(\sigma_k^2 + \lambda^2)$$ instead of $$1/\sigma_k$$:

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/dls-gain.svg' | relative_url }}" alt="Gain against singular value. The pseudo-inverse gain 1/sigma rises without bound as sigma goes to zero. The damped gains rise to a peak of 1/(2 lambda) at sigma = lambda and fall back to zero.">
<figcaption><b>Figure 3.</b> Damped least squares limits the gain to \(1/(2\lambda)\), reached at \(\sigma = \lambda\). Far from singularities (\(\sigma \gg \lambda\)) it behaves like the pseudo-inverse.</figcaption>
</figure>

Numerical solvers have three practical failure modes, all of which show up in MoveIt logs as "no IK solution":

1. **Local minima and joint limits.** The iteration follows the local gradient. Clamping to limits can stall it against a limit while the solution lies on the other elbow.
2. **Seed dependence.** The result depends on the start guess $$\mathbf q_0$$. Solvers therefore restart from random seeds until a time budget runs out; `kinematics_solver_attempts` and `kinematics_solver_timeout` control that budget.
3. **Unreachable targets.** For a target that violates (1.3) the error never reaches the tolerance, and the solver spends its whole budget before reporting failure, unless approximate solutions are accepted.

### Solvers available in MoveIt
{: #moveit-solvers}

| Plugin | Method | Notes |
| --- | --- | --- |
| KDL (`kdl_kinematics_plugin`) | Newton-type iteration with joint limits, random restarts | MoveIt's default; struggles with joint limits |
| TRAC-IK | KDL iteration with random restarts *and* an SQP formulation, run in parallel; first to succeed wins | Beeson & Ames 2015; much higher success rate than KDL |
| bio_ik / **pick_ik** | gradient descent locally; a memetic (evolutionary + local) search globally; weighted costs | pick_ik reimplements bio_ik for MoveIt 2; PickNik has marked it deprecated |
| IKFast | generated closed-form solver | needs an offline generation step; exact and very fast |
{: .notation}

## 7. IK as a constrained optimisation (QP)
{: #qp}

The iteration in section 6 handles joint limits by clamping, which is why it stalls. A cleaner formulation solves, at every step, a small quadratic program:

$$
\min_{\Delta\mathbf q}\ \big\lVert\mathbf J\Delta\mathbf q - \mathbf e\big\rVert^2_{\mathbf W} + \lambda^2\lVert\Delta\mathbf q\rVert^2 \quad\text{s.t.}\quad \mathbf q_{\min} \le \mathbf q + \Delta\mathbf q \le \mathbf q_{\max},\ \ \lvert\Delta\mathbf q\rvert \le \dot{\mathbf q}_{\max}\Delta t. \tag{1.9}
$$

The weight $$\mathbf W$$ states which parts of the pose matter (for Remibot: position and tool direction, but not the unreachable sideways tilt). Further linear constraints can keep a distance to obstacles or keep a camera pointed at a target. For redundant arms (seven joints for a six-dimensional task), secondary tasks are added in the null space of the primary one, or as lower-priority objectives. Libraries that implement (1.9) on top of a dynamics library include Pink (Pinocchio) and mink (MuJoCo); Drake and TSID solve the same kind of problem. This formulation is also what a teleoperation or servoing loop runs at control rate, where the goal moves continuously and an answer is needed in a millisecond.

## 8. Learning-based IK
{: #learning}

Three directions are active:

- **Regression from FK samples.** Train a network $$\mathbf q = f_\theta(\mathbf p, \mathbf R)$$ on random joint configurations and their FK. Where IK has several solutions, the regression averages them and returns a configuration that solves neither. Plain regression is therefore only reliable when restricted to one solution branch.
- **Generative models.** IKFlow (Ames, Morgan, Konidaris 2022) learns the whole distribution of solutions with a normalising flow and samples many diverse solutions in one batch; a few Newton steps then refine them. This addresses the multiplicity problem directly.
- **Reinforcement learning.** PolicyIK (Liu et al., arXiv 2611.05372, November 2026) trains a goal-conditioned policy that does not output joint angles in one shot. It updates joint-position references from measured pose error, observes its own reference relative to the measured joints, and so learns to keep the offset a position controller needs at rest. It is trained in simulation and on a real arm. The authors report errors within 1 mm and 0.2° on 93.5 % of held-out simulated tasks for a single attempt, and use it to execute the end-effector commands of the π0.5 vision-language-action policy in simulated pick-and-place. The interest of this approach is that it closes the loop on the real hardware, including calibration errors and controller behaviour, which an exact model-based IK does not see.

For Remibot the kinematic IK has a closed form, so learning is not needed to solve it. It becomes relevant when the commands come from a learned policy that knows nothing about (1.3) or about the drives' tracking error, which is the situation PolicyIK targets.

## 9. IK on Remibot today
{: #remibot}

<p class="src"><span>src/kitchen_arm_moveit_config/config/kinematics.yaml</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/src/kitchen_arm_moveit_config/config/kinematics.yaml">ebaf2d1 ↗</a></p>

```yaml
arm:
  kinematics_solver: pick_ik/PickIkPlugin
  kinematics_solver_attempts: 50
  kinematics_solver_timeout: 0.5
  mode: global
```

Every other pick_ik parameter is at the default of its parameter file, in particular `position_scale: 1.0`, `rotation_scale: 0.5`, `position_threshold: 0.001` m and `orientation_threshold: 0.001` rad. A pose goal that violates (1.3) by more than about 0.001 rad therefore fails after the full budget. The repository README still names TRAC-IK; that is out of date, `kinematics.yaml` is what MoveIt loads.

Where IK is actually called:

| Caller | How | Notes |
| --- | --- | --- |
| Console state machine (`system_state_manager.py`) | joint goals only | no IK involved; poses such as prep are stored as joint angles |
| `joy_arm_control.py`, stirring start | `/compute_ik` service with a full pose | tool pointing down, so (1.3) holds |
| `joy_arm_control.py`, stirring circle | `/compute_cartesian_path`, IK at every 5 mm step | see the next chapter |
| MoveIt pose goals (RViz, future perception) | goal sampling inside the planner | subject to (1.3) |
{: .notation}

<p class="src"><span>scripts/joy_arm_control.py · IK for the stirring start</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/joy_arm_control.py#L437-L449">L437–449 ↗</a></p>

```python
ik_req = GetPositionIK.Request()
ik_req.ik_request.group_name = 'arm'
ps = PoseStamped()
ps.header.frame_id = 'base_link'
ps.pose = self._make_stir_pose(start_angle)     # quaternion (0, 0.7071, 0, 0.7071): tool down
ik_req.ik_request.pose_stamped = ps
ik_req.ik_request.timeout.sec = 1
resp = self._sync_call(self._ik_client, ik_req, timeout=3.0)
if resp is None or resp.error_code.val != 1:     # 1 = SUCCESS
    ...
```

For the six-axis arm the counting argument of section 2 disappears: six joints can reach a general pose, and if the last three axes intersect (a spherical wrist), the closed-form decoupling of section 3 extends to position and orientation separately. That is a design choice worth making on purpose.

## 10. Exercises
{: #exercises}

1. Using (1.2), compute the link5 position at prep, $$\mathbf q = (0, 0.471, 0.436, 0.035, 0)$$, and compare with the "safe" entry in `joy_arm_control.py`.
2. A grasp pose has its tool axis tilted 10° sideways out of the arm plane. What does the closed-form solver return? What would pick_ik return with the current settings, and with `rotation_scale: 0`?
3. Find a target where all four solutions of section 3 are within the joint limits, or argue why none exists.
4. Run the closed-form solver on the 37 waypoints of the stirring circle. How much does J1 turn, and why does J5 turn by the same amount?
5. Explain, using Figure 3, why damped least squares needs a larger $$\lambda$$ near home than at prep.

## References
{: #references}

- K. M. Lynch, F. C. Park, *Modern Robotics*, 2017, ch. 4–6 (forward kinematics, velocity kinematics, inverse kinematics). [Free preprint](http://hades.mech.northwestern.edu/index.php/Modern_Robotics)
- B. Siciliano et al., *Robotics: Modelling, Planning and Control*, Springer, 2009, ch. 2–3.
- S. R. Buss, "Introduction to inverse kinematics with Jacobian transpose, pseudoinverse and damped least squares methods", University of California San Diego, 2004.
- P. Beeson, B. Ames, "TRAC-IK: an open-source library for improved solving of generic inverse kinematics", *IEEE-RAS Humanoids*, 2015.
- S. Starke, N. Hendrich, J. Zhang, "Memetic evolution for generic full-body inverse kinematics in robotics and animation", *IEEE Transactions on Evolutionary Computation* 23(3), 2019 (bio_ik). [pick_ik](https://github.com/PickNikRobotics/pick_ik)
- R. Diankov, *Automated Construction of Robotic Manipulation Programs*, PhD thesis, Carnegie Mellon University, 2010 (IKFast).
- B. Ames, J. Morgan, G. Konidaris, "IKFlow: generating diverse inverse kinematics solutions", *IEEE Robotics and Automation Letters* 7(3), 2022.
- Y. Liu, X. Liu, Z. Dong, K. W. Ross, S. Wan, "PolicyIK: high-precision inverse kinematics for robot arms with reinforcement learning", [arXiv:2611.05372](https://arxiv.org/abs/2611.05372), 2026.
