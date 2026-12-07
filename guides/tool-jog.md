---
layout: handbook
lang: en
translation_key: tool-jog
title: Tool jog
nav_title: "Tool jog"
section: Robot reference
subgroup: features
math: true
nav_order: 6.6
permalink: /guides/tool-jog/
summary: Move and turn the gripper with the joystick instead of commanding one joint at a time. How to enter it, what each control does, the speed and safety limits, the inverse kinematics in every control cycle, and how five and six axes differ.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>In this chapter</strong>Operating the tool jog, its frames, speeds and limits, each step of the inverse kinematics, and what the tests and the simulation showed.</li>
<li class="cm-code"><strong>Code</strong><code>remibot_console/cartesian_jog.py</code>, <code>remibot_console/kinematics.py</code>, <code>system_state_manager.py</code>, <code>kitchen_qt/joy_mapping.py</code></li>
<li class="cm-next"><strong>Theory</strong><a href="../inverse-kinematics/#jacobian">Inverse kinematics › Differential kinematics and singularities</a></li>
</ul>

The joint jog gives each stick axis one joint. The tool jog moves the gripper itself: push a stick and the gripper translates along the base frame or turns about its own axes, and the state manager turns that motion into joint targets every cycle.

| Item | Status (2026-12-07) |
| --- | --- |
| Code | On branch `feat/six-axis`, not yet in `main` |
| Checked | Unit tests (ideal arm) and closed loop on the six-axis MuJoCo model, results in [§7](#checks); joystick axis signs read on the Legion (D-pad up and left give +1) |
| Not yet | The rest of the checklist in mock (first joystick run on 2026-12-07, video below); the arm (five axes first, position only) |

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1920" height="1080" aria-label="The tool jog in the six-axis mock: the console with the teal MANUAL · TOOL JOG badge and the orange jogged off PREP_POSE pill, the 3D arm view with its TCP readout and motion arrow, and RViz with the arm next to the pot" poster="{{ '/assets/tool-jog-mock-2026-12-07.jpg' | relative_url }}">
      <source src="{{ '/assets/tool-jog-mock-2026-12-07.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/tool-jog-mock-2026-12-07.mp4' | relative_url }}">Tool jog in the six-axis mock, 7 Dec</a>
    </video>
  </div>
  <figcaption><b>First run with the joystick, six-axis mock on the Legion, 7 Dec.</b> The console (left) shows the tool jog in teal and the orange <i>jogged off PREP_POSE</i>; its 3D view draws the TCP readout and the motion arrow, RViz (right) the arm on MoveIt's fake hardware. Played at 4× (recorded at 2×, sped up once more), 7.5 s, no sound.</figcaption>
</figure>

## 1. Entering and leaving
{: #enter}

The tool jog works where the joint jog works: MANUAL mode, READY at IDLE, PREP_POSE or OVER_POT, fresh feedback, no move in progress.

1. Press **Circle** for MANUAL.
2. Press **PS** for the tool jog. The console's title bar shows `Operation: MANUAL · TOOL JOG` in teal (the joint jog is amber, AUTO blue; the same badge is in the 3D view) and the state manager logs `Manual jog: tool`.
3. Push the sticks to move the gripper; when you let go, the drives hold the last target.
4. Press **PS** again for the joint jog.

Switching clears both jogs, so nothing continues from an old target.

**Going back to a pose.** After a jog the arm is no longer at the pose its state names; the title bar then adds `jogged off PREP_POSE` (or IDLE, OVER_POT). Requesting that same state moves the arm back with MoveIt: **Back to Prep Pose** in the console or Triangle at PREP_POSE, Cross at IDLE (home), Square at OVER_POT (AUTO only). The other poses can be requested as usual, planned from where the arm is. Stirring and replay wait until the arm is back at their pose.

## 2. Controls
{: #keys}

{% include joystick.html mode="tool" %}

## 3. Directions and frames
{: #frames}

| Input | Motion | Frame |
| --- | --- | --- |
| Left stick up/down | Forward / back | x axis of `base_link` |
| Left stick left/right | Yaw: left turns left | the gripper's own z axis |
| D-pad up/down | Up / down | z axis of the base |
| D-pad left/right | Left / right | y axis of the base (left is positive) |
| Right stick up/down | Pitch: up lifts the gripper's tip | the gripper's own y axis |
| Right stick left/right | Roll: right turns clockwise seen from behind the gripper | the gripper's own x axis (where it points) |

The D-pad is either pressed or not, with nothing in between, so up/down and left/right run at a fixed 3 cm/s; forward/back and the three rotations are on the sticks, where the speed follows the deflection. Hold **L2** to open and **R2** to close the gripper; the speed follows how far the trigger is pressed, up to 2 cm/s per finger. So far only the mock profile moves the fingers (MoveIt's `gripper_controller`); the arm has no gripper drive yet. The triggers' buttons (6, 7) count as fully pressed, and the 3D view and its readout (`gripper … % open`) show the fingers. The back paddles are free in the tool jog. On this controller the back paddles send the same buttons as pressing the sticks (11 and 12), so pressing a stick in the joint jog of the six-axis arm also turns J5.

Translations use the base frame: for an operator standing next to the arm, forward is always the same direction, wherever J1 has turned. Rotations use the gripper's own axes, so pitch always lifts or lowers its tip. Rotations turn about the tool centre point between the finger pads (six axes; the `link5` origin on five axes), so the TCP stays where it is and the other joints compensate.

Without a rotation input the gripper keeps its orientation; without a translation input the TCP keeps its position.

**In the console.** The 3D arm view draws the tool frame at the TCP and, bottom right, its position (mm) and roll/pitch/yaw (deg) in `base_link`. While the tool moves, a translucent violet arrow points along the translation; a rotation draws its axis through the tool (dashed) with an orange curved arrow around it, right-hand rule. The readout names the main direction, for example `moving 52 mm/s (mostly +x)` or `turning 29 deg/s (roll +)`. The motion is estimated from the measured joint angles, so it also shows MoveIt moves and replays, and what the arm actually does rather than what the stick asks for.

<figure class="tfig ss26-single">
<a href="{{ '/assets/arm-view-tool-2026-12-07.png' | relative_url }}"><img src="{{ '/assets/arm-view-tool-2026-12-07.png' | relative_url }}" width="950" height="400" style="height:auto" alt="Two views of the six-axis arm in the console: left, the gripper moving forward with a violet arrow along +x and the readout moving 52 mm/s (mostly +x); right, the gripper rolling with a dashed orange axis along the gripper and a curved orange arrow, readout turning 29 deg/s (roll +)."></a>
<figcaption>Six axes, tool jog in the console's arm view: forward (left stick up) and roll (right stick right).</figcaption>
</figure>

## 4. Speeds and limits
{: #limits}

| Limit | Value | Note |
| --- | --- | --- |
| Translation | forward/back up to 5 cm/s; up/down and left/right 3 cm/s | stick fully deflected; 15 % stick dead zone |
| Rotation | up to 0.5 rad/s (about 29°/s) | often slower about the TCP: the whole arm moves and reaches the joint speed limit first |
| Joint speed | as in the joint jog: 0.4 rad/s, 0.8 rad/s for the last joint (0.3 and 0.6 until 2026-12-07) | a faster step is scaled down as a whole, keeping its direction |
| Joint limits | software limits from `motor_config*.yaml`, 0.001 rad margin | a joint at its limit is locked and the others re-solved |
| Lead | target at most 0.15 rad ahead of the measured joints | as in the joint jog: a blocked joint does not build up a jump |
| Lowest height | TCP not below 2 cm under `base_link` (about 3.5 cm above the table) | limits going down only; a TCP already lower is not pushed up |
| Singular poses | slows down near them | see [§5](#solver) |

Like the joint jog, **the tool jog checks no collisions**: it does not know objects, cables or the camera on the table, nor the arm's own links. Push slowly and watch the arm.

## 5. What happens in every cycle
{: #solver}

The state manager calls `CartesianJog.step` every 50 ms:

1. **Move the desired pose.** The sticks and the D-pad give a tool velocity: translation $$\mathbf v$$ in the base frame and rotation $$\boldsymbol\omega$$ in the gripper frame (turned into the base frame with the current desired orientation). Integrating it moves the desired TCP position and orientation.
2. **One damped least-squares IK step.** At the current joint target $$\mathbf q$$ the URDF gives the TCP Jacobian $$\mathbf J$$ (6 × joints) and the pose error $$\mathbf e$$ (position difference and the rotation vector of the orientation difference). Rotation errors weigh 0.1 m/rad, $$\mathbf W = \mathrm{diag}(1,1,1,0.1,0.1,0.1)$$, and with the SVD $$\mathbf W\mathbf J = \mathbf U\boldsymbol\Sigma\mathbf V\T$$:

   $$
   \Delta\mathbf q = \sum_k \frac{\sigma_k}{\sigma_k^2 + \lambda^2}\,\mathbf v_k\,\mathbf u_k\T\,\mathbf W\mathbf e,
   \qquad
   \lambda^2 =
   \begin{cases}
   0 & \sigma_{\min} \ge 0.015\\
   \left(1 - (\sigma_{\min}/0.015)^2\right)\cdot 0.01^2 & \sigma_{\min} < 0.015
   \end{cases}
   $$

   Away from singular poses $$\lambda = 0$$ and the step is the pseudo-inverse; near them the damping grows, the joint speeds stay bounded and the arm slows down instead of swinging (see [Inverse kinematics › Numerical IK](../inverse-kinematics/#numerical)).
3. **Speed, limits, lead.** A step faster than the joint speed limits is scaled down as a whole; joints that would cross a limit are locked, their columns removed from $$\mathbf J$$ and the step solved again; finally the lead limit applies.
4. **No build-up.** If the pose the joint target reaches is more than 5 mm or 0.05 rad from the desired pose (held back by a limit, a singular pose or the lead), the desired pose is pulled back to it. After you let go, the arm therefore does not chase a motion that was blocked.

The first push starts from the last joint target sent, if it is within 0.2 rad of the measured joints, otherwise from the measured joints, as in the joint jog, so gravity sag does not become a step down.

**Where the singular poses are.** On six axes, J4 and J6 line up at J5 = ±90° (wrist singularity), outside J5's ±52.5° mechanical stops, so the arm cannot reach it. What remains is the arm stretched out, where the position directions degenerate. In working poses the smallest singular value of $$\mathbf W\mathbf J$$ is about 0.03–0.05, and still about 0.028 with J5 at its stop, so the damping only acts near a stretched arm.

## 6. Five and six axes
{: #five-six}

With six joints, all six quantities of the tool pose can be commanded independently.

Five joints cannot make every six-dimensional motion. Position errors weigh ten times more than rotation errors, so **on five axes the position comes first**:

- Forward/back and up/down: the gripper keeps its orientation.
- Sideways: J1 has to turn and the gripper yaws with it (holding the D-pad for 2 s: 38 mm sideways and about 16° of yaw).
- Rotations the arm cannot make while holding the position are dropped; the gripper stays where it is.

## 7. What was checked
{: #checks}

| Check | Result |
| --- | --- |
| Jacobian against finite differences | agrees for six and five axes at the working pose (error < 1e-5) |
| Forward kinematics | five-axis prep TCP at (0.061, 0, 0.207) m; the old joystick script measured (0.060, 0, 0.205) m with `tf2_echo` |
| Ideal arm, six axes | every input moves along or about its own axis only; under 2 mm of translation and 0.5° of rotation in the other directions |
| Speeds and limits | yawing into the wrist limit: every step within the joint speeds and limits, ending with `joint limit` |
| Lead | with the arm not moving, the target stays within 0.15 rad of it |
| Closed loop on the six-axis MuJoCo model (position actuators, gravity) | every direction right; cross-talk up to about 5 mm and 1.2°, from the actuators' sag changing with the pose |

The unit tests are in `src/remibot_console/test/test_cartesian_jog.py`.

## 8. Changing controls and settings
{: #change}

- **Controls**: the tool jog's bindings are the table `TOOL_JOG_INPUTS` at the top of `cartesian_jog.py`, one line per motion: which axis, its sign and a speed fraction. A reversed direction is a `+1` changed to `-1`. Button and axis numbers are in `kitchen_qt/joy_mapping.py` (the PS button is `BTN_JOG_FRAME`). After changing the code, change [`_data/joystick.yml`]({{ site.repo_url }}/blob/gh-pages/_data/joystick.yml) in this handbook; the drawing and the table above follow.
- **Gripper**: `GRIPPER_INPUTS` and `GRIPPER_SPEED` at the top of `gripper_jog.py`.
- **Speeds and limits**: the constants at the top of `cartesian_jog.py`, for example `LINEAR_SPEED`, `ANGULAR_SPEED`, `FLOOR_Z` and `ROTATION_WEIGHT`.
- **Forward along the gripper instead of the base x axis**: turn the translation into the gripper frame in `twist` as well (multiply by the current orientation), a one-line change.

## 9. Where the code is
{: #code}

| File | Contents |
| --- | --- |
| `src/remibot_console/remibot_console/kinematics.py` | forward kinematics and geometric Jacobian of a URDF chain (numpy only) |
| `src/remibot_console/remibot_console/cartesian_jog.py` | sticks to tool velocity, the IK step, the limits |
| `src/remibot_console/remibot_console/system_state_manager.py` | switching the jog (`_toggle_jog_frame`), the 50 ms call (`_manual_jog_tick`), `manual_jog` in the published state |
| `src/remibot_console/remibot_console/gripper_jog.py` | L2/R2 to a `finger_left` target, published on `/arm/gripper_target`; `scripts/mock_drives.py` forwards it in mock |
| `src/remibot_console/kitchen_qt/joy_mapping.py` | button numbers |
| `src/remibot_console/kitchen_qt/ui/widgets/arm_view.py` | tool frame, readout and motion arrows in the 3D view |
| `src/remibot_console/kitchen_qt/ui/system_state_panels.py` | `TOOL JOG` in the title bar |
