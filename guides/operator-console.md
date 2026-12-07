---
layout: handbook
lang: en
translation_key: operator-console
title: The operator console
nav_title: "Operator console"
section: Robot reference
subgroup: features
nav_order: 6.5
permalink: /guides/operator-console/
summary: The Qt console that runs the arm through the state manager. What each screen is for and how to use it, a full session from Initialize to Shut Down, and the mock profile for trying all of it without drives.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>You will learn</strong>What each screen and button of the console does, the order of a normal session, what ESTOP and Shut Down do, and how to practise everything on MoveIt's fake hardware.</li>
<li class="cm-code"><strong>Code</strong><code>src/remibot_console/kitchen_qt/</code> (console), <code>remibot_console/system_state_manager.py</code>, <code>scripts/mock_drives.py</code>, <code>start_kitchen_arm.sh</code></li>
<li class="cm-next"><strong>Next chapter</strong><a href="../drag-teaching/">Drag teaching</a>: what happens inside teaching, recording and replay</li>
</ul>

The console (`kitchen_arm_gui`) is a window on top of the **system state manager**. Every button sends a request (`/remibot/transition_cmd`) and the state manager decides: it checks the current state, plans with MoveIt, commands the drives and reports back. The console itself never sends a joint target, so a button that is greyed out is a state the request would be refused in, not a missing feature. Screenshots on this page are from the console's mock backend on 4 Dec (angles and the recording are made up; layout and buttons are those of the arm).

## 1. Starting it
{: #start}

| Command (workspace root) | What runs | Use it for |
| --- | --- | --- |
| `./start_kitchen_arm.sh hardware` | CANdle, motor init, feedback bridge, mapper, teach controller, MoveIt, state manager, console | The arm |
| `./start_kitchen_arm.sh mock` | MoveIt with fake hardware and RViz, the real state manager, `mock_drives.py` in place of the drives, console | Practising the whole session without the arm ([section 4](#mock)) |
| `./start_kitchen_arm.sh ui-dev` | Only the console, with its built-in mock | Looking at the layout; nothing moves anywhere |

The console opens about 18 s after the start (it waits for the state manager). `REMIBOT_EDITOR=0` in front of the command starts it without the Trajectory Editor tab. Stop everything with **Shut Down** in the console, or `bash scripts/stop_kitchen_arm.sh`.

## 2. The parts that are always visible
{: #frame}

<figure class="report-figure">
<a href="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The console at STOWED: header with status pills and SIMULATION no drives, the state strip with STOWED highlighted, Next: Enter Working State and Enter Teaching; the System State tab with State Controls, Feedback and Torque, the live 3D arm and the state graph; the emergency stop bar at the bottom."></a>
<figcaption>At STOWED, the usual starting point after Initialize. Next offers Enter Working State and Enter Teaching.</figcaption>
</figure>

| Part | What it shows | How to use it |
| --- | --- | --- |
| Status pills (top left) | **Feedback** (drive feedback verdict from the feedback bridge), ROS link, **Motors Ready**, joystick | All four should be green-ish before Initialize on the arm. *Feedback N/A* means no bridge is running (normal in mock) |
| **SIMULATION · no drives** (purple, top right) | Appears when no drives are behind the console: the mock profile or `ui-dev` | If it is missing, the buttons move the real arm |
| **● REC m:ss** | Blinks while a teach recording runs, with the elapsed time | Visible from every tab |
| Operation / TOOL | One colour per mode: **AUTO** blue (buttons and presets), **MANUAL · JOINT JOG** amber (sticks drive single joints), **MANUAL · TOOL JOG** teal (sticks drive the gripper, [tool jog](../tool-jog/)); an orange **Jogged off …** pill after a jog; current tool | Toggle in State Controls, only in stable states; PS switches the jog. The 3D arm view shows the same colours top right |
| State strip | Layer 2 (BOOT … ESTOP) and, in READY, layer 3 (IDLE, PREP_POSE, …, REPLAYING) with the running phase | The highlighted box is where the state machine is; hover for a description |
| **Next:** | The (at most four) actions valid right now, the usual one in blue | Clicking one is the same as clicking that button in State Controls, with the same dialogs, so a normal session needs no tab switching |
| ESTOP bar (bottom) | ESTOP CLEAR or EMERGENCY STOP ACTIVE with the reason | **Emergency Stop** works in every state; see [section 3.6](#estop) |

## 3. The screens
{: #screens}

### 3.1 System State: run the arm
{: #system-state}

**For:** every state change, from Initialize to Shut Down, and a first look at feedback.

**Left:** *State Controls*, grouped by what they do. A button is enabled only where the state machine accepts it (in AUTO unless noted):

| Group | Button | Enabled in | Does |
| --- | --- | --- | --- |
| Start and stop | Initialize System | WAITING_MANUAL_INIT | Opens the zero dialog: rest the arm at the home markers, then **Zero** |
| | Enter Working State | STOWED | Leaves home for READY (IDLE) |
| | Stow | READY (not while replaying) | Back home, to STOWED |
| | Shut Down (red outline) | STOWED, BOOT, MANUAL INIT, ESTOP; READY at IDLE or PREP_POSE | Asks first; from READY it stows, then stops every process |
| | Toggle AUTO/MANUAL | STOWED; READY at IDLE, PREP_POSE, OVER_POT | MANUAL: sticks and triggers jog the joints ([joystick](#joystick)) |
| Drag teaching | Enter / Exit Teaching | STOWED / TEACHING | [Drag teaching](../drag-teaching/) |
| | Start / Stop Recording | TEACHING | Red outline while recording |
| | Replay Latest | READY at PREP_POSE | Replays the newest recording; any other one from the Trajectories tab |
| Working poses | Enter Prep Pose → Go to Over Pot → Start Stirring | READY at IDLE → PREP_POSE → OVER_POT | The demo sequence; Stop Stirring ends after the current circle |

The line under the buttons repeats the state manager's answer ("Accepted: …" or "Rejected: …"). *Feedback and Torque* lists the joint angles, speeds, measured and model torques.

**Right:** *Arm (live)*, the URDF arm posed from the measured angles (drag to orbit, Shift-drag to pan, wheel to zoom, double-click to reset), and the *State Graph* of layer 2 with the current state outlined.

### 3.2 System State while teaching
{: #teaching}

<figure class="report-figure">
<a href="{{ '/assets/console-teaching-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-teaching-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The console in TEACHING while recording: REC 0:02 in the header, TEACHING highlighted in the state strip and the state graph, Next: Exit Teaching and Stop Recording (red outline); in State Controls only Exit Teaching and Stop Recording are enabled."></a>
<figcaption>Teaching with a recording running: everything except Exit Teaching, Stop Recording and Emergency Stop is locked.</figcaption>
</figure>

**How:** at STOWED click **Enter Teaching** (Next or State Controls). The arm goes home → prep and the state becomes TEACHING; move it by hand. **Start Recording**, demonstrate, **Stop Recording**: the Trajectories tab selects the new file and asks for a title. **Exit Teaching** brings the arm back home and to STOWED. Joystick: **Share** enters and exits, **L1** starts and stops recording.

### 3.3 Trajectories: the recording library and replay
{: #trajectories}

<figure class="report-figure">
<a href="{{ '/assets/console-replay-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-replay-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The Trajectories tab during a replay: the library table on the left with one recording; on the right its title, description, id, length, data channels and replay estimate, a plot of J1 to J5 in degrees with a vertical cursor at 10.1 of 38.4 s; buttons Title and Description, Edit Trajectory, Move to Trash, Preview in RViz and Replay. The state strip shows REPLAYING, phase REPLAY RUN."></a>
<figcaption>Replaying: the cursor sweeps over the recording at the replay's timing (here 10.1 s of 38.4 s, slowed to the speed limit).</figcaption>
</figure>

**For:** finding, naming and replaying recordings (and their edited versions).

**How:**

1. Pick a recording in the list (newest first). The right side shows its details, the five joint angles over time and, under *Replay*, how long the replay will take after slowing to the speed limits.
2. **Title and Description…** names it; the recorded data are never changed. **Move to Trash…** moves the file to `~/remibot_teach/.trash/` (it can be moved back).
3. **Preview in RViz** plays it in the MoveIt window without moving the arm; works in every state.
4. Bring the arm to PREP_POSE (AUTO) and click **Replay**: turn J1, approach the first point, run, retract, back to prep. The phase is shown in the state strip and the cursor follows the run.
5. **Edit Trajectory…** opens it in the editor.

### 3.4 Trajectory Editor: tidy a recording into a new version
{: #editor}

<figure class="report-figure">
<a href="{{ '/assets/console-editor-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-editor-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The Trajectory Editor: five lanes J1 to J5 over 24 s with a selected range from 9.5 to 14.5 s, buttons Keep Only Selection, Cut Out Selection and Clear; on the right the tools Shorten Pauses, Smooth, Set Speed and Freeze Joint, the edit list with Smooth (sigma 50 ms), the result line saying the version replays in 43.1 s, a table of ranges, peak speeds and accelerations, and the check line Within the drive limits, no jumps, ends at rest."></a>
<figcaption>After Smooth, with 9.5–14.5 s selected for trimming or cutting. The check line at the bottom right decides whether the version can be saved.</figcaption>
</figure>

**For:** cutting a recording to the useful part, removing pauses, smoothing, changing the speed, holding one joint still. The recording itself is never changed; saving writes `<recording>_v1`, `_v2`, … into the library.

**How:** choose a recording at the top and **Open**. Drag across the lanes to select a range, then **Keep Only Selection** (trim) or **Cut Out Selection**. The tools on the right work on the whole trajectory. Every edit is added to the list (**Undo Last**, **Reset**); grey lines show the trajectory before the last edit. Under *Result*: the replay time, per-joint range, peak speed and acceleration, and the check line (drive limits, jumps, start and end at rest). **Check Self-Collision**, **Preview in RViz**, then save under a title. Details and limits: [Drag teaching, section 6](../drag-teaching/#editor).

### 3.5 Joints and Scope, Data Recorder, Logs
{: #other-tabs}

<figure class="report-figure">
<a href="{{ '/assets/console-scope-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-scope-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The Joints and Scope tab: a joint table with current, angle, speed, temperature and fault per joint, the tool position and orientation, a signal selector set to Current; on the right a scrolling plot of J1 to J5 and the live 3D arm."></a>
<figcaption>Joints and Scope (values from the console's built-in mock, which also invents currents and temperatures).</figcaption>
</figure>

| Tab | For | How |
| --- | --- | --- |
| **Joints and Scope** | Watching the drives: current, angle, speed, temperature and fault per joint, the tool pose (xyz, rpy) and a scrolling plot | Choose the plotted signal under the table. Read-only: nothing here commands the arm |
| **Data Recorder** | The runs written by `data_recorder` to `data/recordings/` (MCAP with every `/md/*` topic, joint states, targets, joystick and state messages) | **Start segment** / **End segment** cut a run by hand; select a run to read its `metadata.yaml`, add notes, **Analyze** or **Gravity replay** (offline scripts). **Replay to ROS** plays the bag back onto the ROS graph, including `/md/motion_command` and `/remibot/transition_cmd`: use it only with the arm's stack stopped |
| **Logs** | Everything the console reports (requests, answers, warnings) with times | **Clear Log** empties the view; the state manager's own log is in its tmux pane |

### 3.6 Emergency stop and reset
{: #estop}

<figure class="report-figure">
<a href="{{ '/assets/console-estop-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-estop-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The console in EMERGENCY_STOP: red EMERGENCY STOP ACTIVE in the bottom bar, the Emergency Stop button disabled and the amber Reset (re-init at home markers) button enabled, also offered under Next; only Shut Down is enabled in State Controls."></a>
<figcaption>ESTOP latched. Next offers the reset; its label says what reset will do.</figcaption>
</figure>

**Emergency Stop** (bottom right, or **Options** on the joystick) latches ESTOP in any state: running motions are cancelled, teaching holds the arm with the stiff spring. The bar turns red and shows the reason (for example a lost drive). The amber reset button says what follows:

- **Reset (arm moves home)**: the drives kept their calibration; MoveIt plans the arm back home.
- **Reset (re-init at home markers)**: calibration is lost (a drive went silent or teaching faulted); rest the arm at the home markers and **Initialize** again, which re-zeroes and re-enables the drives.

In ESTOP, **Shut Down** is allowed after a warning: the drives are released, so support the arm first.

### 3.7 Joystick
{: #joystick}

The joystick sends the same requests as the buttons; the state manager applies the same rules. Pick a mode above the drawing to see what each control does there; the table under it lists every mode and the constants in the code. The tool jog is explained in [Tool jog](../tool-jog/).

{% include joystick.html %}

## 4. Mock mode: the whole console without drives
{: #mock}

`./start_kitchen_arm.sh mock` (or `ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=mock`) runs the console and the **real** state manager on MoveIt's fake hardware. Every button behaves as on the arm, but the arm that moves is the one in RViz. Only the drives are replaced, by `scripts/mock_drives.py`:

| On the arm | In mock |
| --- | --- |
| `motor_init` reports motors ready after encoder init | `mock_drives.py` reports ready once `/joint_states` from the fake hardware arrives |
| State manager watches `/md/joint_states` for silent drives | Off (`simulated_drives:=true`); no drive can be lost |
| Teach controller: IMPEDANCE, drag by hand | Same services; the arm goes home → prep on the fake controller, then you move it with RViz's MotionPlanning panel (drag the marker, **Plan & Execute**); recording samples `/joint_states` at 100 Hz |
| MANUAL joystick jog through the joint mapper | Forwarded to the fake controller |
| Recordings in `~/remibot_teach/` | In `~/remibot_teach_mock/` (set `REMIBOT_TEACH_DIR` to change), so mock files never appear in the arm's library |

**Not simulated:** torques (no τ meas, no gravity sag, recordings carry no torques), tracking errors, drive faults, the feedback bridge (*Feedback N/A* is expected). The header shows **SIMULATION · no drives** the whole time. Mock needs only `kitchen_arm_ws` built; `motor_test_ws` and the CANdle are not used.

**A first session in mock** (about 5 minutes):

1. `./start_kitchen_arm.sh mock`; wait for the console and RViz.
2. **Initialize System** → **Zero**. The state goes CALIBRATING → STOWED.
3. **Enter Teaching**. In RViz the arm moves home → prep; the state becomes TEACHING.
4. **Start Recording**. In RViz drag the interactive marker somewhere reachable, **Plan & Execute**; repeat two or three times. **Stop Recording** and give it a title.
5. **Exit Teaching** (the arm returns home, STOWED) → **Enter Working State** → **Enter Prep Pose**.
6. Trajectories tab: select the recording, **Preview in RViz**, then **Replay**. Watch the phases in the state strip and the cursor on the plot.
7. Optional: **Edit Trajectory…**, Shorten Pauses, save a version, replay it.
8. **Emergency Stop** during a replay, then the reset, to see how recovery looks.
9. **Shut Down**: the arm stows, then every pane closes.

## 5. Where it is in the code
{: #code}

| File | Role |
| --- | --- |
| `kitchen_qt/ui/main_window.py` | Window, tabs, header |
| `kitchen_qt/ui/system_state_panels.py` | State Controls, Next, REC light, ESTOP bar |
| `kitchen_qt/ui/trajectory_library_panel.py`, `trajectory_editor_panel.py` | Trajectories and editor tabs |
| `kitchen_qt/ui/widgets/arm_view.py` | Arm (live) |
| `kitchen_qt/backend/ros2_state_driver.py` | Requests to and state from the state manager |
| `remibot_console/system_state_manager.py` | The state machine that decides |
| `scripts/mock_drives.py` | Drive stand-in for the mock profile |
