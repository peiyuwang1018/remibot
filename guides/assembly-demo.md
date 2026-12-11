---
layout: handbook
lang: en
translation_key: assembly-demo
title: Collaborative assembly demo
nav_title: "Assembly demo"
section: Project
subgroup: current
nav_order: 21
permalink: /guides/assembly-demo/
summary: Semester demo. Given the STEP file of a product nobody has seen, the system derives the assembly constraints and a step plan, the arm stages parts ahead of time, and a camera follows the build and checks for mistakes. Architecture, method, practice path, related work and team split.
---

## 0. Status
{: #status}

| Item | State (2026-12-11) |
| --- | --- |
| Direction | Set after discussion on 1 Dec: LLM-supported task planning for collaborative assembly at a distance. Made concrete at the meeting on 7 Dec: take a CAD file (STEP), derive the parts and the assembly logic from it, guide a person through assembling a product they have never seen, always have the parts for the next one or two steps ready, and monitor for assembly mistakes |
| Page version | Second version. The 2 Dec version had a hand-written task graph per product; this version derives the order constraints and the step plan from the CAD geometry (§3) |
| Object set and deadline | Deadline not fixed. Algorithms are developed and tested on the gripper's STEP file; the physical demo uses a purpose-designed 3D-printed kit (§7) |
| Design | Draft, to be reviewed with Björn |
| Code | The upstream pipeline (offline layer in §2) lives in its own repository, [cad2mise](https://github.com/peiyuwang1018/cad2mise). Version 0.1 of 8 Dec: STEP reading, fasteners and bought units, blocking and tool-access rules, three known-answer tests passing. 9 Dec: browser step player. 11 Dec: tested on the gripper; the plan avoids geometric conflicts but is not how a person assembles (parts left hanging, a rail slid in along its axis, screws grouped with the wrong step). Reference order for the gripper agreed; version 0.2 designed (preferred insertion directions, fastener ownership, stability and moving parts, a multi-layer relation graph with a checker; an LLM planner under discussion). Online part not started |
| Planner handbook | Method, gripper findings, 0.2 design, references and the dated log of the planner: [cad2mise handbook](https://peiyuwang1018.github.io/cad2mise/) (Chinese for now). This page keeps the demo-level decisions |

This page collects the decisions for the demo. Each conclusion is added here with its date, and the dated discussion goes into the [project board](../project-board/) log.

## 1. Goal and scope
{: #goal}

A person at a table assembles a product they have never seen. Beforehand the system receives only the product's STEP file. It has collected no data for this product and has not been trained or labelled for it. The system has to

1. read the STEP file and obtain the part list, the order constraints between parts and a step plan;
2. show each step on a screen: an animation, the tools needed and why this step has to happen here;
3. let the arm stage the parts for the next one or two steps ahead of time, following the order constraints;
4. follow the build with a camera, check for mistakes when a part is picked up and when it is placed, and say how to correct them;
5. return misplaced parts to the tray while the person's hands are away.

The collaboration keeps the principle of the first version: **at a distance**. The arm never hands a part directly to the person and never touches the assembly.

“A product nobody has seen” means here that changing the product means changing only the STEP file.

Out of scope this semester: the robot assembling by itself, hand-to-hand handover, products without CAD, and judging whether a screw is tight.

## 2. Architecture
{: #architecture}

<figure class="tfig">
<img src="{{ '/assets/tutorials/assembly-pipeline.svg' | relative_url }}" alt="Two layers. The offline layer runs once per new product: CAD parsing, part knowledge, assembly analysis, assembly plan. The online layer runs continuously: perception, world state, task executive, execution and interaction. Part knowledge feeds templates and grasps to perception; the assembly plan feeds the plan and constraints to the task executive.">
<figcaption><b>Figure 1.</b> The two layers of the system. The offline layer turns one STEP file into <code>assembly_plan.json</code>; the online layer keeps comparing the world state with the plan, and staging, hints and warnings all follow from that comparison. The blue boxes are this project's own research content; the other modules use existing open-source implementations wherever possible.</figcaption>
</figure>

| Module | Input | Output |
| --- | --- | --- |
| CAD parsing | STEP file | `parts.json`: for each part its mesh, assembled pose, kind (made, purchased, fastener) and size |
| Part knowledge | `parts.json` | Render templates for segmentation, a grasp set per part, symmetries, a list of look-alike parts |
| Assembly analysis | `parts.json` | Order constraints (a partial order), step grouping, tools per step, checkpoints (§3–§5) |
| Assembly plan | Analysis results | `assembly_plan.json`: steps, target poses, explanation text, animation, tray layout |
| Perception | D435i colour and depth | Part identity and 6D pose, hand keypoints |
| World state | Perception output | `world_state`: whether each part is in its tray slot, staged, in a hand or built in |
| Task executive | Plan, `world_state` | Staging commands, hints, mistake reports, checkpoint requests |
| Execution and interaction | Executive commands | Pick and place `stage(part, slot)`, assembler screen, speech |

The large language model does two things only: it interprets what the person says, and it rewrites constraint records into readable explanations. It does not decide the assembly order and does not command the arm. The order comes from geometric and physical checks, and every sentence of an explanation can be traced back to one check record (§3.2).

## 3. From CAD to assembly order
{: #sequence}

### 3.1 What a STEP file contains
{: #step-content}

A STEP file usually provides three things: the assembly tree (which parts belong to which sub-assembly), the exact geometry of each part (B-rep: faces, edges and their surface equations), and each part's pose in the assembled state.

It usually does **not** contain mates. In Fusion or SolidWorks the designer aligns parts with mate constraints, but these are normally lost on STEP export and only the resulting poses remain. STEP AP242 can carry manufacturing information such as tolerances (PMI), but exports rarely include it. The assembly logic therefore has to be derived from where the parts are and what they look like; the file will not state the order.

### 3.2 Blocking and order constraints
{: #blocking}

The classical starting point is **assembly by disassembly**: start from the assembled state, remove one part at a time, and the reversed removal sequence is a feasible assembly sequence. The question becomes: which part can be removed in the current state?

Let the parts be $$P=\{p_1,\dots,p_n\}$$ with known assembled poses. Take a set of candidate removal directions $$D$$: the axis directions $$\pm x,\pm y,\pm z$$ plus the axis of every cylindrical face in the B-rep. Most insertions run along the axis of a hole, shaft or pin, which is one reason to work from STEP rather than from meshes alone.

Define the directional blocking relation

$$
B_d(i,j)=\begin{cases}1, & p_i \text{ collides with } p_j \text{ when translated along } d \text{ by some } t\in(0,L]\\ 0, & \text{otherwise}\end{cases}
$$

where $$L$$ is long enough for the bounding box of $$p_i$$ to clear all other parts. With $$S$$ the set of parts still present, $$p_i$$ can be removed if and only if some direction is free of every remaining part:

$$
\exists\, d\in D:\quad \forall\, j\in S\setminus\{i\}:\ B_d(i,j)=0 .
$$

Removing a removable part again and again until only the base part remains gives a disassembly sequence.

A simple sufficient condition gives order constraints. If part $$p_j$$ **alone** blocks every removal direction of $$p_i$$,

$$
\forall\, d\in D:\ B_d(i,j)=1 ,
$$

then $$p_j$$ has to come off before $$p_i$$ during disassembly, so $$p_i$$ has to go in before $$p_j$$ during assembly, written $$i\prec j$$.

<figure class="tfig">
<img src="{{ '/assets/tutorials/assembly-blocking.svg' | relative_url }}" alt="Left: section through a housing with a bearing, an end cap with four screws and a side plate. The bearing is blocked upwards by the cap and sideways by the housing; a hex-key sweep is drawn above a screw. Right: the derived order graph, one chain housing, bearing, end cap, screws and a second chain housing, plate, screw.">
<figcaption><b>Figure 2.</b> A minimal example. Every removal direction of the bearing is blocked by the housing or the end cap, so the cap comes off first and the bearing goes in first; the screws pass through the cap, so they come after it. There is no constraint between the plate branch and the bearing branch: fitting the plate first is entirely correct and the system must not warn.</figcaption>
</figure>

Figure 2 shows a fact that matters for the demo: **the feasible assembly sequences form a partial order, not one fixed sequence.** Homem de Mello and Sanderson's AND/OR graph represents all feasible plans compactly; describing the internal structure of an assembly through directional blocking goes back to Wilson and Latombe's non-directional blocking graph.

The task executive therefore uses two rules:

- **Checking:** when part $$k$$ is built in while some $$i\prec k$$ is still missing, report an order mistake. Any order that respects $$\prec$$ is correct.
- **Staging:** the staging area holds parts whose predecessors are all built in, the “frontier” of the partial order, not the next two parts of one fixed sequence.

The sufficient condition above covers only the case where one part blocks all directions. In general the directions of $$p_i$$ may be blocked by different parts, and the constraint becomes a disjunction such as “remove A first or remove B first”, which needs a full disassembly search or an AND/OR graph. For the demo, pairwise constraints come first and a full search confirms that the plan is feasible.

Every constraint keeps its origin: which two parts, which direction, which check. The explanations on the screen are generated from these records, for example “The end cap goes in after the bearing: once the cap is on, the bearing is blocked axially by the cap and radially by the housing.” The language model only turns the record into a fluent sentence.

### 3.3 Constraints that geometry does not see
{: #beyond-geometry}

Directional blocking answers only whether a part fits in geometrically. Several kinds of constraints are invisible to it:

| Constraint | Example | Handling |
| --- | --- | --- |
| Stability under gravity | A part falls off unless someone holds it | Physics simulation checks each intermediate state, as ASAP does |
| Tool access | Screws do not block each other, but the hex key cannot reach | Collision check of a swept tool cylinder (§4) |
| Process semantics | Align before tightening, apply glue before fitting | Annotated by hand, or proposed by the language model and confirmed by a person |
| Personal habit | Large parts first or small parts first | Changes only the ranking within the partial order, never the hard constraints |

The first two can be computed and are hard constraints. The last two only change the ranking and may never override a geometric or physical check.

Sequence planning is not written from scratch. [Assemble Them All](https://arxiv.org/abs/2211.03977) plans assembly by disassembly with physics simulation, handles translational and rotational assembly (screws, interlocking puzzles), solves 80-part assemblies within minutes and releases a benchmark of thousands of real CAD assemblies; [ASAP](https://arxiv.org/abs/2309.16909) adds gravitational stability and learning-guided search. This project writes a simplified blocking analysis of its own as a baseline for understanding the problem and as a unit test, and hands complex assemblies to their open-source implementations.

### 3.4 Real CAD: the Remibot gripper
{: #real-cad}

Reading `kitchen_arm_ws/sim/cad/remibot_simplified_with_gripper.step` with [OCP](https://github.com/CadQuery/OCP) (the Python bindings of OpenCascade) gives the following for the gripper sub-assembly `Gripper_New`:

| Kind | Instances | Content |
| --- | --- | --- |
| Functional parts | 31 | 2 MGN7 rails, 4 carriages, the servo (a sub-assembly in the file), servo mount, crank, 2 slider connectors, 2 middle links, three finger layers per side, 4 MSB04-10 shoulder screws as pivots, 4 × 5909K1, 4 spacers |
| Socket head screws ISO 4762 | 51 | M2×6, M2×12, M2.5×20, M3×10, M3×12, M3×16, M3×20, M4×10: eight sizes |
| Nuts ISO 4032 / ISO 7040 | 18 | 10 plain M3 nuts, 8 M3 nylon-insert lock nuts |

The file shows how real CAD differs from a textbook example. The handling rules:

1. **Group fasteners.** Seventy per cent of the instances are fasteners; with one step per screw the plan would have a hundred steps. Fasteners are identified by the ISO number in their name and merged into one step with the part they hold, for example “fix the slider connector to the carriage with 4 × M2×6”. Screws and nuts are paired by coaxial contact.
2. **Merge purchased units.** A bearing may be modelled with its balls, and a locking bushing consists of two cones and several screws, yet in practice each is handled as one part. Purchased units are identified by four rules in order:
    - assembly tree: a sub-assembly node (such as the servo) is first taken as one unit;
    - name: a standard number or supplier part number (ISO, DIN, MGN, MSB, 5909K1, …) marks a purchased part;
    - geometric interlock: a group of parts that cannot be separated along any candidate direction (balls trapped between the rings) shows up as a mutually locked group in the blocking relation, which almost always means one unit;
    - manual switch: the interface lets the user mark any group as one unit.
3. **Do not trust the assembly tree blindly.** In the gripper file the MGN7 rail and its carriages are separate parts, although they are bought as a set and a carriage taken off the rail loses its balls. Designers structure the tree for design and manufacturing, not necessarily for assembly.
4. **A unit can carry a follow-up action.** A locking bushing is handled as one part, but after it is in place its own screws must be tightened crosswise. Besides merging, a part can carry a post-placement action.

The interactive model on the [gripper page](../gripper/) takes the gripper apart in a hand-chosen order: screws first, then the arm adapter, fingers, crank and links, slider connectors, and finally the carriages slide off the rails. This order can serve as the reference answer for the algorithm.

## 4. Tools and part semantics
{: #tools}

| Tool | Depth of handling | Note |
| --- | --- | --- |
| Hex keys, screwdrivers | Part of planning, as a hard constraint | Size follows from the fastener name; access is checked by a sweep |
| Jigs and fixtures | Flag the steps that need one | Designing fixtures automatically is a research field of its own |
| Arbor press, mallet | Hint on the step | The difficulty is recognising interference fits |
| Puller, jacking screws | Hint in the recovery flow | Their physical process is not planned |

**Tool sizes.** For ISO 4762 socket head screws the key size follows from the thread size and can be written into every step:

| Thread | M2 | M2.5 | M3 | M4 |
| --- | --- | --- | --- | --- |
| Hex key | 1.5 mm | 2 mm | 2.5 mm | 3 mm |

The keys needed go into the tray and are staged with the parts.

**Tool access constraint.** Let screw $$s$$ have head centre $$h_s$$ and axis direction $$a_s$$ pointing out of the head. The space the key occupies is approximated by a cylinder

$$
C_s=\{\,h_s+u\,a_s+r \;:\; u\in[0,\ell],\ \ r\perp a_s,\ \|r\|\le\rho\,\},
$$

with $$\ell$$ and $$\rho$$ the length and radius of the key. If some part $$p_j$$ intersects $$C_s$$, the key cannot reach, so $$s$$ has to be tightened before $$p_j$$ is fitted: $$s\prec j$$. The dashed box above the screw in Figure 2 is this cylinder. Two parts that do not block each other do not imply that a tool can reach, so this check has to be made separately.

**Jigs and fixtures.** The planner checks whether the partial assembly is stable under gravity after each step and whether two hands are enough. Steps where they are not are flagged “needs a holding aid”. Later the arm could act as that extra hand, but this conflicts with the decision that the arm only picks and places, so it is deferred.

**Press fits.** A bearing seat and its shaft have the same nominal size, so STEP does not show whether the fit is interference or clearance. A heuristic is used: a standard bearing on a shaft or in a bore of equal nominal size is marked as possibly pressed, and a person confirms it once.

**Disassembly for correction.** When a part is found wrong, the parts to remove first are those after it in the order graph that are already built in. If a pressed part has to come out, the hint suggests a puller; for parts with jacking threads, such as locking bushings, the instructions say how to push them out.

## 5. Monitoring and mistake detection
{: #monitoring}

Closing the loop is what separates this demo from staging alone. Without monitoring the system does not know when the person makes a mistake, and it cannot follow when the person changes the order.

### 5.1 Mistake types
{: #error-types}

| Mistake | Example | Detection | Difficulty |
| --- | --- | --- | --- |
| Wrong part | M3×10 and M3×12 swapped, left and right parts swapped | Which tray slot the hand entered tells which part was taken | Low |
| Wrong order | End cap fitted before the bearing | Built-in set compared with $$\prec$$ (§3.2) | Low |
| Wrong pose | Upside down, rotated by 90°, wrong hole | Observed pose compared with target pose (§5.3) | Medium |
| Not seated | A pressed part 2 mm short of its seat | Position error along the insertion direction | Medium |
| Small part missing | One screw missing, washer forgotten | Checkpoint before it is covered (§5.4) | High |
| Not tightened | Screw placed but not tightened | Not visible; ask the person | Not covered |

### 5.2 Prevent before detecting
{: #prevent}

A tray with fixed slots lets the system catch a wrong part and a wrong order **at the moment the part is picked up**, before it is fitted. When a hand enters a slot, the system checks at once whether all predecessors of that part are built in. If not, it warns immediately; the person has not fitted anything yet and the correction costs almost nothing.

### 5.3 Pose check
{: #pose-check}

Let $$T_i^{\mathrm{tgt}}$$ be the target pose of part $$p_i$$ relative to the base part, $$T_i^{\mathrm{obs}}$$ its observed pose, and $$G_i$$ its set of symmetry transformations. The pose error is the minimum over all symmetries:

$$
e_i=\min_{g\in G_i}\ \Big\|\log\!\big((T_i^{\mathrm{tgt}}\,g)^{-1}\,T_i^{\mathrm{obs}}\big)\Big\| .
$$

Translation and rotation get separate thresholds. Taking the minimum prevents a symmetric part turned by 180° from being reported as upside down; $$G_i$$ is computed from the mesh offline. “Not seated” is the component of the translation error along the insertion direction $$a_i$$ exceeding its tolerance.

### 5.4 Visibility checkpoints
{: #checkpoints}

A missing small screw is hard to see in real time, but the moment it becomes **invisible for good** can be computed. Offline, the CAD is rendered from the camera view after each step, giving the visible fraction $$v_e(k)$$ of element $$e$$ after step $$k$$. The last step at which it is visible is

$$
k_e^{*}=\max\{\,k : v_e(k)\ge v_{\min}\,\},
$$

and a checkpoint is inserted before step $$k_e^{*}+1$$, for example:

> Before fitting the end cap, please confirm that all four M2 screws are in.

The checkpoint combines a local camera check with the person's confirmation. Its position follows entirely from the CAD, which is more reliable than watching small screws throughout.

### 5.5 Warning strength from the cost of correction
{: #severity}

How many parts have to come off to correct a mistake follows from the order graph. With $$\prec^{+}$$ the transitive closure of $$\prec$$ and $$S_{\mathrm{built}}$$ the parts built in, the cost of correcting a wrongly fitted part $$e$$ is

$$
c(e)=\big|\{\,j\in S_{\mathrm{built}} : e\prec^{+} j\,\}\big| .
$$

With $$c(e)=0$$ a mild hint suffices; if the next step would cover the part (so $$c$$ is about to grow), the system interrupts at once. The cost of a mistake grows with time, so the warning has to come before it does.

### 5.6 Predicting error-prone spots from CAD
{: #error-prone}

Three kinds of error-prone spots can be computed from geometry offline and announced at the right step:

- **look-alikes:** screws of one series that differ only in length, or left and right parts that are mirror images;
- **near-symmetric parts:** a part that almost coincides with a rotated copy of itself but is not symmetric (for example one offset hole);
- **elements that get covered:** the objects of the checkpoints in §5.4.

The demo kit (§7) deliberately contains each kind so that detection can be tested.

### 5.7 When the state is updated
{: #update-timing}

While a hand is in the work area, occlusion is heavy and pose estimates are unreliable. The world state is updated and compared only after the hands have withdrawn from the work area, which removes most false warnings. Two cameras are suggested: one looking down on the tray and the hands to tell which part was taken, one at an angle on the assembly for pose estimation.

## 6. Desk tidying
{: #tidy}

Tidying is a supporting function, not a main contribution. The first stage handles **known parts** only. A part found outside the tray and the staging area goes to the task executive first, because it may itself be a mistake signal, for example a wrong part picked up and put down again. Once it is clear that it is unrelated, the arm returns it to its slot while no hand is nearby. This stage reuses the grasp sets from the part knowledge and needs no new segmentation or grasp generation.

Rules:

- neither the arm's target nor its path may enter the person's work zone (the region of the hand keypoints over the last few seconds, grown by a safety margin);
- the arm pauses when a hand enters;
- staging always has priority over tidying.

Unknown clutter (packaging, unrelated objects) is left to a second stage. It would need open-vocabulary segmentation and generic grasping, exactly the two things the fixed tray is designed to avoid. Related work: [TidyBot](https://arxiv.org/abs/2305.05658) uses a large language model to generalise a user's storage preferences from a few examples; [ManiCast](https://arxiv.org/abs/2310.13258) forecasts when a human arm will reach a shared area and retracts the robot beforehand; Tung et al. ([HRI 2024](https://arxiv.org/abs/2401.12965)) let the robot arrange the shared workspace to reduce the variance of human motion and improve intent prediction. The last one suggests a research goal for tidying: not only a tidy table, but a next step that is easier to predict and monitoring that is more reliable.

Tidying close to a person's hands needs speed and separation monitoring or power and force limiting. Whether Remibot can detect collisions has to be checked before M3.

## 7. Scene and kit
{: #scene}

| Zone | Content |
| --- | --- |
| Tray | A generic grid tray or foam mat on the robot side. The system assigns one cell to each part and tool from the CAD, the screen shows the layout and the person fills the tray accordingly |
| Staging area | Two or three marked places between robot and person where the arm puts parts |
| Work area | The person assembles here; only the person touches it |
| Screen | Facing the person: animation of the current step, tools, explanation, warnings and checkpoints |
| Cameras | One D435i looking down on tray and hands, one at an angle on the assembly; both calibrated to the robot base |

The first idea was to generate a tray from the CAD and 3D-print it. Printing a tray takes hours, which conflicts with changing the product on the spot. A generic grid tray that the person fills by following the screen needs no new hardware per product; filling the tray counts as preparation, and the camera checks it once filled.

The objects serve two purposes:

| Object | Use | Reason |
| --- | --- | --- |
| Gripper STEP | Algorithm development and offline evaluation, no physical demo | Its complexity is close to a real product (§3.4). But an M2 screw head is under 4 mm across; the D435i at 0.6 m resolves about 0.9 mm per pixel, so the head covers four or five pixels. MGN carriages should not be taken off and on repeatedly, and the gripper is mounted on the arm |
| 3D-printed demo kit | Physical closed-loop demo | 10–15 parts, each at least three to four centimetres and within the 0–80 mm gripper opening; M3 and M4 screws from the lab stock; can be assembled and taken apart any number of times; costs only filament |

The demo kit should deliberately contain the following, so that the demo and the evaluation have something to measure:

- a blocking relation that forces A before B;
- two branches whose order is interchangeable, to test that the system does not warn wrongly;
- a structure where a flange size decides the order, as with a timing pulley: if its flange is smaller than the bracket bore, it can go onto the motor first and pass through the bracket with it, otherwise it has to come last;
- a mirror-image pair, two screws of similar length and one near-symmetric part;
- one screw that a later part covers.

AprilTags remain as a fallback for perception in M2, so the executive and mistake checks can be tested before CNOS and FoundationPose are running.

## 8. Interaction flow
{: #flow}

| Step | Person | System |
| --- | --- | --- |
| Prepare | Selects a STEP file | Generates plan, animation, explanations and tray layout; the screen shows what goes into each cell |
| Fill the tray | Puts parts and tools into the tray as shown | Camera checks each cell and reports misplaced or missing items |
| Stage | — | Arm puts the parts on the frontier of the partial order into the staging area |
| Build | Takes parts and assembles | Checks part and predecessors at pick-up; compares poses once the hands withdraw; progress advances; arm refills the staging area |
| Checkpoint | Confirms on the screen | Local camera check and confirmation before a part gets covered |
| Mistake | Wrong part, wrong pose or wrong order | Screen shows expected and seen, why it is wrong and which parts must come off first |
| Question | “Why does this one go first?” | Language model answers from the constraint records |
| Tidy | — | With no hand nearby, misplaced parts go back to the tray |

## 9. Language and vision model
{: #model}

The model sits behind one adapter interface so that it can be swapped.

| Phase | Choice | Reason |
| --- | --- | --- |
| Prototype | A hosted model through its API | Fastest way to get the flow working |
| Demo and experiments | [Qwen3-VL](https://github.com/QwenLM/Qwen3-VL) 8B Instruct, run locally | Open weights under Apache-2.0, runs on one GPU when quantized, built-in 2D grounding; no network delay and reproducible results |

The model's input is the structured constraint records and the person's question. Its output is validated first: every part and constraint mentioned in an explanation must exist in the records, otherwise it is not shown. Check the GPU memory on the lab PC with `nvidia-smi` before choosing the quantization.

## 10. Team split
{: #team}

Three workstreams. The interfaces are fixed in §2, so each stream can be developed and tested on its own.

| Stream | Content | Owner |
| --- | --- | --- |
| A · Robot and integration | Arm repair and calibration, camera–robot calibration, pick-and-place skills, gripper node, integration | Peiyu |
| B · Perception and monitoring | Printing the demo kit, the tray, CNOS and FoundationPose, hand keypoints, `world_state`, mistake detection, recorded test scenes | to agree |
| C · CAD and planning | STEP parsing and part semantics, blocking and tool-access analysis, planner back end, assembly plan, animation and explanations, assembler screen, language adapter | to agree |

Weekly: each stream shows one recorded or live result against its milestone.

## 11. Practice path
{: #practice}

Every open-source module is brought in the same way, in four steps: read the paper to understand the problem it solves, its assumptions and where it fails; run the authors' example; switch to our data; only then modify it. Every module must state its input, output and failure conditions, and it gets a test **with a known answer** before it sees real data.

| Module | Open-source implementation | First test with a known answer | Integration |
| --- | --- | --- | --- |
| STEP parsing | [OCP](https://github.com/CadQuery/OCP) (`pip install cadquery-ocp`) | Instance counts of the gripper STEP match §3.4 | Writes `parts.json` |
| Blocking and tool access | [trimesh](https://trimesh.org/) + [python-fcl](https://github.com/BerkeleyAutomation/python-fcl) | A motor bracket generated parametrically with CadQuery: motor, L bracket, 4 screws, timing pulley; changing the flange diameter must change the order constraints | Writes constraint records |
| Planner back end | [Assemble Them All](https://github.com/yunshengtian/Assemble-Them-All), [ASAP](https://asap.csail.mit.edu) | The authors' examples first, then the gripper, compared with the order on the gripper page | Reads meshes and poses, returns a sequence |
| Novel-part segmentation | [CNOS](https://github.com/nv-nguyen/cnos) | Templates rendered from the demo kit's CAD, segmentation on recorded images | CAD templates only, no training |
| Pose estimation | [FoundationPose](https://github.com/NVlabs/FoundationPose) | Static part on the table, compared with the pose from an AprilTag | CAD mesh only, no training |
| Hand keypoints | [MediaPipe Hands](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker) | Which tray cell a hand entered, on recorded video | Reports the slot entered |
| Task executive | [py_trees](https://github.com/splintered-reality/py_trees) or [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) | A scripted “person” who builds in order, skips a step, takes a wrong part, fits one upside down; check the system's reactions | Reads `world_state`, issues commands |
| Pick and place | Existing MoveIt 2 and drive stack | Every part type from its slot to the staging area and back | `stage(part, slot)` |

Two working habits:

- code written with AI help often runs and still gives wrong results, so the tests with known answers cannot be skipped;
- results and failures of each module are written down here or in the board log as the work goes on; these notes later become the method section and appendix of a paper.

## 12. Milestones and evaluation
{: #milestones}

| Milestone | Done when | Arm needed |
| --- | --- | --- |
| M0 Design | This page is reviewed; the demo kit is designed | No |
| M1 Offline chain | For the motor bracket, the gripper and the demo kit, plan, animation and grounded explanations are generated automatically; offline measures reported on a subset of the Assemble Them All benchmark | No |
| M2 Camera-only monitoring | On recorded scenes the tracker follows a complete build, and every kind of scripted mistake is reported | No |
| M3 Pick and place | The arm moves every part type from its slot to the staging area and back | Yes |
| M4 Closed-loop demo | Given an unseen STEP on the spot: plan generated, tray filled by following the screen, arm stages, person builds, an injected mistake is caught and corrected as instructed | Yes |

**Offline measures:** success rate of automatic planning, average number of steps after grouping, share of assemblies stuck on purchased units or closed linkages.

**Online measures:** detection rate per mistake type, delay from mistake to warning, false warnings, total assembly time, time from a finished step to the next parts being ready, operator interventions, and **the preparation time for a new product**. The last one shows best what “only a STEP file” is worth.

**Evaluation:** 8–12 people who have not seen the demo kit, under three conditions: paper instructions only, a [D-RMGPT](https://arxiv.org/abs/2408.11761)-style baseline (order relations given by hand, a vision-language model judging whether each part is in place), and this system. A separate set of runs with scripted mistakes measures the detection rate per type. The recordings can be turned into a small benchmark.

## 13. Related work and positioning
{: #related}

A literature search on 8 Dec (web search; IEEE Xplore, Scopus and the CIRP journals not yet searched systematically) found that each module of the system has been done on its own, but not the closed loop of deriving the order constraints from CAD, using them to drive staging and mistake detection, and letting the person deviate from the plan.

| Direction | Representative work | What this project takes | Gap to this project |
| --- | --- | --- | --- |
| Assembly order from CAD | AND/OR graph (1990); non-directional blocking graph (1994); [JoinABLe](https://arxiv.org/abs/2111.12772) (CVPR 2022); [Assemble Them All](https://arxiv.org/abs/2211.03977) (SIGGRAPH Asia 2022); [ASAP](https://arxiv.org/abs/2309.16909) (ICRA 2024) | Assembly by disassembly, partial-order representation, planners and benchmark | One sequence for a robot or simulation; no person, no closed loop |
| Instructions from CAD | [AR assembly instructions](https://publica-rest.fraunhofer.de/server/api/core/bitstreams/877ec293-92ec-4b16-97fc-17029d2bd4ff/content) (CIRP CMS 2018); [work instructions from CAD](https://documentserver.uhasselt.be/bitstream/1942/33430/1/1-s2_0-S2212827120314190-main.pdf) (Procedia CIRP 2020); [ARCaide](https://publica.fraunhofer.de/signposting/describedby/461d1f69-3736-4563-88a1-4638e7de7c9c); [BrickPal](https://arxiv.org/abs/2307.03162) (2023) | How step instructions are presented; BrickPal points out that pre-generated instructions fix one deterministic order | Do not monitor what the person actually built; no robot |
| Human–robot collaborative assembly | [D-RMGPT](https://arxiv.org/abs/2408.11761) (2024, journal 2026); [Chen and Deng](https://arxiv.org/abs/2601.00978) (2026); [CoViLLM](https://arxiv.org/abs/2603.11461) (2026); Unhelkar et al. (2018); Nemlekar and Nikolaidis (2023) | Delivering the next part, letting the person deviate, local replanning on deviation | Order relations given by hand or from language; only “is the part there”, no pose check |
| Assembly state monitoring | [ASDF](https://arxiv.org/abs/2403.16400) (2024); [ViMAT](https://arxiv.org/abs/2506.15285) (2025); [stage verification](https://arxiv.org/abs/2507.17304) (2025) | Fusing pose and state; state transitions with CAD and instructions as priors | Need product-specific training, or the instructions are given beforehand |
| Perception from CAD only | [CNOS](https://arxiv.org/abs/2307.11067) (2023); [FoundationPose](https://arxiv.org/abs/2312.08344) (CVPR 2024) | Novel-part segmentation and 6D pose, both without training | Perception only |

The closest system is D-RMGPT: GPT-4V judges which parts are in place, GPT-4 decides the next step, the robot delivers the part, and the operator may deviate from the suggested order; in a toy-aircraft assembly, inexperienced operators needed 33 % less time than with the manual process. Its order relations are given to the system by hand as one image, and its state goes no further than “in place or not”. Chen and Deng align RGB-D observations with the design specification and update the plan locally only when an observation deviates; this is closest to the partial-order executive here, but their objects are building structures.

<figure class="tfig">
<a href="{{ '/assets/papers/drmgpt-fig1-architecture.webp' | relative_url }}"><img src="{{ '/assets/papers/drmgpt-fig1-architecture.webp' | relative_url }}" width="1600" height="1093" loading="lazy" alt="D-RMGPT structure: on the left the toy-aircraft assembly and pizza preparation scenarios; DetGPT-V (GPT-4V) takes scene images, pointing images and speech and outputs identified objects and commands; R-ManGPT (GPT-4) plans the next actions and outputs end-effector position, rotation and gripper state; in the pizza scenario a 3D CNN with an LSTM recognises the person's action from video."></a>
<figcaption><b>Figure 3.</b> The structure of D-RMGPT. DetGPT-V identifies objects and commands from scene images, pointing images and speech; R-ManGPT plans the next step from them and outputs discrete end-effector actions. In the toy-aircraft assembly the system needs one image listing all components and their precedence relations (Figure 3 of the paper), which is exactly the part this project derives from STEP; the state goes no further than whether a part is in place, with no pose check. Source: M. Forlini, M. Babcinschi, G. Palmieri, P. Neto, “D-RMGPT: Robot-assisted collaborative tasks driven by large multimodal models”, <i>Biomimetic Intelligence and Robotics</i> 6 (2026) 100334, Figure 1, <a href="https://doi.org/10.1016/j.birob.2026.100334">doi:10.1016/j.birob.2026.100334</a>. Published under <a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>; resized and converted to webp here, content unchanged.</figcaption>
</figure>

**Contributions this project can claim:**

1. One STEP file as the only input, driving planning, perception templates, the tray, mistake detection and explanations; a new product needs no data collection or training;
2. order constraints derived automatically from geometry, tool access and stability checks and used as a partial order by the person and the executive; every sentence of an explanation traces back to a check record;
3. pose-level mistake detection, plus two practices not found in this search: predicting error-prone spots from CAD and placing checkpoints by visibility. A dedicated search on assembly mistake detection is needed before claiming these two as new.

**Claims to avoid:** “the first human–robot collaborative assembly guidance system”, “the first to generate assembly instructions from CAD”. Several works do both.

**On figures:** Figures 1 and 2 are drawn for this page. Figure 3 comes from the journal version of D-RMGPT, which is open access under CC BY 4.0; the caption gives the credit and the changes it requires. Most other papers carry no licence that allows reproduction, so this page only links to them: Figure 1 of ASDF and of ViMAT shows each system's structure, Figure 1 of Assemble Them All a numbered assembly order, and Figures 2 and 4 of ASAP its disassembly search tree and the stability comparison with Assemble Them All.

## 14. Open questions
{: #open}

- Deadline for the demo.
- Owners of streams B and C.
- Detailed design of the demo kit, and how it is printed and laid out.
- The Assemble Them All documentation describes running it on custom meshes (added in March 2023); to verify whether it reads our “meshes plus poses” directly and how it copes with assemblies full of fasteners. Same for ASAP.
- Screen hardware and where it stands.
- Whether the lab PC's GPU can run a local vision-language model.
- Whether Remibot can detect collisions or limit force when tidying near a person's hands.

## 15. Decision log
{: #decisions}

| Date | Decision |
| --- | --- |
| 2026-12-02 | Assembly with a designed kit instead of arbitrary objects. Language model only interprets requests; task graph and step checks are deterministic. A screen shows instructions to the person. Model behind an adapter: hosted for the prototype, local Qwen3-VL 8B for the demo. Three workstreams. |
| 2026-12-07 | Demo requirements stated at the meeting: STEP as input, guide a person through assembling an unseen product, have the parts for the next one or two steps ready, monitor for assembly mistakes. |
| 2026-12-08 | Order constraints are derived from geometry and used as a partial order, replacing hand-written task graphs; sequence planning reuses Assemble Them All / ASAP, with only a simplified blocking analysis of our own as a baseline. The arm only picks and places, no hand-to-hand handover. Closed-loop mistake detection is central; the monitoring stream starts together with offline planning and does not depend on the arm. Merging purchased units, grouping fasteners and naming the tools per step are required; tool-access constraints and modular decomposition are research points; press fits, pullers and jacking screws are hints only. The gripper STEP is used for algorithm development, a 3D-printed kit for the physical demo; the tray becomes a generic grid filled by following the screen. Desk tidying is a supporting function, first for known parts only. Streams reorganised as A robot and integration, B perception and monitoring, C CAD and planning. |

## References
{: #references}

- L. S. Homem de Mello, A. C. Sanderson, "AND/OR graph representation of assembly plans", *IEEE Transactions on Robotics and Automation* 6(2), 1990.
- R. H. Wilson, J.-C. Latombe, "Geometric reasoning about mechanical assembly", *Artificial Intelligence* 71(2), 1994.
- K. D. D. Willis et al., "[JoinABLe: Learning bottom-up assembly of parametric CAD joints](https://arxiv.org/abs/2111.12772)", *CVPR*, 2022.
- Y. Tian et al., "[Assemble Them All: Physics-based planning for generalizable assembly by disassembly](https://arxiv.org/abs/2211.03977)", *ACM Transactions on Graphics* 41(6) (SIGGRAPH Asia), 2022.
- Y. Tian et al., "[ASAP: Automated sequence planning for complex robotic assembly with physical feasibility](https://arxiv.org/abs/2309.16909)", *IEEE ICRA*, 2024.
- "[Generation of AR-enhanced assembly instructions based on assembly features](https://publica-rest.fraunhofer.de/server/api/core/bitstreams/877ec293-92ec-4b16-97fc-17029d2bd4ff/content)", *51st CIRP Conference on Manufacturing Systems*, 2018.
- "[Semi-automatic extraction of digital work instructions from CAD models](https://documentserver.uhasselt.be/bitstream/1942/33430/1/1-s2_0-S2212827120314190-main.pdf)", *Procedia CIRP* 97, 2020.
- Fraunhofer, "[ARCaide: Automated generation of AR-based assembly instructions using CAD data](https://publica.fraunhofer.de/signposting/describedby/461d1f69-3736-4563-88a1-4638e7de7c9c)".
- Y. Shi et al., "[BrickPal: Augmented reality-based assembly instructions for brick models](https://arxiv.org/abs/2307.03162)", 2023.
- M. Forlini, M. Babcinschi, G. Palmieri, P. Neto, "[D-RMGPT: Robot-assisted collaborative tasks driven by large multimodal models](https://doi.org/10.1016/j.birob.2026.100334)", *Biomimetic Intelligence and Robotics* 6, 100334, 2026 (open access, CC BY 4.0; preprint [arXiv:2408.11761](https://arxiv.org/abs/2408.11761)).
- Y. Chen, M. Deng, "[From perception to symbolic task planning: Vision-language guided human-robot collaborative structured assembly](https://arxiv.org/abs/2601.00978)", 2026.
- J. Zhao et al., "[CoViLLM: An adaptive human-robot collaborative assembly framework using large language models for manufacturing](https://arxiv.org/abs/2603.11461)", *ASME MSEC*, 2026.
- V. V. Unhelkar et al., "[Human-aware robotic assistance for collaborative assembly: Integrating human motion prediction with planning in time](https://www.amnh.org/content/download/235510/4118227/file/Human-Aware%20Robotic%20Assistance%20for%20Collaborative%20Assembly-Integrating%20Human%20Motion%20Prediction%20with%20Planning%20in%20Time.pdf)", *IEEE Robotics and Automation Letters*, 2018.
- H. Nemlekar, S. Nikolaidis et al., predicting a person's order on a large assembly from their preferences on a small one, 2023. [USC news](https://viterbischool.usc.edu/news/2023/04/robots-predict-human-intention-for-faster-builds/)
- H. Schieber et al., "[ASDF: Assembly state detection utilizing late fusion by integrating 6D pose estimation](https://arxiv.org/abs/2403.16400)", 2024.
- "[ViMAT: Visual monitoring of industrial assembly tasks](https://arxiv.org/abs/2506.15285)", 2025.
- "[Learning-based stage verification system in manual assembly scenarios](https://arxiv.org/abs/2507.17304)", 2025.
- V. N. Nguyen et al., "[CNOS: A strong baseline for CAD-based novel object segmentation](https://arxiv.org/abs/2307.11067)", *ICCV Workshops*, 2023.
- B. Wen et al., "[FoundationPose: Unified 6D pose estimation and tracking of novel objects](https://arxiv.org/abs/2312.08344)", *CVPR*, 2024.
- J. Wu et al., "[TidyBot: Personalized robot assistance with large language models](https://arxiv.org/abs/2305.05658)", *IROS*, 2023.
- "[ManiCast: Collaborative manipulation with cost-aware human forecasting](https://arxiv.org/abs/2310.13258)", *CoRL*, 2023.
- Y.-S. Tung, M. B. Luebbers, A. Roncone, B. Hayes, "[Workspace optimization techniques to improve prediction of human motion during human-robot collaboration](https://arxiv.org/abs/2401.12965)", *ACM/IEEE HRI*, 2024.
