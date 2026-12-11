---
layout: handbook
lang: en
translation_key: sim-imitation
title: Imitation learning in simulation (10 Dec 2026)
nav_title: "Sim imitation (10 Dec)"
section: Experiments
math: true
nav_order: 19.6
permalink: /guides/sim-imitation/
summary: "The imitation learning route in MuJoCo, step by step and reproducible: why we start in simulation, the arm model, task A, scripted demonstrations, the converter to LeRobot, the evaluation and the behaviour cloning baseline, with every command, the expected output and what it means."
---

<ul class="chapter-map">
<li class="cm-learn"><strong>In this chapter</strong>What the simulation route is for, how to set it up on a new machine, and each step from the arm model to a trained and evaluated policy, with the commands, the expected output and what each number means.</li>
<li class="cm-code"><strong>Code</strong>branch <code>sim/il</code>, folder <a href="https://github.com/peiyuwang1018/remibot/tree/sim/il/sim"><code>sim/</code></a>: <code>remibot_sim/</code> (arm, tasks, expert, episodes, evaluation, bc), <code>scripts/</code>, <code>tests/</code></li>
<li class="cm-next"><strong>Theory</strong><a href="../behavior-cloning/">Behaviour cloning</a>, in particular <a href="../behavior-cloning/#compounding">why errors compound</a> and <a href="../behavior-cloning/#pitfalls">other ways cloning fails</a></li>
</ul>

| Item | Status (2026-12-10) |
| --- | --- |
| Done | Six-axis MuJoCo model with gripper; task A; scripted expert (50 of 50 evaluation starts); 200 clean and 200 DART-noise demonstrations; both converted to LeRobot datasets on the Legion |
| First results | Evaluation harness checked on the expert (50 of 50); behaviour cloning baseline in three variants: angles only 30/50, with velocities 0/50, DART 37/50 ([section 8](#bc-results)); sweep over 25–400 demonstrations: with an expert whose speed depends only on the joint angles, 50/50 from 25 demonstrations on ([sweep](#bc-sweep)) |
| Next | Task B with the simulated camera; ACT and Diffusion Policy; the arm's teach recordings through the same converter |

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1280" height="720" aria-label="Task A in MuJoCo: the six-axis arm moves from a random start to the prep pose, shown as a green ghost; on the right the distance of each joint from the goal falls below the success band. Episodes 1 to 3 are clean demonstrations, episode 4 has noise on the executed target." poster="{{ '/assets/sim-task-a-2026-12-10.jpg' | relative_url }}">
      <source src="{{ '/assets/sim-task-a-2026-12-10.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/sim-task-a-2026-12-10.mp4' | relative_url }}">Task A with the scripted expert</a>
    </video>
  </div>
  <figcaption><b>Task A with the scripted expert, four episodes, real time.</b> Left: the simulated arm (solid) and the goal pose (green ghost). Right: how far each joint is from the goal, in degrees on a log axis; the episode succeeds when all six curves stay below the dashed band (0.02 rad) for 0.5 s. Episode 4 is a DART demonstration: noise on the executed target makes the curves jitter, and the expert's corrections are what the data gain.</figcaption>
</figure>

## 1. Why simulation first
{: #why}

Drive 12 (J2) failed on 3 December and the arm will not move again before the bus is protected and a new drive board is fitted ([drive 12 report](../drive12-report/)). Learning methods still need the same chain of work whether the data come from a simulator or from the arm:

1. a model of the robot and a task with a clear success criterion;
2. demonstrations recorded in one raw format;
3. a converter from that format to training examples;
4. a training script;
5. an evaluation that runs the policy from fixed starts and counts.

Steps 2 to 5 do not care where the demonstrations come from. Building them in MuJoCo now means that when the arm is back, only the source of the demonstrations changes: teach recordings instead of the scripted expert, through the same converter, the same training script and an evaluation with the same metrics. Simulation also gives what the arm cannot: hundreds of demonstrations in a minute, the exact same start pose as often as needed, and no damage when a policy fails.

| Step | Code | Status |
| --- | --- | --- |
| 1 Arm model | `tools/`, `remibot_sim/model/` | done (6 Dec) |
| 2 Task A environment | `remibot_sim/tasks/reach_pose.py` | done (7 Dec) |
| 3 Scripted demonstrations | `remibot_sim/experts.py`, `scripts/record_demos.py` | done (10 Dec, Legion) |
| 4 LeRobot dataset | `remibot_sim/episodes.py`, `scripts/convert_to_lerobot.py` | done (10 Dec, Legion) |
| 5 Behaviour cloning | `remibot_sim/bc.py`, `scripts/train_bc.py` | first results (10 Dec, Legion) |
| 6 Evaluation | `remibot_sim/evaluation.py`, `scripts/evaluate.py` | done (10 Dec, Legion) |
{: .notation}

## 2. Setting up a machine
{: #setup}

The simulation is plain Python, no ROS. It runs on Linux and macOS; training is faster with an NVIDIA GPU (the Legion has an RTX 4060 with 8 GB). On the Legion the ROS workspace stays in `~/kitchen_arm_ws` on `feat/six-axis`, and the simulation lives in a second working tree of the same repository on `sim/il`, so both branches are checked out at once:

```bash
cd ~/kitchen_arm_ws
git fetch origin
git worktree add ~/remibot-sim sim/il
```

The Python environment is managed by [uv](https://docs.astral.sh/uv/), which installs the right Python (3.12) and every package into `sim/.venv`, pinned by `sim/uv.lock`, so every machine gets the same versions. ffmpeg writes the videos.

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
sudo apt install ffmpeg
```

Every session starts in a clean terminal:

```bash
unset PYTHONPATH
cd ~/remibot-sim/sim
uv sync --extra learn
uv run python scripts/check_env.py
```

`unset PYTHONPATH` matters on the Legion: `.bashrc` sources ROS 2 Humble, which puts ROS's Python packages on `PYTHONPATH`, and those would be imported before the ones in `.venv`. The `learn` extra adds PyTorch and LeRobot (`lerobot[dataset,training]`); leave it out on a machine that only runs the simulation. `check_env.py` changes nothing and prints one line per check; all should be OK. Then the tests:

```bash
uv run python -m unittest discover -s tests
```

The tests use Python's own `unittest`; pytest is not installed. With the learn extra all 20 run; without it the dataset and training tests are skipped.

To look at the model:

```bash
uv run python -m mujoco.viewer --mjcf=remibot_sim/model/scene.xml
```

In the viewer, Tab and Shift+Tab hide the side panels; Option › Font changes the text size.

## 3. The arm model
{: #model}

One pipeline turns three sources into the MuJoCo model, so that the model can be rebuilt when the CAD or a parameter changes:

| Source | Gives |
| --- | --- |
| `params.yaml` → kinematics | joint positions, axes and ranges (J1–J4 from the SolidWorks URDF, J5–J6 from the motor axes in the STEP; J5 ±52.5° and J6 ±180° from the mechanical stops) |
| simplified Fusion STEP of arm and gripper | link and gripper geometry and volumes, split per link; 12k faces for drawing, 3k for collisions |
| `params.yaml` → rest | densities, MA-p-45 motor masses, finger stroke, actuator gains, mount height |
{: .notation}

`build_urdf.py` writes the URDF, `urdf_to_mjcf.py` the MuJoCo XML, and `check_model.py` compares MuJoCo's static gravity torques with `scripts/gravity_model.py` (the model used for gravity compensation on the arm) on the same URDF; any difference above 10⁻⁴ N·m is a conversion error. The arm weighs 2.51 kg.

The drives on the arm hold position with an integral term, so they reach the target even under gravity. MuJoCo's position actuators are plain PD controllers: under gravity they settle a little below the target (J3 about 0.02 rad at prep, exactly the success tolerance). The tasks therefore add gravity feed-forward through the actuators, which stands in for the integral term. Without it the expert would fail on accuracy, not because of anything it does wrong.

## 4. Task A: back to the prep pose
{: #task-a}

The first task needs no camera: from a random start pose, bring the arm to the prep pose $$q^\ast = (0,\ 0.471,\ 0.436,\ 0.035,\ 0,\ 0)$$ rad, the pose the console uses before cooking moves. It is the camera-free experiment of the [behaviour cloning chapter](../behavior-cloning/#remibot): it uses the whole pipeline and shows compounding error as a distance in joint space.

| Part | Definition |
| --- | --- |
| Observation | the six joint angles in rad; optionally followed by the six joint velocities in rad/s |
| Action | the next joint target in rad, at 20 Hz (each step is 25 physics steps of 2 ms); clipped to the joint limits and to 0.15 rad around the measured angles, as the console's jog does |
| Success | every joint within 0.02 rad (1.15°) of $$q^\ast$$ for 0.5 s |
| Failure | an arm link touches the table (`collision_table`), the mount (`collision_mount`) or another link (`collision_self`), or 300 steps (15 s) pass (`timeout`) |
| Starts | uniform in a joint box; rejected if the pose or the straight joint-space path from it to $$q^\ast$$ collides, if the gripper comes within 5 cm of the table, or if the start is closer than 0.3 rad to $$q^\ast$$. The path is checked every 0.02 rad; until 10 Dec it was checked at 12 poses only, which let one of the first 1000 training starts (seed 378) through with a path that touched the mount, so the 1000-demonstration sets have 999 episodes |
| Seeds | `reset(seed=k)` always gives the same start; seeds 10000–10049 are the evaluation set and are never used for training |
{: .notation}

The fixed evaluation seeds make results comparable: two policies are tested from exactly the same 50 starts. The action is a target, not a torque, because that is what the arm's drives receive (`/arm/joint_targets`), so a policy trained here could later drive the arm through the same interface.

```bash
uv run python scripts/run_task_a.py --eval
uv run python scripts/run_task_a.py --viewer
```

The first runs the expert on the 50 evaluation starts and prints one line per episode; it should end with `Expert success: 50/50`. The second shows five episodes in the MuJoCo window in real time.

## 5. Scripted demonstrations
{: #demos}

The expert moves all joints along a straight line in joint space from the start to $$q^\ast$$ with a minimum-jerk timing

$$
s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad \tau = t/T,
$$

which starts and stops with zero velocity and acceleration. The duration $$T$$ is chosen so that no joint exceeds 0.5 rad/s (J1–J4) or 1 rad/s (J5–J6); these are the console's MoveIt speeds at 0.5 scaling. Because the starts are sampled with a collision-free straight path, the expert succeeds from every start. That makes it the upper reference: a learned policy can at best match it.

`record_demos.py` runs the expert on training seeds (0, 1, 2, …) and saves each episode in the console's teach recording format 2: one JSON file per episode, joint angles and velocities at 100 Hz. Simulated episodes also store the commands the expert sent. Using the arm's own format is deliberate: the converter in the next step cannot tell a simulated episode from a recording made by drag teaching, so it is tested on both.

```bash
uv run python scripts/record_demos.py --episodes 200
uv run python scripts/record_demos.py --episodes 200 --noise 0.02 --out out/demos/task_a_noise
```

Expected output on the Legion (10 Dec):

```text
200 episodes written to .../out/demos/task_a (94745 samples at 100 Hz, noise 0.0 rad)
200 episodes written to out/demos/task_a_noise (102385 samples at 100 Hz, noise 0.02 rad)
```

Only successful episodes are written; a failure would be listed as `not written (failed)`. There was none.

**Why a second set with noise.** A cloned policy only ever sees states near the demonstrations. When it makes a small mistake, it reaches a state the demonstrator never visited and has no example of how to get back ([compounding error](../behavior-cloning/#compounding)). DART (Laskey et al., 2017) fixes this at recording time: while the expert demonstrates, the target that is actually executed is disturbed by Gaussian noise (here a standard deviation of 0.02 rad per joint, only while the expert moves), so the arm drifts off the ideal path. The expert, which always plans from the current state, steers it back. The dataset keeps the expert's clean command as the action. It therefore contains states slightly off the path together with the correct action from there, which is exactly what the policy needs when it drifts at run time. In the video, episode 4 is such a demonstration. The noisy episodes are longer (102 385 against 94 745 samples) because tracking a jittery target takes longer to settle.

## 6. From episodes to a LeRobot dataset
{: #dataset}

LeRobot is Hugging Face's library for robot learning; its dataset format is what its ACT and Diffusion Policy implementations read, so we write our data in that format from the start. `convert_to_lerobot.py` passes every raw episode through `remibot_sim/episodes.py`:

1. **Trim the still start.** Frames before the arm starts moving teach nothing but "stand still" (behaviour cloning, [standing still](../behavior-cloning/#pitfalls)).
2. **Keep 0.5 s of stillness at the end.** The policy must learn to stop at the goal, so the end of the hold stays in. This is why demonstrations are recorded with a 1.5 s hold, longer than the task's 0.5 s.
3. **Resample to 20 frames per second**, the policy's control rate. Training and execution rates must match.
4. **Set the action.** For recordings from the arm, $$a_t = q_{t+1}$$, the next measured angle, because there is no command to record. For simulated episodes either the same or, with `--action command`, the command the expert actually sent. The DART set must use the command: $$q_{t+1}$$ there contains the noise, which the policy should not learn.
5. **Split by episode**: the last 10 % of the episodes are validation episodes, listed in `splits.json`. Frames within one episode are almost duplicates, so splitting by frame would let validation leak into training.

```bash
uv run python scripts/convert_to_lerobot.py out/demos/task_a
uv run python scripts/convert_to_lerobot.py out/demos/task_a_noise --action command --name remibot_task_a_dart
```

The converter reads the dataset back and checks it. Expected output (Legion, 10 Dec):

```text
Dataset .../out/datasets/remibot_task_a
  200 episodes, 15079 frames at 20 fps (27-107 frames per episode), action = next_state
  train 180 / val 20 episodes (splits.json)
  actions inside the range of the states: True
  largest change between consecutive actions in an episode: 2.86 deg
  largest action - state (how far ahead the target is): 2.86 deg
Dataset .../out/datasets/remibot_task_a_dart
  200 episodes, 16991 frames at 20 fps (31-120 frames per episode), action = command
  train 180 / val 20 episodes (splits.json)
  actions inside the range of the states: True
  largest change between consecutive actions in an episode: 2.86 deg
  largest action - state (how far ahead the target is): 7.49 deg
```

| Check | Meaning |
| --- | --- |
| frames per episode | 27–107 frames = 1.35–5.35 s of motion plus the kept tail |
| actions inside the range of the states | no action points somewhere the arm never was; catches a wrong sign or unit |
| 2.86° between consecutive actions | J5/J6 at 1 rad/s move 0.05 rad per 50 ms frame, which is 2.86°: the expert's top speed, nothing faster |
| action − state 7.49° (DART) | the clean command leads the noisy arm by up to 0.13 rad, still inside the 0.15 rad lead clamp, so no command was cut off |
{: .notation}

## 7. Evaluation
{: #evaluation}

`evaluate.py` runs a policy from the 50 evaluation starts and reports four things.

**Success rate with its 95 % Wilson interval.** With 50 episodes a rate is uncertain: a measured 45/50 = 90 % is compatible with anything from 79 % to 96 %. The Wilson interval

$$
\frac{\hat p + \frac{z^2}{2n} \pm z\sqrt{\frac{\hat p(1-\hat p)}{n} + \frac{z^2}{4n^2}}}{1 + \frac{z^2}{n}}, \qquad z = 1.96,
$$

behaves well near 0 and 100 %, where the simpler $$\hat p \pm z\sqrt{\hat p(1-\hat p)/n}$$ gives impossible bounds. Two policies whose intervals overlap widely are not shown to be different.

**Failure kinds.** A collision says the policy went somewhere dangerous; a timeout says it got lost or stopped.

**Time to success**, next to the expert's time from the same start.

**Off-path distance.** For every state the policy visits, the distance (largest joint error, in degrees) to the nearest state on the expert's trajectory from the same start. This measures compounding error directly: a policy that tracks the demonstrated path stays near 0°; one that drifts into states the data never covered shows a distance that grows over the episode. Timing does not count here: a policy that follows the same path more slowly is not off the path.

```bash
uv run python scripts/evaluate.py expert
```

The expert must give 50/50 and 0° off-path distance; anything else means the harness itself is wrong. Each run writes `out/eval/<policy>/report.json` with every episode, the off-path curve over time and the summary, and `out/eval/<policy>/episodes.mp4` with four episodes in the layout of the video above, failures first. `--viewer` plays the episodes in the MuJoCo window instead.

## 8. Behaviour cloning baseline
{: #bc}

The simplest learned policy: a multilayer perceptron (two hidden layers of 256 units, ReLU) maps the observation to the change of the joint target, $$\Delta_t = a_t - q_t$$, and the action is $$q_t + \Delta_t$$. Predicting the change rather than the absolute target keeps the output small and centred around zero. Inputs and outputs are normalised with the mean and standard deviation of the training set; the statistics are stored with the network, so the policy takes and returns radians. The loss is the mean squared error

$$
\mathcal{L}(\theta) = \frac{1}{N}\sum_{i=1}^{N} \bigl\lVert f_\theta(o_i) - \Delta_i \bigr\rVert^2
$$

on normalised values, trained with AdamW (learning rate 10⁻³, cosine decay, 300 epochs, batches of 256). Squared error is maximum likelihood under a Gaussian of fixed variance: the network learns the mean action in each state. That is right for task A, where the expert has exactly one action per state. When demonstrations disagree (around an obstacle to the left or to the right), the mean is wrong, and that is the motivation for mixture outputs, ACT and Diffusion Policy ([when demonstrations disagree](../behavior-cloning/#multimodal)).

Three variants, each one question:

| Policy | Data | Input | Question |
| --- | --- | --- | --- |
| `bc_state` | clean | joint angles | does the pipeline work at all? |
| `bc_state_vel` | clean | angles and velocities | does more input help, or does the network copy the current motion ([copying](../behavior-cloning/#pitfalls))? |
| `bc_dart_state` | DART | joint angles | do recoveries in the data reduce the off-path distance and the failures? |
{: .notation}

```bash
uv run python scripts/train_bc.py --dataset remibot_task_a
uv run python scripts/evaluate.py out/policies/bc_state
uv run python scripts/train_bc.py --dataset remibot_task_a --velocity
uv run python scripts/evaluate.py out/policies/bc_state_vel
uv run python scripts/train_bc.py --dataset remibot_task_a_dart
uv run python scripts/evaluate.py out/policies/bc_dart_state
```

Training prints the training and validation loss ten times during the run, and the worst error of a predicted action on the validation episodes. Each policy goes to `out/policies/<name>/` (`model.pt`, `config.json`, `history.csv`). On the RTX 4060 training takes well under a minute.

### Results
{: #bc-results}

Legion, 10 December: 180 training episodes per dataset, the 50 evaluation starts, training about 15 s each on the GPU.

| Policy | Validation loss at the end | Success | 95 % interval | Failures | Time to success vs expert | Off-path distance (median of the largest per episode) |
| --- | --- | --- | --- | --- | --- | --- |
| expert | – | 50/50 | 93–100 % | – | 1.00× | 0.00° |
| `bc_state` | 0.74 | 30/50 | 46–72 % | 10 table, 10 timeout | 1.30× | 7.0° |
| `bc_state_vel` | 0.056 | 0/50 | 0–7 % | 50 timeout | – | 12.3° |
| `bc_dart_state` | 1.90 | 37/50 | 60–84 % | 8 table, 5 timeout | 0.76× | 9.7° |
{: .notation}

**Validation loss is not success.** The validation loss measures how well the network predicts the expert's action in states taken from the demonstrations. At run time the policy chooses its own states. The table shows how far apart the two are: the policy with by far the lowest validation loss is the only one that never succeeds.

**Velocities: the copycat problem.** With joint velocities in the input the network predicts the next step almost perfectly from the current speed ($$\Delta_t \approx \dot q_t\,\Delta t$$) and never learns why the arm moves at all. Every episode starts at rest, so the predicted change is close to zero and the arm barely moves; all 50 episodes time out. This is the [copying failure](../behavior-cloning/#pitfalls) of the behaviour cloning chapter, reproduced cleanly.

**Angles only: the pipeline works, but something is missing.** 30 of 50 is far from the expert. During training the validation loss is lowest near the start and rises from about epoch 30 while the training loss keeps falling. A first guess was thin coverage: a state from a validation episode is typically 8° (median; 90th percentile 24°) from the nearest training state. The sweep below tests that guess and rules it out: more demonstrations do not help. What helps is training for fewer epochs and, above all, giving the policy the information the expert used. The minimum-jerk expert's direction is always exactly towards the goal, a function of the joint angles, but its speed is not: it depends on where the episode started (the minimum-jerk phase). At the same remaining distance the expert moves anywhere from 0.3° to 2.5° per frame, so from the angles alone the speed is ambiguous, and the squared-error network answers with an average speed that fits no episode well.

**DART: better, not yet significant.** 37 against 30 successes and half the timeouts, but the intervals (60–84 % and 46–72 %) overlap: with 50 starts this is a hint, not a result. The DART policy is faster than the expert (0.76×) because its actions are the clean commands, which lead the noisy arm by more than in the clean data, so it learned larger steps. Its validation loss is the highest of all because the noisy states make the mapping harder to fit, one more reason not to select policies by validation loss.

The largest off-path distances (about 180°) come from failed episodes in which one joint went far from every expert state; the videos in `out/eval/<policy>/episodes.mp4` show the failures first.

### Sweep: demonstrations, epochs and the expert
{: #bc-sweep}

`sweep_bc.py` trains and evaluates the angles-only MLP over a grid: 25, 50, 100, 200 and 400 demonstrations; 40 or 300 epochs; three training seeds each; and two experts. Besides the minimum-jerk expert there is a **feedback expert** (`--expert feedback`): it moves along the same straight joint-space line, but computes each step from the current error $$e = q^\ast - q$$ alone,

$$
\Delta = e \cdot \min\Bigl(k\,\Delta t,\; \min_j \frac{v_j \Delta t}{\lvert e_j \rvert}\Bigr), \qquad k = 3\ \mathrm{s}^{-1},
$$

so far from the goal it runs at the joint speed limits and near the goal it slows in proportion to the error. Its action is a function of the joint angles only: everything it uses, the policy can see. On its own it succeeds from all 50 evaluation starts (`evaluate.py expert_feedback`), 1.2 times slower than the minimum-jerk expert because it slows down earlier. Each dataset has 999 demonstrations (seeds 0–999 without 378, see [task A](#task-a)), 899 of them for training, so the grid stops at 400.

<figure class="tfig ss26-single">
<a href="{{ '/assets/sim-bc-scaling-2026-12-10.png' | relative_url }}"><img src="{{ '/assets/sim-bc-scaling-2026-12-10.png' | relative_url }}" width="1200" height="660" style="height:auto" alt="Success on 50 evaluation starts against the number of training demonstrations. Feedback expert: 100 % at every number from 25 to 400, with 40 and 300 epochs. Minimum-jerk expert: about 75–87 % with 40 epochs and 56–65 % with 300 epochs, flat in the number of demonstrations."></a>
<figcaption><b>Success against the number of demonstrations</b> (Legion, 10 Dec). Each point is the mean of three training seeds; bars are the 95 % Wilson interval of a single run of 50 episodes at that rate. Solid: 40 epochs; dashed: 300 epochs.</figcaption>
</figure>

| Expert | Epochs | 25 | 50 | 100 | 200 | 400 | Failures (all runs) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| minimum-jerk | 40 | 41.3 | 43.3 | 37.7 | 40.3 | 38.7 | 95 table collisions, 51 timeouts |
| minimum-jerk | 300 | 28.0 | 32.3 | 28.7 | 28.3 | 31.7 | 243 table collisions, 60 timeouts |
| feedback | 40 | 50 | 50 | 50 | 50 | 50 | none |
| feedback | 300 | 50 | 50 | 50 | 50 | 50 | none |
{: .notation}

Mean successes out of 50 over three training seeds; the seeds differ by at most three successes.

**What the sweep shows.**

1. **The expert decides, not the amount of data.** With the feedback expert, all 30 policies succeed from all 50 starts, already with 25 demonstrations and regardless of the number of epochs. With the minimum-jerk expert, 16 times more demonstrations (25 → 400) change nothing. A policy can only imitate what it can observe: when the demonstrator acts on information the policy does not have (here the phase of the motion), more demonstrations of the same kind do not help.
2. **Training longer makes the minimum-jerk policies worse**, at every number of demonstrations and for every seed: about 80 % after 40 epochs, about 60 % after 300, with almost all of the extra failures table collisions. The lowest validation loss comes after 5–15 epochs. Where the target is ambiguous, a longer fit commits the network to whichever speeds the training paths happened to have, and between them it extrapolates badly. With the feedback expert there is nothing ambiguous to commit to, and 300 epochs do no harm.
3. **Success is not imitation.** The feedback policies reach the goal from every start, but take about 1.9 times the minimum-jerk expert's time (their own expert takes 1.2 times), and stay 3–5° off its path. The squared error near the goal, where the steps are tiny, is easy to get slightly wrong in a way that slows the final approach.

**What it means for the arm.** A person guiding the arm is a minimum-jerk expert, not a feedback expert: how fast they move at a pose depends on where they started, how far they still have to go and when they decide to slow down, none of which the joint angles show. Policies trained on teach recordings will meet the same ambiguity. The remedies are the ones this route builds towards: predicting a chunk of future actions instead of one step (ACT), conditioning on a short history (with the copycat risk of section 5 in the behaviour cloning chapter), or a model of the whole action distribution instead of its mean (Diffusion Policy). Until then, train for few epochs and select by rollouts, not by validation loss.

## 9. What comes next
{: #next}

| Step | Content |
| --- | --- |
| Results into the theory | the baseline and the sweep as the simulation section of the behaviour cloning chapter |
| Mixture output | the same MLP with a Gaussian mixture head, as the bridge to multimodal policies |
| Task B | reach or push an object placed at random, seen through a simulated D435i. The [dual-camera viewpoints](../dual-camera-perception/#integration) are validated in the ROS 2/MuJoCo scene on `feat/camera`. Task B still needs that observation integrated |
| ACT and Diffusion Policy | trained with LeRobot on the Legion's GPU, compared with the baseline on the same evaluation starts |
| Arm recordings | the teach recordings of 3–4 December (five axes) through the same converter, once the arm runs again |
{: .notation}

## 10. Troubleshooting
{: #troubleshooting}

| Symptom | Cause and fix |
| --- | --- |
| Import errors that mention `/opt/ros/humble` | ROS's `PYTHONPATH` from `.bashrc`; run `unset PYTHONPATH` in the terminal first |
| `No module named pytest` | the tests use `unittest`: `uv run python -m unittest discover -s tests` |
| `No module named lerobot` or `torch` | the learn extra is missing: `uv sync --extra learn` |
| Video or render fails without a screen (SSH) | use the off-screen context: `MUJOCO_GL=egl` (`evaluate.py` sets it when there is no display) |
| The viewer is too close or the text too big | `scene.xml` sets the initial view; in the viewer, Tab/Shift+Tab hide the panels and Option › Font sets the text size |
| `.../datasets/<name> exists` | the converter does not overwrite; add `--overwrite` |
| `training seeds overlap the evaluation seeds` | `record_demos.py --seed` was set inside 10000–10049; use other seeds |
{: .notation}

## References

- Laskey, M., Lee, J., Fox, R., Dragan, A., Goldberg, K. (2017). DART: Noise injection for robust imitation learning. *CoRL*.
- Ross, S., Bagnell, J. A. (2010). Efficient reductions for imitation learning. *AISTATS*.
- Wen, C., Lin, J., Darrell, T., Jayaraman, D., Gao, Y. (2020). Fighting copycat agents in behavioral cloning from observation histories. *NeurIPS*.
- Wilson, E. B. (1927). Probable inference, the law of succession, and statistical inference. *Journal of the American Statistical Association* 22(158).
- Cadene, R. et al. (2024). LeRobot: State-of-the-art machine learning for real-world robotics in PyTorch. GitHub, huggingface/lerobot.
