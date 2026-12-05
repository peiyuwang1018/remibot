---
layout: handbook
lang: en
translation_key: learning-overview
title: "Overview: robot learning"
nav_title: "Overview: robot learning"
featured: true
summary: What changes when a controller is learned from data instead of written by hand, the two routes (imitation and reinforcement learning), and what observations, actions and data look like on Remibot.
section: Learning
subgroup: lbc
math: true
widget: il-demos
nav_order: 11.1
permalink: /guides/learning-overview/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Prerequisites</strong><a href="../control-architecture/">Control architecture</a>, <a href="../drag-teaching/">Drag teaching</a>; expectation and probability distributions; what training a network by gradient descent means.</li>
<li class="cm-learn"><strong>You will learn</strong>What a policy is and where it would sit in Remibot's stack, imitation versus reinforcement learning, the notation of this series, how a teach recording becomes a training episode, and how to report a success rate.</li>
<li class="cm-code"><strong>Code</strong>None yet. Planned: a converter from teach recordings to training episodes.</li>
<li class="cm-next"><strong>Next</strong><a href="../behavior-cloning/">Behaviour cloning</a></li>
</ul>

**Status.** Principles only. Nothing in this series has run on Remibot yet; every Remibot-specific part below is marked *planned*, and no results are quoted until they have been measured.

## 1. From a written controller to a learned one
{: #policy}

Every motion Remibot makes today was written by a person. MoveIt plans a path to a pose that an operator or a script chose; drag teaching records a path and replays it point by point. Neither looks at the world. A replayed stirring motion is the same whether the pot is where it was during recording, ten centimetres to the left, or not there at all.

A learned controller, called a **policy**, closes that gap. Many times per second it takes what the robot currently observes and returns the next action:

<div class="key-eq" markdown="1">

$$
a_t \sim \pi_\theta(\,\cdot \mid o_t). \tag{0.1}
$$

The policy $$\pi_\theta$$ is a distribution over actions given the observation $$o_t$$; a deterministic policy is the special case $$a_t = \pi_\theta(o_t)$$. The parameters $$\theta$$, the weights of a neural network, are not written by anyone but fitted to data.

</div>

The policy takes the place of the planner and the recorded path for one task. Everything below it stays as it is: the state manager's limits and modes, the position loop in the drives and the emergency stop. Hover over the blocks for what each one is and whether it exists yet.

<figure class="il-fig il-tips">
<svg viewBox="0 0 880 250" xmlns="http://www.w3.org/2000/svg" font-family="Inter,-apple-system,'PingFang SC',sans-serif" role="img"><defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="#56606d"/></marker></defs><g data-tip="Five joint angles, velocities and motor-current torques. Recorded every 10 ms during drag teaching. Available now."><rect x="10" y="14" width="150" height="52" rx="7" fill="#ffffff" stroke="#323943" stroke-width="1.5"/><text x="85.0" y="36.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Joint encoders</text><text x="85.0" y="54.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">q, q̇, τ · 100 Hz</text></g><g data-tip="Shows where the pot and utensil are. Connected to the lab PC, not yet recorded together with demonstrations. Planned."><rect x="10" y="80" width="150" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="85.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Camera</text><text x="85.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">RGB-D, D435i</text></g><g data-tip="Servo through the Uno. The command is known, the actual opening is not measured. Planned."><rect x="10" y="146" width="150" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="85.0" y="168.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Gripper</text><text x="85.0" y="186.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">opening command</text></g><g data-tip="Everything the policy is given at step t: joint state, image features, gripper command. It must mean the same thing during demonstration and during rollout."><rect x="196" y="80" width="118" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="255.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Observation</text><text x="255.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">o<tspan baseline-shift="sub" font-size="9">t</tspan></text></g><g data-tip="A neural network with parameters θ, trained from data. It replaces the planner and the recorded path for one task. Planned."><rect x="350" y="72" width="140" height="68" rx="7" fill="#eaf2fc" stroke="#2f6fb3" stroke-width="1.5"/><text x="420.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Policy</text><text x="420.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">π<tspan baseline-shift="sub" font-size="9">θ</tspan>(a | o)</text></g><g data-tip="Joint position targets for the next step, or a chunk of k steps (ACT, Diffusion Policy). Planned."><rect x="526" y="80" width="118" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="585.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Actions</text><text x="585.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">a<tspan baseline-shift="sub" font-size="9">t</tspan> … a<tspan baseline-shift="sub" font-size="9">t+k−1</tspan></text></g><g data-tip="The existing safety layer: joint and speed limits, operating modes, refusal of out-of-range targets. Unchanged by learning."><rect x="682" y="40" width="186" height="52" rx="7" fill="#ffffff" stroke="#323943" stroke-width="1.5"/><text x="775.0" y="62.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">State manager</text><text x="775.0" y="80.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">limits · modes · E-stop</text></g><g data-tip="The same path drag-teaching replay uses: targets through the trajectory bridge to the drives' position controller."><rect x="682" y="120" width="186" height="52" rx="7" fill="#ffffff" stroke="#323943" stroke-width="1.5"/><text x="775.0" y="142.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">Position loop</text><text x="775.0" y="160.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">POSITION_PID → MAB</text></g><path d="M160 40 C 178 40, 178 106, 194 106" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M160 106 C 178 106, 178 106, 194 106" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M160 172 C 178 172, 178 106, 194 106" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><line x1="314" y1="106" x2="348" y2="106" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><line x1="490" y1="106" x2="524" y2="106" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M644 106 C 662 106, 662 66, 680 66" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><line x1="775" y1="92" x2="775" y2="118" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M775 172 V 226 H 85 V 200" fill="none" stroke="#56606d" stroke-width="1.5" stroke-dasharray="2 3" marker-end="url(#ah)"/><text x="430" y="242" text-anchor="middle" font-size="12" fill="#56606d">the arm moves; the sensors read it again at the next step</text><rect x="196" y="18" width="16" height="11" rx="3" fill="#fff" stroke="#323943" stroke-width="1.3"/><text x="218" y="28" font-size="11.5" fill="#56606d">exists</text><rect x="282" y="18" width="16" height="11" rx="3" fill="#f8f9fb" stroke="#56606d" stroke-width="1.3" stroke-dasharray="4 3"/><text x="304" y="28" font-size="11.5" fill="#56606d">planned</text><rect x="368" y="18" width="16" height="11" rx="3" fill="#eaf2fc" stroke="#2f6fb3" stroke-width="1.3"/><text x="390" y="28" font-size="11.5" fill="#56606d">learned</text></svg>

<figcaption><b>A policy in Remibot's loop.</b> Solid outline: exists today. Dashed: planned. Blue: the part that is learned. The safety layer below the policy is unchanged.</figcaption>
</figure>

Why learn at all? Tasks with variation and contact, such as stirring a pot whose position changes or picking up a utensil that lies differently each time, are easy to demonstrate and hard to write down as a planner goal. The price is that a policy is only as good as its data and its training, and its behaviour away from the situations it was trained on is hard to predict. That is the reason the safety layer stays underneath it.

## 2. Two routes: imitation and reinforcement learning
{: #routes}

There are two ways to obtain $$\theta$$. In **imitation learning** a demonstrator shows the task and the policy is fitted to reproduce the demonstrated actions. In **reinforcement learning** the policy acts, receives a reward that scores the outcome, and is improved to collect more reward; there are no demonstrations of the right action, only feedback on how well it went.

| | Imitation learning | Reinforcement learning |
| --- | --- | --- |
| Learns from | demonstrated observation–action pairs | a reward signal from its own trials |
| Needs | a way to demonstrate (teleoperation, kinesthetic teaching) and tens to hundreds of episodes | a reward function, many trials (typically millions of steps), so in practice a simulator |
| Good at | a working policy for a demonstrated task, quickly; no reward to design | exceeding the demonstrator; finding recovery behaviour nobody showed |
| Weak at | it is at most as good as the demonstrations, and errors grow once it leaves them | sample cost, reward functions that are exploited in unintended ways, the gap between simulation and the real arm |
| First step on Remibot | kinesthetic demonstrations from drag teaching | a MuJoCo model of the arm (planned) |
{: .notation}

The routes combine. Demonstrations can initialise reinforcement learning; a small residual policy can be trained with reward on top of a cloned one; and DAgger sits in between, asking the demonstrator for the correct action in the situations the policy itself reaches. This series starts with imitation learning because Remibot already records demonstrations.

## 3. Notation
{: #notation}

| Symbol | Meaning |
| --- | --- |
| $$t,\ \Delta t$$ | control step and its length (50 ms at a 20 Hz policy rate) |
| $$s_t$$ | full state of robot and surroundings; never observed completely |
| $$o_t$$ | observation: what the policy is given (joint angles, image features, gripper command) |
| $$a_t$$ | action: what the policy sends (here: joint position targets) |
| $$\pi_\theta(a \mid o)$$ | policy with parameters $$\theta$$ |
| $$\pi^\ast$$ | the demonstrator, also called the expert |
| $$\tau = (o_0, a_0, \dots, o_{T-1}, a_{T-1})$$ | one episode of length $$T$$ |
| $$\mathcal D = \{\tau_i\}_{i=1}^{N}$$ | a dataset of $$N$$ demonstrations |
| $$d_\pi$$ | distribution of observations visited when policy $$\pi$$ runs |
| $$k$$ | length of an action chunk (ACT, Diffusion Policy) |
{: .notation}

The distinction between $$s_t$$ and $$o_t$$ matters. A policy can only react to what is in $$o_t$$. If the pot's position is not in the observation, no amount of training lets the policy find the pot.

## 4. Observations on Remibot
{: #observations}

| Signal | Rate | Status | Note |
| --- | --- | --- | --- |
| Joint angles $$q$$ (five joints) | 100 Hz in teach recordings | available | where the arm is |
| Joint velocities $$\dot q$$ | 100 Hz | available | can encourage copying the previous motion; see the behaviour cloning chapter |
| Joint torques $$\tau$$ from motor current | 100 Hz | available | during drag teaching they contain the hand's force, which is absent when the policy runs |
| Camera images (D435i, RGB and depth) | typically 30 Hz | planned | connected to the lab PC, not yet recorded with demonstrations |
| Gripper command | per command | planned | servo through the Uno; the actual opening is not measured |
{: .notation}

Two consequences follow. First, joint angles tell the policy where the arm is, not where the task is. A policy that sees only $$q$$ can at best reproduce the demonstrated motion from a different starting pose; anything that depends on the scene has to come from the camera. Second, an observation must mean the same thing when the policy runs as when it was demonstrated. The torque channel breaks this by construction: in a kinesthetic demonstration it includes the demonstrator's push, at run time it does not. Feeding it to a policy builds a difference between training and use into the data.

## 5. Actions on Remibot
{: #actions}

| Action | Pro | Contra | Use |
| --- | --- | --- | --- |
| Absolute joint position targets | the path drag-teaching replay already uses; the state manager can check every target against limits | none serious at low speed | **start here** (planned) |
| Joint position increments | invariant to small offsets | increments accumulate drift | later comparison |
| End-effector pose | closer to how tasks are described | needs inverse kinematics every step; a five-axis arm cannot reach every six-dimensional pose | not for now |
| Joint torques | most expressive | bypasses the position loop and its protection | simulation only |
{: .notation}

A kinesthetic demonstration has no recorded action. Nobody commanded the arm; a person moved it, and the recording holds the resulting joint states. The action is therefore defined from the states, as the position the arm reached one policy step later:

<div class="key-eq" markdown="1">

$$
a_t \;:=\; q_{t+1}, \qquad t = 0, \dots, T-2, \tag{0.2}
$$

with the recording first resampled from 100 Hz to the policy rate. Executed by a position loop, this target brings the arm to where the demonstrator took it.

</div>

The policy rate is a design choice: 10–20 Hz is common for arm manipulation, with the drives interpolating between targets. The ACT and Diffusion Policy chapters output a chunk of $$k$$ future targets at once and execute several of them before asking the policy again.

## 6. From a teach recording to a training episode
{: #data}

A teach recording (format 2) holds, every 10 ms, the five joint angles, velocities and measured torques, plus every phase change of the teach controller, such as a *catch* at a joint limit, with its time. For learning, four things are missing: camera frames on the same clock, the gripper command, which task the recording shows, and whether it succeeded.

Planned converter, one step per line:

| Step | What it does |
| --- | --- |
| 1. Trim | drop still stretches at start and end, as replay already does; still frames teach the policy to stand still |
| 2. Clean | drop or mark segments where the teach controller caught or held the arm; they show the controller, not the task |
| 3. Resample | to the policy rate, and build $$(o_t, a_t)$$ pairs with (0.2) |
| 4. Attach | camera frames and gripper command by timestamp |
| 5. Label | task name and outcome |
| 6. Split | into training and validation sets **by episode**, never by frame; consecutive frames are almost identical |
| 7. Store | in a standard episode format, for example the LeRobot dataset format (per-frame state, action and camera video, with frame rate and episode index), so existing training code runs on it |
{: .notation}

## 7. Measuring how good a policy is
{: #evaluation}

A training loss says how well the network fits the demonstrations, not whether the task succeeds. In a large study of policies trained on human demonstrations, the checkpoint with the lowest validation loss was often not the one with the highest success rate (Mandlekar et al., 2021). The only reliable measure is rollouts:

- Fix a set of initial conditions (arm pose, object positions) before testing, and use the same set for every policy that is compared.
- Run the trials in a randomised order, so that drift of the set-up does not favour one policy.
- Record each failure with a category (missed, collision, limit reached, timeout) and keep the video.
- Report the success rate **with its uncertainty**. With few trials it is large.

For $$k$$ successes in $$n$$ trials, the Wilson score interval at 95 % confidence ($$z = 1.96$$) is

$$
\frac{\hat p + \frac{z^2}{2n}}{1 + \frac{z^2}{n}} \;\pm\; \frac{z}{1 + \frac{z^2}{n}}\sqrt{\frac{\hat p(1-\hat p)}{n} + \frac{z^2}{4n^2}}, \qquad \hat p = \frac{k}{n}. \tag{0.3}
$$

Seventeen successes in twenty trials is reported as 85 % (95 % CI 64–95 %). Change the numbers to see how many trials it takes before two policies can be told apart.

<figure class="il-fig">
<div class="il-wilson"></div>
<figcaption><b>Success rate with its uncertainty.</b> The dot is the measured rate, the bar the 95 % Wilson interval (0.3). Hover over a bar for its reading.</figcaption>
</figure>

> A learned policy commands the arm directly. Run every new policy first in the mock profile or in simulation, then on the arm with reduced speed limits, an operator at the emergency stop and the workspace clear of people.
{: .danger}

## 8. The plan for this series
{: #roadmap}

| Chapter | Content | Status |
| --- | --- | --- |
| Overview | this page | draft |
| Behaviour cloning | imitation as supervised learning; compounding errors; averaging of different demonstrations | draft |
| DAgger | collecting the demonstrator's corrections in the states the policy reaches | planned |
| ACT | predicting chunks of actions with a transformer and a latent variable | planned |
| Diffusion Policy | sampling action chunks by iterative denoising | planned |
| Reinforcement learning | MuJoCo model, PPO and SAC in simulation, transfer to the arm via system identification, residual RL | planned |
{: .notation}

What Remibot needs before the first policy can run on the arm: camera frames recorded together with drag teaching, the gripper on the arm, the converter above, and a fixed set of evaluation set-ups.

## References
{: #references}

- B. D. Argall, S. Chernova, M. Veloso, B. Browning, "A survey of robot learning from demonstration", *Robotics and Autonomous Systems* 57(5), 2009.
- T. Osa, J. Pajarinen, G. Neumann, J. A. Bagnell, P. Abbeel, J. Peters, "An algorithmic perspective on imitation learning", *Foundations and Trends in Robotics* 7(1–2), 2018.
- R. S. Sutton, A. G. Barto, *Reinforcement Learning: An Introduction*, 2nd ed., MIT Press, 2018.
- A. Mandlekar et al., "What matters in learning from offline human demonstrations for robot manipulation", *CoRL*, 2021.
- E. B. Wilson, "Probable inference, the law of succession, and statistical inference", *Journal of the American Statistical Association* 22(158), 1927.
- [LeRobot](https://github.com/huggingface/lerobot): datasets, policies and training code for real-world robot learning.
