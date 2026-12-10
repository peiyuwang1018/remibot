---
layout: handbook
lang: en
translation_key: behavior-cloning
title: Behaviour cloning
nav_title: "Behaviour cloning"
summary: Imitation as supervised learning. How a policy is fitted to demonstrations, why its errors grow once it leaves them, why averaging demonstrations can produce an action nobody showed, and how the first experiment on Remibot would be set up.
featured: true
section: Learning
subgroup: lbc
math: true
widget: il-demos
nav_order: 11.2
permalink: /guides/behavior-cloning/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Prerequisites</strong><a href="../learning-overview/">Overview: robot learning</a> (notation, observations, actions); regression with a neural network; maximum likelihood.</li>
<li class="cm-learn"><strong>You will learn</strong>The behaviour cloning objective and its probabilistic reading, the practical choices that decide whether it works, compounding errors and the T²ε bound, the averaging problem with multimodal demonstrations, and the other ways cloning fails.</li>
<li class="cm-code"><strong>Code</strong>None yet. Planned: training with LeRobot on converted teach recordings.</li>
<li class="cm-next"><strong>Next</strong>DAgger (planned) · <a href="../drag-teaching/">Drag teaching</a> for how demonstrations are recorded</li>
</ul>

**Status.** Principles only; the Remibot experiment in section 6 is planned and has not run.

Behaviour cloning (BC) is the simplest form of imitation learning and still the baseline every other method is compared with. It ignores that the data come from a sequence of decisions and treats them as an ordinary labelled dataset: the observation is the input, the demonstrated action the label. One of the first systems to do this drove a vehicle: ALVINN (Pomerleau, 1989) mapped camera images to steering commands with a small network trained on recordings of a human driver. Modern manipulation policies, including ACT and Diffusion Policy, are behaviour cloning with more expressive networks and better choices of what to predict.

## 1. Imitation as supervised learning
{: #objective}

Collect all observation–action pairs of all demonstrations into one set and fit the policy to them:

<div class="key-eq" markdown="1">

$$
\theta^\ast = \arg\min_\theta \sum_{i=1}^{N} \sum_{t=0}^{T_i-1} \ell\big(\pi_\theta(o^i_t),\, a^i_t\big). \tag{1.1}
$$

$$\ell$$ is a loss between predicted and demonstrated action, most often the squared error.

</div>

The same objective has a probabilistic reading. If the policy is a distribution, the natural fit is maximum likelihood: make the demonstrated actions as probable as possible,

$$
\theta^\ast = \arg\max_\theta \sum_{i,t} \log \pi_\theta\big(a^i_t \mid o^i_t\big). \tag{1.2}
$$

For a Gaussian policy with mean $$\mu_\theta(o)$$ and fixed variance $$\sigma^2$$, $$\log\pi_\theta(a\mid o) = -\lVert a-\mu_\theta(o)\rVert^2/2\sigma^2 + \text{const}$$, and (1.2) becomes the squared-error version of (1.1). Choosing squared error is therefore choosing a unimodal Gaussian model of the demonstrator. Section 4 shows when that assumption breaks.

Two things set BC apart from an ordinary regression problem, and both come from the data being sequential. The samples are not independent: neighbouring frames of one episode are nearly identical, so a split into training and validation data must be made by episode, otherwise the validation set contains near-copies of training frames. And the policy's own actions decide which observations it will see next, which the objective (1.1) knows nothing about. Section 3 is about the consequence.

## 2. What the network sees and predicts
{: #practice}

The objective is a few lines; whether BC works is decided by choices around it. Typical starting points for an arm with joint-angle and camera observations:

| Choice | Typical start | Why |
| --- | --- | --- |
| Input normalisation | per dimension, mean and standard deviation from the training set | joint angles in radians and pixels in 0–255 would otherwise dominate differently |
| Action normalisation | the same, undone at the output | the loss weighs all joints alike |
| Image encoder | small pretrained convolutional network (for example ResNet-18) with a spatial-softmax or pooling head | turns an image into a few hundred features; pretrained weights help with few demonstrations |
| Observation history | the current frame only, or two or three | more history can help with occlusion and velocity but invites copying the previous action (section 5) |
| Output | the next joint target, or a chunk of the next $$k$$ targets | chunks reduce the number of decisions per episode (ACT chapter) |
| Policy rate | 10–20 Hz | slow enough for a camera pipeline, fast enough for smooth motion with interpolation in the drives |
| Data split | by episode, about 10 % for validation | frames within an episode are almost duplicates |
| Model selection | by rollouts in simulation or on the arm | the lowest validation loss is often not the best policy |
{: .notation}

## 3. Why errors compound
{: #compounding}

A cloned policy is trained on the observations the demonstrator visited, the distribution $$d_{\pi^\ast}$$. It is run on the observations it visits itself, $$d_{\pi_\theta}$$. As long as it acts like the demonstrator the two are the same. A small mistake, however, moves the arm slightly off the demonstrated path, into a state the demonstrator never visited. There the training data say nothing about what to do, in particular nothing about how to steer back, because the demonstrator never had to. The next action is less reliable, the next state further off, and so on.

Ross and Bagnell (2010) made this precise. Let the cloned policy make a mistake with probability at most $$\varepsilon$$ in states drawn from the demonstrator's distribution, and let a task of $$T$$ steps cost one unit for every step on which the policy's action differs from the demonstrator's. Then

<div class="key-eq" markdown="1">

$$
J(\pi_\theta) \;\le\; J(\pi^\ast) + T^2 \varepsilon, \tag{1.3}
$$

and there are tasks for which this bound is reached. A supervised learner whose mistakes did not change its inputs would pay $$T\varepsilon$$; the extra factor $$T$$ is the price of the policy choosing its own inputs.

</div>

<details markdown="1">
<summary>Where the factor T² comes from</summary>

Consider step $$t$$. The probability that the policy has made at least one mistake among the steps before $$t$$ is at most $$t\varepsilon$$ (union bound: each step contributes at most $$\varepsilon$$ as long as the policy is still on the demonstrator's distribution). In the worst case, once the first mistake has happened, the policy is in unfamiliar states and errs on every remaining step. The expected extra cost at step $$t$$ is therefore at most $$t\varepsilon$$, and summing over the episode gives

$$
\sum_{t=1}^{T} t\,\varepsilon = \frac{T(T+1)}{2}\,\varepsilon \;\le\; T^2\varepsilon .
$$

The argument is pessimistic: real policies often recover from small deviations. But it shows what the remedy must be. The policy needs training data in the states it reaches itself, or the demonstrations must contain recoveries.

</details>

The figure plays this out on a toy task: follow the dark expert path from left to right. The demonstrations visited only the shaded band around it. Inside the band the clone behaves like the demonstrator plus a small error; outside it the clone has never seen a corrective action. Increase the per-step error and watch rollouts leave the band and diverge. Then switch on noise injection: the demonstrator is disturbed while demonstrating, so the data cover a wider band and contain the corrections back to the path.

<figure class="il-fig">
<div class="il-drift"></div>
<figcaption><b>Compounding error.</b> Top: sixteen rollouts of the cloned policy (blue inside the demonstrated band, red after leaving it). Bottom: their mean distance from the expert path over time, with the edge of the data dashed. Hover over a rollout for its distance at that step.</figcaption>
</figure>

There are four ways out, and the following chapters take them in turn:

- **Demonstrations with recoveries.** Perturb the demonstrator during recording so that the data contain the way back (DART, Laskey et al., 2017). On Remibot this would mean disturbing the arm slightly while it is being guided; whether that is practical with kinesthetic teaching is open.
- **Data in the policy's own states.** Run the policy, let the demonstrator label the states it reaches with the right action, add them to the data and retrain (DAgger, next chapter). This turns $$T^2\varepsilon$$ into a bound linear in $$T$$.
- **Fewer decisions.** Predict a chunk of $$k$$ actions and execute it before deciding again. An episode then has $$T/k$$ decisions instead of $$T$$ (ACT chapter).
- **Feedback below the policy.** The position loop already corrects small tracking errors. It cannot correct a wrong target, but it keeps the arm on the path the policy intends.

## 4. When demonstrations disagree
{: #multimodal}

Squared error has a second, quieter failure. The function that minimises the expected squared error is the conditional mean:

<div class="key-eq" markdown="1">

$$
\arg\min_{f}\; \mathbb E\big[\lVert a - f(o)\rVert^2\big] \;=\; \mathbb E[a \mid o]. \tag{1.4}
$$

</div>

If, in the same situation, some demonstrations go left round an obstacle and others go right, the mean goes straight through it. Each demonstration is correct; their average is not, and no demonstrator ever did it. Such data are called **multimodal**, and they are the normal case with human demonstrators: there are several good ways to approach a pot, grasp a spoon or order two subtasks.

<figure class="il-fig">
<div class="il-modes"></div>
<figcaption><b>Averaging two ways round an obstacle.</b> Grey: demonstrations. Red: what a network trained with squared error converges to. Blue: paths sampled from a model of the whole action distribution. Change the share of left-hand demonstrations; hover over the red path or the obstacle.</figcaption>
</figure>

A policy must therefore represent the distribution of actions, not only its mean, and pick one mode when it acts. The main families:

| Output model | Idea | Example |
| --- | --- | --- |
| Mixture of Gaussians | the network outputs weights, means and variances of several Gaussians | mixture density networks (Bishop, 1994); used in robomimic |
| Discretised actions | split the action range into bins, classify, then regress a small offset | Behavior Transformers (Shafiullah et al., 2022) |
| Latent variable | a variable $$z$$ selects the style of the motion; trained as a conditional VAE | ACT (Zhao et al., 2023), a later chapter |
| Diffusion | sample an action by iteratively removing noise, which can represent any distribution | Diffusion Policy (Chi et al., 2023), a later chapter |
| Energy-based | learn a scalar score of observation–action pairs and choose the best-scoring action | Implicit BC (Florence et al., 2021) |
{: .notation}

The cheapest fix is in the data. One demonstrator following one strategy produces far less multimodality than several people improvising. For Remibot's first experiments that means writing down how the demonstration is done before recording, and sticking to it.

## 5. Other ways cloning fails
{: #pitfalls}

**Causal confusion.** More information in the observation can make a cloned policy worse. If a feature correlates with the demonstrator's action without causing it, the network may rely on the feature. De Haan et al. (2019) show this with driving: when the image includes the dashboard, the policy learns to brake when the brake indicator is lit, although the indicator lights up because the driver brakes, not the other way round.

**Copying the previous action.** With a history of observations, or with joint velocities in the observation, "continue what you were doing" predicts most frames of a smooth demonstration almost perfectly. The policy learns that shortcut and fails exactly at the moments that matter, where the demonstrator changed course (Wen et al., 2020). Remibot's recordings contain joint velocities; a first experiment should compare policies with and without them.

**Standing still.** Demonstrations begin and end with still stretches, and kinesthetic demonstrations contain pauses where the person adjusts the grip. Every still frame is a lesson in standing still. A policy trained on many of them can freeze in the middle of a task. Trimming idle segments, as replay already does at the start and end, removes most of the problem.

**Signals that change meaning.** The joint torques in a teach recording include the demonstrator's hand; when the policy runs, they do not. Any such signal shifts between training and use and should stay out of the observation, or be replaced by something that means the same in both.

**Inconsistent timing.** A policy trained at one rate and run at another sees a different relation between successive observations. Training and execution rates must match, and so must the resampling used to build actions (overview, equation 0.2).

## 6. On Remibot: a first experiment without a camera
{: #remibot}

Planned on the arm, not yet run; the same task now runs in simulation (task A in [Imitation learning in simulation](../sim-imitation/#task-a)). A camera is needed for any task that depends on where objects are. One task does not: bringing the arm from different starting poses to a fixed working pose above the cooktop along a demonstrated style of motion. It needs joint angles only, it exercises the whole pipeline, and compounding error shows directly as the distance from the demonstrated paths.

| Step | Plan |
| --- | --- |
| Demonstrations | drag teaching from about 20 starting poses spread over the reachable range, ending at the working pose; one demonstrator, one way of moving |
| Data | converter from the overview: trim, drop catches, resample to 20 Hz, $$a_t = q_{t+1}$$ |
| Observation | five joint angles; a second variant adds joint velocities (to test copying, section 5) |
| Policy | a small multilayer perceptron trained with squared error, then the same with a mixture output |
| Test in mock | joint targets published on `/arm/joint_targets` reach the simulated arm controller in the mock profile |
| Test on the arm | ten held-out starting poses, reduced speed limits, operator at the emergency stop |
| Measure | final joint error to the working pose, joint-limit catches, smoothness; success rate with its interval (overview, 0.3) |
| Baseline | MoveIt planning to the same pose from the same starts |
{: .notation}

The comparison with MoveIt is deliberate. For a fixed goal pose a planner will win; the experiment is about the pipeline and about measuring compounding error on the real arm, not about beating the planner. The camera experiments that follow will change the goal with the scene, which a fixed plan cannot do.

## 7. Checking a trained policy
{: #checks}

1. **Held-out loss per joint.** On validation episodes, compare the loss per joint. One joint far worse than the others usually points to a normalisation or resampling error.
2. **Predictions along a held-out episode.** Feed the recorded observations of one episode to the policy and plot predicted against demonstrated targets. This is open loop: the policy never sees the consequences of its own actions.
3. **Closed loop in the mock profile or in simulation.** Now the policy chooses its own inputs. A policy that looks perfect open loop and drifts closed loop is showing section 3.
4. **On the arm.** With the protocol of the overview: fixed starting set, randomised order, failure categories, success rate with its interval.

## References
{: #references}

- D. A. Pomerleau, "ALVINN: An autonomous land vehicle in a neural network", *Advances in Neural Information Processing Systems* 1, 1989.
- S. Ross, J. A. Bagnell, "Efficient reductions for imitation learning", *AISTATS*, 2010.
- S. Ross, G. Gordon, J. A. Bagnell, "A reduction of imitation learning and structured prediction to no-regret online learning", *AISTATS*, 2011.
- M. Laskey, J. Lee, R. Fox, A. Dragan, K. Goldberg, "DART: Noise injection for robust imitation learning", *CoRL*, 2017.
- C. M. Bishop, "Mixture density networks", Technical report NCRG/94/004, Aston University, 1994.
- P. de Haan, D. Jayaraman, S. Levine, "Causal confusion in imitation learning", *NeurIPS*, 2019.
- C. Wen, J. Lin, T. Darrell, D. Jayaraman, Y. Gao, "Fighting copycat agents in behavioral cloning from observation histories", *NeurIPS*, 2020.
- P. Florence et al., "Implicit behavioral cloning", *CoRL*, 2021.
- A. Mandlekar et al., "What matters in learning from offline human demonstrations for robot manipulation", *CoRL*, 2021.
- N. M. Shafiullah, Z. J. Cui, A. Altanzaya, L. Pinto, "Behavior Transformers: Cloning $$k$$ modes with one stone", *NeurIPS*, 2022.
- T. Z. Zhao, V. Kumar, S. Levine, C. Finn, "Learning fine-grained bimanual manipulation with low-cost hardware", *RSS*, 2023.
- C. Chi et al., "Diffusion Policy: Visuomotor policy learning via action diffusion", *RSS*, 2023.
