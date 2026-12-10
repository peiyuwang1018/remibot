---
layout: handbook
lang: zh-CN
translation_key: behavior-cloning
title: 行为克隆
nav_title: "行为克隆"
summary: 把模仿当作监督学习：策略如何拟合示范，为什么一旦偏离示范误差就会变大，为什么把示范平均会得到一个没人演示过的动作，以及 Remibot 上的第一个实验怎样设计。
featured: true
section: Learning
subgroup: lbc
math: true
widget: il-demos
nav_order: 11.2
permalink: /guides/behavior-cloning_CN/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>前置知识</strong><a href="../learning-overview_CN/">总览：机器人学习</a>（符号、观测、动作）；用神经网络做回归；极大似然。</li>
<li class="cm-learn"><strong>你将了解</strong>行为克隆的目标函数及其概率解释；决定它能否奏效的工程选择；误差累积与 T²ε 界；多模态示范的平均问题；以及克隆失败的其他方式。</li>
<li class="cm-code"><strong>代码</strong>暂无。计划中：用 LeRobot 在转换后的示教录制上训练。</li>
<li class="cm-next"><strong>下一章</strong>DAgger（计划中）· 示范如何录制见<a href="../drag-teaching_CN/">拖动示教</a></li>
</ul>

**状态。** 目前只有原理部分；第 6 节的 Remibot 实验是计划，还没有运行。

行为克隆（behaviour cloning，BC）是最简单的模仿学习，至今仍是其他方法比较的基线。它不管数据来自一连串决策，而是把它们当作普通的带标签数据：观测是输入，示范动作是标签。最早这样做的系统之一是驾驶：ALVINN（Pomerleau, 1989）用一个小型网络，把摄像头图像映射为转向指令，训练数据是人类驾驶员的记录。如今的操作策略，包括 ACT 和 Diffusion Policy，本质上都是行为克隆，只是网络表达能力更强，预测的对象选得更好。

## 1. 把模仿当作监督学习
{: #objective}

把所有示范中的观测–动作对放进一个集合，然后让策略去拟合它们：

<div class="key-eq" markdown="1">

$$
\theta^\ast = \arg\min_\theta \sum_{i=1}^{N} \sum_{t=0}^{T_i-1} \ell\big(\pi_\theta(o^i_t),\, a^i_t\big). \tag{1.1}
$$

$$\ell$$ 是预测动作与示范动作之间的损失，最常用的是平方误差。

</div>

同一个目标还有概率上的解释。如果策略是一个分布，最自然的拟合方式是极大似然：让示范动作出现的概率尽可能大，

$$
\theta^\ast = \arg\max_\theta \sum_{i,t} \log \pi_\theta\big(a^i_t \mid o^i_t\big). \tag{1.2}
$$

对均值为 $$\mu_\theta(o)$$、方差 $$\sigma^2$$ 固定的高斯策略，$$\log\pi_\theta(a\mid o) = -\lVert a-\mu_\theta(o)\rVert^2/2\sigma^2 + \text{常数}$$，于是 (1.2) 就变成 (1.1) 的平方误差形式。所以选择平方误差，实际上就是假设示范者服从单峰高斯分布。第 4 节说明这个假设什么时候会失效。

行为克隆与普通回归有两点不同，都源于数据是序列。第一，样本不独立：同一片段里相邻的帧几乎一样，所以训练集和验证集必须按片段划分，否则验证集里会混入训练帧的近似副本。第二，策略自己的动作决定了它接下来会看到什么观测，而目标函数 (1.1) 对此一无所知。第 3 节讲的就是这件事的后果。

## 2. 网络看到什么、预测什么
{: #practice}

目标函数只有几行；行为克隆能否奏效，取决于围绕它的各种选择。对一台用关节角和相机作观测的机械臂，常见的起点如下：

| 选择 | 常见起点 | 原因 |
| --- | --- | --- |
| 输入归一化 | 逐维度，用训练集的均值和标准差 | 否则以弧度计的关节角和 0–255 的像素值，对网络的影响相差悬殊 |
| 动作归一化 | 同上，输出时再还原 | 让损失对每个关节一视同仁 |
| 图像编码器 | 小型预训练卷积网络（例如 ResNet-18），接空间 softmax 或池化头 | 把一张图压成几百个特征；示范少时，预训练权重很有帮助 |
| 观测历史 | 只用当前帧，或两三帧 | 更多历史有助于处理遮挡和估计速度，但容易导致照抄上一步动作（第 5 节） |
| 输出 | 下一个关节目标，或接下来 $$k$$ 个目标组成的动作块 | 动作块减少每个片段中的决策次数（ACT 一章） |
| 策略频率 | 10–20 Hz | 足够慢，能等相机处理完；又足够快，配合驱动器插值能动得平滑 |
| 数据划分 | 按片段，约 10% 作验证 | 同一片段内的帧几乎重复 |
| 模型选择 | 在仿真或实机上试跑 | 验证损失最低的往往不是最好的策略 |
{: .notation}

## 3. 误差为什么会累积
{: #compounding}

克隆出来的策略是在示范者经过的观测上训练的，即分布 $$d_{\pi^\ast}$$；运行时它面对的却是自己经过的观测，即 $$d_{\pi_\theta}$$。只要它的行为和示范者一样，两者就相同。可是一个小错误就会让机械臂稍稍偏离示范路径，进入示范者从没到过的状态。训练数据对这里该怎么做一无所知，尤其不知道怎样纠正回来，因为示范者从来不需要纠正。于是下一个动作更不可靠，下一个状态偏得更远，如此循环。

Ross 和 Bagnell（2010）把这一点说得很精确。设克隆策略在示范者分布下的状态中出错的概率不超过 $$\varepsilon$$，一个 $$T$$ 步的任务中，策略的动作与示范者每不同一步，就记一个单位的代价。那么

<div class="key-eq" markdown="1">

$$
J(\pi_\theta) \;\le\; J(\pi^\ast) + T^2 \varepsilon, \tag{1.3}
$$

而且存在能达到这个界的任务。如果一个监督学习器犯的错不改变它的输入，代价只是 $$T\varepsilon$$；多出来的这个因子 $$T$$，就是策略自己选择输入所付出的代价。

</div>

<details markdown="1">
<summary>因子 T² 从哪里来</summary>

看第 $$t$$ 步。策略在第 $$t$$ 步之前至少犯过一次错的概率不超过 $$t\varepsilon$$（并集界：只要策略还在示范者的分布上，每一步最多贡献 $$\varepsilon$$）。最坏情况下，一旦第一次出错，策略就进入陌生状态，此后每一步都出错。因此第 $$t$$ 步的期望额外代价不超过 $$t\varepsilon$$，对整个片段求和得到

$$
\sum_{t=1}^{T} t\,\varepsilon = \frac{T(T+1)}{2}\,\varepsilon \;\le\; T^2\varepsilon .
$$

这个论证是悲观的：实际的策略常常能从小偏差中恢复。但它指明了补救方向：策略需要在它自己会到达的状态上有训练数据，或者示范中本身就要包含纠正动作。

</details>

下图在一个玩具任务上演示这一过程：从左到右沿着深色的专家路径走。示范只覆盖了它周围的阴影带。带内，克隆策略的行为等于示范者加一点小误差；带外，它从没见过纠正动作。调大单步误差，看试跑如何离开阴影带并发散。再打开噪声注入：示范时对示范者施加扰动，数据就覆盖了更宽的范围，也包含了回到路径上的纠正。

<figure class="il-fig">
<div class="il-drift"></div>
<figcaption><b>误差累积。</b>上：克隆策略的十六次试跑（在示范范围内为蓝色，离开后为红色）。下：它们离专家路径的平均距离随时间的变化，虚线为数据边缘。鼠标悬停在某次试跑上，可看该步离专家的距离。</figcaption>
</figure>

出路有四条，后面几章会逐一展开：

- **示范中包含纠正。** 录制时对示范者施加扰动，让数据里有回去的路（DART，Laskey et al., 2017）。在 Remibot 上，这意味着在人引导机械臂时轻微扰动它；拖动示教能否做到这一点，还是一个开放问题。
- **在策略自己的状态上采集数据。** 运行策略，请示范者为它到达的状态标注正确动作，加入数据后重新训练（DAgger，下一章）。这把 $$T^2\varepsilon$$ 变成随 $$T$$ 线性增长的界。
- **减少决策次数。** 一次预测 $$k$$ 个动作组成的动作块，执行完再做下一次决策。这样一个片段只有 $$T/k$$ 次决策，而不是 $$T$$ 次（ACT 一章）。
- **策略下方的反馈。** 位置环已经在纠正小的跟踪误差。它纠正不了错误的目标，但能让机械臂保持在策略想走的路径上。

## 4. 示范之间不一致时
{: #multimodal}

平方误差还有第二个更隐蔽的问题。使期望平方误差最小的函数是条件均值：

<div class="key-eq" markdown="1">

$$
\arg\min_{f}\; \mathbb E\big[\lVert a - f(o)\rVert^2\big] \;=\; \mathbb E[a \mid o]. \tag{1.4}
$$

</div>

如果在同一情形下，有的示范从左边绕过障碍物，有的从右边，均值就会直穿过去。每条示范都对，它们的平均却是错的，而且没有任何示范者这样做过。这样的数据叫做**多模态**（multimodal）数据，在人类示范中是常态：接近一口锅、抓起一把勺子、安排两个子任务的先后，往往都有好几种正确做法。

<figure class="il-fig">
<div class="il-modes"></div>
<figcaption><b>两种绕法被平均。</b>灰色：示范。红色：用平方误差训练的网络最终收敛到的路径。蓝色：从整个动作分布的模型中采样出的路径。调整从左边绕过的示范比例；鼠标悬停在红色路径或障碍物上。</figcaption>
</figure>

因此策略必须表示动作的分布，而不只是它的均值，并在行动时选定其中一个模态。主要有以下几类：

| 输出模型 | 思路 | 例子 |
| --- | --- | --- |
| 高斯混合 | 网络输出若干个高斯的权重、均值和方差 | 混合密度网络（Bishop, 1994）；robomimic 中使用 |
| 离散化动作 | 把动作范围切成若干区间，先分类，再回归一个小偏移 | Behavior Transformers（Shafiullah et al., 2022） |
| 隐变量 | 用变量 $$z$$ 选择动作的风格；按条件 VAE 训练 | ACT（Zhao et al., 2023），后面一章 |
| 扩散 | 从噪声出发逐步去噪来采样动作，能表示任意分布 | Diffusion Policy（Chi et al., 2023），后面一章 |
| 基于能量 | 学习一个给观测–动作对打分的标量函数，选得分最高的动作 | Implicit BC（Florence et al., 2021） |
{: .notation}

最省事的办法在数据上。一个示范者按一种策略来做，产生的多模态远少于好几个人各自发挥。对 Remibot 的第一批实验来说，这意味着录制之前先把示范方法写下来，然后严格照做。

## 5. 克隆失败的其他方式
{: #pitfalls}

**因果混淆。** 观测里信息越多，克隆策略反而可能越差。如果某个特征和示范者的动作相关、却不是动作的原因，网络就可能依赖它。De Haan 等人（2019）用驾驶举例：当图像里包含仪表盘时，策略学会了"刹车指示灯亮就刹车"，而实际上是驾驶员刹车才让指示灯亮，因果关系正好相反。

**照抄上一步动作。** 如果观测里有历史帧或关节速度，"继续刚才在做的事"就能几乎完美地预测平滑示范中的大部分帧。策略学会这条捷径，却恰恰在关键时刻失败：也就是示范者改变方向的时候（Wen et al., 2020）。Remibot 的录制里有关节速度；第一个实验应当比较有和没有速度输入的策略。

**原地不动。** 示范的开头和结尾都有静止段，拖动示教中途也会有人调整握法的停顿。每一帧静止都在教策略静止。用大量这样的数据训练出的策略，可能会在任务中途卡住。裁掉空闲段（回放时已经在开头和结尾这样做）能解决大部分问题。

**含义会变的信号。** 示教录制中的关节力矩包含示范者的手力，策略运行时却没有。凡是这类在训练和使用之间含义不同的信号，都应排除在观测之外，或换成在两种情况下含义相同的量。

**时间不一致。** 用一个频率训练、却以另一个频率运行的策略，看到的相邻观测之间的关系是不同的。训练和执行的频率必须一致，构造动作时用的重采样也必须一致（总览，式 0.2）。

## 6. 在 Remibot 上：一个不需要相机的初步实验
{: #remibot}

实机上计划中，尚未运行；同一个任务已经在仿真里运行（[仿真中的模仿学习](../sim-imitation_CN/#task-a)中的任务 A）。凡是取决于物体位置的任务都需要相机，但有一个任务不需要：从不同的起始姿态出发，按示范的运动方式，把机械臂带到灶台上方一个固定的工作姿态。它只需要关节角，却能把整条流程走一遍，而误差累积会直接表现为偏离示范路径的距离。

| 步骤 | 计划 |
| --- | --- |
| 示范 | 从可达范围内约 20 个起始姿态出发，用拖动示教把机械臂带到工作姿态；同一位示范者，同一种运动方式 |
| 数据 | 用总览中的转换器：裁剪、去掉接住段、重采样到 20 Hz、$$a_t = q_{t+1}$$ |
| 观测 | 五个关节角；第二种变体加入关节速度（检验照抄问题，第 5 节） |
| 策略 | 先用平方误差训练一个小型多层感知机，再换成混合高斯输出 |
| mock 测试 | 在 mock 模式下，发布到 `/arm/joint_targets` 的关节目标会送到仿真的机械臂控制器 |
| 实机测试 | 十个未参与训练的起始姿态，降低速度限制，操作员守在急停旁 |
| 测量 | 到工作姿态的最终关节误差、触发关节限位接住的次数、平滑程度；带区间的成功率（总览，式 0.3） |
| 基线 | 从同样的起点，用 MoveIt 规划到同一姿态 |
{: .notation}

与 MoveIt 比较是有意为之。目标姿态固定时，规划器肯定更好；这个实验的目的是打通流程、在实机上测出误差累积，而不是打败规划器。后面带相机的实验会让目标随场景变化，那是固定的规划做不到的。

## 7. 检查训练好的策略
{: #checks}

1. **逐关节的验证损失。** 在验证片段上比较每个关节的损失。如果某个关节明显比其他差，通常是归一化或重采样出了错。
2. **沿一条验证片段的预测。** 把某个片段录下的观测逐帧喂给策略，把预测目标和示范目标画在一起。这是开环的：策略从来看不到自己动作的后果。
3. **在 mock 模式或仿真中闭环运行。** 这时策略开始自己选择输入。开环看起来完美、闭环却漂移的策略，正是第 3 节说的情况。
4. **上实机。** 按总览中的方法：固定的起始集合、随机顺序、失败分类、带区间的成功率。

## 参考文献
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
