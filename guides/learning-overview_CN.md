---
layout: handbook
lang: zh-CN
translation_key: learning-overview
title: 总览：机器人学习
nav_title: "总览：机器人学习"
featured: true
summary: 控制器不再由人编写、而是从数据中学出来时，会有哪些变化；模仿学习和强化学习两条路线；以及在 Remibot 上观测、动作和数据分别是什么。
section: Learning
subgroup: lbc
math: true
widget: il-demos
nav_order: 11.1
permalink: /guides/learning-overview_CN/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>前置知识</strong><a href="../control-architecture_CN/">控制架构</a>、<a href="../drag-teaching_CN/">拖动示教</a>；期望与概率分布；用梯度下降训练神经网络是怎么回事。</li>
<li class="cm-learn"><strong>你将了解</strong>什么是策略、它在 Remibot 控制栈中放在哪里；模仿学习与强化学习的区别；本系列的符号；一条示教录制如何变成训练片段；如何报告成功率。</li>
<li class="cm-code"><strong>代码</strong>暂无。计划中：把示教录制转换成训练片段的转换器。</li>
<li class="cm-next"><strong>下一章</strong><a href="../behavior-cloning_CN/">行为克隆</a></li>
</ul>

**状态。** 目前只有原理部分。本系列的内容还都没有在 Remibot 上跑过；下文所有与 Remibot 相关的部分都标为*计划中*，实测之前不写任何结果。

## 1. 从写出来的控制器到学出来的控制器
{: #policy}

Remibot 现在的每个动作都是人写出来的。MoveIt 规划一条路径，去往操作员或脚本选定的位姿；拖动示教录下一条路径，再逐点回放。两者都不看周围环境。回放一段搅拌动作时，锅在原位、往左挪了十厘米、或者根本不在，动作都一模一样。

学出来的控制器叫做**策略**（policy），它补上了这一环。它每秒运行许多次，接收机器人当前的观测，返回下一步动作：

<div class="key-eq" markdown="1">

$$
a_t \sim \pi_\theta(\,\cdot \mid o_t). \tag{0.1}
$$

策略 $$\pi_\theta$$ 是给定观测 $$o_t$$ 时动作的分布；确定性策略 $$a_t = \pi_\theta(o_t)$$ 是它的特例。参数 $$\theta$$ 就是神经网络的权重，不由人编写，而是用数据拟合出来。

</div>

对一个具体任务，策略取代的是规划器和录好的路径。它下面的一切保持不变：状态管理器的限位和模式、驱动器里的位置环、急停。把鼠标悬停在各个方块上，可以看到每一块是什么、现在是否已经有了。

<figure class="il-fig il-tips">
<svg viewBox="0 0 880 250" xmlns="http://www.w3.org/2000/svg" font-family="Inter,-apple-system,'PingFang SC',sans-serif" role="img"><defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="#56606d"/></marker></defs><g data-tip="五个关节的角度、速度和由电流估算的力矩。拖动示教时每 10 ms 记录一次。已有。"><rect x="10" y="14" width="150" height="52" rx="7" fill="#ffffff" stroke="#323943" stroke-width="1.5"/><text x="85.0" y="36.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">关节编码器</text><text x="85.0" y="54.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">q, q̇, τ · 100 Hz</text></g><g data-tip="告诉策略锅和工具在哪里。已接到实验室电脑，但还没有和示范同步录制。计划中。"><rect x="10" y="80" width="150" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="85.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">相机</text><text x="85.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">RGB-D，D435i</text></g><g data-tip="经 Uno 控制的舵机。指令已知，实际开度没有测量。计划中。"><rect x="10" y="146" width="150" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="85.0" y="168.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">夹爪</text><text x="85.0" y="186.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">开度指令</text></g><g data-tip="第 t 步交给策略的全部信息：关节状态、图像特征、夹爪指令。示范时和运行时，它的含义必须一致。"><rect x="196" y="80" width="118" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="255.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">观测</text><text x="255.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">o<tspan baseline-shift="sub" font-size="9">t</tspan></text></g><g data-tip="参数为 θ 的神经网络，由数据训练得到。它替代某个任务中的规划器和录好的路径。计划中。"><rect x="350" y="72" width="140" height="68" rx="7" fill="#eaf2fc" stroke="#2f6fb3" stroke-width="1.5"/><text x="420.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">策略</text><text x="420.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">π<tspan baseline-shift="sub" font-size="9">θ</tspan>(a | o)</text></g><g data-tip="下一步的关节位置目标，或一次给出 k 步（ACT、Diffusion Policy）。计划中。"><rect x="526" y="80" width="118" height="52" rx="7" fill="#f8f9fb" stroke="#56606d" stroke-width="1.5" stroke-dasharray="5 4"/><text x="585.0" y="102.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">动作</text><text x="585.0" y="120.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">a<tspan baseline-shift="sub" font-size="9">t</tspan> … a<tspan baseline-shift="sub" font-size="9">t+k−1</tspan></text></g><g data-tip="现有的安全层：关节和速度限位、运行模式、拒绝超范围的目标。引入学习后不变。"><rect x="682" y="40" width="186" height="52" rx="7" fill="#ffffff" stroke="#323943" stroke-width="1.5"/><text x="775.0" y="62.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">状态管理器</text><text x="775.0" y="80.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">限位 · 模式 · 急停</text></g><g data-tip="与拖动示教回放相同的路径：目标经轨迹桥发给驱动器的位置控制器。"><rect x="682" y="120" width="186" height="52" rx="7" fill="#ffffff" stroke="#323943" stroke-width="1.5"/><text x="775.0" y="142.0" text-anchor="middle" font-size="13.5" font-weight="650" fill="#181b20">位置环</text><text x="775.0" y="160.0" text-anchor="middle" font-size="11.5" fill="#56606d" font-family="IBM Plex Mono,monospace">POSITION_PID → MAB</text></g><path d="M160 40 C 178 40, 178 106, 194 106" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M160 106 C 178 106, 178 106, 194 106" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M160 172 C 178 172, 178 106, 194 106" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><line x1="314" y1="106" x2="348" y2="106" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><line x1="490" y1="106" x2="524" y2="106" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M644 106 C 662 106, 662 66, 680 66" fill="none" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><line x1="775" y1="92" x2="775" y2="118" stroke="#56606d" stroke-width="1.5" marker-end="url(#ah)"/><path d="M775 172 V 226 H 85 V 200" fill="none" stroke="#56606d" stroke-width="1.5" stroke-dasharray="2 3" marker-end="url(#ah)"/><text x="430" y="242" text-anchor="middle" font-size="12" fill="#56606d">机械臂运动，下一步传感器再读一次</text><rect x="196" y="18" width="16" height="11" rx="3" fill="#fff" stroke="#323943" stroke-width="1.3"/><text x="218" y="28" font-size="11.5" fill="#56606d">已有</text><rect x="282" y="18" width="16" height="11" rx="3" fill="#f8f9fb" stroke="#56606d" stroke-width="1.3" stroke-dasharray="4 3"/><text x="304" y="28" font-size="11.5" fill="#56606d">计划中</text><rect x="368" y="18" width="16" height="11" rx="3" fill="#eaf2fc" stroke="#2f6fb3" stroke-width="1.3"/><text x="390" y="28" font-size="11.5" fill="#56606d">学习得到</text></svg>

<figcaption><b>Remibot 控制回路中的策略。</b>实线框：现在已有。虚线框：计划中。蓝色：通过学习得到的部分。策略下面的安全层保持不变。</figcaption>
</figure>

为什么要学？有变化、有接触的任务，比如锅的位置会变的搅拌、每次摆放方式不同的餐具抓取，演示起来很容易，写成规划目标却很难。代价是：策略的好坏完全取决于数据和训练，而在训练没见过的情况下，它会做什么很难预料。这正是安全层要留在它下面的原因。

## 2. 两条路线：模仿学习与强化学习
{: #routes}

得到 $$\theta$$ 有两种方式。**模仿学习**中，示范者把任务做一遍，策略被拟合成能复现示范的动作。**强化学习**中，策略自己行动，得到一个给结果打分的奖励，再朝着获得更多奖励的方向改进；它没有"正确动作"的示范，只有"做得好不好"的反馈。

| | 模仿学习 | 强化学习 |
| --- | --- | --- |
| 学习来源 | 示范中的观测–动作对 | 自己试验得到的奖励信号 |
| 需要 | 一种示范方式（遥操作、拖动示教），以及几十到几百个片段 | 一个奖励函数和大量试验（通常数百万步），所以实际上需要仿真器 |
| 擅长 | 很快得到一个能完成示范任务的策略；不需要设计奖励 | 超越示范者；找到没人演示过的恢复动作 |
| 短板 | 最多和示范一样好；一旦偏离示范，误差会越积越大 | 样本代价高；奖励函数会被以意想不到的方式钻空子；仿真与实机之间有差距 |
| 在 Remibot 上的第一步 | 用拖动示教录制示范 | 机械臂的 MuJoCo 模型（计划中） |
{: .notation}

两条路线可以结合：用示范初始化强化学习；在克隆出来的策略之上，用奖励再训练一个小的残差策略；DAgger 则介于两者之间，在策略自己走到的状态里向示范者询问正确动作。Remibot 已经能录制示范，所以本系列从模仿学习开始。

## 3. 符号
{: #notation}

| 符号 | 含义 |
| --- | --- |
| $$t,\ \Delta t$$ | 控制步及其时长（策略频率 20 Hz 时为 50 ms） |
| $$s_t$$ | 机器人和环境的完整状态；从来不能被完整观测 |
| $$o_t$$ | 观测：策略得到的信息（关节角、图像特征、夹爪指令） |
| $$a_t$$ | 动作：策略发出的指令（本系列中为关节位置目标） |
| $$\pi_\theta(a \mid o)$$ | 参数为 $$\theta$$ 的策略 |
| $$\pi^\ast$$ | 示范者，也称专家 |
| $$\tau = (o_0, a_0, \dots, o_{T-1}, a_{T-1})$$ | 一个长度为 $$T$$ 的片段（episode） |
| $$\mathcal D = \{\tau_i\}_{i=1}^{N}$$ | 由 $$N$$ 条示范组成的数据集 |
| $$d_\pi$$ | 运行策略 $$\pi$$ 时所经过的观测的分布 |
| $$k$$ | 动作块（action chunk）的长度（ACT、Diffusion Policy） |
{: .notation}

$$s_t$$ 和 $$o_t$$ 的区别很重要。策略只能对 $$o_t$$ 里有的东西作出反应。如果观测里没有锅的位置，训练再多，策略也找不到锅。

## 4. Remibot 上的观测
{: #observations}

| 信号 | 频率 | 状态 | 说明 |
| --- | --- | --- | --- |
| 关节角 $$q$$（五个关节） | 示教录制中 100 Hz | 已有 | 机械臂在哪里 |
| 关节速度 $$\dot q$$ | 100 Hz | 已有 | 容易让策略照抄上一步的运动，见行为克隆一章 |
| 由电机电流估算的关节力矩 $$\tau$$ | 100 Hz | 已有 | 拖动示教时其中包含了手的推力，而策略运行时没有这部分 |
| 相机图像（D435i，RGB 与深度） | 通常 30 Hz | 计划中 | 已接到实验室电脑，但还没有和示范一起录制 |
| 夹爪指令 | 按指令 | 计划中 | 经 Uno 控制的舵机；实际开度没有测量 |
{: .notation}

由此有两个推论。第一，关节角告诉策略机械臂在哪里，而不是任务在哪里。只看 $$q$$ 的策略，最多能从不同的起始姿态复现示范的动作；凡是取决于场景的信息，都必须来自相机。第二，策略运行时的观测，必须和示范时含义相同。力矩通道天生就违反这一点：拖动示教时它包含示范者的推力，运行时没有。把它喂给策略，就等于把训练与使用之间的差异直接写进了数据。

## 5. Remibot 上的动作
{: #actions}

| 动作 | 优点 | 缺点 | 用法 |
| --- | --- | --- | --- |
| 绝对关节位置目标 | 拖动示教回放已经在用这条路径；状态管理器能逐个检查目标是否超限 | 低速下没有严重问题 | **从这里开始**（计划中） |
| 关节位置增量 | 对小的偏置不敏感 | 增量会累积漂移 | 之后作对比 |
| 末端位姿 | 更接近任务的描述方式 | 每一步都要解逆运动学；五轴机械臂达不到任意六维位姿 | 暂不使用 |
| 关节力矩 | 表达能力最强 | 绕过了位置环及其保护 | 只在仿真中用 |
{: .notation}

拖动示教没有记录下来的动作。没有人给机械臂发指令，是人推着它走，录制里只有由此产生的关节状态。因此动作要由状态来定义：取一个策略步之后机械臂到达的位置。

<div class="key-eq" markdown="1">

$$
a_t \;:=\; q_{t+1}, \qquad t = 0, \dots, T-2, \tag{0.2}
$$

录制先从 100 Hz 重采样到策略频率。这个目标交给位置环执行，就会把机械臂带到示范者当时带到的位置。

</div>

策略频率是一个设计选择：机械臂操作中常用 10–20 Hz，目标之间由驱动器插值。ACT 和 Diffusion Policy 两章会一次输出 $$k$$ 个未来目标组成的动作块，执行其中若干个之后才再次调用策略。

## 6. 从示教录制到训练片段
{: #data}

一条示教录制（格式 2）每 10 ms 记录一次五个关节的角度、速度和实测力矩，并带时间记录示教控制器的每次阶段变化，例如在关节限位处的*接住*（catch）。用于学习还缺四样东西：同一时钟下的相机帧、夹爪指令、录的是哪个任务，以及是否成功。

计划中的转换器，每行一步：

| 步骤 | 做什么 |
| --- | --- |
| 1. 裁剪 | 去掉开头和结尾的静止段，回放时已经这样做；静止帧会教策略原地不动 |
| 2. 清理 | 去掉或标记示教控制器接住、保持机械臂的片段；它们展示的是控制器，而不是任务 |
| 3. 重采样 | 降到策略频率，并按 (0.2) 构造 $$(o_t, a_t)$$ 对 |
| 4. 对齐 | 按时间戳挂上相机帧和夹爪指令 |
| 5. 标注 | 任务名称和结果 |
| 6. 划分 | **按片段**划分训练集和验证集，绝不能按帧；相邻帧几乎一模一样 |
| 7. 存储 | 存成标准的片段格式，例如 LeRobot 数据集格式（逐帧的状态、动作和相机视频，加上帧率和片段编号），这样现成的训练代码可以直接使用 |
{: .notation}

## 7. 如何衡量策略的好坏
{: #evaluation}

训练损失说明网络对示范拟合得好不好，而不是任务能否成功。一项基于人类示范训练策略的大规模研究发现，验证损失最低的检查点往往不是成功率最高的那个（Mandlekar et al., 2021）。唯一可靠的衡量方式是实际试跑：

- 测试前固定一组初始条件（机械臂姿态、物体位置），所有参与比较的策略都用同一组。
- 试验顺序随机打乱，避免实验装置的漂移偏向某个策略。
- 每次失败都记下类别（没够到、碰撞、触发限位、超时），并保留视频。
- 报告成功率时**带上不确定度**。试验次数少时，不确定度很大。

$$n$$ 次试验中成功 $$k$$ 次，95% 置信度（$$z = 1.96$$）下的 Wilson 区间为

$$
\frac{\hat p + \frac{z^2}{2n}}{1 + \frac{z^2}{n}} \;\pm\; \frac{z}{1 + \frac{z^2}{n}}\sqrt{\frac{\hat p(1-\hat p)}{n} + \frac{z^2}{4n^2}}, \qquad \hat p = \frac{k}{n}. \tag{0.3}
$$

20 次试验成功 17 次，应报告为 85%（95% 置信区间 64–95%）。改一改下面的数字，看看要多少次试验才能区分两个策略。

<figure class="il-fig">
<div class="il-wilson"></div>
<figcaption><b>带不确定度的成功率。</b>圆点是实测成功率，色条是 95% Wilson 区间 (0.3)。鼠标悬停在色条上可看读数。</figcaption>
</figure>

> 学出来的策略直接指挥机械臂。每个新策略都要先在 mock 模式或仿真中运行，然后才上实机：降低速度限制，操作员守在急停旁，工作空间内不留人。
{: .danger}

## 8. 本系列的计划
{: #roadmap}

| 章节 | 内容 | 状态 |
| --- | --- | --- |
| 总览 | 本页 | 草稿 |
| 行为克隆 | 把模仿当作监督学习；误差累积；不同示范被平均 | 草稿 |
| DAgger | 在策略自己走到的状态里收集示范者的纠正 | 计划中 |
| ACT | 用 Transformer 和隐变量预测动作块 | 计划中 |
| Diffusion Policy | 通过逐步去噪来采样动作块 | 计划中 |
| 强化学习 | MuJoCo 模型；仿真中的 PPO 和 SAC；借助系统辨识迁移到实机；残差强化学习 | 计划中 |
{: .notation}

第一个策略上实机之前，Remibot 还需要：与拖动示教同步录制的相机帧、装到机械臂上的夹爪、上面所说的转换器，以及一组固定的评估场景。

## 参考文献
{: #references}

- B. D. Argall, S. Chernova, M. Veloso, B. Browning, "A survey of robot learning from demonstration", *Robotics and Autonomous Systems* 57(5), 2009.
- T. Osa, J. Pajarinen, G. Neumann, J. A. Bagnell, P. Abbeel, J. Peters, "An algorithmic perspective on imitation learning", *Foundations and Trends in Robotics* 7(1–2), 2018.
- R. S. Sutton, A. G. Barto, *Reinforcement Learning: An Introduction*, 2nd ed., MIT Press, 2018.
- A. Mandlekar et al., "What matters in learning from offline human demonstrations for robot manipulation", *CoRL*, 2021.
- E. B. Wilson, "Probable inference, the law of succession, and statistical inference", *Journal of the American Statistical Association* 22(158), 1927.
- [LeRobot](https://github.com/huggingface/lerobot)：面向真实机器人学习的数据集、策略和训练代码。
