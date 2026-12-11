---
layout: handbook
lang: zh-CN
translation_key: sim-imitation
title: 仿真中的模仿学习（2026-12-10）
nav_title: "仿真模仿学习（12-10）"
section: Experiments
math: true
nav_order: 19.6
permalink: /guides/sim-imitation_CN/
summary: "MuJoCo 中模仿学习路线的逐步、可复现说明：为什么先做仿真；机械臂模型、任务 A、脚本化示范、到 LeRobot 的转换、评估和行为克隆基线；每一步给出命令、预期输出和含义。"
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本章内容</strong>仿真路线是做什么的；怎样在一台新电脑上搭起来；从机械臂模型到训练、评估一个策略的每一步，包括命令、预期输出和每个数字的含义。</li>
<li class="cm-code"><strong>相关代码</strong>分支 <code>sim/il</code>，文件夹 <a href="https://github.com/peiyuwang1018/remibot/tree/sim/il/sim"><code>sim/</code></a>：<code>remibot_sim/</code>（arm、tasks、expert、episodes、evaluation、bc）、<code>scripts/</code>、<code>tests/</code></li>
<li class="cm-next"><strong>原理</strong><a href="../behavior-cloning_CN/">行为克隆</a>，特别是<a href="../behavior-cloning_CN/#compounding">误差为什么累积</a>和<a href="../behavior-cloning_CN/#pitfalls">克隆的其他失败方式</a></li>
</ul>

| 项目 | 状态（2026-12-10） |
| --- | --- |
| 已完成 | 带夹爪的六轴 MuJoCo 模型；任务 A；脚本专家（50 个评估起点全部成功）；200 条干净示范和 200 条 DART 噪声示范，均已在 Legion 上转成 LeRobot 数据集 |
| 首批结果 | 评估工具已用专家验证（50/50）；行为克隆基线三个变体：只用关节角 30/50，加速度 0/50，DART 37/50（[第 8 节](#bc-results)）；25–400 条示范的扫描：换成速度只取决于关节角的专家后，从 25 条示范起就是 50/50（[扫描](#bc-sweep)） |
| 下一步 | 带仿真相机的任务 B；ACT 和 Diffusion Policy；实机示教录制走同一个转换器 |

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1280" height="720" aria-label="MuJoCo 中的任务 A：六轴机械臂从随机起点运动到 prep 姿态（绿色半透明虚影）；右侧每个关节离目标的距离降到成功带以下。第 1 到 3 回合是干净示范，第 4 回合在执行目标上加了噪声。" poster="{{ '/assets/sim-task-a-2026-12-10.jpg' | relative_url }}">
      <source src="{{ '/assets/sim-task-a-2026-12-10.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/sim-task-a-2026-12-10.mp4' | relative_url }}">脚本专家执行任务 A</a>
    </video>
  </div>
  <figcaption><b>脚本专家执行任务 A，四个回合，实时速度。</b>左：仿真中的机械臂（实体）和目标姿态（绿色虚影）。右：每个关节离目标还差多少度，纵轴为对数；六条曲线都保持在虚线（0.02 rad）以下 0.5 s 即为成功。第 4 回合是 DART 示范：执行目标上的噪声让曲线抖动，专家把它拉回来的动作正是数据里多出来的东西。</figcaption>
</figure>

## 1. 为什么先做仿真
{: #why}

驱动 12（J2）在 12 月 3 日损坏。在母线加上保护、换上新驱动板之前，机械臂不会再动（[驱动 12 报告](../drive12-report_CN/)）。但学习方法需要的工作链条，不管数据来自仿真还是实机，都是一样的：

1. 机器人模型，加上一个有明确成功标准的任务；
2. 用同一种原始格式录下来的示范；
3. 从这种格式到训练样本的转换器；
4. 训练脚本；
5. 评估：从固定的起点运行策略并统计结果。

第 2 到 5 步不关心示范从哪里来。现在在 MuJoCo 里把它们搭好，等实机恢复后，只需要换掉示范的来源：用拖动示教录制代替脚本专家，经过同一个转换器、同一个训练脚本，用同样的指标评估。仿真还能做到实机做不到的事：一分钟生成几百条示范；同一个起始姿态想重复多少次都行；策略失败也不会撞坏东西。

| 步骤 | 代码 | 状态 |
| --- | --- | --- |
| 1 机械臂模型 | `tools/`、`remibot_sim/model/` | 完成（12 月 6 日） |
| 2 任务 A 环境 | `remibot_sim/tasks/reach_pose.py` | 完成（12 月 7 日） |
| 3 脚本化示范 | `remibot_sim/experts.py`、`scripts/record_demos.py` | 完成（12 月 10 日，Legion） |
| 4 LeRobot 数据集 | `remibot_sim/episodes.py`、`scripts/convert_to_lerobot.py` | 完成（12 月 10 日，Legion） |
| 5 行为克隆 | `remibot_sim/bc.py`、`scripts/train_bc.py` | 首批结果（12 月 10 日，Legion） |
| 6 评估 | `remibot_sim/evaluation.py`、`scripts/evaluate.py` | 完成（12 月 10 日，Legion） |
{: .notation}

## 2. 搭建环境
{: #setup}

仿真是纯 Python，不需要 ROS，Linux 和 macOS 都能跑；有 NVIDIA 显卡训练会更快（Legion 上是 8 GB 的 RTX 4060）。在 Legion 上，ROS 工作空间仍在 `~/kitchen_arm_ws`（分支 `feat/six-axis`），仿真放在同一个仓库的第二个工作树里（分支 `sim/il`），这样两个分支可以同时检出：

```bash
cd ~/kitchen_arm_ws
git fetch origin
git worktree add ~/remibot-sim sim/il
```

Python 环境由 [uv](https://docs.astral.sh/uv/) 管理。它会把正确版本的 Python（3.12）和所有包装进 `sim/.venv`，版本由 `sim/uv.lock` 锁定，所以每台电脑装出来的都一样。ffmpeg 用来生成视频。

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
sudo apt install ffmpeg
```

每次都从一个干净的终端开始：

```bash
unset PYTHONPATH
cd ~/remibot-sim/sim
uv sync --extra learn
uv run python scripts/check_env.py
```

在 Legion 上 `unset PYTHONPATH` 很关键：`.bashrc` 里加载了 ROS 2 Humble，它把 ROS 的 Python 包放进了 `PYTHONPATH`，这些包会先于 `.venv` 里的包被导入。`learn` 这个额外依赖组会装上 PyTorch 和 LeRobot（`lerobot[dataset,training]`），只跑仿真、不训练的电脑可以不装。`check_env.py` 不会改动任何东西，每项检查打印一行，应该全部是 OK。然后跑测试：

```bash
uv run python -m unittest discover -s tests
```

测试用的是 Python 自带的 `unittest`，没有装 pytest。装了 learn 时 20 个测试全部运行；没装时，数据集和训练相关的测试会被跳过。

查看模型：

```bash
uv run python -m mujoco.viewer --mjcf=remibot_sim/model/scene.xml
```

在查看器里，Tab 和 Shift+Tab 隐藏两侧面板，Option › Font 调整字号。

## 3. 机械臂模型
{: #model}

一条流水线把三种来源合成 MuJoCo 模型，所以 CAD 或参数一改就能重新生成：

| 来源 | 提供 |
| --- | --- |
| `params.yaml` → kinematics | 关节位置、轴向和范围（J1–J4 来自 SolidWorks 导出的 URDF，J5–J6 来自 STEP 里的电机轴线；J5 ±52.5°、J6 ±180° 按机械限位） |
| 简化后的 Fusion STEP（机械臂和夹爪） | 各连杆和夹爪的几何与体积，按连杆拆分；绘制用 12k 面，碰撞用 3k 面 |
| `params.yaml` → 其余部分 | 密度、MA-p-45 电机质量、手指行程、执行器增益、底座高度 |
{: .notation}

`build_urdf.py` 生成 URDF，`urdf_to_mjcf.py` 生成 MuJoCo XML。`check_model.py` 在同一个 URDF 上比较 MuJoCo 的静态重力矩和 `scripts/gravity_model.py`（实机重力补偿用的模型）：差值超过 10⁻⁴ N·m 就说明转换有错。整臂质量 2.51 kg。

实机驱动的位置环带积分项，有重力时也能到达目标。MuJoCo 的位置执行器只是 PD 控制器：受重力时会停在目标稍下方（J3 在 prep 处约差 0.02 rad，正好等于成功容差）。因此任务里通过执行器加了重力前馈，代替积分项的作用。否则专家会因为精度不够而失败，而这不是专家本身的问题。

## 4. 任务 A：回到 prep 姿态
{: #task-a}

第一个任务不需要相机：从随机起始姿态把机械臂带到 prep 姿态 $$q^\ast = (0,\ 0.471,\ 0.436,\ 0.035,\ 0,\ 0)$$ rad，也就是上位机在做烹饪动作前使用的姿态。这就是[行为克隆一章](../behavior-cloning_CN/#remibot)里不需要相机的那个实验：它用到了整条流水线，误差累积直接表现为关节空间里的距离。

| 部分 | 定义 |
| --- | --- |
| 观测 | 六个关节角（rad）；可选地再加六个关节速度（rad/s） |
| 动作 | 下一步的关节目标（rad），20 Hz（每步是 25 个 2 ms 的物理步）；被限制在关节范围内，并限制在测量角度 ±0.15 rad 以内，和上位机的点动一样 |
| 成功 | 每个关节离 $$q^\ast$$ 都在 0.02 rad（1.15°）以内，并保持 0.5 s |
| 失败 | 机械臂连杆碰到桌面（`collision_table`）、底座（`collision_mount`）或其他连杆（`collision_self`），或者过了 300 步（15 s）还没成功（`timeout`） |
| 起点 | 在一个关节空间的盒子里均匀采样；以下情况重新采样：该姿态或它到 $$q^\ast$$ 的关节空间直线路径有碰撞、夹爪离桌面不到 5 cm、起点离 $$q^\ast$$ 不到 0.3 rad。路径每隔 0.02 rad 检查一次；12 月 10 日之前只检查 12 个姿态，让前 1000 个训练起点中的一个（种子 378）漏了过去，它的路径会碰到底座，所以 1000 条示范的数据集实际只有 999 条 |
| 种子 | `reset(seed=k)` 每次给出同一个起点；种子 10000–10049 是评估集，绝不用于训练 |
{: .notation}

固定的评估种子让结果可以比较：两个策略都从完全相同的 50 个起点测试。动作取目标位置而不是力矩，因为实机驱动接收的就是目标位置（`/arm/joint_targets`）。这样在这里训练的策略，以后可以通过同一个接口驱动实机。

```bash
uv run python scripts/run_task_a.py --eval
uv run python scripts/run_task_a.py --viewer
```

第一条在 50 个评估起点上运行专家，每个回合打印一行，最后应该是 `Expert success: 50/50`。第二条在 MuJoCo 窗口里实时演示 5 个回合。

## 5. 脚本化示范
{: #demos}

专家让所有关节沿关节空间里的直线，从起点运动到 $$q^\ast$$，时间规律用最小加加速度曲线：

$$
s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad \tau = t/T,
$$

起点和终点的速度、加速度都是零。时长 $$T$$ 的选取保证每个关节都不超过 0.5 rad/s（J1–J4）或 1 rad/s（J5–J6），即上位机里 MoveIt 在 0.5 缩放下的速度。起点在采样时就保证了直线路径无碰撞，所以专家从任何起点都能成功。因此专家是评估的上限参照：学出来的策略最多和它一样好。

`record_demos.py` 在训练种子（0、1、2 ……）上运行专家，每个回合按上位机的示教录制格式 2 存成一个 JSON 文件：100 Hz 的关节角和关节速度。仿真回合还会另外记下专家发出的指令。用实机的录制格式是有意的：下一步的转换器分不出一条示范是仿真生成的，还是拖动示教录的，所以两种数据都能用来测试它。

```bash
uv run python scripts/record_demos.py --episodes 200
uv run python scripts/record_demos.py --episodes 200 --noise 0.02 --out out/demos/task_a_noise
```

Legion 上的预期输出（12 月 10 日）：

```text
200 episodes written to .../out/demos/task_a (94745 samples at 100 Hz, noise 0.0 rad)
200 episodes written to out/demos/task_a_noise (102385 samples at 100 Hz, noise 0.02 rad)
```

只有成功的回合才会写盘；失败的会在 `not written (failed)` 里列出。这次没有失败的。

**为什么要第二套带噪声的数据。**克隆出来的策略只见过示范附近的状态。一旦犯了小错，它就进入示范者从没到过的状态，数据里也没有"从这里怎么回去"的例子（[误差累积](../behavior-cloning_CN/#compounding)）。DART（Laskey 等，2017）在录制时解决这个问题：专家示范时，实际执行的目标被加上高斯噪声（这里每个关节标准差 0.02 rad，只在专家运动时加），于是机械臂会偏离理想路径；专家每一步都从当前状态重新规划，会把它拉回来。数据集里的动作保存的是专家的干净指令。这样数据就包含了稍微偏离路径的状态，以及从那里该怎么做的正确动作，正是策略运行时偏离后需要的东西。视频里的第 4 回合就是这样一条示范。带噪声的回合更长（102 385 对 94 745 个采样），因为跟踪一个抖动的目标需要更久才能稳定下来。

## 6. 从回合到 LeRobot 数据集
{: #dataset}

LeRobot 是 Hugging Face 的机器人学习库，它的 ACT 和 Diffusion Policy 实现读取的就是它自己的数据集格式，所以我们从一开始就用这个格式存数据。`convert_to_lerobot.py` 把每个原始回合交给 `remibot_sim/episodes.py` 处理：

1. **裁掉开头的静止段。**机械臂开始运动之前的帧，只会教网络"站着不动"（行为克隆，[站着不动](../behavior-cloning_CN/#pitfalls)）。
2. **保留结尾 0.5 s 的静止。**策略必须学会在目标处停下，所以保持阶段的末尾要留着。这也是为什么录制时保持 1.5 s，比任务要求的 0.5 s 更长。
3. **重采样到每秒 20 帧**，即策略的控制频率。训练和执行的频率必须一致。
4. **确定动作。**实机录制里没有指令可记，所以 $$a_t = q_{t+1}$$，即下一帧测到的角度。仿真回合可以同样处理，也可以用 `--action command` 取专家实际发出的指令。DART 数据必须用指令：那里的 $$q_{t+1}$$ 包含噪声，不应该让策略学。
5. **按回合划分**：最后 10 % 的回合作为验证集，列在 `splits.json` 里。同一回合里的帧几乎一样，按帧划分会让验证集的信息漏进训练集。

```bash
uv run python scripts/convert_to_lerobot.py out/demos/task_a
uv run python scripts/convert_to_lerobot.py out/demos/task_a_noise --action command --name remibot_task_a_dart
```

转换器写完后会把数据集读回来检查。预期输出（Legion，12 月 10 日）：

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

| 检查项 | 含义 |
| --- | --- |
| 每回合帧数 | 27–107 帧 = 1.35–5.35 s 的运动加上保留的结尾 |
| 动作都在状态范围内 | 没有指向机械臂从未到过的位置的动作；能发现符号或单位错误 |
| 相邻动作最大差 2.86° | J5/J6 以 1 rad/s 运动，每 50 ms 一帧走 0.05 rad，即 2.86°，正好是专家的最高速度 |
| 动作 − 状态 7.49°（DART） | 干净指令最多领先带噪的机械臂 0.13 rad，仍在 0.15 rad 的领先限幅以内，所以没有指令被截断 |
{: .notation}

## 7. 评估
{: #evaluation}

`evaluate.py` 从 50 个评估起点运行一个策略，报告四项结果。

**成功率及其 95 % Wilson 区间。**50 个回合测出的成功率是有不确定性的：测到 45/50 = 90 %，真实值可能在 79 % 到 96 % 之间。Wilson 区间

$$
\frac{\hat p + \frac{z^2}{2n} \pm z\sqrt{\frac{\hat p(1-\hat p)}{n} + \frac{z^2}{4n^2}}}{1 + \frac{z^2}{n}}, \qquad z = 1.96,
$$

在接近 0 和 100 % 时也表现正常；更简单的 $$\hat p \pm z\sqrt{\hat p(1-\hat p)/n}$$ 在那里会给出不可能的上下限。两个策略的区间大面积重叠时，不能说明它们有差别。

**失败类型。**碰撞说明策略去了危险的地方；超时说明它迷路了或者停住了。

**到达时间**，和专家从同一起点出发的时间并列显示。

**偏离路径距离。**对策略经过的每个状态，计算它到专家从同一起点出发的轨迹上最近一点的距离（取各关节误差的最大值，单位度）。这个量直接衡量误差累积：沿着示范路径走的策略保持在 0° 附近；漂进数据没覆盖的状态的策略，这个距离会在回合中越来越大。这里不看时间快慢：沿同一路径走得慢一些，不算偏离。

```bash
uv run python scripts/evaluate.py expert
```

专家必须是 50/50、偏离距离 0°；否则就是评估工具本身有问题。每次运行会写出 `out/eval/<policy>/report.json`，里面有每个回合的结果、偏离距离随时间的曲线和汇总；还会写出 `out/eval/<policy>/episodes.mp4`，包含四个回合，版式和上面的视频一样，失败的回合排在前面。加 `--viewer` 则改为在 MuJoCo 窗口里播放。

## 8. 行为克隆基线
{: #bc}

最简单的学习策略：一个多层感知机（两层 256 个单元的隐藏层，ReLU）把观测映射到关节目标的变化量 $$\Delta_t = a_t - q_t$$，动作为 $$q_t + \Delta_t$$。预测变化量而不是绝对目标，能让输出小、并以零为中心。输入和输出都用训练集的均值和标准差归一化；这些统计量和网络一起保存，所以策略的输入输出都直接是弧度。损失是均方误差

$$
\mathcal{L}(\theta) = \frac{1}{N}\sum_{i=1}^{N} \bigl\lVert f_\theta(o_i) - \Delta_i \bigr\rVert^2
$$

（在归一化后的数值上计算），用 AdamW 训练（学习率 10⁻³，余弦衰减，300 轮，批大小 256）。均方误差等价于方差固定的高斯分布下的最大似然：网络学到的是每个状态下动作的平均值。这对任务 A 是对的，因为专家在每个状态只有一个动作。当示范之间有分歧时（从障碍物左边还是右边绕），平均值就错了，这正是混合输出、ACT 和 Diffusion Policy 要解决的问题（[示范有分歧时](../behavior-cloning_CN/#multimodal)）。

三个变体，各回答一个问题：

| 策略 | 数据 | 输入 | 问题 |
| --- | --- | --- | --- |
| `bc_state` | 干净 | 关节角 | 整条流水线能不能跑通？ |
| `bc_state_vel` | 干净 | 关节角和速度 | 输入更多会更好，还是网络会照抄当前的运动（[照抄](../behavior-cloning_CN/#pitfalls)）？ |
| `bc_dart_state` | DART | 关节角 | 数据里有纠正动作，能不能减少偏离距离和失败？ |
{: .notation}

```bash
uv run python scripts/train_bc.py --dataset remibot_task_a
uv run python scripts/evaluate.py out/policies/bc_state
uv run python scripts/train_bc.py --dataset remibot_task_a --velocity
uv run python scripts/evaluate.py out/policies/bc_state_vel
uv run python scripts/train_bc.py --dataset remibot_task_a_dart
uv run python scripts/evaluate.py out/policies/bc_dart_state
```

训练过程中会打印十次训练损失和验证损失，以及验证回合上预测动作的最大误差。每个策略存到 `out/policies/<name>/`（`model.pt`、`config.json`、`history.csv`）。在 RTX 4060 上训练用时远少于一分钟。

### 结果
{: #bc-results}

Legion，12 月 10 日：每个数据集 180 个训练回合，50 个评估起点，每个策略在 GPU 上训练约 15 s。

| 策略 | 训练结束时的验证损失 | 成功 | 95 % 区间 | 失败 | 到达时间（相对专家） | 偏离路径距离（各回合最大值的中位数） |
| --- | --- | --- | --- | --- | --- | --- |
| 专家 | – | 50/50 | 93–100 % | – | 1.00× | 0.00° |
| `bc_state` | 0.74 | 30/50 | 46–72 % | 10 次碰桌面，10 次超时 | 1.30× | 7.0° |
| `bc_state_vel` | 0.056 | 0/50 | 0–7 % | 50 次超时 | – | 12.3° |
| `bc_dart_state` | 1.90 | 37/50 | 60–84 % | 8 次碰桌面，5 次超时 | 0.76× | 9.7° |
{: .notation}

**验证损失不等于成功。**验证损失衡量的是：在取自示范的状态上，网络能多准地预测专家的动作。运行时，策略的状态由它自己的动作决定。表里能看出两者差得多远：验证损失最低的那个策略，恰恰是唯一一次都没成功的。

**加速度：照抄问题。**输入里有关节速度时，网络几乎可以完美地从当前速度预测下一步（$$\Delta_t \approx \dot q_t\,\Delta t$$），却从来没学会机械臂为什么要动。每个回合都从静止开始，预测的变化量接近零，机械臂几乎不动，50 个回合全部超时。这正是行为克隆一章里的[照抄](../behavior-cloning_CN/#pitfalls)问题，在这里干净地复现了出来。

**只用关节角：流程是通的，但缺了点东西。**30/50 离专家还差很远。训练过程中，验证损失在开始不久就最低，大约从第 30 轮起上升，而训练损失还在继续下降。最初的猜测是覆盖太稀：验证回合里的一个状态，离最近的训练状态通常有 8°（中位数；90 % 分位数是 24°）。下面的扫描检验了这个猜测，结果把它排除了：示范更多并没有帮助。真正有用的是少训练几轮，更重要的是把专家用到的信息交给策略。最小加加速度专家的方向总是正对目标，是关节角的函数；但它的速度不是：速度取决于这一回合从哪里出发（最小加加速度曲线所处的阶段）。在离目标同样远的地方，专家每帧可能走 0.3°，也可能走 2.5°。只看关节角，速度是不确定的，用均方误差训练的网络就给出一个平均速度，而这个速度对哪个回合都不太合适。

**DART：更好，但还不显著。**37 对 30 次成功，超时减半；但两个区间（60–84 % 和 46–72 %）有重叠：50 个起点下这只是个迹象，还不算结论。DART 策略比专家还快（0.76×），因为它的动作是干净指令，而干净指令领先带噪机械臂的幅度比干净数据里更大，所以它学到了更大的步长。它的验证损失是三个里最高的，因为带噪的状态让映射更难拟合；这又是一个不该按验证损失挑选策略的理由。

最大的偏离距离（约 180°）来自失败的回合：某个关节跑到了离所有专家状态都很远的地方。`out/eval/<policy>/episodes.mp4` 里的视频把失败回合排在最前面。

### 扫描：示范数量、训练轮数和专家
{: #bc-sweep}

`sweep_bc.py` 在一组网格上训练并评估只看关节角的 MLP：示范数量 25、50、100、200、400；训练 40 轮或 300 轮；每个组合三个训练种子；两种专家。除了最小加加速度专家，还有一个**反馈专家**（`--expert feedback`）：路径是同一条关节空间直线，但每一步只根据当前误差 $$e = q^\ast - q$$ 计算：

$$
\Delta = e \cdot \min\Bigl(k\,\Delta t,\; \min_j \frac{v_j \Delta t}{\lvert e_j \rvert}\Bigr), \qquad k = 3\ \mathrm{s}^{-1},
$$

离目标远时按关节限速运动，接近目标时按误差成比例减速。它的动作只是关节角的函数：它用到的一切，策略都看得到。它自己从 50 个评估起点全部成功（`evaluate.py expert_feedback`），比最小加加速度专家慢 1.2 倍，因为它减速开始得更早。每个数据集有 999 条示范（种子 0–999，缺 378，见[任务 A](#task-a)），其中 899 条用于训练，所以网格最大到 400。

<figure class="tfig ss26-single">
<a href="{{ '/assets/sim-bc-scaling-2026-12-10.png' | relative_url }}"><img src="{{ '/assets/sim-bc-scaling-2026-12-10.png' | relative_url }}" width="1200" height="660" style="height:auto" alt="成功率随训练示范数量的变化。反馈专家：从 25 到 400 条，40 轮和 300 轮都是 100 %。最小加加速度专家：40 轮约 75–87 %，300 轮约 56–65 %，与示范数量基本无关。"></a>
<figcaption><b>成功率随示范数量的变化</b>（Legion，12 月 10 日）。每个点是三个训练种子的平均值；竖线是在该成功率下、单次 50 个回合的 95 % Wilson 区间。实线：40 轮；虚线：300 轮。</figcaption>
</figure>

| 专家 | 轮数 | 25 | 50 | 100 | 200 | 400 | 失败（全部运行合计） |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 最小加加速度 | 40 | 41.3 | 43.3 | 37.7 | 40.3 | 38.7 | 95 次碰桌面，51 次超时 |
| 最小加加速度 | 300 | 28.0 | 32.3 | 28.7 | 28.3 | 31.7 | 243 次碰桌面，60 次超时 |
| 反馈 | 40 | 50 | 50 | 50 | 50 | 50 | 无 |
| 反馈 | 300 | 50 | 50 | 50 | 50 | 50 | 无 |
{: .notation}

表中是三个训练种子在 50 次中的平均成功次数；不同种子之间最多差三次。

**扫描说明了什么。**

1. **决定结果的是专家，不是数据量。**用反馈专家时，30 个策略全部从 50 个起点成功，25 条示范就够了，训练轮数也无所谓。用最小加加速度专家时，示范多 16 倍（25 → 400）也没有变化。策略只能模仿它观测得到的东西：示范者依据的信息如果策略看不到（这里是运动所处的阶段），再多同类示范也没用。
2. **训练越久，最小加加速度策略越差**，每个示范数量、每个种子都是如此：40 轮后约 80 %，300 轮后约 60 %，多出来的失败几乎都是碰桌面。验证损失最低出现在第 5–15 轮。目标本身不确定时，拟合得越久，网络就越是死记训练路径上恰好出现的速度，在路径之间外推得很差。反馈专家没有这种不确定，300 轮也没有坏处。
3. **成功不等于模仿。**反馈策略从每个起点都能到达目标，但用时约为最小加加速度专家的 1.9 倍（它自己的专家是 1.2 倍），离专家路径偏 3–5°。接近目标时步长很小，均方误差稍有偏差，最后一段就会变慢。

**这对实机意味着什么。**拖着机械臂示教的人，是最小加加速度专家，而不是反馈专家：他在某个姿态走多快，取决于从哪里出发、还要走多远、什么时候决定减速，这些关节角都看不出来。用示教录制训练的策略会遇到同样的不确定。解决办法正是这条路线接下来要做的：一次预测未来一段动作而不是一步（ACT）；以一小段历史为条件（但要注意行为克隆一章第 5 节的照抄风险）；或者建模整个动作分布而不只是均值（Diffusion Policy）。在那之前：少训练几轮，用实际运行（rollout）而不是验证损失来挑选策略。

## 9. 接下来
{: #next}

| 步骤 | 内容 |
| --- | --- |
| 结果写进原理章 | 基线和扫描作为行为克隆一章的仿真小节 |
| 混合输出 | 同样的 MLP 换成高斯混合输出头，作为通向多峰策略的过渡 |
| 任务 B | 到达或推动随机摆放的物体，通过仿真的 D435i 相机观测。[双相机视角](../dual-camera-perception_CN/#integration)已在 `feat/camera` 的 ROS 2/MuJoCo 场景验证。任务 B 仍需接入该观测 |
| ACT 和 Diffusion Policy | 用 LeRobot 在 Legion 的 GPU 上训练，在同一组评估起点上与基线比较 |
| 实机录制 | 12 月 3–4 日的示教录制（五轴）走同一个转换器，等机械臂恢复运行后进行 |
{: .notation}

## 10. 常见问题
{: #troubleshooting}

| 现象 | 原因和解决办法 |
| --- | --- |
| 导入报错里出现 `/opt/ros/humble` | `.bashrc` 设置了 ROS 的 `PYTHONPATH`；先在终端里运行 `unset PYTHONPATH` |
| `No module named pytest` | 测试用的是 `unittest`：`uv run python -m unittest discover -s tests` |
| `No module named lerobot` 或 `torch` | 没装 learn：`uv sync --extra learn` |
| 没有屏幕（SSH）时视频或渲染失败 | 用离屏上下文：`MUJOCO_GL=egl`（没有显示器时 `evaluate.py` 会自动设置） |
| 查看器视角太近或字太大 | 初始视角在 `scene.xml` 里设置；查看器里用 Tab/Shift+Tab 隐藏面板，Option › Font 调字号 |
| `.../datasets/<name> exists` | 转换器不会覆盖已有数据集；加 `--overwrite` |
| `training seeds overlap the evaluation seeds` | `record_demos.py --seed` 设在了 10000–10049 之内；换其他种子 |
{: .notation}

## 参考文献

- Laskey, M., Lee, J., Fox, R., Dragan, A., Goldberg, K. (2017). DART: Noise injection for robust imitation learning. *CoRL*.
- Ross, S., Bagnell, J. A. (2010). Efficient reductions for imitation learning. *AISTATS*.
- Wen, C., Lin, J., Darrell, T., Jayaraman, D., Gao, Y. (2020). Fighting copycat agents in behavioral cloning from observation histories. *NeurIPS*.
- Wilson, E. B. (1927). Probable inference, the law of succession, and statistical inference. *Journal of the American Statistical Association* 22(158).
- Cadene, R. et al. (2024). LeRobot: State-of-the-art machine learning for real-world robotics in PyTorch. GitHub, huggingface/lerobot.
