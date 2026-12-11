---
layout: handbook
lang: zh-CN
translation_key: assembly-demo
title: 协作装配演示
section: Project
subgroup: current
nav_order: 21
permalink: /guides/assembly-demo_CN/
summary: 本学期的演示：输入一个没见过的产品的 STEP 文件，系统推出装配约束和分步计划，机械臂提前备料，相机跟踪装配并检查错误；包括架构、算法原理、实践路径、相关工作和团队分工。
---

## 0. 状态
{: #status}

| 项目 | 状态（2026-12-11） |
| --- | --- |
| 方向 | 12 月 1 日经过讨论确定：结合大语言模型的任务规划，用于保持距离的协作装配。12 月 7 日会议上进一步明确：以 CAD 文件（STEP）为输入，从中得到零件和装配逻辑，引导人装配一个没见过的产品，始终提前备好后一两步的零件，并监测装配错误 |
| 本页版本 | 第二版。12 月 2 日版中每个成品手写一张任务图；本版改为从 CAD 几何自动推出先后约束和分步计划（§3） |
| 装配件与截止时间 | 截止时间未定。算法用夹爪的 STEP 开发和测试；实物演示用一套专门设计的 3D 打印件（§7） |
| 设计 | 草案，待与 Björn 讨论 |
| 代码 | 上游流程（§2 离线层）放在独立仓库 [cad2mise](https://github.com/peiyuwang1018/cad2mise)。12 月 8 日 0.1 版：STEP 读取、紧固件与外购单元、阻挡和工具可达规则，三个答案已知的测试通过。12 月 9 日：浏览器分步播放器。12 月 11 日：在夹爪上测试，计划在几何上不冲突，但不是人的装法（零件悬空、导轨沿轴向插入、螺钉归错步骤）；确定了夹爪的标准装配顺序；完成 0.2 设计（首选装入方向、紧固件归属、稳定性与活动件、多层关系图加检查器；是否引入 LLM 规划器还在讨论）。在线部分未开始 |
| 规划器手册 | 规划器的方法、夹爪测试、0.2 设计、参考资料和工作日志：[cad2mise 手册](https://peiyuwang1018.github.io/cad2mise/)。本页只记录演示层面的决定 |

本页汇总演示的各项决定。每得出一个结论就带日期写进来，当天的讨论过程记入[项目看板](../project-board_CN/)的工作日志。

## 1. 目标与范围
{: #goal}

一个人在桌前装配一个他没见过的产品。系统事先只拿到这个产品的 STEP 文件，没有为它采集过数据，也没有训练或标注。系统需要：

1. 读入 STEP，得到零件清单、零件之间的先后约束和分步计划；
2. 在屏幕上显示每一步：动画、所需工具，以及这一步为什么必须在这里做的讲解；
3. 让机械臂按先后约束，提前把后一两步的零件放到待装区；
4. 用相机跟踪装配进度，在零件被拿起和装上时检查错误，并给出纠正办法；
5. 人手不在附近时，把放错位置的零件送回料盘。

协作方式沿用第一版的原则：**保持距离**。机械臂不把零件直接递到人手里，也不碰装配体。

“没见过的产品”在这里的含义是：换一个产品，只需要换一个 STEP 文件。

本学期不做：机器人自己装配、手对手交接、没有 CAD 的产品、判断螺钉是否拧紧。

## 2. 系统架构
{: #architecture}

<figure class="tfig">
<img src="{{ '/assets/tutorials/assembly-pipeline_CN.svg' | relative_url }}" alt="两层架构。上层离线，每个新产品运行一次：CAD 解析、零件知识库、装配分析、装配计划。下层在线持续运行：感知、世界状态、任务调度、执行与交互。零件知识库向感知提供模板和抓取集合，装配计划向任务调度提供计划和约束。">
<figcaption><b>图 1.</b> 系统的两层结构。离线层把一个 STEP 文件变成 <code>assembly_plan.json</code>；在线层不断把世界状态和计划比较，备件、提示和报错都是这个比较的结果。蓝色框是本项目自己的研究内容，其余模块尽量使用现成的开源实现。</figcaption>
</figure>

| 模块 | 输入 | 输出 |
| --- | --- | --- |
| CAD 解析 | STEP 文件 | `parts.json`：每个零件的网格、装好时的位姿、类型（自制件、外购件、紧固件）、规格 |
| 零件知识库 | `parts.json` | 用于分割的渲染模板、每个零件的抓取集合、对称性、易混件列表 |
| 装配分析 | `parts.json` | 先后约束（偏序）、分步方案、每一步所需工具、检查点（§3–§5） |
| 装配计划 | 装配分析结果 | `assembly_plan.json`：步骤、目标位姿、讲解文字、动画、料盘布局 |
| 感知 | D435i 彩色图和深度图 | 零件的类型和 6D 位姿、手部关键点 |
| 世界状态 | 感知结果 | `world_state`：每个零件位于料盘槽位、待装区、人手中还是已装上 |
| 任务调度 | 计划、`world_state` | 备件指令、提示、错误报告、检查点请求 |
| 执行与交互 | 调度指令 | 取放动作 `stage(part, slot)`、装配者屏幕、语音 |

大语言模型在这个系统里只做两件事：理解人的语言请求，以及把约束记录改写成通顺的讲解。它不决定装配顺序，也不直接控制机械臂。顺序来自几何和物理检查，每一句讲解都能追溯到一条检查记录（§3.2）。

## 3. 从 CAD 到装配顺序
{: #sequence}

### 3.1 STEP 文件里有什么
{: #step-content}

STEP 文件通常给出三样东西：装配树（哪些零件属于哪个子装配体）、每个零件的精确几何（B-rep，由面、边和曲面方程组成），以及每个零件在装好状态下的位姿。

它通常**不**包含配合约束（mate）。在 Fusion 或 SolidWorks 里，设计师用配合约束把零件对齐，但导出 STEP 时这些约束一般丢失，只剩结果位姿。STEP AP242 允许携带尺寸公差等制造信息（PMI），实际导出时很少带。因此装配逻辑必须从“零件在哪里、长什么样”推出来，不能指望文件里写好了顺序。

### 3.2 阻挡关系与先后约束
{: #blocking}

经典的出发点是**拆装法**：从装好的状态出发，一次拆下一个零件，拆卸序列倒过来就是一条可行的装配序列。问题于是变成：在当前状态下，哪个零件能被拆出来？

设零件集合为 $$P=\{p_1,\dots,p_n\}$$，装好时的位姿已知。取一组候选拆出方向 $$D$$：坐标轴方向 $$\pm x,\pm y,\pm z$$，再加上 B-rep 中所有圆柱面的轴线方向。大多数插入动作沿孔、轴、销的轴线进行，这是直接用 STEP 而不只用网格的一个好处。

定义方向阻挡关系：

$$
B_d(i,j)=\begin{cases}1, & p_i \text{ 沿 } d \text{ 平移某个 } t\in(0,L] \text{ 时与 } p_j \text{ 干涉}\\ 0, & \text{否则}\end{cases}
$$

其中 $$L$$ 取到 $$p_i$$ 的包围盒完全离开其余零件为止。若当前还剩零件集合 $$S$$，则 $$p_i$$ 可以拆出，当且仅当存在一个方向，没有任何剩余零件在这个方向上挡住它：

$$
\exists\, d\in D:\quad \forall\, j\in S\setminus\{i\}:\ B_d(i,j)=0 .
$$

反复找出可拆的零件并移除，直到只剩基件，就得到一条拆卸序列。

先后约束有一个简单的充分条件：如果零件 $$p_j$$ **单独**就挡住了 $$p_i$$ 的所有拆出方向，

$$
\forall\, d\in D:\ B_d(i,j)=1 ,
$$

那么拆卸时 $$p_j$$ 必须先于 $$p_i$$ 拆下，装配时 $$p_i$$ 必须先于 $$p_j$$ 装上，记作 $$i\prec j$$。

<figure class="tfig">
<img src="{{ '/assets/tutorials/assembly-blocking_CN.svg' | relative_url }}" alt="左：箱体、轴承、端盖、四颗螺钉和侧面铭牌的剖面图。轴承向上被端盖挡住，向侧面被箱体挡住；螺钉上方画出扳手扫掠圆柱。右：推出的先后约束图，箱体到轴承到端盖到螺钉为一条链，箱体到铭牌到一颗螺钉为另一条链。">
<figcaption><b>图 2.</b> 一个最小例子。轴承的每个拆出方向都被箱体或端盖挡住，于是端盖必须先拆、轴承必须先装；螺钉穿过端盖，所以螺钉在端盖之后。铭牌支路和轴承支路之间没有约束：人先装铭牌也完全正确，系统不应报错。</figcaption>
</figure>

图 2 说明了一个对演示很重要的事实：**可行的装配序列构成一个偏序，而不是一条固定顺序。** 所有可行计划可以用 Homem de Mello 和 Sanderson 的 AND/OR 图紧凑地表示；用方向阻挡关系描述装配体内部结构的思路，来自 Wilson 和 Latombe 的非方向阻挡图。

据此，调度层的两条规则是：

- **检错：** 零件 $$k$$ 被装上时，若存在 $$i\prec k$$ 而 $$p_i$$ 还没装上，就报告顺序错误。只要不违反 $$\prec$$，人按什么顺序装都算对。
- **备件：** 待装区里放的是所有前置零件都已装好的零件，也就是偏序的“前沿”，而不是某条固定序列里的下两个。

上面的充分条件只处理“一个零件挡住全部方向”的情况。更一般地，$$p_i$$ 的各个方向可能分别被不同零件挡住，这时约束是“先拆 A 或先拆 B”这样的析取形式，需要完整的拆装法搜索或 AND/OR 图才能表示。演示阶段先用两两约束，再用完整搜索验证计划可行。

每一条约束都保留它的来源：哪两个零件、哪个方向、哪一次检查。屏幕上的讲解由这些记录生成，例如“端盖必须在轴承之后装：端盖装上后，轴承沿轴向被端盖挡住，沿径向被箱体挡住”。大语言模型只负责把记录改写成通顺的句子。

### 3.3 几何发现不了的约束
{: #beyond-geometry}

方向阻挡只回答“几何上能不能装进去”，还有几类约束它看不到：

| 约束 | 例子 | 处理方式 |
| --- | --- | --- |
| 重力稳定性 | 零件放上去，没人扶会掉 | 物理仿真检查每个中间状态，ASAP 就是这样做的 |
| 工具可达 | 螺钉之间互不阻挡，但扳手伸不进去 | 扫掠工具圆柱做干涉检查（§4） |
| 工艺语义 | 先对正再拧紧，先涂胶再装 | 人工标注，或由语言模型提出建议、人确认 |
| 人的习惯 | 先装大件还是小件 | 只影响偏序内的排序，不改变硬约束 |

前两类可以计算，属于硬约束。后两类只调整排序，永远不允许推翻几何和物理检查的结论。

顺序规划不从头自己写。[Assemble Them All](https://arxiv.org/abs/2211.03977) 用物理仿真做拆装法规划，能处理平移和旋转装配（螺钉、榫卯），在几分钟内解出 80 个零件的装配体，并公开了一个由数千个真实 CAD 装配体组成的基准；[ASAP](https://arxiv.org/abs/2309.16909) 在此基础上加入重力稳定性和学习引导的搜索。本项目自己写一个简化的阻挡分析，作为理解问题的基线和单元测试；复杂装配体交给这两者的开源实现。

### 3.4 真实 CAD：以 Remibot 夹爪为例
{: #real-cad}

用 [OCP](https://github.com/CadQuery/OCP)（OpenCascade 的 Python 绑定）读取 `kitchen_arm_ws/sim/cad/remibot_simplified_with_gripper.step`，夹爪子装配体 `Gripper_New` 的内容如下：

| 类别 | 实例数 | 内容 |
| --- | --- | --- |
| 功能件 | 31 | 2 根 MGN7 导轨、4 个滑块、舵机（文件中本身是子装配体）、舵机座、曲柄、2 个滑块连接件、2 根中间连杆、两侧各三层手指、4 个 MSB04-10 台阶螺钉（作转轴）、4 个 5909K1、4 个垫块 |
| 内六角螺钉 ISO 4762 | 51 | M2×6、M2×12、M2.5×20、M3×10、M3×12、M3×16、M3×20、M4×10，共 8 种规格 |
| 螺母 ISO 4032 / ISO 7040 | 18 | M3 普通螺母 10 个，M3 尼龙锁紧螺母 8 个 |

这份文件暴露了真实 CAD 和教科书例子的差别，处理规则如下：

1. **紧固件归组。** 七成实例是紧固件，每颗螺钉算一步，计划会有一百步。紧固件按名称里的 ISO 标准号识别，并和它固定的零件合并成一步，例如“用 4 颗 M2×6 把滑块连接件固定到滑块上”。螺钉和螺母的配对用同轴接触判断。
2. **外购件合并。** 轴承在模型里可能带滚珠，胀套由两个锥套加几颗螺钉组成，现实中它们都按一件处理。识别外购件依次用四条规则：
    - 装配树：子装配体节点（如舵机）先当作整体；
    - 名称：带标准号或供应商料号（ISO、DIN、MGN、MSB、5909K1 等）的视为外购件；
    - 几何互锁：一组零件沿任何候选方向都无法分开（滚珠被内外圈夹住），在阻挡关系里表现为互相锁死的一组，基本可断定是一个整体件；
    - 人工开关：界面上允许把任意一组零件标记为“一体”。
3. **装配树不可全信。** 夹爪文件里 MGN7 导轨和滑块是两个独立零件，现实中却成套购买，滑块拆下会掉滚珠。设计师分层时考虑的是设计和制造，不一定是装配。
4. **整体件可以带装后动作。** 胀套搬运时是一件，装到位后还要对角拧紧自带的螺钉。零件除了合并，还可以附带一个装后动作。

[夹爪页](../gripper_CN/)的交互模型按手工选定的顺序拆解夹爪：先螺钉，再转接件、手指、曲柄和连杆、滑块连接件，最后滑块沿导轨滑出。这条顺序可以作为算法输出的对照答案。

## 4. 工具与零件语义
{: #tools}

| 工具 | 处理深度 | 说明 |
| --- | --- | --- |
| 内六角扳手、螺丝刀 | 进入规划，作为硬约束 | 规格从紧固件名称推出；可达性用扫掠检查 |
| 工装、治具 | 只标记需要的步骤 | 自动设计治具本身是另一个研究方向 |
| 手动压力机、橡皮锤 | 步骤上的提示信息 | 难点在识别过盈配合 |
| 拉马、顶丝 | 纠错流程中的提示信息 | 不规划其物理过程 |

**工具规格。** ISO 4762 内六角螺钉的扳手规格由螺纹规格决定，可以直接写进每一步：

| 螺纹 | M2 | M2.5 | M3 | M4 |
| --- | --- | --- | --- | --- |
| 内六角扳手 | 1.5 mm | 2 mm | 2.5 mm | 3 mm |

所需扳手也放进料盘，和零件一起备好。

**工具可达约束。** 设螺钉 $$s$$ 的头部中心为 $$h_s$$，轴线方向（指向螺钉头外侧）为 $$a_s$$。扳手需要占用的空间近似为一个圆柱：

$$
C_s=\{\,h_s+u\,a_s+r \;:\; u\in[0,\ell],\ \ r\perp a_s,\ \|r\|\le\rho\,\},
$$

$$\ell$$ 和 $$\rho$$ 取扳手的长度和半径。若某个零件 $$p_j$$ 与 $$C_s$$ 干涉，扳手就伸不进去，所以 $$s$$ 必须在 $$p_j$$ 之前拧，即 $$s\prec j$$。图 2 中螺钉上方的虚线框就是这个圆柱。两个零件之间互不阻挡，不代表工具能够到，这类约束只能这样单独检查。

**工装治具。** 规划器检查每一步结束时，半成品能否在重力下自己稳住、人用两只手是否够用。不够的步骤标记为“需要辅助夹持”。以后可以让机械臂充当这只辅助的手，但这和“机械臂只做取放”的决定冲突，放到后期考虑。

**压装。** 轴承孔和轴的名义尺寸相同，STEP 里看不出是过盈还是间隙配合。采用启发式判断：标准轴承套在名义尺寸相同的轴上或孔里，就当作可能需要压装，再请人确认一次。

**纠错拆卸。** 发现某个零件装错时，需要先拆下的零件就是先后约束图中排在它后面、且已经装上的零件。如果要拆的是压装件，提示使用拉马；胀套这类带顶丝孔的件，在说明里写清顶出方法。

## 5. 装配监测与检错
{: #monitoring}

闭环是这个演示和“只做备料”的根本区别。只备料不监测，人装错了系统不知道，人换了顺序系统也跟不上。

### 5.1 错误类型
{: #error-types}

| 错误类型 | 例子 | 检测方法 | 难度 |
| --- | --- | --- | --- |
| 拿错零件 | M3×10 和 M3×12 拿混，左右件拿反 | 人手伸进料盘第几格，就是拿了哪个零件 | 低 |
| 顺序错误 | 端盖先于轴承装上 | 已装集合与 $$\prec$$ 比较（§3.2） | 低 |
| 位姿错误 | 装反、转了 90°、装错孔位 | 观测位姿与目标位姿比较（§5.3） | 中 |
| 没装到位 | 压装件差 2 mm 没到底 | 沿插入方向的位置偏差 | 中 |
| 漏装小件 | 少一颗螺钉、漏放垫片 | 遮挡前的检查点（§5.4） | 高 |
| 没拧紧 | 螺钉放上了但没拧 | 视觉无法判断，请人确认 | 不做 |

### 5.2 先预防，再检测
{: #prevent}

固定槽位的料盘让“拿错件”和“顺序错误”在**拿起零件的那一刻**就能发现，不必等装上去。人手进入某一格时，系统立即检查这个零件的前置零件是否都已装好；没有的话马上提示，人还没动手装，纠正几乎没有代价。

### 5.3 位姿检查
{: #pose-check}

设零件 $$p_i$$ 的目标位姿（相对基件）为 $$T_i^{\mathrm{tgt}}$$，观测位姿为 $$T_i^{\mathrm{obs}}$$，零件的对称变换集合为 $$G_i$$。位姿误差取对所有对称变换的最小值：

$$
e_i=\min_{g\in G_i}\ \Big\|\log\!\big((T_i^{\mathrm{tgt}}\,g)^{-1}\,T_i^{\mathrm{obs}}\big)\Big\| .
$$

平移和转动分量分别设阈值。取最小值是为了避免把对称零件转 180° 误报为装反；$$G_i$$ 在离线阶段从网格计算。“没装到位”是平移误差中沿插入方向 $$a_i$$ 的分量超出公差。

### 5.4 可见性检查点
{: #checkpoints}

漏装的小螺钉很难实时看出来，但可以算出它什么时候会**再也看不见**。离线时从相机视角渲染每一步完成后的 CAD，得到元素 $$e$$ 在第 $$k$$ 步之后的可见比例 $$v_e(k)$$。它最后一次可见的步骤是

$$
k_e^{*}=\max\{\,k : v_e(k)\ge v_{\min}\,\},
$$

于是在第 $$k_e^{*}+1$$ 步开始前插入一个检查点，例如：

> 装端盖前请确认：4 颗 M2 螺钉都已拧上。

检查点由相机局部检查和人的确认共同完成。它的位置完全由 CAD 决定，比整个过程都盯着小螺钉可靠。

### 5.5 按纠错代价决定提示强度
{: #severity}

一个错误要拆多少零件才能改正，可以从先后约束图算出。记 $$\prec^{+}$$ 为 $$\prec$$ 的传递闭包，$$S_{\mathrm{built}}$$ 为已装零件集合，则零件 $$e$$ 装错时的纠错代价为

$$
c(e)=\big|\{\,j\in S_{\mathrm{built}} : e\prec^{+} j\,\}\big| .
$$

$$c(e)=0$$ 时温和提示；如果下一步就会盖住它（$$c$$ 即将增大），立即打断。错误的代价随时间增长，提示应该在代价变大之前发出。

### 5.6 从 CAD 预测易错点
{: #error-prone}

有三类易错点可以在离线阶段从几何算出来，在相应步骤提前提醒：

- **易混件：** 同一系列只差长度的螺钉，或彼此为镜像的左右件；
- **近似对称件：** 零件和自身旋转后的副本几乎重合，但并不真正对称（例如一个孔有偏置）；
- **会被遮住的元素：** 即 §5.4 中的检查对象。

演示件（§7）会有意包含每一类，用来验证检测效果。

### 5.7 状态更新时机
{: #update-timing}

人手在装配区时遮挡严重，位姿估计不可靠。世界状态只在人手撤出装配区之后更新和比较，这能大幅减少误报。相机建议两台：一台俯视料盘和手，判断拿了哪个零件；一台斜视装配体，用于位姿估计。

## 6. 桌面整理
{: #tidy}

收拾桌面作为配套功能，不作为主要贡献。第一阶段只处理**已知零件**：零件出现在料盘和待装区之外时，先交给调度层判断。这本身可能是一个错误信号，例如人拿错了零件又放下；确认无关后，在人手不在附近时把它送回槽位。这一阶段复用零件知识库中的抓取集合，不需要新的分割或抓取生成。

规则：

- 机械臂的目标和路径都不能进入人的工作区（过去几秒手部关键点的范围外扩一个安全距离）；
- 人手进入时暂停；
- 备件的优先级始终高于整理。

未知杂物（包装、无关物品）放到第二阶段。那时需要开放词表分割和通用抓取，正好是固定料盘设计想避开的两项。相关工作：[TidyBot](https://arxiv.org/abs/2305.05658) 用大语言模型从少量示例归纳收纳偏好；[ManiCast](https://arxiv.org/abs/2310.13258) 预测人手何时到达共享区域并提前退让；Tung 等人的工作（[HRI 2024](https://arxiv.org/abs/2401.12965)）让机器人主动布置共享工作空间，以降低人的动作的随机性、提高意图预测的准确率。最后一项给整理提供了一个有研究价值的目标：整理不只是为了整洁，也为了让人的下一步更可预测、让监测更可靠。

整理靠近人手时需要速度与间距监控或力和功率限制。Remibot 目前是否具备碰撞检测，需要在 M3 之前确认。

## 7. 场景与装配件
{: #scene}

| 区域 | 内容 |
| --- | --- |
| 料盘 | 机器人一侧的通用网格料盘或泡棉垫。系统根据 CAD 为每个零件和工具分配一格，屏幕显示布局，人按图摆料 |
| 待装区 | 机器人和人之间两三个标记好的位置，机械臂把零件放在这里 |
| 装配区 | 人在这里装配，只有人会碰 |
| 屏幕 | 面向装配者：当前步骤的动画、所需工具、讲解、警告和检查点 |
| 相机 | 一台 D435i 俯视料盘和手，一台斜视装配体；都与机器人基座标定 |

第一版设想过从 CAD 自动生成料盘并 3D 打印。但打印一个料盘需要几个小时，和“当场换一个新产品”冲突。通用网格料盘加“人按屏幕摆料”可以做到换产品不需要任何新硬件；摆料算作准备环节，摆完后系统用相机核对一遍。

装配对象分两种用途：

| 对象 | 用途 | 原因 |
| --- | --- | --- |
| 夹爪 STEP | 算法开发与离线评估，不做实物演示 | 复杂度接近真实产品（§3.4）。但 M2 螺钉头直径不到 4 mm，D435i 在 0.6 m 外约 0.9 mm 一个像素，只占四五个像素；MGN 滑块不宜反复拆装；夹爪装在机械臂上 |
| 3D 打印演示件 | 实物闭环演示 | 10–15 个零件，每个至少三四厘米，在夹爪 0–80 mm 开口内；用实验室常备的 M3、M4 螺钉；可以无限次拆装，成本只是耗材 |

演示件需要有意包含以下结构，让演示和评估有内容可测：

- 必须先装 A 才能装 B 的阻挡关系；
- 两个可以互换顺序的支路，用来检验系统不误报；
- 一个“法兰尺寸决定能否先装”的结构：如同步轮法兰小于支架孔时，可以先装在电机上再一起穿过支架，否则必须后装；
- 一对镜像件、两种长度相近的螺钉、一个近似对称件；
- 一颗会被后续零件盖住的螺钉。

AprilTag 保留为 M2 阶段感知的备用方案，以便在 CNOS 和 FoundationPose 调通之前先测调度和检错逻辑。

## 8. 交互流程
{: #flow}

| 步骤 | 人 | 系统 |
| --- | --- | --- |
| 准备 | 选择 STEP 文件 | 生成计划、动画、讲解和料盘布局；屏幕显示每格放什么 |
| 摆料 | 按屏幕把零件和工具放进料盘 | 相机核对每格，提示放错或缺少的 |
| 备料 | — | 机械臂把偏序前沿上的零件放到待装区 |
| 装配 | 拿零件装配 | 拿起时检查零件和前置条件；手撤出后比较位姿，进度前进；机械臂补充待装区 |
| 检查点 | 按屏幕确认 | 在零件被遮住前做局部检查并请人确认 |
| 出错 | 拿错、装反或顺序错 | 屏幕显示应有和实际情况、为什么错、需要先拆哪些零件 |
| 提问 | “为什么这个要先装？” | 语言模型根据约束记录回答 |
| 收拾 | — | 人手不在时，把放错位置的零件送回料盘 |

## 9. 语言与视觉模型
{: #model}

模型放在一个统一的适配接口后面，可以随时替换。

| 阶段 | 选择 | 理由 |
| --- | --- | --- |
| 原型 | 通过 API 调用托管模型 | 最快把流程跑通 |
| 演示与实验 | 本地运行 [Qwen3-VL](https://github.com/QwenLM/Qwen3-VL) 8B Instruct | 权重开放（Apache-2.0），量化后单张显卡可以运行，自带 2D 定位能力；没有网络延迟，结果可复现 |

模型的输入是结构化的约束记录和人的问题，输出要先校验：讲解中提到的每个零件和约束，都必须在记录里能找到，否则不显示。选择量化方式之前，先在实验室电脑上用 `nvidia-smi` 查看显存。

## 10. 团队分工
{: #team}

三条工作线，接口已在 §2 固定，可以分别开发和测试。

| 工作线 | 内容 | 负责人 |
| --- | --- | --- |
| A · 机器人与集成 | 机械臂维修和标定、相机与机器人标定、取放技能、夹爪节点、整体集成 | Peiyu |
| B · 感知与监测 | 演示件打印、料盘、CNOS 与 FoundationPose、手部关键点、`world_state`、错误检测、录制测试场景 | 待商定 |
| C · CAD 与规划 | STEP 解析与零件语义、阻挡与工具可达分析、规划后端、装配计划、动画与讲解、装配者屏幕、语言适配层 | 待商定 |

每周：每条线拿出一个录制或现场的结果，对照自己的里程碑。

## 11. 实践路径
{: #practice}

每接入一个开源模块，都按同样的四步走：读论文，弄清它解决什么问题、做了哪些假设、在什么情况下失效；在作者提供的例子上跑通；换成我们的数据；最后才修改。每个模块必须能说清输入、输出和失效条件，并且先有一个**答案已知**的测试，再用到真实数据上。

| 模块 | 开源实现 | 第一个答案已知的测试 | 接入 |
| --- | --- | --- | --- |
| STEP 解析 | [OCP](https://github.com/CadQuery/OCP)（`pip install cadquery-ocp`） | 夹爪 STEP 的实例数与 §3.4 一致 | 输出 `parts.json` |
| 阻挡与工具可达 | [trimesh](https://trimesh.org/) + [python-fcl](https://github.com/BerkeleyAutomation/python-fcl) | 用 CadQuery 参数化生成的电机支架：电机、L 形支架、4 颗螺钉、同步轮；改变法兰直径，先后约束应随之变化 | 输出约束记录 |
| 规划后端 | [Assemble Them All](https://github.com/yunshengtian/Assemble-Them-All)、[ASAP](https://asap.csail.mit.edu) | 先跑作者的例子，再跑夹爪，与夹爪页的拆解顺序对照 | 读入网格和位姿，输出序列 |
| 新零件分割 | [CNOS](https://github.com/nv-nguyen/cnos) | 用演示件 CAD 渲染模板，在录制图像上分割 | 只用 CAD 模板，不训练 |
| 位姿估计 | [FoundationPose](https://github.com/NVlabs/FoundationPose) | 桌上静止零件，与 AprilTag 给出的位姿比较 | 只用 CAD 网格，不训练 |
| 手部关键点 | [MediaPipe Hands](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker) | 录制视频中判断手伸进了第几格 | 输出手进入的槽位 |
| 任务调度 | [py_trees](https://github.com/splintered-reality/py_trees) 或 [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) | 脚本模拟的“人”：按序装、跳步、拿错、装反，检查系统的反应 | 读 `world_state`，发指令 |
| 取放 | 现有 MoveIt 2 与驱动栈 | 每种零件从槽位到待装区再返回 | `stage(part, slot)` |

两点工作习惯：

- AI 生成的代码常常能运行但结果是错的，所以答案已知的测试不能省；
- 每个模块边做边在本页或看板日志里记下结果和失效情况，这些记录以后就是论文的方法部分和附录。

## 12. 里程碑与评价
{: #milestones}

| 里程碑 | 完成标准 | 需要机械臂 |
| --- | --- | --- |
| M0 设计 | 本页讨论通过；演示件设计完成 | 否 |
| M1 离线链路 | 电机支架、夹爪和演示件三个 STEP 都能自动生成计划、动画和带依据的讲解；在 Assemble Them All 基准的一个子集上报告离线指标 | 否 |
| M2 只用相机的监测 | 用录制场景，进度跟踪能跟完整个装配；按脚本注入的每类错误都能被提示 | 否 |
| M3 取放 | 机械臂能把每种零件从槽位放到待装区，再放回槽位 | 是 |
| M4 闭环演示 | 现场给一个没见过的 STEP：生成计划，人按屏幕摆料，机械臂备料，人装配，注入的错误被发现并按提示纠正 | 是 |

**离线指标：** 计划自动生成的成功率、归组后的平均步数、被外购件或闭环机构卡住的比例。

**在线指标：** 每类错误的检出率、从犯错到提示的延迟、误报次数、装配总时间、从一步完成到下一步零件就绪的时间、操作员干预次数，以及**换一个新产品所需的准备时间**。最后一项最能体现“只需要 STEP”的价值。

**评价方式：** 8–12 名没见过演示件的人参与，比较三种条件：只看纸质说明、[D-RMGPT](https://arxiv.org/abs/2408.11761) 式基线（人工给出先后关系、视觉语言模型判断零件装没装）、本系统。另做一组按脚本故意犯错的试验，测各类错误的检出率。录下的数据可以整理成一个小型基准。

## 13. 相关工作与定位
{: #related}

12 月 8 日做了一轮检索（网页检索，尚未系统查 IEEE Xplore、Scopus 和 CIRP 期刊）。结论：系统的每个模块单独看都有人做过，但“从 CAD 自动推出先后约束，再用它驱动备件和检错，并允许人偏离计划”这个闭环，没有找到完整实现。

| 方向 | 代表工作 | 本项目借用什么 | 与本项目的差距 |
| --- | --- | --- | --- |
| 从 CAD 推装配顺序 | AND/OR 图（1990）；非方向阻挡图（1994）；[JoinABLe](https://arxiv.org/abs/2111.12772)（CVPR 2022）；[Assemble Them All](https://arxiv.org/abs/2211.03977)（SIGGRAPH Asia 2022）；[ASAP](https://arxiv.org/abs/2309.16909)（ICRA 2024） | 拆装法、偏序表示、规划器和基准 | 输出给机器人或仿真的单一序列，没有人、没有闭环 |
| 从 CAD 生成装配说明 | [AR 装配说明](https://publica-rest.fraunhofer.de/server/api/core/bitstreams/877ec293-92ec-4b16-97fc-17029d2bd4ff/content)（CIRP CMS 2018）；[CAD 半自动提取作业指导](https://documentserver.uhasselt.be/bitstream/1942/33430/1/1-s2_0-S2212827120314190-main.pdf)（Procedia CIRP 2020）；[ARCaide](https://publica.fraunhofer.de/signposting/describedby/461d1f69-3736-4563-88a1-4638e7de7c9c)；[BrickPal](https://arxiv.org/abs/2307.03162)（2023） | 分步说明的呈现方式；BrickPal 指出预先生成的说明只给出单一确定顺序 | 不监测人实际装成什么样，没有机器人 |
| 人机协作装配 | [D-RMGPT](https://arxiv.org/abs/2408.11761)（2024，期刊版 2026）；[Chen 与 Deng](https://arxiv.org/abs/2601.00978)（2026）；[CoViLLM](https://arxiv.org/abs/2603.11461)（2026）；Unhelkar 等（2018）；Nemlekar 与 Nikolaidis（2023） | 递送下一个零件、允许人偏离、偏离时局部重规划 | 先后关系人工给出或来自语言指令；只判断零件装没装，不检查位姿 |
| 装配状态监测 | [ASDF](https://arxiv.org/abs/2403.16400)（2024）；[ViMAT](https://arxiv.org/abs/2506.15285)（2025）；[阶段核验](https://arxiv.org/abs/2507.17304)（2025） | 位姿与状态融合；以 CAD 和说明为先验的状态转移建模 | 需要针对产品训练，或说明事先给定 |
| 只用 CAD 的感知 | [CNOS](https://arxiv.org/abs/2307.11067)（2023）；[FoundationPose](https://arxiv.org/abs/2312.08344)（CVPR 2024） | 新零件分割和 6D 位姿，都不需要训练 | 只管感知 |

与本项目最接近的是 D-RMGPT：GPT-4V 判断哪些零件已装，GPT-4 决定下一步，机器人递送零件，操作者可以不按推荐顺序装；在玩具飞机装配实验中，新手的装配时间比纯手工流程减少 33%。它的先后关系是作为一张图人工提供给系统的，状态判断只到“装了没有”。Chen 与 Deng 把 RGB-D 观测和设计规格对齐，只在观测偏离预期时局部更新计划，与本项目的偏序调度最相似，但对象是建筑结构装配。

<figure class="tfig">
<a href="{{ '/assets/papers/drmgpt-fig1-architecture.webp' | relative_url }}"><img src="{{ '/assets/papers/drmgpt-fig1-architecture.webp' | relative_url }}" width="1600" height="1093" loading="lazy" alt="D-RMGPT 的结构：左侧是玩具飞机装配和披萨制作两个场景；中间 DetGPT-V（基于 GPT-4V）接收场景图像、指点图像和语音，输出识别出的物体和指令；R-ManGPT（基于 GPT-4）规划下一步动作并输出末端位置、姿态和夹爪开合；披萨场景另用 3D CNN 加 LSTM 从视频识别人的动作。"></a>
<figcaption><b>图 3.</b> D-RMGPT 的结构。DetGPT-V 从场景图像、指点图像和语音中识别物体与指令，R-ManGPT 据此规划下一步并输出离散的末端动作。玩具飞机装配中，系统需要一张列出全部零件及其先后关系的图（原文图 3），这正是本项目要从 STEP 自动推出的部分；状态判断停留在零件是否已装上，不检查位姿。图源：M. Forlini, M. Babcinschi, G. Palmieri, P. Neto, “D-RMGPT: Robot-assisted collaborative tasks driven by large multimodal models”, <i>Biomimetic Intelligence and Robotics</i> 6 (2026) 100334，图 1，<a href="https://doi.org/10.1016/j.birob.2026.100334">doi:10.1016/j.birob.2026.100334</a>。以 <a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a> 发布；此处缩小尺寸并转为 webp，内容未改动。</figcaption>
</figure>

**可以主张的贡献：**

1. 以一个 STEP 文件为唯一输入，同时驱动规划、感知模板、料盘、检错和讲解；换产品不需要采集数据或训练；
2. 先后约束由几何、工具可达和稳定性检查自动推出，以偏序形式交给人和调度层；讲解中的每一句都能追溯到一条检查记录；
3. 位姿级检错，以及两项在本轮检索中没有找到的做法：从 CAD 预测易错点，按可见性安排检查点。这两项还需要针对“装配错误检测”再检索一轮才能确认是新的。

**需要避免的说法：** “首个人机协作装配指导系统”“首个从 CAD 生成装配说明”。这两件事都已有多篇工作。

**关于插图：** 图 1、图 2 为本项目绘制。图 3 来自 D-RMGPT 的期刊版，该文以 CC BY 4.0 开放获取，按其要求在图注中署名并注明改动。其他论文的插图大多没有允许转载的许可，本页只给链接：ASDF、ViMAT 的图 1 是各自的系统结构，Assemble Them All 的图 1 和 ASAP 的图 2、图 4 分别展示了装配顺序、拆卸搜索树和与 Assemble Them All 的稳定性对比。

## 14. 待定问题
{: #open}

- 演示的截止时间。
- 工作线 B 和 C 的负责人。
- 演示件的具体设计，以及打印和摆料方案。
- Assemble Them All 的代码说明里给出了对自定义网格运行的方法（2023 年 3 月加入），需要验证它能否直接读入我们的“网格加位姿”，以及在含大量紧固件的装配体上表现如何；ASAP 同理。
- 屏幕用什么硬件、放在哪里。
- 实验室电脑的显卡能否运行本地视觉语言模型。
- 在人手附近整理时，Remibot 能否做碰撞检测或力限制。

## 15. 决定记录
{: #decisions}

| 日期 | 决定 |
| --- | --- |
| 2026-12-02 | 使用专门设计的装配件，不做任意物体。语言模型只负责理解请求；任务图和步骤检查是确定性的。用一块屏幕向装配者显示指示。模型放在适配层后面：原型用托管模型，演示用本地 Qwen3-VL 8B。分成三条工作线。 |
| 2026-12-07 | 会议上明确演示要求：以 STEP 为输入，引导人装配没见过的产品，提前备好后一两步的零件，并监测装配错误。 |
| 2026-12-08 | 先后约束从几何自动推出，以偏序形式使用，取代手写任务图；顺序规划复用 Assemble Them All / ASAP，自己只写简化的阻挡分析作为基线。机械臂只做取放，不做手对手交接。闭环检错是核心，监测线与离线规划同时开始，不依赖机械臂。外购件合并、紧固件归组、每步标注工具属于必做项；工具可达约束、模块化拆分属于研究点；压装、拉马、顶丝只作提示。夹爪 STEP 用于算法开发，实物演示用 3D 打印件；料盘改为通用网格加“人按屏幕摆料”。桌面整理只作为配套功能，第一阶段只处理已知零件。工作线调整为 A 机器人与集成、B 感知与监测、C CAD 与规划。 |

## 参考文献
{: #references}

- L. S. Homem de Mello, A. C. Sanderson, "AND/OR graph representation of assembly plans", *IEEE Transactions on Robotics and Automation* 6(2), 1990.
- R. H. Wilson, J.-C. Latombe, "Geometric reasoning about mechanical assembly", *Artificial Intelligence* 71(2), 1994.
- K. D. D. Willis 等, "[JoinABLe: Learning bottom-up assembly of parametric CAD joints](https://arxiv.org/abs/2111.12772)", *CVPR*, 2022.
- Y. Tian 等, "[Assemble Them All: Physics-based planning for generalizable assembly by disassembly](https://arxiv.org/abs/2211.03977)", *ACM Transactions on Graphics* 41(6)（SIGGRAPH Asia）, 2022.
- Y. Tian 等, "[ASAP: Automated sequence planning for complex robotic assembly with physical feasibility](https://arxiv.org/abs/2309.16909)", *IEEE ICRA*, 2024.
- "[Generation of AR-enhanced assembly instructions based on assembly features](https://publica-rest.fraunhofer.de/server/api/core/bitstreams/877ec293-92ec-4b16-97fc-17029d2bd4ff/content)", *51st CIRP Conference on Manufacturing Systems*, 2018.
- "[Semi-automatic extraction of digital work instructions from CAD models](https://documentserver.uhasselt.be/bitstream/1942/33430/1/1-s2_0-S2212827120314190-main.pdf)", *Procedia CIRP* 97, 2020.
- Fraunhofer, "[ARCaide: Automated generation of AR-based assembly instructions using CAD data](https://publica.fraunhofer.de/signposting/describedby/461d1f69-3736-4563-88a1-4638e7de7c9c)".
- Y. Shi 等, "[BrickPal: Augmented reality-based assembly instructions for brick models](https://arxiv.org/abs/2307.03162)", 2023.
- M. Forlini, M. Babcinschi, G. Palmieri, P. Neto, "[D-RMGPT: Robot-assisted collaborative tasks driven by large multimodal models](https://doi.org/10.1016/j.birob.2026.100334)", *Biomimetic Intelligence and Robotics* 6, 100334, 2026（开放获取，CC BY 4.0；预印本 [arXiv:2408.11761](https://arxiv.org/abs/2408.11761)）.
- Y. Chen, M. Deng, "[From perception to symbolic task planning: Vision-language guided human-robot collaborative structured assembly](https://arxiv.org/abs/2601.00978)", 2026.
- J. Zhao 等, "[CoViLLM: An adaptive human-robot collaborative assembly framework using large language models for manufacturing](https://arxiv.org/abs/2603.11461)", *ASME MSEC*, 2026.
- V. V. Unhelkar 等, "[Human-aware robotic assistance for collaborative assembly: Integrating human motion prediction with planning in time](https://www.amnh.org/content/download/235510/4118227/file/Human-Aware%20Robotic%20Assistance%20for%20Collaborative%20Assembly-Integrating%20Human%20Motion%20Prediction%20with%20Planning%20in%20Time.pdf)", *IEEE Robotics and Automation Letters*, 2018.
- H. Nemlekar, S. Nikolaidis 等, 从小装配体上的偏好预测大装配体上的装配顺序，2023。[USC 报道](https://viterbischool.usc.edu/news/2023/04/robots-predict-human-intention-for-faster-builds/)
- H. Schieber 等, "[ASDF: Assembly state detection utilizing late fusion by integrating 6D pose estimation](https://arxiv.org/abs/2403.16400)", 2024.
- "[ViMAT: Visual monitoring of industrial assembly tasks](https://arxiv.org/abs/2506.15285)", 2025.
- "[Learning-based stage verification system in manual assembly scenarios](https://arxiv.org/abs/2507.17304)", 2025.
- V. N. Nguyen 等, "[CNOS: A strong baseline for CAD-based novel object segmentation](https://arxiv.org/abs/2307.11067)", *ICCV Workshops*, 2023.
- B. Wen 等, "[FoundationPose: Unified 6D pose estimation and tracking of novel objects](https://arxiv.org/abs/2312.08344)", *CVPR*, 2024.
- J. Wu 等, "[TidyBot: Personalized robot assistance with large language models](https://arxiv.org/abs/2305.05658)", *IROS*, 2023.
- "[ManiCast: Collaborative manipulation with cost-aware human forecasting](https://arxiv.org/abs/2310.13258)", *CoRL*, 2023.
- Y.-S. Tung, M. B. Luebbers, A. Roncone, B. Hayes, "[Workspace optimization techniques to improve prediction of human motion during human-robot collaboration](https://arxiv.org/abs/2401.12965)", *ACM/IEEE HRI*, 2024.
