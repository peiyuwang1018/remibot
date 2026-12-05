---
layout: handbook
lang: zh-CN
translation_key: inverse-kinematics
title: 逆运动学
summary: 从关节角到末端位姿，再反过来。正运动学、雅可比、解析与数值逆解、基于优化和学习的求解器、五轴臂够不到的地方，以及 MoveIt 的 IK 插件在 Remibot 上怎样配置。
featured: true
section: Learning
subgroup: principles
math: true
nav_order: 8
permalink: /guides/inverse-kinematics_CN/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>预备知识</strong>齐次变换、叉乘、一点线性代数（最小二乘、SVD）。这是本系列的第一章。</li>
<li class="cm-learn"><strong>本章内容</strong>IK 为什么可能无解、唯一解或多解，Remibot 的封闭解，数值求解器怎样工作、怎样失败，以及 pick_ik 做了什么。</li>
<li class="cm-code"><strong>相关代码</strong><code>kinematics.yaml</code>、<code>joy_arm_control.py</code>、本章给出的解析求解器</li>
<li class="cm-next"><strong>下一章</strong><a href="../motion-planning_CN/">MoveIt 中的运动规划</a></li>
</ul>

任务总是在工具所在的位置上描述的：锅的上方、螺钉处、往左 5 cm。电机却总是用关节角来指令。逆运动学（IK）就是两者之间的翻译。机器人软件栈里大多数"机械臂到不了"的报错其实都是 IK 的问题：要么根本无解，要么解存在但求解器没找到。

## 1. 正运动学
{: #fk}

正运动学（FK）把关节角映射为机器人上某个坐标系的位姿，这里是 `link5` 的原点和朝向：

$$
\mathbf T_{05}(\mathbf q) = \prod_{i=1}^{5}\mathbf T_{\text{origin},i}\,\begin{pmatrix}\mathbf R(\mathbf a_i, q_i) & \mathbf 0\\ \mathbf 0\T & 1\end{pmatrix} = \begin{pmatrix}\mathbf R(\mathbf q) & \mathbf p(\mathbf q)\\ \mathbf 0\T & 1\end{pmatrix}. \tag{1.1}
$$

两章之后的[重力模型](../gravity-friction_CN/#implementation)还会用到同样的变换链。FK 总是唯一的，计算也便宜；逆问题两者都不是。

Remibot 的五个关节结构很简单，见图 1：J1 让整条臂绕竖直轴转动（偏航）；J2、J3、J4 是轴线互相平行的水平俯仰关节；J5 让工具绕自身轴线滚转。所有连杆偏置都位于过 J1 轴的同一平面内，所以这条臂就是装在转台上的平面三连杆，末端再加一个滚转关节。

<figure class="tfig">
<img src="{{ '/assets/tutorials/kinematic-structure.svg' | relative_url }}" alt="左：Remibot 在 prep 姿态的侧视图，标出 J1–J5、连杆长度 0.240、0.180、0.035 m、基座高度 0.065 m 和工具轴。右：俯视图，过 J1 轴、方位角为 psi 的手臂平面，一个目标点，平面内的绿色工具方向标为可达，伸出平面的红色方向标为无精确解。">
<figcaption><b>图 1.</b> 由 URDF 得到的运动学结构。左：在手臂平面内，\(q_2 = 0\) 时大臂（\(\ell_2\)）向后仰，前臂（\(\ell_3\)）朝前。右：从上往下看，所有部件都在方位角为 \(\psi\) 的竖直平面内；离开该平面的工具方向无法精确到达。</figcaption>
</figure>

| 符号 | 含义 | 来自 `kitchen_arm.urdf` 的值 |
| --- | --- | --- |
| $$h$$ | J2 相对基座的高度 | 0.065 m |
| $$\ell_2,\ \beta_2$$ | J2 → J3 的长度及 $$q_2 = 0$$ 时的角度 | 0.240 m，155.0° |
| $$\ell_3,\ \beta_3$$ | J3 → J4 的长度及 $$q_3 = 0$$ 时的角度 | 0.180 m，−13.3° |
| $$\ell_4$$ | J4 → J5（link5 原点） | 0.035 m |
| $$\psi$$ | 手臂平面的方位角 | $$\psi = -q_1$$（J1 绕 $$-z$$ 转） |
| $$\phi$$ | 工具在平面内的俯仰角，向上为正 | $$\phi = -q_2 + q_3 + q_4$$ |
{: .notation}

在手臂平面内，记 $$r$$ 为到 J1 轴的水平距离：

$$
\begin{aligned}
r &= \ell_2\cos(\beta_2 - q_2) + \ell_3\cos(\beta_3 - q_2 + q_3) + \ell_4\cos\phi,\\
z &= h + \ell_2\sin(\beta_2 - q_2) + \ell_3\sin(\beta_3 - q_2 + q_3) + \ell_4\sin\phi,
\end{aligned}
\qquad (x, y) = r\,(\cos\psi, \sin\psi). \tag{1.2}
$$

验证：在 home（$$\mathbf q = 0$$）得到 $$(r, z) = (-0.007, 0.125)$$ m，正是 `joy_arm_control.py` 中用 `tf2_echo` 读到的 home 位置。

## 2. IK 要解什么，以及五轴臂为什么做不到所有事
{: #counting}

空间中的位姿有六个自由度：三个位置、三个姿态。Remibot 只有五个关节。光数个数就知道，一般的位姿无解；机械臂能精确到达的位姿集合是五维的。

对 Remibot，缺的那个方向可以明确指出来。因为机械臂上每个点都在方位角为 $$\psi$$ 的竖直平面内，工具轴 $$\hat{\mathbf x}_5$$ 也是。目标位姿 $$(\mathbf p_d, \mathbf R_d)$$ 可达，当且仅当它的工具轴在过 J1 轴和 $$\mathbf p_d$$ 的平面的法向上没有分量：

<div class="key-eq" markdown="1">

$$
\hat{\mathbf x}_{5,d}\cdot\hat{\mathbf n}(\psi_d) = 0, \qquad \hat{\mathbf n}(\psi) = (-\sin\psi,\ \cos\psi,\ 0),\quad \psi_d = \operatorname{atan2}(p_{d,y}, p_{d,x}). \tag{1.3}
$$

工具可以朝上、朝下或任意中间方向，也可以绕自身轴线自由滚转，但不能侧向伸出手臂平面。
</div>

感知模块给出的抓取位姿、学习策略输出的末端指令，通常不会考虑 (1.3)。这时要么先把它投影到可达集合上（保持位置，把工具轴转进平面），要么近似求解。`joy_arm_control.py` 中的搅拌任务之所以能工作，是因为工具竖直朝下，而竖直方向位于任何竖直平面内。

即使 (1.3) 成立，也可能有多个解，而且解的个数在工作空间中会变化：

- **两个方位。** 手臂可以面向目标（$$\psi$$），也可以转过去、从上方向后够（$$\psi + \pi$$）。
- **两个肘型。** 对给定的腕点，大臂和前臂可以朝两个方向弯。
- **关节限位**会去掉四个解中的大部分。在搅拌姿态 $$\mathbf p = (-0.088, -0.240, 0.220)$$ m、工具朝下时，四个解在数学上都存在，只有一个 $$\mathbf q = (110.1°, 84.3°, 85.9°, -91.6°, 110.1°)$$ 在 URDF 限位之内。

## 3. Remibot 的封闭解
{: #analytic}

由于结构是平面的，五个方程解耦为一个转台、一个平面两连杆和两个角度之和。给定 $$\mathbf p_d$$、$$\mathbf R_d$$，工具轴 $$\mathbf a = \mathbf R_d\hat{\mathbf x}$$：

1. **手臂平面。** $$\psi = \operatorname{atan2}(p_y, p_x)$$（或 $$\psi + \pi$$），$$q_1 = -\psi$$。检查 (1.3)。
2. **工具俯仰。** 令 $$\hat{\mathbf e}_r = (\cos\psi, \sin\psi, 0)$$：$$r = \mathbf p\cdot\hat{\mathbf e}_r$$，$$\phi = \operatorname{atan2}(a_z, \mathbf a\cdot\hat{\mathbf e}_r)$$。
3. **腕点。** 沿工具轴回退 $$\ell_4$$，并以 J2 为参考：

   $$
   \mathbf w = \big(r - \ell_4\cos\phi,\ \ z - \ell_4\sin\phi - h\big). \tag{1.4}
   $$

4. **肘部。** 距离 $$\lvert\mathbf w\rvert$$ 由余弦定理确定大臂与前臂之间的夹角 $$\gamma$$；$$\gamma$$ 与 $$-\gamma$$ 对应两种肘型：

   $$
   \cos\gamma = \frac{\lvert\mathbf w\rvert^2 - \ell_2^2 - \ell_3^2}{2\,\ell_2\ell_3}, \qquad q_3 = \gamma - \beta_3 + \beta_2. \tag{1.5}
   $$

   若 $$\lvert\cos\gamma\rvert > 1$$，腕点够不到。
5. **肩部。** 大臂指向 $$\operatorname{atan2}(w_z, w_r)$$ 减去前臂带来的角度：

   $$
   q_2 = \beta_2 - \operatorname{atan2}(w_z, w_r) + \operatorname{atan2}\big(\ell_3\sin\gamma,\ \ell_2 + \ell_3\cos\gamma\big). \tag{1.6}
   $$

6. **腕部俯仰。** 由 $$\phi = -q_2 + q_3 + q_4$$ 得 $$q_4 = \phi + q_2 - q_3$$。
7. **滚转。** J1–J4 之后工具坐标系为 $$\mathbf R_z(-q_1)\mathbf R_y(-\phi)$$。$$\mathbf R_d$$ 剩下的部分是绕工具轴的转动，由 J5（绕 $$-x$$ 转）提供：令 $$\mathbf N = \big(\mathbf R_z(-q_1)\mathbf R_y(-\phi)\big)\T\mathbf R_d$$，则 $$q_5 = -\operatorname{atan2}(N_{32}, N_{22})$$。

整个求解器约 40 行。它不在仓库里，放在这里是为了让结构更具体，也可以作为测试 MoveIt 数值求解器的参考。

<p class="src"><span>教程代码 · 五轴臂封闭解</span><span>在 3000 个随机姿态上与 URDF 正运动学对比，最大残差 2·10⁻¹³</span></p>

```python
import math
import numpy as np

H = 0.065
L2, B2 = math.hypot(-0.21751, 0.10143), math.atan2(0.10143, -0.21751)     # 0.240 m, 155.0°
L3, B3 = math.hypot(0.17517, -0.041428), math.atan2(-0.041428, 0.17517)   # 0.180 m, -13.3°
L4 = 0.035

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def ik(p, R, plane_tol=1e-6):
    """把 link5 放到位置 p (3,)、姿态 R (3x3) 的全部关节解。"""
    a = R[:, 0]                                         # 工具轴
    solutions = []
    for psi in (math.atan2(p[1], p[0]), math.atan2(p[1], p[0]) + math.pi):
        e_r = np.array([math.cos(psi), math.sin(psi), 0.0])
        e_n = np.array([-math.sin(psi), math.cos(psi), 0.0])
        if abs(a @ e_n) > plane_tol:                    # (1.3)
            continue
        r, z = p @ e_r, p[2]
        phi = math.atan2(a[2], a @ e_r)
        w = np.array([r - L4 * math.cos(phi), z - L4 * math.sin(phi) - H])    # (1.4)
        c = (w @ w - L2**2 - L3**2) / (2 * L2 * L3)      # (1.5)
        if abs(c) > 1:
            continue
        for gamma in (math.acos(c), -math.acos(c)):
            q3 = wrap(gamma - B3 + B2)
            q2 = wrap(B2 - math.atan2(w[1], w[0]) + math.atan2(L3 * math.sin(gamma), L2 + L3 * math.cos(gamma)))  # (1.6)
            q4 = wrap(phi + q2 - q3)
            q1 = wrap(-psi)
            solutions.append([q1, q2, q3, q4, roll_from(q1, phi, R)])
    return solutions

def roll_from(q1, phi, R):
    c1, s1, cp, sp = math.cos(q1), math.sin(q1), math.cos(phi), math.sin(phi)
    Rz = np.array([[c1, s1, 0], [-s1, c1, 0], [0, 0, 1]])     # J1：绕 -z 转 q1
    Ry = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])     # J2..J4：绕 -y 转 phi
    N = (Rz @ Ry).T @ R                                       # 剩下的是绕 x 的纯滚转
    return -math.atan2(N[2, 1], N[1, 1])
```

封闭解能精确地、在微秒内返回所有解，并且能说明为什么无解。带球形手腕的六轴工业臂通常都这样求解。IKFast 之类的工具可以从 URDF 自动生成这类求解器；IKFast 的 `TranslationDirection5D` 类型正好对应五轴臂"位置加工具方向"的问题。

## 4. 工作空间取决于要求的姿态
{: #workspace}

图 2 给出了在 URDF 关节限位下，两种工具俯仰要求对应的 link5 可达位置。要求工具竖直，会去掉水平工具可达区域中的很大一部分，而两个区域只部分重叠。所以同一个目标对一种姿态"在工作空间内"，对另一种却可能不在。位姿目标失败时，先检查姿态，再怀疑求解器。

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/workspace-pitch.svg' | relative_url }}" alt="r-z 平面中两个重叠区域。蓝色：工具水平时 link5 的可达位置，呈月牙形，r 约 -0.2 到 0.42 m，高至 0.45 m。橙色：工具朝下时的可达位置，较小、位置更低。图中标出 home、prep 和搅拌姿态。">
<figcaption><b>图 2.</b> 满足关节限位时，link5 原点在手臂平面内的可达位置：工具水平（蓝）与工具朝下（橙）。未考虑碰撞；\(z = 0\) 以下在桌面里。home 位于水平集合的边缘，搅拌姿态位于朝下集合之内。</figcaption>
</figure>

## 5. 微分运动学与奇异性
{: #jacobian}

数值 IK 在速度层面工作。几何雅可比 $$\mathbf J(\mathbf q)\in\R^{6\times5}$$ 把关节速度映射为工具的线速度和角速度：

$$
\begin{pmatrix}\dot{\mathbf p}\\ \boldsymbol\omega\end{pmatrix} = \mathbf J(\mathbf q)\,\dot{\mathbf q}, \qquad \mathbf J_i = \begin{pmatrix}\mathbf z_i\times(\mathbf p - \mathbf o_i)\\ \mathbf z_i\end{pmatrix}\ \text{（转动关节 } i\text{）}. \tag{1.7}
$$

请记住这一列 $$\mathbf z_i\times(\mathbf p - \mathbf o_i)$$：它是某一个关节转动时一个点的速度，[重力与摩擦补偿](../gravity-friction_CN/#gravity)一章的 (3.4) 中，重力力矩用的也是同一个表达式。

奇异值分解 $$\mathbf J = \mathbf U\boldsymbol\Sigma\mathbf V\T$$ 告诉我们机械臂在各方向上运动的能力：奇异值 $$\sigma_k$$ 小，意味着要让工具沿 $$\mathbf u_k$$ 运动需要很大的关节速度。奇异位形处某个 $$\sigma_k = 0$$。Remibot 有两类：

- **工具点位于 J1 轴上**（$$r = 0$$）：转 J1 不会移动该点，第 3 节第 1 步中的方位角无定义。home 很接近这种情况：link5 距轴线 7 mm，位置雅可比的最小奇异值只有 0.007 m/rad，而 prep 下为 0.061，搅拌姿态下为 0.144。
- **手臂伸直或折叠**（(1.5) 中 $$\gamma = 0$$ 或 $$\pi$$）：两种肘型合并，腕点不能沿手臂方向移动。

从雅可比的角度看，第 2 节的五轴局限就是 $$\mathbf J$$ 的秩最多为 5：工具轴的侧向倾斜这个运动方向永远不可用。

## 6. 数值 IK
{: #numerical}

没有封闭解时，IK 被当作求根或最小化问题来解。在当前猜测 $$\mathbf q_k$$ 处定义位姿误差

$$
\mathbf e(\mathbf q_k) = \begin{pmatrix}\mathbf p_d - \mathbf p(\mathbf q_k)\\ \log\big(\mathbf R_d\,\mathbf R(\mathbf q_k)\T\big)^{\vee}\end{pmatrix}\in\R^6, \tag{1.8}
$$

其中 $$\log(\cdot)^\vee$$ 把剩余转动化为轴角向量。线性化 $$\mathbf e(\mathbf q_k + \Delta\mathbf q)\approx\mathbf e - \mathbf J\Delta\mathbf q$$，得到一族迭代方法：

| 方法 | 步长 $$\Delta\mathbf q$$ | 特点 |
| --- | --- | --- |
| 雅可比转置 | $$\alpha\,\mathbf J\T\mathbf e$$ | 简单、鲁棒，接近目标时慢 |
| 高斯–牛顿（伪逆） | $$\mathbf J^{+}\mathbf e = (\mathbf J\T\mathbf J)^{-1}\mathbf J\T\mathbf e$$ | 接近目标时快；在奇异位形附近步长发散 |
| 阻尼最小二乘（Levenberg–Marquardt） | $$(\mathbf J\T\mathbf J + \lambda^2\mathbf I)^{-1}\mathbf J\T\mathbf e$$ | 步长有界；收敛稍慢 |
{: .notation}

对 Remibot，$$\mathbf J\T\mathbf J$$ 是 $$5\times5$$ 的，$$\mathbf J^+\mathbf e$$ 是最小二乘步。如果目标违反 (1.3)，迭代会收敛到在 (1.8) 度量下离目标最近的关节角。位置误差与姿态误差之间如何取舍，取决于 $$\mathbf e$$ 两部分的相对权重，这正是 pick_ik 中 `position_scale` 和 `rotation_scale` 的作用。

用 SVD 表示，阻尼步把沿 $$\mathbf u_k$$ 的误差分量乘以 $$\sigma_k/(\sigma_k^2 + \lambda^2)$$，而不是 $$1/\sigma_k$$：

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/dls-gain.svg' | relative_url }}" alt="增益随奇异值变化。伪逆增益 1/sigma 在 sigma 趋于零时无界增大；阻尼增益在 sigma = lambda 处达到峰值 1/(2 lambda)，然后回落到零。">
<figcaption><b>图 3.</b> 阻尼最小二乘把增益限制在 \(1/(2\lambda)\)，在 \(\sigma = \lambda\) 处达到。远离奇异位形（\(\sigma \gg \lambda\)）时，它与伪逆一致。</figcaption>
</figure>

数值求解器在实践中有三种失效方式，在 MoveIt 日志里都表现为 "no IK solution"：

1. **局部极小与关节限位。** 迭代沿局部梯度走。把关节截断到限位可能让它卡在限位上，而真正的解在另一个肘型那边。
2. **依赖初值。** 结果取决于起始猜测 $$\mathbf q_0$$。所以求解器会从随机初值反复重启，直到时间用完；`kinematics_solver_attempts` 和 `kinematics_solver_timeout` 控制这个预算。
3. **目标不可达。** 对违反 (1.3) 的目标，误差永远达不到容差，求解器会耗尽全部预算才报告失败，除非允许返回近似解。

### MoveIt 中可用的求解器
{: #moveit-solvers}

| 插件 | 方法 | 说明 |
| --- | --- | --- |
| KDL（`kdl_kinematics_plugin`） | 带关节限位的牛顿型迭代，随机重启 | MoveIt 默认；在关节限位附近表现差 |
| TRAC-IK | KDL 迭代加随机重启，与 SQP 形式并行运行，谁先成功用谁 | Beeson & Ames 2015；成功率远高于 KDL |
| bio_ik / **pick_ik** | 局部梯度下降；全局用模因（进化 + 局部）搜索；带权重的代价函数 | pick_ik 是 bio_ik 在 MoveIt 2 上的重写；PickNik 已将其标为弃用 |
| IKFast | 自动生成的封闭解 | 需要离线生成；精确且极快 |
{: .notation}

## 7. 把 IK 写成约束优化（QP）
{: #qp}

第 6 节的迭代用截断处理关节限位，所以会卡住。更干净的做法是每一步求解一个小的二次规划：

$$
\min_{\Delta\mathbf q}\ \big\lVert\mathbf J\Delta\mathbf q - \mathbf e\big\rVert^2_{\mathbf W} + \lambda^2\lVert\Delta\mathbf q\rVert^2 \quad\text{s.t.}\quad \mathbf q_{\min} \le \mathbf q + \Delta\mathbf q \le \mathbf q_{\max},\ \ \lvert\Delta\mathbf q\rvert \le \dot{\mathbf q}_{\max}\Delta t. \tag{1.9}
$$

权重 $$\mathbf W$$ 表达位姿中哪些部分重要（对 Remibot：位置和工具方向，而不是不可达的侧向倾斜）。还可以加入线性约束，与障碍物保持距离，或让相机一直对准目标。对冗余机械臂（七个关节做六维任务），次要任务放在主任务的零空间中，或作为低优先级目标。在动力学库之上实现 (1.9) 的库有 Pink（基于 Pinocchio）和 mink（基于 MuJoCo）；Drake 和 TSID 求解的也是同类问题。遥操作或伺服回路在控制频率下运行的也是这种形式：目标连续变化，一毫秒内就要给出答案。

## 8. 基于学习的 IK
{: #learning}

目前有三个方向：

- **从 FK 样本回归。** 用随机关节构型及其 FK 训练网络 $$\mathbf q = f_\theta(\mathbf p, \mathbf R)$$。IK 有多解的地方，回归会把它们平均，得到一个哪个都不是的构型。所以单纯回归只在限定于某一个解分支时才可靠。
- **生成模型。** IKFlow（Ames、Morgan、Konidaris，2022）用归一化流学习整个解的分布，一个批次就能采样出许多不同的解，再用几步牛顿迭代精修。这直接解决了多解问题。
- **强化学习。** PolicyIK（Liu 等，arXiv 2611.05372，2026 年 11 月）训练一个以目标为条件的策略，它不是一次性输出关节角，而是根据测得的位姿误差更新关节位置参考，并观察自己的参考相对实测关节的偏差，从而学会保持位置控制器静止时所需的那个偏置。它在仿真和真实机械臂上训练。作者报告：单次尝试下，93.5 % 的未见过的仿真任务误差在 1 mm 和 0.2° 以内；在仿真抓放任务中，它被用来执行 π0.5 视觉–语言–动作策略的末端指令。这条路线的意义在于它在真实硬件上闭环，包括标定误差和控制器行为，而这些是精确的基于模型的 IK 看不到的。

Remibot 的运动学 IK 有封闭解，所以求解本身不需要学习。当指令来自一个不了解 (1.3)、也不了解驱动器跟踪误差的学习策略时，学习方法才变得有意义，这正是 PolicyIK 针对的场景。

## 9. Remibot 现在的 IK
{: #remibot}

<p class="src"><span>src/kitchen_arm_moveit_config/config/kinematics.yaml</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/src/kitchen_arm_moveit_config/config/kinematics.yaml">ebaf2d1 ↗</a></p>

```yaml
arm:
  kinematics_solver: pick_ik/PickIkPlugin
  kinematics_solver_attempts: 50
  kinematics_solver_timeout: 0.5
  mode: global
```

pick_ik 的其他参数都是其参数文件中的默认值，尤其是 `position_scale: 1.0`、`rotation_scale: 0.5`、`position_threshold: 0.001` m 和 `orientation_threshold: 0.001` rad。所以一个违反 (1.3) 超过约 0.001 rad 的位姿目标，会在耗尽全部预算后失败。仓库 README 里写的还是 TRAC-IK，这已经过时了，MoveIt 实际加载的是 `kinematics.yaml`。

实际调用 IK 的地方：

| 调用方 | 方式 | 说明 |
| --- | --- | --- |
| 控制台状态机（`system_state_manager.py`） | 只用关节目标 | 不涉及 IK；prep 等姿态以关节角存储 |
| `joy_arm_control.py`，搅拌起点 | `/compute_ik` 服务，完整位姿 | 工具朝下，满足 (1.3) |
| `joy_arm_control.py`，搅拌圆 | `/compute_cartesian_path`，每 5 mm 一次 IK | 见下一章 |
| MoveIt 位姿目标（RViz、将来的感知） | 规划器内部的目标采样 | 受 (1.3) 约束 |
{: .notation}

<p class="src"><span>scripts/joy_arm_control.py · 搅拌起点的 IK</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/joy_arm_control.py#L437-L449">L437–449 ↗</a></p>

```python
ik_req = GetPositionIK.Request()
ik_req.ik_request.group_name = 'arm'
ps = PoseStamped()
ps.header.frame_id = 'base_link'
ps.pose = self._make_stir_pose(start_angle)     # 四元数 (0, 0.7071, 0, 0.7071)：工具朝下
ik_req.ik_request.pose_stamped = ps
ik_req.ik_request.timeout.sec = 1
resp = self._sync_call(self._ik_client, ik_req, timeout=3.0)
if resp is None or resp.error_code.val != 1:     # 1 = SUCCESS
    ...
```

到了六轴臂，第 2 节的计数论证就不成立了：六个关节可以到达一般位姿；如果最后三根轴交于一点（球形手腕），第 3 节的封闭解耦还能进一步把位置和姿态分开求。这是值得有意识去做的设计选择。

## 10. 练习
{: #exercises}

1. 用 (1.2) 计算 prep（$$\mathbf q = (0, 0.471, 0.436, 0.035, 0)$$）下 link5 的位置，并与 `joy_arm_control.py` 中的 "safe" 项比较。
2. 某个抓取位姿的工具轴侧向偏出手臂平面 10°。封闭解求解器返回什么？pick_ik 在当前设置下返回什么？设置 `rotation_scale: 0` 后又如何？
3. 找一个第 3 节四个解都在关节限位内的目标，或者论证这样的目标不存在。
4. 在搅拌圆的 37 个路点上运行封闭解求解器。J1 转了多少？为什么 J5 转过同样的角度？
5. 结合图 3 解释：为什么在 home 附近，阻尼最小二乘需要比在 prep 更大的 $$\lambda$$。

## 参考文献
{: #references}

- K. M. Lynch, F. C. Park, *Modern Robotics*, 2017，第 4–6 章（正运动学、速度运动学、逆运动学）。[免费预印本](http://hades.mech.northwestern.edu/index.php/Modern_Robotics)
- B. Siciliano 等, *Robotics: Modelling, Planning and Control*, Springer, 2009，第 2–3 章。
- S. R. Buss, "Introduction to inverse kinematics with Jacobian transpose, pseudoinverse and damped least squares methods", University of California San Diego, 2004.
- P. Beeson, B. Ames, "TRAC-IK: an open-source library for improved solving of generic inverse kinematics", *IEEE-RAS Humanoids*, 2015.
- S. Starke, N. Hendrich, J. Zhang, "Memetic evolution for generic full-body inverse kinematics in robotics and animation", *IEEE Transactions on Evolutionary Computation* 23(3), 2019（bio_ik）。[pick_ik](https://github.com/PickNikRobotics/pick_ik)
- R. Diankov, *Automated Construction of Robotic Manipulation Programs*, PhD thesis, Carnegie Mellon University, 2010（IKFast）。
- B. Ames, J. Morgan, G. Konidaris, "IKFlow: generating diverse inverse kinematics solutions", *IEEE Robotics and Automation Letters* 7(3), 2022.
- Y. Liu, X. Liu, Z. Dong, K. W. Ross, S. Wan, "PolicyIK: high-precision inverse kinematics for robot arms with reinforcement learning", [arXiv:2611.05372](https://arxiv.org/abs/2611.05372), 2026.
