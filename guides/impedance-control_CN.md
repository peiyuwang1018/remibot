---
layout: handbook
lang: zh-CN
translation_key: impedance-control
title: 阻抗控制（基于 MAB 驱动）
nav_title: "阻抗控制"
summary: 从弹簧–阻尼律到 Remibot 上的柔顺保持与拖动示教：MD20 算什么、上位机补什么、增益怎样经过传动比换算，以及怎样无跳变地切换模式。
featured: true
section: Learning
subgroup: principles
math: true
nav_order: 11
permalink: /guides/impedance-control_CN/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>预备知识</strong><a href="../gravity-friction_CN/">重力与摩擦补偿</a>；二阶系统（固有频率、阻尼比）。</li>
<li class="cm-learn"><strong>本章内容</strong>阻抗与导纳、关节空间阻抗控制的闭环特性、无源性，以及 Remibot 上的实现。</li>
<li class="cm-code"><strong>相关代码</strong><code>scripts/impedance_test.py</code>、<code>teach_controller.py</code>、<code>impedance_test.yaml</code></li>
<li class="cm-next"><strong>相关页面</strong><a href="../mab-control-modes_CN/">执行器控制模式</a> · <a href="../drag-teaching_CN/">控制台中的拖动示教</a></li>
</ul>

位置控制器的设计目标是：无论发生什么，都把误差压到零。在 `POSITION_PID` 下推一个关节，驱动器会不断加大力矩直到关节回位，上限是它的电流限制。在自由空间跟踪轨迹时这是对的，在接触时就不对了：一个刚性的机械臂碰到桌子、锅或者人，为了到达一个稍微"过头"的目标，会产生任意大的力。

阻抗控制规定的是另一件事：外力作用时，关节允许让多少、对运动阻碍多少。刚度低，机械臂就柔顺；刚度为零且重力模型准确，机械臂就会"浮"在空中，可以用手牵引。本章推导控制律、分析它的性质，并顺着 Remibot 的代码一直追到驱动器寄存器。

## 1. 阻抗与导纳
{: #concepts}

对一个速度为 $$v$$、力为 $$F$$ 的机械端口，*阻抗*把运动映射为力，$$F = Z(v)$$；*导纳*把力映射为运动，$$v = Y(F)$$。Hogan（1985）提出的思想是：处于接触中的机械臂不应只给定位置或只给定力，而应给定两者之间的动态关系，因为另一个量是由环境决定的。

两者的因果方向相反：

| | 阻抗控制 | 导纳控制 |
| --- | --- | --- |
| 测量 | 运动（位置、速度） | 力（六维力传感器或关节力矩） |
| 输出 | 力矩 | 位置或速度 |
| 需要 | 可反驱、能控力矩的关节 | 刚性、精确的位置环 |
| 擅长 | 柔顺接触、低刚度、手动牵引 | 高刚度、精确定位；自由空间中可能显得迟钝 |
| 典型硬件 | 准直驱或低减速比执行器、带力矩传感的机械臂 | 带腕部力传感器的工业臂 |
{: .notation}

Remibot 的 MAB 执行器减速比低、可反驱，驱动器内部闭合电流环，所以阻抗控制是自然的选择。没有力传感器，不加新硬件就做不了导纳控制。

## 2. 关节空间阻抗控制律
{: #law}

单个关节的目标行为是一个由外力矩驱动的质量–弹簧–阻尼系统：

$$
m_d\,\ddot e + d_d\,\dot e + k_d\,e = \tau_{\text{ext}}, \qquad e = q - q_t. \tag{4.1}
$$

要改变惯量 $$m_d$$ 就得测量 $$\tau_{\text{ext}}$$，我们做不到。保留机器人本身的惯量、只设计刚度和阻尼，则不需要测力。对所有关节，控制律为

<div class="key-eq" markdown="1">

$$
\boldsymbol\tau = \mathbf K(\mathbf q_t - \mathbf q) + \mathbf D(\dot{\mathbf q}_t - \dot{\mathbf q}) + \hat{\mathbf g}(\mathbf q) + \hat{\boldsymbol\tau}_f(\dot{\mathbf q}), \tag{4.2}
$$

刚度 $$\mathbf K$$ 为对角半正定，阻尼 $$\mathbf D$$ 为对角正定。最后两项是上一章的前馈。
</div>

把 (4.2) 代入运动方程 (3.1)。目标固定（$$\dot{\mathbf q}_t = 0$$）、$$\mathbf e = \mathbf q - \mathbf q_t$$ 时：

$$
\mathbf M(\mathbf q)\ddot{\mathbf e} + \big(\mathbf C + \mathbf D\big)\dot{\mathbf e} + \mathbf K\mathbf e = \boldsymbol\tau_{\text{ext}} + \underbrace{(\hat{\mathbf g} - \mathbf g)}_{\text{模型误差}} + \underbrace{(\hat{\boldsymbol\tau}_f - \boldsymbol\tau_f)}_{\text{摩擦残差}}. \tag{4.3}
$$

关节的行为就像自身惯量连着一根弹簧 $$\mathbf K$$ 和一个阻尼器 $$\mathbf D$$，两项模型误差相当于额外的外力矩。无外力静止时，关节停在弹簧与它们平衡的位置：

$$
\mathbf e_{ss} = \mathbf K^{-1}\big(\hat{\mathbf g} - \mathbf g + \boldsymbol\tau_{f,\text{rest}}\big). \tag{4.4}
$$

(4.4) 说明了为什么机械臂越软，重力模型就越重要。J2 在 A 阶段的刚度是 30 N·m/rad，0.1 N·m 的模型误差会让它偏 3 mrad。当 $$K = 0$$ 时根本没有弹簧：模型误差变成一个净力矩，让关节一直加速，直到静摩擦把它卡住。这就是拖动测试中的"漂移"检查：松手后机械臂必须停在原处。

### 笛卡尔阻抗
{: #cartesian}

同样的思想也可以在末端表述。给定期望位姿 $$\mathbf x_d$$、笛卡尔刚度 $$\mathbf K_x$$ 和阻尼 $$\mathbf D_x$$，力旋量 $$\mathbf F = \mathbf K_x(\mathbf x_d - \mathbf x) - \mathbf D_x\dot{\mathbf x}$$ 经雅可比转置映射为关节力矩，$$\boldsymbol\tau = \mathbf J\T\mathbf F + \hat{\mathbf g}$$。这样可以让工具在竖直方向软、在侧向硬，搅拌或擦拭任务正需要这样。它要求在控制频率下计算雅可比，并在六个方向上都给出合理的刚度；五轴臂只能实现其中五个（见[逆运动学](../inverse-kinematics_CN/)）。Remibot 目前使用关节空间阻抗。

## 3. 稳定性：为什么这个控制律是安全的
{: #passivity}

在重力完全补偿的假设下，取闭环 (4.3) 的能量

$$
H = \tfrac12\,\dot{\mathbf q}\T\mathbf M(\mathbf q)\dot{\mathbf q} + \tfrac12\,\mathbf e\T\mathbf K\mathbf e \;\ge 0. \tag{4.5}
$$

利用 $$\dot{\mathbf M} - 2\mathbf C$$ 反对称的性质，它的变化率为

<div class="key-eq" markdown="1">

$$
\dot H = \dot{\mathbf q}\T\boldsymbol\tau_{\text{ext}} - \dot{\mathbf q}\T\mathbf D\dot{\mathbf q} - \dot{\mathbf q}\T\big(\boldsymbol\tau_f - \hat{\boldsymbol\tau}_f\big) \;\le\; \dot{\mathbf q}\T\boldsymbol\tau_{\text{ext}}. \tag{4.6}
$$

储存的能量最多只增加环境对机械臂所做的功：受控关节是*无源*的。
</div>

无源性是阻抗控制在接触中安全的原因。无源系统与任何无源环境（手、桌子、弹簧）耦合后都保持稳定，与环境刚度无关。(4.6) 中的不等式需要两个条件：

1. **$$\mathbf D$$ 为正。** 只要关节在动，阻尼就在耗散能量。
2. **摩擦补偿小于真实摩擦。** (4.6) 最后一项非正，当且仅当 $$\boldsymbol\tau_f - \hat{\boldsymbol\tau}_f$$ 与 $$\dot{\mathbf q}$$ 同号。这就是[上一章第 7 节](../gravity-friction_CN/#compensation)中 $$\alpha < 1$$ 的条件，这里给出了证明。

重力模型误差是另一类破坏：一个恒定力矩相对固定点不是无源的，所以 $$\mathbf K = 0$$ 时，它可以在关节漂移的过程中做任意多的功。实际中它被范围限位和速度拦截所约束（第 7 节）。

连续时间分析没有体现两件事：时延和采样。带时延 $$T$$ 的阻尼器在频率 $$\omega$$ 处相当于阻尼加上 $$\omega T$$ 的相位滞后，高于某个频率后反而会注入能量。所以阻抗律应当在驱动器内部、靠近编码器的地方运行，而不是在上位机上隔着 ROS 和 CAN 计算。

## 4. 单关节的定量分析
{: #one-dof}

对绕轴转动惯量为 $$I$$ 的单个关节，没有扰动时 (4.3) 是一个阻尼振子：

$$
\omega_n = \sqrt{K/I}, \qquad \zeta = \frac{D}{2\sqrt{K I}}, \qquad e_{ss} = \frac{\tau}{K}\ \text{（恒定力矩 } \tau\text{）}. \tag{4.7}
$$

对 prep 姿态下的 J2，用 URDF 惯量张量加上拟合的 0.4 kg 算出绕 J2 轴的连杆转动惯量 $$I \approx 0.052\ \text{kg·m}^2$$（未计入折算到输出端的转子惯量，所以真实值会稍大）。取 A 阶段增益 $$K = 30$$ N·m/rad、$$D = 1.5$$ N·m·s/rad，得到 $$\omega_n \approx 24$$ rad/s（3.8 Hz），$$\zeta \approx 0.60$$。

<figure class="tfig">
<img src="{{ '/assets/tutorials/impedance-response.svg' | relative_url }}" alt="左：D = 0.3、1.5、3.0 时 J2 在 1 N·m 阶跃下的偏移，最终都停在 33 mrad；阻尼最小的振荡多个周期，最大的无超调缓慢上升。右：J1–J4 拖动时稳态速度随手推力矩的变化，每条都是从剩余摩擦处开始的直线，水平线是速度拦截阈值。">
<figcaption><b>图 1.</b> 左：用 URDF 惯量仿真 J2 在 \(K = 30\)、三种阻尼下的 (4.3)。所有曲线最终都到 \(\tau/K = 33\) mrad，阻尼决定怎样到达。右：拖动模式（\(K = 0\)）下恒定手推力矩对应恒定速度，见 (4.9c)。直线从手克服未补偿的 30 % 库仑摩擦处开始，斜率为 \(1/D\)。</figcaption>
</figure>

## 5. MD20 算的是什么
{: #drive}

MAB 文档给出的驱动器阻抗控制器是带力矩前馈的 PD 律，以 40 kHz 运行，并限幅到设定的输出上限：

```c
c->output = c->setTorque + c->kp * (c->positionTarget - position) + c->kd * (c->velocityTarget - velocity);
c->output = mab_commons_range(c->output, -c->outputMax, c->outputMax);
```

这就是 (4.2)，重力和摩擦项通过 `setTorque` 给入。输出送到电流环，电流环带宽是驱动器的一个设置项，不是用户增益。驱动器与上位机的分工如下：

| 运行位置 | 频率 | 计算内容 |
| --- | --- | --- |
| MD20 驱动器 | 40 kHz | $$K(q_t - q) + D(v_t - v) + \tau_{\text{ff}}$$、限幅、电流环 |
| 上位机（`teach_controller.py`） | 100 Hz | $$q_t$$、$$\tau_{\text{ff}} = \hat g + \hat\tau_f + \tau_{\text{wall}}$$、安全逻辑 |
{: .notation}

上位机的 100 Hz 只需跟上缓慢变化的前馈和目标；刚度和阻尼以驱动器的频率起作用。在 ROS 侧，md_node 提供两个输入：

- `/md/motion_command`（`MotionCmd`）：每个驱动器的 `target_position`、`target_velocity`、`target_torque`，每周期发送。
- `/md/impedance_command`（`ImpedanceCmd`）：`kp`、`kd`、`max_output`，写入寄存器 `motorImpPidKp`、`motorImpPidKd` 和 `maxTorque`。这些只存在 RAM 中，驱动器断电即丢失；上位机只在增益变化时发送。

<figure class="tfig">
<img src="{{ '/assets/tutorials/impedance-architecture.svg' | relative_url }}" alt="框图。上位机以 100 Hz 计算重力、摩擦和软限位力矩，求和、限幅后换算到执行器侧。两个 ROS 话题经 md_node 把目标和增益送到 MD20 驱动器，驱动器以 40 kHz 运行阻抗 PD，之后是电流环和执行器输出。反馈经 /md/joint_states 返回。">
<figcaption><b>图 2.</b> Remibot 上 (4.2) 各部分在哪里计算。上位机从不跨 ROS 闭合反馈环，它只发送目标、前馈和增益。</figcaption>
</figure>

## 6. 关节侧与执行器侧
{: #transmission}

驱动器工作在执行器坐标下，模型和配置文件则用关节坐标。设传动比为 $$g$$、方向为 $$d = \pm1$$（J4：$$g = 1.5$$，$$d = -1$$；其余关节 $$g = 1$$，$$d = +1$$）：

$$
q_j = d\,g\,q_a. \tag{4.8a}
$$

理想传动两侧功率相等，$$\tau_a\dot q_a = \tau_j\dot q_j$$，所以 $$\tau_a = d\,g\,\tau_j$$。执行器侧的一根弹簧 $$\tau_a = K_a(q_{a,t} - q_a)$$，从关节侧看是

$$
\tau_j = \frac{\tau_a}{d g} = \frac{K_a}{d g}\cdot\frac{q_{j,t} - q_j}{d g} = \frac{K_a}{g^2}\,(q_{j,t} - q_j),
$$

所以发给驱动器的应当是

$$
K_a = g^2 K_j,\qquad D_a = g^2 D_j,\qquad \lvert\tau_a\rvert_{\max} = g\,\lvert\tau_j\rvert_{\max}. \tag{4.8b}
$$

方向 $$d$$ 出现两次而抵消，传动比以平方出现，和折算惯量一样。如果忘了 J4 的平方，它的弹簧会软 2.25 倍。

<p class="src"><span>scripts/impedance_test.py · (4.8)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/impedance_test.py#L125-L139">L125–139 ↗</a></p>

```python
def actuator_gains(motors: list, K, D, max_torque) -> tuple:
    """Joint-side K, D, torque limit -> actuator-side kp, kd, max_output."""
    kp = [k * m["g"] ** 2 for k, m in zip(K, motors)]
    kd = [c * m["g"] ** 2 for c, m in zip(D, motors)]
    limit = [t * m["g"] for t, m in zip(max_torque, motors)]
    return kp, kd, limit

def to_actuator(motors: list, q=None, tau=None) -> list:
    if q is not None:
        return [m["d"] * v / m["g"] for m, v in zip(motors, q)]      # q_a = d q_j / g
    return [m["d"] * m["g"] * v for m, v in zip(motors, tau)]      # tau_a = d g tau_j
```

## 7. Remibot 中的两种用法
{: #use}

### 7.1 刚性保持：测量模型误差
{: #stage-a}

在 `impedance_test.sh` 的 A 阶段，关节刚度很高（$$\mathbf K$$ = 20、30、25、8、4 N·m/rad），J2–J4 的目标绕姿态缓慢摆动，$$q_t(t) = q_0 + a\sin(2\pi f t)$$，$$a = 0.05$$ rad，$$f = 0.25$$ Hz。每半个周期关节朝一个方向运动，摩擦取一个符号，整周期内摩擦贡献相互抵消。对整周期取平均（记作 $$\langle\cdot\rangle$$），弹簧力矩为

$$
\big\langle K(q_t - q)\big\rangle = \big\langle g(\mathbf q)\big\rangle - \big\langle \hat g(\mathbf q)\big\rangle, \tag{4.9a}
$$

即以 N·m 表示的模型误差。在同样的时间窗内关闭前馈，得到的就是 $$\langle g\rangle$$ 本身，补偿比例为 $$\langle\hat g\rangle/\langle g\rangle$$。12 月 2 日的测试在加上[上一章第 4 节](../gravity-friction_CN/#model-error)的缩放系数后，J2 和 J3 达到 95–100 %（[报告 8.1](../gravity-report_CN/#impedance-results)）。

### 7.2 拖动：零刚度
{: #drag}

拖动示教时自由关节 $$K = 0$$，目标跟随测量角度。(4.3) 对单个关节变为

$$
I\,\ddot q + D\,\dot q = \tau_{\text{hand}} - (1-\alpha)F_c\operatorname{sgn}(\dot q) + (\hat g - g). \tag{4.9b}
$$

持续推动时，关节先加速一段时间（量级为 $$I/D$$，J2 约 35 ms，J3 约 12 ms），然后以

<div class="key-eq" markdown="1">

$$
\dot q_{ss} = \frac{\lvert\tau_{\text{hand}}\rvert - (1-\alpha)F_c}{D}\,\operatorname{sgn}(\tau_{\text{hand}}) \tag{4.9c}
$$

的速度运动。剩余摩擦决定要用多大力才推得动，阻尼决定推动之后走多快。
</div>

这就是图 1 右。它也给出了调参原则：$$D$$ 越小关节越轻，但同样的力会推出更高的速度，松手后机械臂也滑得更远。最终的取值（J1–J4：1.0、1.5、1.2、0.3）经过了八次运行才确定（[报告 8.2](../gravity-report_CN/#drag-tuning)）。J2 的阻尼最大、剩余摩擦也最大（0.27 N·m），所以它仍然是最重的关节。

自由关节没有弹簧，由三个安全项代替：

$$
\tau_{\text{wall},j} = \begin{cases} k_w\,(q_{\min} - q_j) & q_j < q_{\min}\\ k_w\,(q_{\max} - q_j) & q_j > q_{\max}\\ 0 & \text{其他}\end{cases}, \qquad k_w = 10\ \text{N·m/rad}, \tag{4.10}
$$

即关节越过范围端点后向回推的软墙；另外两个是硬检查：关节越过范围超过 0.06 rad，或速度超过限值（J1–J3 为 0.8 rad/s，J4 为 1.5 rad/s），就会被*拦截*。这时控制器当拍切换到刚性保持增益，目标取当前角度，弹簧项从零开始，关节不会被猛拉；随后在固定时间内把目标平滑拉回范围内，再恢复拖动。J5 全程保持 $$K = 4$$；它的输出端目前什么也没装。

<p class="src"><span>scripts/teach_controller.py · 一个拖动周期</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L337-L354">L337–354 ↗</a></p>

```python
def _tick_drag(self, now, q, dq) -> Output:
    drag = self.cfg["drag"]
    self._record(now, q)
    k = it.outside_range(q, it.widen(drag["range"], drag["margin"]))
    over = [abs(v) - m for v, m in zip(dq, drag["max_speed"])]
    f = max(range(5), key=lambda i: over[i])
    if k >= 0 or over[f] > 0:                                   # 拦截
        self._catch_from = q
        self._catch_to = clamp_to_ranges(q, drag["range"])
        self._go("CATCH", now, ...)
        return Output(target=q, tau=tuple(self.g_hat(q)), gains=self._hold_gains())
    wall = [w if kk == 0 else 0.0 for w, kk in zip(it.wall_torque(q, drag["range"], drag["wall"]), drag["K"])]  # (4.10)
    fric = it.friction_ff(dq, self.cfg["friction"], self.cfg["eps"], drag["alpha"], self.cfg["deadband"])
    tau = it.clamp([a + b + c for a, b, c in zip(self.g_hat(q), fric, wall)], self.cfg["max_torque"])
    anchor = self.cfg["pose"]
    target = tuple(a if kk == 0 else b for a, b, kk in zip(q, anchor, drag["K"]))   # 自由关节：q_t = q
    return Output(target=target, tau=tuple(tau))
```

ROS 节点把每个 `Output` 转换为消息，增益只在变化时发布：

<p class="src"><span>scripts/teach_controller.py · 节点周期</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L504-L520">L504–520 ↗</a></p>

```python
out = self.core.tick(time.monotonic(), self.q, self.dq, self.fresh())
if out.gains is not None:
    K, D, limit = out.gains
    kp, kd, mx = it.actuator_gains(motors, K, D, limit)                 # (4.8b)
    ...
    self.gains_pub.publish(msg)                                          # /md/impedance_command
if out.target is not None:
    self.flip = -self.flip                                               # 目标不重复
    cmd.target_position = [float(v + self.flip * it.JITTER) for v in it.to_actuator(motors, q=out.target)]
    cmd.target_velocity = [0.0] * 5
    cmd.target_torque = [float(v) for v in it.to_actuator(motors, tau=out.tau)]
    self.motion_pub.publish(cmd)                                         # /md/motion_command
```

## 8. 无跳变地切换模式
{: #switching}

控制器切换前后输出力矩相同，切换才是安全的，这叫无扰切换。对 (4.2) 而言，就是在切换瞬间取 $$q_t = q$$、$$\tau_{\text{ff}} = \hat g(\mathbf q)$$：两个 PD 项都为零，驱动器输出的正是它在位置模式下已经在输出的保持力矩。

MD20 还有两个控制律里看不出来的行为，都是 12 月 2 日观察到的（[执行器控制模式 3.1](../mab-control-modes_CN/#switching)）：

1. 对已使能的驱动器调用 `/md/set_mode`，会把它的位置目标重置为 0，即零位姿态。
2. 与上一次相同的目标不会被再次执行。

在转过 J1 的 prep 姿态下，J1 的目标是恒定的，所以切换后驱动器一直保持着重置后的目标 0，J1 从 1.85 rad 甩回了零位。由此得到的规则都已写进 `teach_controller.py`：

- **只在 home 选择一次模式**，此时重置后的目标 0 就是当前姿态。之后机械臂在阻抗模式下以刚性保持增益移动到示教姿态，离开前再回到 home。
- 目标永不重复：每周期叠加 $$2\times10^{-5}$$ rad 的交替偏移。
- 在**低力矩上限**下使能，每个关节为 $$\lvert\tau_{\text{ff}}\rvert + 0.6$$ N·m；只有当机械臂在 0.03 rad 内保持 home 0.5 s 后，才恢复完整上限。这样即使切换时出现意外跳变，力矩也最多比重力所需多 0.6 N·m。

## 9. 局限与下一步
{: #limits}

- **没有力矩传感。** 驱动器的力矩来自电机电流，测不到外力。因此无法预判起动摩擦，也无法改变惯量。关节力矩传感器或腕部六维力传感器能让两者都成为可能，并支持导纳控制。
- **折算惯量和减速器摩擦**决定了机械臂最轻能轻到什么程度。即使模型完美，手也要通过减速器带动转子加速。
- **六轴臂的笛卡尔阻抗**，在工具上规定刚度（沿搅拌方向软、垂直方向硬），需要在控制频率下计算 $$\mathbf J(\mathbf q)$$。那时就是引入 Pinocchio 的合适时机。
- **变阻抗**：任务中改变 $$\mathbf K$$（自由空间硬、接触时软）只有在变化缓慢或能量有界时才能保持无源性，见下文 Ferraguti 等人的工作。

## 10. 练习
{: #exercises}

1. 由 (4.7)，J3（prep 下 $$I \approx 0.014$$ kg·m²）在 $$K = 25$$ N·m/rad 时临界阻尼需要多大的 $$D$$？与配置中的 1.0 比较。
2. J4 关节侧刚度 8 N·m/rad，驱动器 `kp` 寄存器收到的值是多少？
3. $$K = 0$$、$$D = 1.5$$、$$\alpha = 0.7$$ 时，要让 J2 以 0.3 rad/s 运动需要多大的推力矩？如果真实 $$F_c$$ 是 0.8 N·m 而不是 0.91，会有什么变化？
4. 证明：如果 J3 的重力模型偏大 10 %，松手后前臂会向上漂而不是向下。拖动日志中哪一次测试出现了相反的情况？
5. 解释为什么拦截时用刚性保持增益并取 $$q_t = q$$，而不是把目标直接跳到范围端点。

## 参考文献
{: #references}

- N. Hogan, "Impedance control: an approach to manipulation, parts I–III", *ASME Journal of Dynamic Systems, Measurement, and Control* 107(1), 1985.
- B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009，第 9 章（力控制）。
- K. M. Lynch, F. C. Park, *Modern Robotics*, 2017，11.6–11.7 节（阻抗与导纳控制）。
- A. Albu-Schäffer, C. Ott, G. Hirzinger, "A unified passivity-based control framework for position, torque and impedance control of flexible joint robots", *International Journal of Robotics Research* 26(1), 2007.
- F. Ferraguti, C. Secchi, C. Fantuzzi, "A tank-based approach to impedance control with variable stiffness", *IEEE ICRA*, 2013.
- [MAB 驱动模式与控制方程](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/MD/motion.html) · [md_node ROS 2 接口](https://mabrobotics.github.io/MD80-x-CANdle-Documentation/CANdle_ROS2/md-node/overview.html)
