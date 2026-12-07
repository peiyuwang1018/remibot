---
layout: handbook
lang: zh-CN
translation_key: tool-jog
title: 末端点动
nav_title: "末端点动"
section: Robot reference
subgroup: features
math: true
nav_order: 6.6
permalink: /guides/tool-jog_CN/
summary: 用手柄直接移动和转动夹爪，而不是一个一个关节地给量：怎样进入、每个键的作用、速度和安全限制、每个控制周期里逆解怎么算，以及五轴和六轴的区别。
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本章内容</strong>末端点动的操作、坐标系、速度与限制、逆解的每一步，以及在测试和仿真里检查到的结果。</li>
<li class="cm-code"><strong>相关代码</strong><code>remibot_console/cartesian_jog.py</code>、<code>remibot_console/kinematics.py</code>、<code>system_state_manager.py</code>、<code>kitchen_qt/joy_mapping.py</code></li>
<li class="cm-next"><strong>原理</strong><a href="../inverse-kinematics_CN/#jacobian">逆运动学 › 微分运动学与奇异性</a></li>
</ul>

关节点动是每个摇杆轴控制一个关节；末端点动则直接控制夹爪：推摇杆，夹爪就沿底座坐标平移，或者绕自身的轴转动，状态管理器每个周期把这个运动换算成各关节的目标。

| 项目 | 状态（2026-12-07） |
| --- | --- |
| 代码 | 在 `feat/six-axis` 分支上，尚未合入 `main` |
| 检查 | 单元测试（理想机械臂）和 MuJoCo 六轴模型闭环，结果见 [§7](#checks)；在 Legion 上读过手柄各轴的符号（方向键上、左为 +1） |
| 未做 | 在 mock 中把清单剩下的项测完（2026-12-07 第一次用手柄试，视频见下）；上实机（可先在五轴上试，只控制位置） |

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1920" height="1080" aria-label="六轴 mock 中的末端点动：上位机顶栏有青绿色的 MANUAL · TOOL JOG 和橙色的 jogged off PREP_POSE，3D 视图里有 TCP 读数和运动箭头，右边 RViz 中机械臂在锅旁" poster="{{ '/assets/tool-jog-mock-2026-12-07.jpg' | relative_url }}">
      <source src="{{ '/assets/tool-jog-mock-2026-12-07.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/tool-jog-mock-2026-12-07.mp4' | relative_url }}">六轴 mock 中的末端点动，12 月 7 日</a>
    </video>
  </div>
  <figcaption><b>第一次用手柄测试，Legion 上的六轴 mock，12 月 7 日。</b>左边上位机顶栏显示青绿色的末端点动和橙色的 <i>jogged off PREP_POSE</i>，3D 视图里有 TCP 读数和运动箭头；右边 RViz 显示 MoveIt fake hardware 上的机械臂。4 倍速播放（录制时已是 2 倍速，又加速一次），7.5 s，无声音。</figcaption>
</figure>

## 1. 进入和退出
{: #enter}

末端点动和关节点动的使用条件相同：MANUAL 模式，READY 下的 IDLE、PREP_POSE 或 OVER_POT，反馈新鲜，没有正在执行的移动。

1. 按 **Circle** 切到 MANUAL。
2. 按 **PS** 切到末端点动。上位机顶栏显示青绿色的 `Operation: MANUAL · TOOL JOG`（关节点动是琥珀色，AUTO 是蓝色；3D 视图右上角也有同样的标签），状态管理器的日志写 `Manual jog: tool`。
3. 推摇杆移动夹爪；松开后，驱动保持最后的目标。
4. 再按 **PS** 回到关节点动。

切换时两种点动都会清空，所以不会从上一次的目标突然接着走。

**回到姿态**：点动之后，机械臂已经不在状态名所指的姿态上，顶栏会多出 `jogged off PREP_POSE`（或 IDLE、OVER_POT）。再请求同一个状态，MoveIt 就把机械臂移回去：PREP_POSE 下用上位机的 **Back to Prep Pose** 或 △，IDLE 下用 ×（回 home），OVER_POT 下用 □（只在 AUTO）。其他姿态照常可以请求，从机械臂当前位置规划。搅拌和轨迹回放要等机械臂回到它们的起始姿态后才能开始。

## 2. 键位
{: #keys}

{% include joystick.html mode="tool" %}

## 3. 方向和坐标系
{: #frames}

| 输入 | 运动 | 坐标系 |
| --- | --- | --- |
| 左摇杆 上下 | 前进 / 后退 | 底座 `base_link` 的 x 轴 |
| 左摇杆 左右 | 偏航：向左推向左转 | 夹爪自身的 z 轴 |
| 方向键 上下 | 上升 / 下降 | 底座的 z 轴 |
| 方向键 左右 | 左移 / 右移 | 底座的 y 轴（向左为正） |
| 右摇杆 上下 | 俯仰：上推抬起夹爪前端 | 夹爪自身的 y 轴 |
| 右摇杆 左右 | 滚转：向右推时，从夹爪后面看顺时针转 | 夹爪自身的 x 轴（夹爪指向） |

方向键只有按下和松开两种状态，没有推多少的区别，所以升降和左右平移用固定的 3 cm/s；前进后退和三个转动在摇杆上，可以细调速度。按住 **L2** 张开夹爪，按住 **R2** 闭合，速度随扳机按下的深度变化，每个手指最快 2 cm/s。目前只有 mock 模式会真的动手指（MoveIt 的 `gripper_controller`），实机还没有夹爪驱动。扳机同时发出的按键（6、7）按全按处理；3D 视图会画出手指，读数里显示 `gripper … % open`。背键在末端点动里空着。这个手柄的背键和按下摇杆发的是同一个按键（11 和 12），所以六轴关节点动时按下摇杆也会转 J5。

平移用底座坐标：操作员站在机械臂旁边，“前进”总是同一个方向，与 J1 转到哪里无关。转动用夹爪自身的轴，所以“俯仰”始终是抬起或压低夹爪前端。转动的中心是 TCP，也就是两指垫中间（六轴；五轴是 `link5` 原点），所以转动时 TCP 位置不变，其余关节一起补偿。

没有转动输入时夹爪朝向保持不变；没有平移输入时 TCP 位置保持不变。

**在上位机里看**：3D 机械臂视图在 TCP 处画出末端坐标系，右下角显示它在 `base_link` 下的位置（mm）和滚转/俯仰/偏航（°）。末端移动时，沿平移方向画一个半透明的紫色箭头；转动时画出穿过末端的转轴（虚线）和绕它的橙色弧形箭头，方向按右手定则。读数会写出主要方向，例如 `moving 52 mm/s (mostly +x)`、`turning 29 deg/s (roll +)`。运动是从实测关节角估算的，所以 MoveIt 移动和轨迹回放时也会显示，而且显示的是机械臂实际怎么动，而不是摇杆要它怎么动。

<figure class="tfig ss26-single">
<a href="{{ '/assets/arm-view-tool-2026-12-07.png' | relative_url }}"><img src="{{ '/assets/arm-view-tool-2026-12-07.png' | relative_url }}" width="950" height="400" style="height:auto" alt="上位机里六轴机械臂的两个视图：左边夹爪向前移动，紫色箭头沿 +x，读数 moving 52 mm/s (mostly +x)；右边夹爪滚转，橙色虚线转轴沿夹爪指向，橙色弧形箭头，读数 turning 29 deg/s (roll +)。"></a>
<figcaption>六轴，上位机 3D 视图中的末端点动：前进（左摇杆上推）和滚转（右摇杆右推）。</figcaption>
</figure>

## 4. 速度和限制
{: #limits}

| 限制 | 值 | 说明 |
| --- | --- | --- |
| 平移速度 | 前进后退最快 5 cm/s；升降和左右 3 cm/s | 摇杆推到底；摇杆死区 15 % |
| 转动速度 | 最快 0.5 rad/s（约 29°/s） | 绕 TCP 转动常常更慢：整条手臂都要动，先碰到关节速度上限 |
| 关节速度 | 与关节点动相同：0.4 rad/s，最后一个关节 0.8 rad/s（2026-12-07 前为 0.3 和 0.6） | 超过时整步按比例缩小，方向不变 |
| 关节限位 | `motor_config*.yaml` 的软件限位，留 0.001 rad | 到限位的关节被锁住，其余关节重新求解 |
| 超前量 | 目标最多领先实测关节 0.15 rad | 与关节点动相同：被挡住的关节不会积累一个大跳变 |
| 最低高度 | TCP 不低于 `base_link` 以下 2 cm（离桌面约 3.5 cm） | 只限制下降；已经更低时不会把它往上推 |
| 奇异位形 | 接近时减速 | 见 [§5](#solver) |

和关节点动一样，**末端点动不检查碰撞**：它不知道桌上的物体、线缆和相机，也不检查手臂自身的碰撞。慢慢推，眼睛看着机械臂。

## 5. 每个周期做什么
{: #solver}

状态管理器每 50 ms 调用一次 `CartesianJog.step`：

1. **移动期望位姿。** 把摇杆和方向键换算成末端速度：平移 $$\mathbf v$$（底座坐标），转动 $$\boldsymbol\omega$$（夹爪坐标，再乘当前期望姿态换到底座坐标），积分得到期望的 TCP 位置和姿态。
2. **一步阻尼最小二乘逆解。** 在当前关节目标 $$\mathbf q$$ 处，用 URDF 算出 TCP 的雅可比 $$\mathbf J$$（6 × 关节数）和位姿误差 $$\mathbf e$$（位置差，以及姿态差的转动向量）。转动误差的权重是 0.1 m/rad，即 $$\mathbf W = \mathrm{diag}(1,1,1,0.1,0.1,0.1)$$，再对 $$\mathbf W\mathbf J = \mathbf U\boldsymbol\Sigma\mathbf V\T$$ 做 SVD：

   $$
   \Delta\mathbf q = \sum_k \frac{\sigma_k}{\sigma_k^2 + \lambda^2}\,\mathbf v_k\,\mathbf u_k\T\,\mathbf W\mathbf e,
   \qquad
   \lambda^2 =
   \begin{cases}
   0 & \sigma_{\min} \ge 0.015\\
   \left(1 - (\sigma_{\min}/0.015)^2\right)\cdot 0.01^2 & \sigma_{\min} < 0.015
   \end{cases}
   $$

   远离奇异位形时 $$\lambda = 0$$，这一步就是伪逆；接近奇异位形时阻尼逐渐加大，关节速度有界，手臂减速而不是突然甩动（原理见[逆运动学 › 数值 IK](../inverse-kinematics_CN/#numerical)）。
3. **限速、限位、超前量。** $$\Delta\mathbf q$$ 超过关节速度上限时整体按比例缩小；会越过限位的关节被锁住，从 $$\mathbf J$$ 里去掉对应的列再解一次；最后按超前量截断。
4. **防止积累。** 如果关节目标实际到达的位姿与期望位姿相差超过 5 mm 或 0.05 rad（被限位、奇异位形或超前量挡住了），期望位姿退回到实际到达的位姿。这样松开摇杆之后，手臂不会突然去追之前被挡住的那段运动。

第一次推摇杆时，目标从上一次发出的关节目标开始（如果它和实测相差不到 0.2 rad），否则从实测关节开始。这与关节点动相同，避免重力下垂变成一次向下的跳变。

**奇异位形在哪里。** 六轴上，J5 = ±90° 时 J4 和 J6 的轴线重合（腕部奇异），但这在 J5 的 ±52.5° 机械限位之外，机械臂到不了。剩下的是手臂伸直时位置方向的退化。正常工作姿态下 $$\mathbf W\mathbf J$$ 的最小奇异值约 0.03–0.05，J5 转到限位时也还有约 0.028，所以阻尼只在手臂接近伸直时才起作用。

## 6. 五轴和六轴
{: #five-six}

六轴有六个关节，末端位置和姿态的六个量都能独立控制。

五轴只有五个关节，做不到任意的六维运动。位置误差的权重是转动误差的十倍，所以**五轴优先保证位置**：

- 前后和上下：夹爪朝向基本不变。
- 横向平移：J1 必须转动，夹爪也跟着偏航（按住方向键 2 s，横移 38 mm，偏航约 16°）。
- 做不到的转动（比如保持位置的同时偏航）会被舍弃，夹爪停在原地。

## 7. 检查结果
{: #checks}

| 检查 | 结果 |
| --- | --- |
| 雅可比与数值差分 | 六轴和五轴在工作姿态下一致（误差 < 1e-5） |
| 正运动学 | 五轴 prep 的末端位置 (0.061, 0, 0.207) m，与旧手柄脚本用 `tf2_echo` 实测的 (0.060, 0, 0.205) m 相差不到 3 mm |
| 理想机械臂，六轴 | 每个输入只沿或绕自己的轴运动；另外两个方向的平移 < 2 mm，转动 < 0.5° |
| 速度和限位 | 偏航一直推到腕部限位：每一步都在关节速度和限位以内，最后报 `joint limit` |
| 超前量 | 机械臂不动时，目标不超过实测 0.15 rad |
| MuJoCo 六轴模型闭环（位置执行器，有重力） | 方向都对；串扰最多约 5 mm、1.2°，来自姿态变化时执行器下垂量的变化 |

单元测试在 `src/remibot_console/test/test_cartesian_jog.py`。

## 8. 改键和改参数
{: #change}

- **改键**：末端点动的键位是 `cartesian_jog.py` 开头的 `TOOL_JOG_INPUTS` 表，每个运动一行：用哪个轴、正负号、速度比例。方向反了就把那一行的 `+1` 改成 `-1`。按钮和轴的编号在 `kitchen_qt/joy_mapping.py`（PS 键是 `BTN_JOG_FRAME`）。改完代码，再改本手册的 [`_data/joystick.yml`]({{ site.repo_url }}/blob/gh-pages/_data/joystick.yml)，上面的示意图和表格会跟着更新。
- **夹爪**：`gripper_jog.py` 开头的 `GRIPPER_INPUTS` 和 `GRIPPER_SPEED`。
- **改速度和限制**：`cartesian_jog.py` 文件开头的常量，例如 `LINEAR_SPEED`、`ANGULAR_SPEED`、`FLOOR_Z`、`ROTATION_WEIGHT`。
- **想让“前进”沿夹爪指向而不是底座 x 轴**：在 `twist` 里把平移也换到夹爪坐标（乘当前姿态），是一处改动。

## 9. 代码位置
{: #code}

| 文件 | 内容 |
| --- | --- |
| `src/remibot_console/remibot_console/kinematics.py` | URDF 链的正运动学和几何雅可比（只用 numpy） |
| `src/remibot_console/remibot_console/cartesian_jog.py` | 摇杆到末端速度的映射、逆解步、限制 |
| `src/remibot_console/remibot_console/system_state_manager.py` | 切换点动方式（`_toggle_jog_frame`）、每 50 ms 调用（`_manual_jog_tick`）、在状态里发布 `manual_jog` |
| `src/remibot_console/remibot_console/gripper_jog.py` | L2/R2 到 `finger_left` 目标，发布在 `/arm/gripper_target`；mock 下由 `scripts/mock_drives.py` 转发 |
| `src/remibot_console/kitchen_qt/joy_mapping.py` | 按键编号 |
| `src/remibot_console/kitchen_qt/ui/widgets/arm_view.py` | 3D 视图里的末端坐标系、读数和运动箭头 |
| `src/remibot_console/kitchen_qt/ui/system_state_panels.py` | 顶栏显示 `TOOL JOG` |
