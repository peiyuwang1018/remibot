---
layout: handbook
lang: zh-CN
translation_key: gripper
title: 夹爪
nav_title: "夹爪"
summary: 腕部的两指夹爪：一个舵机如何带动两根手指，由哪些零件组成，设计进行到哪一步。
section: Robot reference
subgroup: components
nav_order: 6.2
permalink: /guides/gripper_CN/
widget: gripper-viewer
---

**电气集成更新（2026-12-11）：** 新的[六轴电气架构](../electrical-architecture_CN/)采用 STM32 Nucleo 替代 Uno 集成方案，并增加 12 路 Velostat 触觉及夹爪 RGB 相机。以下 CAD 与 Uno 台架教程保留作为历史参考。

中间壳体里的一个位置舵机同时驱动两根手指。舵机带动曲柄转动，两根中间连杆把滑块连接件向外推或向内拉；每根手指装在两个滑块上，沿一对平行的 MGN7 直线导轨滑动。手臂转接件把整个夹爪固定在腕部。Peiyu 在 2026 年 12 月 5 日完成了 CAD，零件还没有打印。

舵机接到 Arduino Uno 并在台架上点动，是另一篇教程：[夹爪舵机台架测试](../gripper-servo_CN/)。

| 项目 | 状态 |
| --- | --- |
| CAD | 已完成，2026-12-05（12 月 4 日最后未完成的是中间连杆的铰点） |
| 打印 | 下一步，确认要打印的零件后开始（看板任务*打印夹爪零件*） |
| 台架测试 | 打印后按[舵机台架测试](../gripper-servo_CN/)第 3–4 节进行 |
| ROS 接入 | 规划中：由夹爪节点独占 Uno 的串口（见[台架测试第 5 节](../gripper-servo_CN/#bridge)） |

## 1. 运动方式
{: #motion}

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1920" height="1080" aria-label="完成的夹爪 CAD：俯视和轴测的边线、隐藏线与着色显示，爆炸图，手指在直线导轨上，然后是装在机械臂上的夹爪" poster="{{ '/assets/gripper-cad-2026-12-05.jpg' | relative_url }}">
      <source src="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}">12 月 5 日夹爪 CAD</a>
    </video>
  </div>
  <figcaption><b>12 月 5 日完成的夹爪 CAD。</b>俯视和轴测两个视角（边线、隐藏线、着色），按装配顺序炸开的爆炸图，手指与两条直线导轨，然后是装在机械臂上的夹爪。01–05、07、08 由 Fusion 截图剪辑，06 爆炸图由导出的 STEP 渲染；18 秒，无声音。</figcaption>
</figure>

两侧的曲柄和连杆各构成一个曲柄滑块机构：曲柄转角决定滑块连接件离中心的距离，所以舵机每转一度，手指移动的距离并不固定。这也是台架测试用对照表、而不是单一比例系数来标定开度与脉宽关系的原因。

## 2. 拆开看看
{: #model}

下面是导出的 STEP 模型，可以在浏览器里旋转、拆开。整个夹爪共 110 个零件：33 个设计件和外购件，77 个螺钉和螺母。四个铰点各由一个轴肩螺钉（MSB04-10）、一个推力轴承（5909K1）和一个铜衬套组成；在零件清单里悬停对应的行就能找到它们。

<figure class="tfig gview-fig">
  <div class="gview" data-model="{{ '/assets/gripper-model' | relative_url }}"></div>
  <figcaption><b>夹爪模型，12 月 5 日。</b>用按钮或滑条把它炸开。零件按装配顺序依次拆下：先是螺钉，然后是手臂转接件、手指、曲柄和带铰点的连杆、滑块连接件，最后滑块沿导轨滑出。几何来自 Fusion 导出的 STEP（1.6 MB），滚动到这里时才加载。</figcaption>
</figure>

## 3. 各视角
{: #views}

<figure class="tfig carousel" data-carousel>
  <div class="carousel-track">
    <div class="carousel-slide"><a href="{{ '/assets/gripper-angled-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-angled-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="轴测着色视图"></a><p class="carousel-cap">轴测着色视图</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-exploded-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-exploded-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="爆炸图，由导出的 STEP 渲染"></a><p class="carousel-cap">爆炸图，由导出的 STEP 渲染</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-top-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-top-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="俯视：壳体、舵机和滑块连接件"></a><p class="carousel-cap">俯视：壳体、舵机和滑块连接件</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-xray-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-xray-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="透视：内部的曲柄、连杆和铰点"></a><p class="carousel-cap">透视：内部的曲柄、连杆和铰点</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-fingers-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-fingers-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="两根直线导轨上的手指"></a><p class="carousel-cap">两根直线导轨上的手指</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-on-arm-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-on-arm-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="装在机械臂上"></a><p class="carousel-cap">装在机械臂上</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-on-arm-top-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-on-arm-top-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="装在机械臂上，俯视"></a><p class="carousel-cap">装在机械臂上，俯视</p></div>
  </div>
  <figcaption><b>完成的 CAD 各视角，12 月 5 日。</b>可滑动，或用箭头和圆点切换；点击图片查看原尺寸。</figcaption>
</figure>


## 4. 零件
{: #parts}

| 分组 | 零件 | 数量 |
| --- | --- | --- |
| 安装 | 手臂转接件、舵机支架 | 1 + 1 |
| 驱动 | 舵机（含舵机板）、舵机曲柄 | 1 + 1 |
| 导向 | 直线导轨 MGN7R、导轨滑块 MGN7C | 2 + 4 |
| 连杆 | 滑块连接件、中间连杆 | 2 + 2 |
| 铰点 | 轴肩螺钉 MSB04-10、推力轴承 5909K1、铜衬套 | 各 4 |
| 手指 | 手指底座、中间层、指垫 | 各 2 |
| 紧固件 | 内六角螺钉 ISO 4762 M2–M4（59 个），M3 螺母 ISO 4032 与防松螺母 ISO 7040（18 个） | 77 |
