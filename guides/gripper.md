---
layout: handbook
lang: en
translation_key: gripper
title: Gripper
nav_title: "Gripper"
summary: The two-finger gripper at the wrist. How one servo moves both fingers, what it is built from and where the design stands.
section: Robot reference
subgroup: components
nav_order: 6.2
permalink: /guides/gripper/
widget: gripper-viewer
---

**Electrical integration update (11 Dec 2026):** The proposed [six-axis electrical architecture](../electrical-architecture/) replaces the Uno integration plan with STM32 Nucleo and adds 12 Velostat tactile channels plus a wrist RGB camera. The earlier CAD and Uno bench test below remain historical references.

One positional servo in the central housing drives both fingers. The servo turns a crank; two middle links push the slider connectors outwards or inwards, and each finger rides on two carriages along a pair of parallel MGN7 linear rails. The arm connector bolts the whole unit to the wrist. Peiyu finished the CAD on 5 Dec 2026; the parts are not printed yet.

Wiring the servo to an Arduino Uno and jogging it on the bench is a separate tutorial: [Gripper servo bench test](../gripper-servo/).

| Item | Status |
| --- | --- |
| CAD | complete, 5 Dec 2026 (pin joints of the middle links were the last open item on 4 Dec) |
| Printing | next, once the parts to print are confirmed (board item *Print gripper components*) |
| Bench test | [servo bench test](../gripper-servo/), sections 3–4, after printing |
| ROS integration | planned: a gripper node owns the Uno's serial port ([section 5 of the bench test](../gripper-servo/#bridge)) |

## 1. How it moves
{: #motion}

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1920" height="1080" aria-label="The finished gripper CAD: edges, hidden lines and shaded views from above and at an angle, an exploded view, the fingers on their linear guides, then the gripper on the arm" poster="{{ '/assets/gripper-cad-2026-12-05.jpg' | relative_url }}">
      <source src="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/gripper-cad-2026-12-05.mp4' | relative_url }}">Gripper CAD, 5 Dec</a>
    </video>
  </div>
  <figcaption><b>The finished gripper CAD, 5 Dec.</b> From above and at an angle (edges, hidden lines, shaded), an exploded view in assembly order, the fingers on their two linear guides, then the gripper on the arm. Steps 01–05, 07 and 08 are cut from Fusion screenshots; the exploded view (06) is rendered from the STEP export. 18 s, no sound.</figcaption>
</figure>

The crank and links form a slider-crank on each side: the crank angle sets how far the slider connectors sit from the centre, so finger travel per degree of servo rotation is not constant. That is why the bench test calibrates opening against pulse width with a table rather than one scale factor.

## 2. Take it apart
{: #model}

The model below is the STEP export, in the browser. It has 110 parts: 33 designed or bought parts and 77 screws and nuts. Each of the four pin joints is a shoulder screw (MSB04-10) with a thrust bearing (5909K1) and a bronze bushing; hover their rows in the parts list to find them.

<figure class="tfig gview-fig">
  <div class="gview" data-model="{{ '/assets/gripper-model' | relative_url }}"></div>
  <figcaption><b>Gripper model, 5 Dec.</b> Explode it with the button or the slider. The parts come off in assembly order: screws, arm connector, fingers, crank and linkage with the pin joints, slider connectors, and last the carriages slide off the rails. Geometry from the Fusion STEP export (1.6 MB), loaded when you scroll here.</figcaption>
</figure>

## 3. Views
{: #views}

<figure class="tfig carousel" data-carousel>
  <div class="carousel-track">
    <div class="carousel-slide"><a href="{{ '/assets/gripper-angled-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-angled-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="Angled view, shaded"></a><p class="carousel-cap">Angled view, shaded</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-exploded-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-exploded-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="Exploded view, rendered from the STEP export"></a><p class="carousel-cap">Exploded view, rendered from the STEP export</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-top-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-top-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="From above: housing, servo and the slider connectors"></a><p class="carousel-cap">From above: housing, servo and the slider connectors</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-xray-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-xray-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="X-ray: crank, links and pin joints inside"></a><p class="carousel-cap">X-ray: crank, links and pin joints inside</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-fingers-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-fingers-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="The fingers on the two linear guides"></a><p class="carousel-cap">The fingers on the two linear guides</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-on-arm-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-on-arm-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="On the arm"></a><p class="carousel-cap">On the arm</p></div>
    <div class="carousel-slide"><a href="{{ '/assets/gripper-on-arm-top-2026-12-05.jpg' | relative_url }}"><img src="{{ '/assets/gripper-on-arm-top-2026-12-05.jpg' | relative_url }}" width="1600" height="1000" loading="lazy" alt="On the arm, from above"></a><p class="carousel-cap">On the arm, from above</p></div>
  </div>
  <figcaption><b>Views of the finished CAD, 5 Dec.</b> Swipe, use the arrows or the dots; select a picture to open it at full size.</figcaption>
</figure>


## 4. Parts
{: #parts}

| Group | Parts | Qty |
| --- | --- | --- |
| Mount | arm connector, servo bracket | 1 + 1 |
| Drive | servo with servo plate, crank arm | 1 + 1 |
| Guides | linear rail MGN7R, carriage MGN7C | 2 + 4 |
| Linkage | slider connector, middle link | 2 + 2 |
| Pin joints | shoulder screw MSB04-10, thrust bearing 5909K1, bronze bushing | 4 each |
| Fingers | finger base, middle layer, pad | 2 each |
| Fasteners | socket head screws ISO 4762 M2 to M4 (59), M3 nuts ISO 4032 and lock nuts ISO 7040 (18) | 77 |
