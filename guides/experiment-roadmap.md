---
layout: handbook
lang: en
translation_key: experiment-roadmap
title: Experiment roadmap
section: Project
subgroup: current
nav_order: 20
permalink: /guides/experiment-roadmap/
legacy: experiment-roadmap
summary: Track the work from the five-axis baseline, on the arm and in simulation, to the first learned policy and the semester demo.
---

Each milestone states what it is for, the evidence that closes it and the board tasks behind it. Select a node on the map to jump to its milestone.

{% include roadmap.html %}

### Dual-camera perception roadmap

| Phase | Status |
| --- | --- |
| 0 — Preliminary camera evaluation | Completed |
| 1.0 — C++ composable perception | Software completed |
| 1.1 — Data-path optimization | Software completed |
| 1.2 — Reliability and recovery | Software completed |
| 1.3 — Physical acceptance | Pending |
| 2 — Optical and mounting optimization | Planned |
| 3 — Simulation and real camera model consistency | Planned |
| 4 — Physical robot integration | Planned |
| 5 — Hand-eye calibration | Planned |
| 6 — Vision-based manipulation and embodied AI | Planned |

Phase 1.3 covers stationary dual-camera throughput, native MJPEG bandwidth and decoder compatibility, USB replug recovery, long-duration operation and exposure synchronization. Physical focus adjustment, full-field calibration, camera mounting, camera-to-robot extrinsics and final grasp accuracy remain on the later roadmap. [Dual-camera guide](../dual-camera-perception/#checks)
