# Remibot6 Dual-Camera Perception — Phase 1 Software Milestone

**December 2026 campaign · Junjie Tang**

Software implementation and synthetic validation completed. Stationary physical hardware acceptance remains pending.

- **Preliminary physical evaluation.** The 60-second standalone dual-device run measured 29.98 FPS per D435i RGB and depth stream and 29.78 FPS from Microdia. The D435i-only run measured 29.99 FPS per stream. The saved depth captures reproduced the observed spatial-filter bias through repeated integer rounding. Microdia's strongest observed focus checkpoint was 200 mm. The fisheye fit is a preliminary baseline with sparse full-field coverage. [English report](dual_camera_evaluation_report.md) · [中文报告](dual_camera_evaluation_report_CN.md) · [Evidence and inventory](../data/camera_evaluation_summary/README.md)
- **Phase 1 software.** ROS 2 Humble C++ components provide demand-driven RGB-D, native Microdia MJPEG, full-size RGB and scaled AI outputs with matching intrinsics. Bounded queues, camera-local retry and aggregate health support shared and split deployments. The Python hardware reference and MuJoCo camera workflows remain available. [Architecture](perception_architecture.md) · [Fault recovery](perception_fault_recovery.md)
- **Software evidence.** Synthetic native 1080p MJPEG delivered 30.02–30.03 FPS at 1.88 MB/s for the test fixture. Current full-resolution RGB delivered 28.22–29.50 FPS to Python and 29.20–29.60 FPS to C++. JPEG decode P95 was 14.3–14.9 ms. Four image streams exceeded 28 FPS in all 60 windows of the 30-minute soak, with median process RSS of 109 MiB. Shared, split and hybrid layouts recovered from injected faults. [Final report](perception_phase1_final_report.md) · [Reproduction commands](perception_benchmark_protocol.md)
- **Release verification.** The Humble build passed, with seven C++ unit tests, three ROS graph tests and five Python interface tests passing. The existing optics and depth evaluation suite passed 13 tests in the lab point-cloud environment. The retained MuJoCo evidence covers exact-stamp pairing, optical TF and depth-to-cloud geometry. [Release test log](assets/perception_phase12/benchmarks/humble_milestone_tests.log) · [Evaluation test log](assets/perception_phase12/benchmarks/humble_evaluation_tests.log)

## Roadmap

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

Phase 1.3 measures physical dual-camera throughput, native MJPEG decoder compatibility and bandwidth, USB replug recovery, long-duration hardware stability and exposure synchronization. Physical lens adjustment, full-field calibration, camera mounting, camera-to-robot extrinsics and grasping accuracy remain open on the later roadmap. [Stationary physical protocol](perception_physical_validation.md)
