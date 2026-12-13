# Remibot6 Phase 1 final report

## Decision

The perception software is ready for **stationary physical acceptance**. It supports demand-gated RGB, native MJPEG and reduced-size AI products. It detects unavailable sources, retries within a configured budget, and isolates supported source faults in software. Hardware acceptance remains a prerequisite for Phase 2 mechanical mounting work. Neither physical camera was enumerated during Phase 1.1–1.2 validation.

The recommended starting launch is the shared C++ container with IPC enabled, the single-threaded executor for management callbacks, dedicated camera capture and processing workers, and demand-driven products. Use split layout if isolating a complete camera process crash takes priority. Use the existing Python launch as fallback. Motion execution, safety and actuators remain outside these camera launches.

## Architecture evolution

| Original Python / Phase 1 | Phase 1.1–1.2 |
|---|---|
| Python hardware reference and MuJoCo simulation. SDK alignment, RGB-axis correction and full-grid cloud generation followed by stride in the original Python path | Preserve the Python and MuJoCo paths. C++ retains the RGB-axis correction and applies cloud stride/crop before packing |
| Phase 1 composable C++ nodes, IPC, one-slot queues and optional processing | Reuse the same ownership model and standard ROS interfaces. Add demand-driven Microdia decoding, native JPEG, read-only consumer benchmark modes and profile-based launches |
| One C++ source fault stopped its worker until the node was restarted | Source-local recovery with explicit state, capped backoff, timeout and timestamp validation. Graph health detects a missing heartbeat. Clear session-specific workers, SDK frames, filter history and handles before reopen |
| ROS transport, simulation and software checks were available | Add controlled external C++/Python reader trials, subscriber load and reconnect tests, three layout fault tests and continuously recorded soak windows |

[Architecture and ROS interfaces](perception_architecture.md) · [Fault recovery](perception_fault_recovery.md)

## Confirmed costs and optimization effects

- For the generated full-resolution typed RGB trials, JPEG decode was the largest separately timed stage, with source-window P95 around **14.3–14.9 ms**. RGB initialization cost roughly **0.66–0.99 ms** and the timed ROS image publish call cost **4.21–4.53 ms**. These measurements do not separate serialization from middleware work.
- Native passthrough delivered **30.02–30.03 FPS at 1.88 MB/s** in two trials while skipping decode and encode. Re-encoding the same generated input used **71.80–74.57%** of one logical CPU core in the publisher process tree versus **1.19%** for native passthrough. An external consumer requiring pixels still has to decode. Payload and codec costs will vary with real scenes and camera encoding.
- Full-resolution external RGB in the current single-camera cases delivered **28.22–29.50 FPS** to Python and **29.20–29.60 FPS** to C++. The experimental 640 × 360 stream delivered **28.98–29.35 FPS** at about **20 MB/s**. The acquisition profile stayed 1920 × 1080. The output-size tests verify pixel geometry for all five sizes. Resize cost depends on scale ratio and kernel.
- The combined Phase 1 standalone result was reproduced at **11.77–13.29 FPS** for Microdia at 64 MiB container shared memory. The old binary delivered **20.55–21.64 FPS** at 512 MiB. The current standalone runs at 512 MiB still ranged from **9.66 to 25.02 FPS**, while current composition without IPC delivered **27.59–27.99 FPS** for gripper RGB in the same all-streams benchmark. Delivery is sensitive to workload, process topology and transport conditions. These results do not isolate one middleware fault.
- IPC was confirmed for internal const-shared consumers while external readers were active. The paired IPC on/off test measured **218/218** internal IPC observations with IPC on and **0/218** with IPC off. Explicit UDP-only and UDP plus SHM profiles were exercised. Keep the existing middleware until representative physical measurements support a change.

[Microdia distribution and known limits](microdia_data_path_optimization.md) · [CSV and JSON evidence](assets/perception_phase12/benchmarks/)

## Reliability and regression evidence

All three deployment layouts recovered from the injected gripper faults while the external source continued streaming. Each ran through ten recovery attempts and four successful sessions, including recovery from its initial injected open failure. The invalid JPEG, stale frame and timestamp rejection counters increased as expected. Tests cover retry exhaustion, unloading and reloading a component, and missing-source health expiry. A slow external Python callback showed that ages can rise downstream of a source-side bounded queue. Resource and latency results are recorded per workload.

The completed **30-minute synthetic soak** included a 10-minute checkpoint, external RGB, two depth streams, cloud and a 640 × 360 AI image. Every image stream delivered at least 28 FPS in every window, with **28.08–29.73 FPS** for external RGB and **29.23–29.83 FPS** for the gripper AI image. Both cameras stayed streaming with no observed timestamp reordering. The camera process had a median RSS of **109 MiB** and no sustained growth. Physical USB, replug and exposure checks remain pending. [Reliability results](perception_reliability.md#long-duration-synthetic-stability) · [Soak summary](assets/perception_phase12/benchmarks/soak_summary.json)

The Humble perception, console and bringup builds passed. **Ten C++ package tests** passed, comprising seven C++ tests and three graph tests. The **five existing Python interface tests** passed. The retained MuJoCo probe passed exact-stamp pairing, optical TF and cloud-depth consistency checks. [Regression log](assets/perception_phase12/benchmarks/humble_final_tests.log) · [Console and bringup build](assets/perception_phase12/benchmarks/humble_bringup_build.log) · [MuJoCo evidence](assets/perception_phase12/benchmarks/sim/probe.json)

## Acceptance and rollout

| Target | Status |
|---|---|
| About 30 FPS generated acquisition | Observed in the tested software workloads |
| At least 28 FPS at the intended downstream subscriber | Observed in several raw single-camera, native JPEG and reduced-size cases. The full all-streams gripper case and artificial slow or contended cases can miss it. Physical acceptance pending |
| Bounded queues and no unexplained memory growth | One-slot source handoff with replacement. Synthetic soak and resource logs document observed stability |
| Explicit failure and supported recovery | Passed injected initialization, invalid, stale, time regression, stall, exception and disconnect cases, plus retry exhaustion |
| Correct standards geometry | Passed CameraInfo scale, depth axis, invalid mask and cloud reprojection tests. Physical calibration and TF still require the stationary bench checks |
| Physical operations | Pending on D435i and Microdia. Keep the Python fallback ready |

The next step is a camera-only physical run with fixed USB topology and exposure, followed by matched Python and C++ subscriber comparisons, repeated starts, replug trials and long-duration stability. Keep the robot stationary and use an optical timing event to measure exposure offset independently of ROS header pairing. These checks should be complete before Phase 2 mounting work begins. [Physical acceptance and pass/fail criteria](perception_physical_validation.md)

## Reproduction and rollback

[Benchmark protocol](perception_benchmark_protocol.md) contains exact Docker, build, synthetic distribution, soak, simulation and rollback commands. With the current Humble overlay sourced inside the camera-only test container, a representative generated launch is:

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=synthetic \
  workspace:=/repo layout:=shared ipc:=true executor:=single
```

For physical use after validation, select `source:=physical` and the verified device identifiers. To roll back, stop the C++ launch first and start `ros2 launch remibot_perception cameras.launch.py mode:=physical workspace:=/repo` with that camera path. The Python simulation launch and camera evaluation workflow remain available. No original data, physical calibration files, robot geometry or control packages were modified.
