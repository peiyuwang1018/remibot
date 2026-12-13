---
layout: handbook
lang: en
translation_key: dual-camera-perception
title: Dual-camera perception
nav_title: "Dual-camera perception"
section: Robot reference
subgroup: features
nav_order: 6.7
permalink: /guides/dual-camera-perception/
summary: D435i RGB-D, Microdia optics, ROS 2 Humble C++ perception, benchmarks, recovery and physical acceptance.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>In this chapter</strong>Camera roles, acquisition, calibration tools, point clouds, ROS interfaces and simulated mounting.</li>
<li class="cm-code"><strong>Code</strong><code>perception/</code>, <code>gripper_camera/</code>, <code>src/remibot_perception/</code>, <code>src/remibot_perception_cpp/</code></li>
<li class="cm-next"><strong>Next</strong>Stationary physical acceptance.</li>
</ul>

**Contributor** Junjie Tang · **Campaign** December 2026 · **Development branch** `feat/camera`

**Phase 1 software milestone.** Software implementation and synthetic validation completed. Stationary physical hardware acceptance remains pending.


## 1. Architecture
{: #architecture}

The camera code is published as [`546bc14` on `feat/camera`](https://github.com/peiyuwang1018/remibot/commit/546bc14d755e48584e8528649313e9401b72bd3e), based on the six-axis commit `8bff0d5`. The external D435i observes the workspace in RGB-D (eye-to-hand); the Microdia observes the gripper's local working area in RGB (eye-in-hand). The existing six-axis URDF and MoveIt configuration are preserved. MuJoCo builds a camera scene from the installed URDF.

| Layer | Responsibility |
| --- | --- |
| `perception/` | RealSense RSUSB acquisition, alignment, stereo IR viewer and emitter controls, colored cloud, cropping, filtering, PLY capture, depth and plane evaluation |
| `gripper_camera/` | Stable V4L2 device selection, operating profile, exposure and image controls, focus and FOV evaluation, pinhole/fisheye calibration and optional rectification |
| `src/remibot_perception/` | Physical and simulated ROS 2 publishers, timing, optical TF, mounting evaluation, RViz and Qt previews |
| `src/remibot_perception_cpp/` | Composable capture and processing, native JPEG, RGB-D, configurable AI resize, diagnostics and automatic recovery |

The [C++ package](https://github.com/peiyuwang1018/remibot/tree/feat/camera/src/remibot_perception_cpp) runs under ROS 2 Humble. The shared component container uses intra-process communication (IPC) for local consumers. Acquisition and processing workers own a one-frame replacement queue per camera. Use the split layout to isolate a full camera process crash. Per-camera diagnostics and bounded retries expose and recover supported source failures. Robot control and safety run in separate processes.

<figure>
  <img src="{{ '/assets/remibot6-camera-phase1.png' | relative_url }}" alt="Camera acquisition, C++ processing and external ROS 2 consumers" loading="lazy" decoding="async">
  <figcaption>The C++ camera container publishes standard ROS topics. Source recovery stays local to each camera. External Python AI uses DDS.</figcaption>
</figure>


## 2. Hardware and geometric baseline
{: #hardware}

| Check | Observed result |
| --- | --- |
| D435i, 640×480 RGB-D | 1,800 frames per stream in 60.030 s, 29.99 FPS |
| Microdia, 1920×1080 MJPEG | 29.77 FPS alone, 29.78 FPS in the 60 s dual run |
| D435i during dual capture | 29.98 FPS per stream; no sequence gaps or disconnects in that run |
| Microdia operating profile | Manual 10 ms exposure, fixed frame rate, 50 Hz, auto white balance |
| Open3D viewer | 29.54 cloud FPS, 18.79 display updates/s in a 62.86 s test |

The RealSense USB bus is passed into Docker with the RSUSB backend; the Microdia uses its V4L2 capture node. Earlier USB protocol failures recovered after reconnecting, but their cause is not isolated. A later ROS restart again failed; see §5.

The point cloud is in the RGB optical frame, in meters. A depth gate and corrected view framing remove the misleading tiny-scene display caused by extreme depth returns. A single view captures visible surfaces, not hidden geometry. Nonzero depth is not a guarantee of accuracy.

## 3. Evaluation and calibration
{: #calibration}

The preliminary D435i run compared raw, spatial and temporal processing. Replaying the librealsense spatial sweeps with stepwise integer rounding matched all 14 saved frames. Keeping fractional values substantially reduced the positive shift. At 200 mm, Microdia had the strongest observed focus score among the tested checkpoints. The preliminary fisheye fit scored 0.235 px on its original held-out set and about 1.16 px on 23 additional views. Full-field coverage, physical FOV and adjusted focus require further captures.

## 4. ROS and virtual mounts
{: #integration}

| Topic | Data |
| --- | --- |
| `/external_camera/color/image_raw` | RGB |
| `/external_camera/depth/image` | Native axial depth, 32FC1 meters |
| `/external_camera/aligned_depth/image` | RGB optical axial depth, 32FC1 meters |
| `/external_camera/points` | Colored PointCloud2 |
| `/gripper_camera/color/image_raw` | Gripper RGB |
| `/gripper_camera/rectified/image_rect` | Optional calibrated image |
| `/gripper_camera/color/image_raw/compressed` | Native MJPEG opt-in |
| `/gripper_camera/ai/image_raw` | Configurable AI image |
| `/camera_diagnostics`, `/perception_health` | Camera and aggregate diagnostics |

Each image has adjacent CameraInfo and timing topics. Source clock domains are retained, ROS stamps are mapped consistently, and stale frames are discarded. Independent RGB streams are approximately paired (40 ms tolerance), not hardware synchronized. Simulation uses a shared clock, domain 46; nominal-frame mode uses 47. Physical mounting TF requires measured extrinsics; nominal simulation values are rejected by the physical loader.

| Selected simulation mount | XYZ (m) | RPY (rad) | Evaluation |
| --- | --- | --- | --- |
| External, `base_link` | [0.75, -0.45, 0.62] | [0, 0.77235, 2.35619] | 77.9% workspace rays clear; pick 93.8%, place 79.0% |
| Gripper, `gripper_base` | [0.072, 0, 0.066] | [0, 0.82068, 0] | 28.1 mm assumed-envelope clearance; TCP visible in 6/9 samples; target distance 113–136 mm |

These are simulation-only candidates. The virtual gripper assumes 50° vertical FOV; full closure substantially occludes the target. Bracket, cable and physical focus checks remain necessary.

<figure>
  <a href="{{ '/assets/remibot6-camera-mounts.png' | relative_url }}"><img src="{{ '/assets/remibot6-camera-mounts.png' | relative_url }}" alt="MuJoCo overview, external camera and gripper camera in the pick and place poses" loading="lazy" decoding="async"></a>
  <figcaption>MuJoCo pick and place poses. The columns show the overview, external RGB, and gripper RGB. Yellow marks the TCP and green marks the target surface.</figcaption>
</figure>

## 5. Checks and limits
{: #checks}

The 12 s physical ROS test with IR enabled received D435i RGB 17.28 FPS, aligned depth 17.50 FPS, cloud 4.81 Hz and Microdia RGB 28.11 FPS. The absolute p95 RGB pair timestamp difference was 33.57 ms. A later D435i restart stalled with UVC errors −110 and −71; the optimized alignment path passed synthetic and simulation checks but needs a physical rerun. Simulation received external RGB 10.71 FPS, depth 11.98 FPS, gripper RGB 11.72 FPS and cloud 4.75 Hz. Exact-stamp TF checks confirmed fixed external and moving gripper frames.

### Phase 1 synthetic software results

| Metric | Result |
| --- | --- |
| Native 1080p MJPEG | 30.02–30.03 FPS at about 1.88 MB/s for the generated fixture |
| Raw 1080p RGB | 28.22–29.50 FPS to Python, 29.20–29.60 FPS to C++ |
| JPEG decode | 14.3–14.9 ms P95 |
| 30-minute soak | Four image streams exceeded 28 FPS in all 60 windows with median camera-process RSS of 109 MiB |
| Recovery | Injected gripper faults recovered in shared, split and hybrid layouts while the external source kept streaming |
| Regression | Seven C++ unit tests, three ROS graph tests and five Python interface tests passed. MuJoCo timing, TF and cloud geometry checks passed |

Real MJPEG bandwidth depends on camera encoding and scene content. Physical dual-camera throughput, MJPEG compatibility and bandwidth, USB replug recovery, long-duration hardware stability and exposure synchronization remain open.


## 6. Reproduce
{: #launch}

Build both perception packages in the sourced Humble lab workspace. The C++ command below uses generated input with the recommended shared layout. The Python launch remains available for physical use and MuJoCo. Follow the stationary acceptance procedure before running the physical C++ workload.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select remibot_perception remibot_perception_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=synthetic \
  layout:=shared ipc:=true executor:=single
```

```bash
./scripts/run_gripper_camera.sh
ros2 launch remibot_perception cameras.launch.py
ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=frames rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=evaluate
```

Source documentation on [feat/camera](https://github.com/peiyuwang1018/remibot/tree/feat/camera): [Docker](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/realsense_docker.md), [RGB-D](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/rgbd_perception.md), [point cloud](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/point_cloud.md), [depth evaluation](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/depth_evaluation.md), [gripper camera](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/gripper_camera.md), [ROS integration and mounting views](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/ros_camera_integration.md).

[Physical evaluation (English)](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/dual_camera_evaluation_report.md) · [中文物理评估](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/dual_camera_evaluation_report_CN.md) · [Software milestone notes](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_phase1_release_notes.md) · [Architecture and ROS interfaces](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_architecture.md) · [Performance and reliability](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_phase1_final_report.md) · [Benchmark commands](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_benchmark_protocol.md) · [Stationary physical acceptance](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_physical_validation.md)
