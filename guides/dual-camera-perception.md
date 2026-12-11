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
summary: External RGB-D and gripper RGB, camera diagnostics, optical calibration, ROS 2 timing and virtual mounting on the six-axis arm.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>In this chapter</strong>Camera roles, acquisition, calibration tools, point clouds, ROS interfaces and simulated mounting.</li>
<li class="cm-code"><strong>Code</strong><code>perception/</code>, <code>gripper_camera/</code>, <code>src/remibot_perception/</code></li>
<li class="cm-next"><strong>Next</strong>Physical accuracy, focus and hand-eye calibration.</li>
</ul>

**Author:** Junjie Tang (dual-camera perception, camera evaluation and calibration tools, ROS 2 integration, and virtual mounting design)  
**Development date:** 2026-12-10 · **Branch:** `feat/camera`


## 1. Architecture
{: #architecture}

The camera code is published as [`546bc14` on `feat/camera`](https://github.com/peiyuwang1018/remibot/commit/546bc14d755e48584e8528649313e9401b72bd3e), based on the six-axis commit `8bff0d5`. The external D435i observes the workspace in RGB-D (eye-to-hand); the Microdia observes the gripper's local working area in RGB (eye-in-hand). The existing six-axis URDF and MoveIt configuration are preserved. MuJoCo builds a camera scene from the installed URDF.

| Layer | Responsibility |
| --- | --- |
| `perception/` | RealSense RSUSB acquisition, alignment, stereo IR viewer and emitter controls, colored cloud, cropping, filtering, PLY capture, depth and plane evaluation |
| `gripper_camera/` | Stable V4L2 device selection, operating profile, exposure and image controls, focus and FOV evaluation, pinhole/fisheye calibration and optional rectification |
| `src/remibot_perception/` | Physical and simulated ROS 2 publishers, timing, optical TF, mounting evaluation, RViz and Qt previews |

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

The D435i evaluation tool records depth bias, repeatability, coverage, plane residuals and point-to-point dimensions, with raw/filtered comparisons. The Microdia tool records focus trials, exposure and image quality, estimates FOV and compares pinhole and fisheye fits on held-out checkerboard observations. Raw and rectified geometry are exported separately. Synthetic tests validate calculations and GUI workflows, not physical accuracy. The lens model, focus range, physical FOV and intrinsic calibration remain to be measured.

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

## 6. Reproduce
{: #launch}

Start from the `feat/camera` worktree. Build `remibot_perception` in the sourced Humble workspace using the guide below. Close other camera viewers before physical launch. In simulation, `rviz:=true` opens RViz for the robot, optical axes and frusta, plus a separate Qt window for live RGB and depth.

```bash
./scripts/run_gripper_camera.sh
ros2 launch remibot_perception cameras.launch.py
ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=frames rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=evaluate
```

Source documentation on [feat/camera](https://github.com/peiyuwang1018/remibot/tree/feat/camera): [Docker](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/realsense_docker.md), [RGB-D](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/rgbd_perception.md), [point cloud](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/point_cloud.md), [depth evaluation](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/depth_evaluation.md), [gripper camera](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/gripper_camera.md), [ROS integration and mounting views](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/ros_camera_integration.md).
