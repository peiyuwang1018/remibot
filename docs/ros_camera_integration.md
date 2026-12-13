# Remibot6 camera integration

The opt-in Humble C++ perception pipeline is available in
`remibot_perception_cpp`. See the [Phase 1 architecture](perception_architecture.md)
and [verification commands](perception_benchmark_protocol.md). The [Phase 1 final report](perception_phase1_final_report.md) covers native JPEG, recovery and hardware acceptance. The launch
examples below describe the Python reference and simulation workflows.

## Architecture

The camera integration branches from `feat/six-axis` at commit `8bff0d5`.
The ROS description is
`remibot_description/urdf/remibot6.urdf`. It originates in the Fusion STEP,
URDF and mesh pipeline on `origin/sim/il` and is imported by
`src/remibot_description/tools/import_sim_urdf.py`. The MoveIt Xacro in
`remibot6_moveit_config` includes that URDF and adds its existing
`ros2_control` configuration. `remibot_bringup` selects the six-axis
description and MoveIt packages with `arm:=6dof`. The robot state publisher
consumes the authoritative `/joint_states`. Revolute names are
`joint1` through `joint6`; the URDF has a mimic right finger and a fixed
TCP 124 mm along `gripper_base` +X.

The packaged console MJCF is the earlier five-axis visualization model.
The new package uses the same MuJoCo engine and the existing sim/il import
conventions for visual and collision geometry. It creates a camera scene
in memory from the unchanged, installed six-axis URDF. The scene uses the
sim/il tabletop datum, with the table 55 mm below the arm base, and adds
representative pick, place, and obstacle targets. It runs kinematic demo
poses for camera validation. Existing console and MoveIt entry points remain
available.

`remibot_perception` owns the camera ROS adapters, launch, TF, model
configuration, evaluation and diagnostics. The physical adapters import the
existing acquisition modules in the camera checkout. This keeps one version
of the Microdia operating settings, RGB-D registration and cloud projection.
The physical launch starts only camera nodes.

## Launch

In an existing Humble environment with the camera checkout mounted, build
the packages in an isolated install directory. This also works inside the
existing Docker image.

```bash
cd /root/kitchen_arm_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --build-base /tmp/ros6-build \
  --install-base /tmp/ros6-install \
  --packages-up-to remibot_perception remibot_bringup
source /tmp/ros6-install/setup.bash
```

For a fresh disposable container using the same installed image, run from
the camera worktree on the host:

```bash
cd ~/kitchen_arm_ws_camera
export REMIBOT_WORKSPACE="$PWD"
export REALSENSE_USB_BUS=006  # use the bus shown by lsusb -d 8086:0b3a
export GRIPPER_VIDEO_DEVICE="$(readlink -f "$(/usr/bin/python3 -m gripper_camera device)")"
docker compose -p remibot-ros6 -f compose.yaml -f compose.gripper.yaml \
  run --rm --no-deps --pull never -w /root/kitchen_arm_ws remibot bash
```

Close standalone camera viewers before opening the same physical sensors.
The physical launch resolves the mapped Microdia endpoint through its stable
identity and applies the verified 1080p MJPEG operating YAML. Set
`workspace:=/path/to/checkout` when launching outside the checkout.

| Entry point | Command |
|---|---|
| Physical dual cameras | `ros2 launch remibot_perception cameras.launch.py` |
| Optional physical IR | Add `infrared:=true` |
| Physical calibrated Microdia rectification | Add `gripper_intrinsics:=/path/to/intrinsics.yaml` |
| Change cloud output rate | Add `cloud_hz:=5.0 cloud_stride:=2`; `cloud_hz:=0.0` disables it |
| Simulated cameras and previews | `ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true rviz:=true` |
| Robot and nominal camera TF in RViz | `ros2 launch remibot_perception cameras.launch.py mode:=frames rviz:=true` |
| Mount comparison and screenshots | `ros2 launch remibot_perception cameras.launch.py mode:=evaluate evaluation_output:=/tmp/mount-evaluation` |

Simulation runs in ROS domain 46 by default. The nominal-frame viewer uses
47. Set `sim_domain:=...` for a different isolated nonzero domain. Set
`ROS_DOMAIN_ID` in companion terminals to the same domain when using
`ros2 topic`, RViz, or the probe. The physical launch leaves the caller's
DDS domain unchanged. Source nodes check the ROS graph at startup and while
running and exit if another camera publisher owns the same topic. The
simulation checks for other `/clock` and `/joint_states` sources in its
domain as well. A physical single-camera check can use
`external:=false` or `gripper:=false`.

## Topics, geometry and clocks

| Topic | Message and optical frame |
|---|---|
| `/external_camera/color/image_raw` | `Image` `rgb8`, `external_camera_color_optical_frame` |
| `/external_camera/depth/image` | `Image` `32FC1` native axial Z in meters, `external_camera_depth_optical_frame` |
| `/external_camera/aligned_depth/image` | `Image` `32FC1` RGB optical Z in meters, `external_camera_color_optical_frame` |
| `/external_camera/left_ir/image_raw`, `/external_camera/right_ir/image_raw` | Optional physical `Image` `mono8`, corresponding IR optical frames |
| `/external_camera/points` | `PointCloud2` XYZ in meters with packed RGB, `external_camera_color_optical_frame` |
| `/gripper_camera/color/image_raw` | `Image` `rgb8`, `gripper_camera_optical_frame` |
| `/gripper_camera/rectified/image_rect` | Optional `Image` `rgb8`, `gripper_camera_optical_frame` |

Each image stream has adjacent `camera_info` and `timing` topics on the
same stamp and frame. D435i uses currently negotiated factory intrinsics,
depth scale and sensor-to-sensor calibration. Unobserved depth is NaN.
The adapter corrects the registered native stereo Z to RGB-axis Z before
publishing standard ROS depth. The stereo viewers retain their existing
registration semantics. The Microdia publishes dimensions with zero K
when uncalibrated. A verified matching calibration supplies `plumb_bob`
or `equidistant` for raw pixels. Rectified output has its own K, zero
distortion and the configured crop dimensions. The simulator models
collocated ideal RGB and depth sensors and publishes the same depth raster
for its two depth topics. It does not simulate physical IR patterns.

Image, camera info, cloud and diagnostics are best effort with queue depth
one. `/camera_diagnostics` reports delivered publisher rates, application
payload bytes per second, source-age percentiles, sequence gaps, stale
drops, CPU as a percentage of one logical core, and peak RSS. The pipeline
has one reader per enabled camera and discards queued Microdia buffers when
it falls behind. DDS overhead and subscriber losses are separate from
source sequence gaps.

Per-frame `DiagnosticArray` timing preserves the source's sequence,
integer nanosecond timestamp and clock domain. V4L2 monotonic timestamps use
the host's monotonic-to-ROS clock relationship. SDK global/system timestamps
use a Unix host anchor. An SDK hardware clock is mapped by keeping the
minimum recent receive offset, and the reported conversion identifies this
estimate. Unknown domains use receive time. Source timestamps always remain
visible in the timing topic. Frames with nonincreasing ROS stamps or stale
age are discarded. The point cloud and aligned image use the native depth
stamp and identify the original RGB frame that was in the SDK frameset.

`/camera_sync` reports one-to-one approximate pairs of RGB header times and
the signed gripper-minus-external delta. The default tolerance is 40 ms,
with eight queued timestamps per camera. These are associations between
independent free-running devices. The difference includes timestamp
conversion uncertainty and cannot measure an exposure trigger offset.
In simulation, camera output and the joint state used for rendering share
a single `/clock` stamp. The physical launch leaves joint and TF timestamps
to their existing state publishers. For geometric consumers,
`frames.points_at_time` looks up the requested TF at the sensor stamp and
propagates unavailable-transform errors.

See [REP-103 optical axes](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst),
[REP-118 depth convention](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst),
and [Humble CameraInfo](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/CameraInfo.msg).

## Extrinsics and virtual mounting

The mounts use +X forward, +Y left and +Z up. Their optical children use
+X right, +Y down and +Z forward. The MuJoCo camera transform accounts
for the renderer's +Y up and −Z viewing convention.

The physical launch publishes the sensor-local optical chain. The links
from `base_link` and `gripper_base` remain disconnected until explicitly
provided through `physical_mounts:=...`. Copy
`physical_mounts.example.yaml` only when measured hand-eye results are
available and enter their provenance. The physical loader rejects the
nominal simulation YAML and the unfinished template. The existing
`gripper_camera/remibot6_eye_in_hand.yaml` contains device settings. Gripper
intrinsic fit exports are separate. The supplied simulator D435i RGB
intrinsic file is a factory readback at 640×480 from the laboratory
camera. It can be replaced with a fresh `factory_intrinsics_output:=...`
export. The virtual gripper FOV is an assumption of 50° vertical at 16:9.

The evaluation used three static joint poses near the pick, place, and obstacle
targets, each at three finger openings. It ray-tested 195 tabletop sample
locations per pose/opening combination and nine points per target surface.
The MuJoCo collision meshes screened an assumed camera envelope against the
robot and table, with a 5 mm minimum clearance criterion. These distances
do not include a bracket, cable, or real mounting tolerances. The robot's
existing joint limits bound the pose samples. The demo motion between poses
is a virtual kinematic interpolation for visualization.

| Selected nominal mount | XYZ, meters | RPY, radians | Measured simulation result |
|---|---|---|---|
| Elevated right, parent `base_link` | `[0.75, -0.45, 0.62]` | `[0, 0.77235, 2.35619]` | 77.9% of workspace rays clear. Pick 93.8%, place 79.0%. Robot occluded 9.6% of workspace rays. Target distances 0.80–0.98 m |
| Near-tip, parent `gripper_base` | `[0.072, 0, 0.066]` | `[0, 0.82068, 0]` | 28.1 mm minimum envelope clearance. TCP visible in six of nine samples. Target visibility 55.6% across all openings, with substantial full-closure occlusion. Target distances 113–136 mm |

The specified initial Eye-in-Hand pose at 30 mm forward and 45 mm up
points through the TCP. Its virtual body had 18.2 mm of overlap
in the envelope check. The selected candidate improves clearance and views
with the fingers partly open or open. Its forward mounting location requires
a bracket and cable-routing check before hardware use. Neither camera mount
is measured. The montage shows the middle finger opening. Yellow marks the
TCP and green the active target surface. [Simulated pick and place views](assets/remibot6-camera-mounts.png)

## Reproduce the checks

```bash
# From the same Humble environment and with the ROS domain matching the publisher
ros2 run remibot_perception camera_probe --seconds 12 --infrared --output /tmp/physical.json
ROS_DOMAIN_ID=46 ros2 run remibot_perception camera_probe --mode sim --expect-motion \
  --seconds 12 --output /tmp/sim.json
PYTHONPATH=src/remibot_perception:"$PYTHONPATH" \
  python3 -m unittest discover src/remibot_perception/test
```

The subscriber probe checks encoding, payload dimensions, exact CameraInfo
stamps, finite cloud points and the expected optical frame. It reprojects
sampled points into the same-stamped aligned depth image when available and
uses exact-stamp TF lookups. Its metrics measure a subscriber on the test
host. Use `--gripper-only`, `--external-only`, or `--no-cloud` to match
the launch options.

In the simulation launch, `rviz:=true` opens RViz for the robot, optical
axes and frusta, plus a Qt window for live external RGB, aligned depth and
gripper RGB. Use `preview:=true` for the image window alone. The Qt window
received all three image streams in the live test and both apps shut down
cleanly. The default RViz layout uses the displays that passed the container
shutdown check. The point cloud remains available on
`/external_camera/points` for an optional RViz PointCloud2 display.

### Observed results

The 12-second physical dual-camera sample with IR enabled produced the
following subscriber rates and payload rates. The D435i used its 640×480
30 FPS profile and the Microdia read back the default 1920×1080 30 FPS
manual-exposure profile.

| Stream | Subscriber FPS | Payload MB/s | Publisher p95 source-to-publish age |
|---|---:|---:|---:|
| D435i RGB | 17.28 | 15.44 | 69.62 ms |
| D435i native depth | 18.06 | 21.40 | 72.74 ms |
| D435i aligned depth | 17.50 | 20.68 | 119.48 ms |
| D435i left/right IR | 18.25 / 18.32 | 5.40 / 5.45 | 124.49 / 124.80 ms |
| Colored cloud | 4.81 | 4.74 | 130.05 ms |
| Microdia RGB | 28.11 | 168.98 | 60.36 ms |

The probe saw matching image geometry and CameraInfo and checked optical TF
at 51 D435i and 82 Microdia image stamps. It received 214 approximate RGB
pairs. The signed median was −10.83 ms and the absolute p95 was 33.57 ms.
A late publisher sample reported 145 sequence gaps on each D435i stream
and four drained Microdia buffers, about 288% of one logical CPU core,
and 265.53 MiB peak RSS. Those are host-side figures.

The D435i stalled during a later restart with kernel UVC errors −110 and
−71. Further D435i retries were stopped. The optimized alignment path was
validated with known synthetic geometry and with the simulation probe, and
its physical D435i performance remains unmeasured. The final Microdia-only
ROS test received 27.46 FPS, 169.55 MB/s, and 41 exact-stamp optical TF
lookups, then shut down cleanly.

The optimized software-rendered simulation received external RGB at 10.71 FPS,
both depth topics at 11.98 FPS, gripper RGB at 11.72 FPS and the cloud at
4.75 Hz. The process sample was about 91.8% of one logical core and
482.38 MiB peak RSS. Color pairs shared exact simulation stamps. The external
camera had zero translation span across 32 exact-stamp lookups. Across 35
lookups the gripper camera moved 0.200 m in X, 0.352 m in Y and 0.022 m in Z.
For 2,694 matched cloud samples, the p95 cloud-versus-aligned Z error was
zero at the recorded float precision. The same optimized simulation can be
run with RViz or with the subscriber probe.
