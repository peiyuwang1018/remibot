# Remibot6 Phase 1 benchmark protocol

The C++ launch starts **synthetic input by default**. It launches perception and its optional observer. The C++ and Python physical sources share topic names. Stop the active source before starting another in the same ROS domain.

## Build and test in the Humble lab image

From the camera checkout on the Docker host, use the same local image as the existing lab container. The example creates an independent build overlay. The source checkout is mounted read-only and the container has no camera devices.

```bash
lab_image=$(docker inspect --format '{{.Image}}' remibot-camera-candidate)
phase_build=$(mktemp -d)
docker run --rm -it --pull=never --network none --read-only \
  --tmpfs /tmp:rw,exec,nosuid --user "$(id -u):$(id -g)" \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=91 -e ROS_LOG_DIR=/tmp/ros-log \
  -e PYTHONDONTWRITEBYTECODE=1 \
  --mount "type=bind,src=$PWD,dst=/repo,readonly" \
  --mount "type=bind,src=$phase_build,dst=/work" -w /work \
  --entrypoint bash "$lab_image"
```

Inside the container:

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=3 colcon build --base-paths /repo/src \
  --packages-up-to remibot_perception_cpp remibot_perception remibot_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source /work/install/setup.bash
colcon test --base-paths /repo/src --packages-select remibot_perception_cpp \
  --event-handlers console_direct+
colcon test-result --all --verbose
PYTHONPATH=/repo:/repo/src/remibot_perception:$PYTHONPATH \
  python3 -m unittest discover /repo/src/remibot_perception/test
```

The build links the image's librealsense2 SDK, system OpenCV, yaml-cpp, and Humble rclcpp/TF2. The graph test uses a separate localhost-only DDS domain (119 by default, configurable via `REMIBOT_TEST_DOMAIN`). Its calibration describes generated images only. [Package sources](../src/remibot_perception_cpp/)

## Offline compute

This executable repeatedly processes the same raster. It excludes camera acquisition, SDK registration, DDS, executors and the subscriber. Timing uses a monotonic timer around each stage. Ten warm-up iterations are excluded from the percentiles. The byte checksum includes all iterations and verifies work was materialized.

```bash
ros2 run remibot_perception_cpp perception_compute synthetic 300 > /work/compute_synthetic.csv
ros2 run remibot_perception_cpp perception_compute /recording 300 > /work/compute_recorded.csv
```

For the recorded command, bind one staged original depth-evaluation session directory as `/recording` with `readonly`. The shipped result uses `20261211T173130.064898Z-depth`. The reader uses its `rgb.png`, `aligned_depth_z16.png` and `metadata.json` and requires the zero-RGB-distortion schema used in this campaign. The native scaling kernel uses the recorded registered Z16 array as its input raster because the original native array is separately stored in NPY. Registered depth still carries native-axis values. The recorded cloud uses saved calibration and the RGB-axis correction. [Staging the campaign originals](../data/camera_evaluation_summary/README.md)

## Synthetic ROS transport

A fixed generated RGB-D raster and an approximately 30 FPS paced 1080p JPEG input give all four layouts a common workload. The depth input is already registered through identity geometry. JPEG is encoded once by each implementation using its OpenCV version. The physical alignment and USB costs are absent. An external Python subscriber collects the metrics in every layout. The same read-only C++ observer subscribes to the selected raw RGB and depth streams on the DDS or IPC path. The probe never displays images in the timed windows.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
for repeat in repeat1 repeat2; do
  python3 /repo/scripts/benchmark_perception.py --profile all --seconds 8 --warmup 5 \
    --output "/work/transport/$repeat"
done
for profile in rgb depth rgbd aligned cloud ir jpeg dual demand compressed; do
  python3 /repo/scripts/benchmark_perception.py --profile "$profile" --configurations D \
    --seconds 4 --warmup 4 --output /work/transport/workloads
done
python3 /repo/scripts/benchmark_perception.py --profile demand --configurations D \
  --seconds 6 --warmup 4 --extra demand_driven:=false --output /work/transport/demand_eager
python3 /repo/scripts/benchmark_perception.py --profile demand --configurations D \
  --seconds 6 --warmup 4 --output /work/transport/demand_gated
python3 /repo/scripts/benchmark_perception.py --profile jpeg --configurations D --fps 120 \
  --seconds 6 --warmup 4 --output /work/transport/overload
python3 /repo/scripts/benchmark_perception.py --profile all --configurations D \
  --seconds 8 --warmup 5 --extra executor:=single --output /work/transport/single_executor
python3 /repo/scripts/benchmark_perception.py --profile all --configurations D \
  --seconds 6 --warmup 5 --extra layout:=split --output /work/transport/split
```

| Setting | Meaning |
|---|---|
| A | Existing Python publication, timing, conversion and metric-alignment code driven by equivalent synthetic fixtures. The adapter supplies a full-grid NumPy cloud and omits the physical SDK and USB code |
| B | Standalone C++ camera, sync and observer processes |
| C | A shared multithreaded C++ container with intra-process communication disabled |
| D | The same shared container with intra-process communication enabled |
| `rgb`, `depth`, `rgbd`, `aligned` | D435i-equivalent RGB only, depth only, RGB-D without alignment, and RGB-D with identity registration and RGB-axis conversion |
| `cloud`, `ir`, `jpeg`, `dual` | Cloud enabled, both IR channels enabled, Microdia-equivalent capture and JPEG decode, and both sources without optional external processors |
| `all` | Both sources, both IR channels, native/registered depth and 5 Hz point cloud. Optional calibration-dependent rectification remains off without a supplied calibration |
| `demand` | Optional alignment and cloud configured with no subscriber or observer requesting them. Raw RGB, native depth and IR remain observed |
| `compressed` | Gripper raw RGB and additional JPEG output with external subscribers. Measures the cost of encoding a second endpoint |

Add `--subscribe gripper_camera/rectified` or `--subscribe gripper_camera/ai` when testing a calibrated configuration. Use repeatable `--extra key:=value` arguments for launch settings. Choose a separate output directory per changed workload if preserving multiple trials. The synthetic and physical benchmark files are prefixed accordingly.

### Metric definitions and inferred copies

- Source rates are the counts of distinct frame identifiers per diagnostic interval. JPEG decode, geometry, registration, cloud, resize, rectification and publication get separate stage counters and bounded duration windows. The synthetic source's registration stage measures its input selection path. Driver gaps, one-slot replacements, stale input and decode rejects have distinct counters.
- Publisher FPS and application bytes per second come from publication counters. The external probe measures received FPS between its first and last samples and payload bytes per wall window. Age is source time mapped to the applicable host clock. ROS transport timestamps include clock conversion uncertainty on physical hardware.
- `explicit_image_copy_bytes` counts known application copies of SDK RGB/IR and optional debug rasters. `compressed_staging_bytes` counts the V4L2 mapped-buffer copy. Conversion writes, codec scratch, allocator initialization and internal DDS allocations/serialization are outside those counters. Use an allocator or middleware trace to measure those costs.
- The observer's `intra_process_received` is measured via ROS message metadata, including while external DDS subscribers are active. It establishes delivery path. It does not instrument physical memory addresses or transport copying.
- Process diagnostics report CPU percentage relative to one logical core and peak RSS. The benchmark also samples the launched process tree's Linux CPU counters at both steady-window boundaries. It sums end RSS, which can count shared pages more than once. Python subscriber CPU is measured separately.
- `/camera_sync` reports nearest header pair deltas. Unmatched frames and physical exposure offsets are outside pair-jitter statistics. Confirm geometry with exact-stamp CameraInfo, optical frame names, finite cloud data and depth-cloud correspondence.

## Physical validation

The Phase 1 run used device-free containers. For a hardware session, use the same Humble image and the build overlay above, expose only the two camera devices, and keep motors and control processes out of the test domain. Verify the USB device identities and current camera permissions first.

```bash
lsusb -d 8086:0b3a
lsusb -d 0c45:6368
v4l2-ctl --list-devices
```

Take the three-digit D435i bus from `lsusb` and the Microdia **video capture** node from `v4l2-ctl`. Export those confirmed values and keep the V4L2 node mapped to the same path so its sysfs identity can be checked. Enter the camera-only test container from the host:

```bash
d435_bus=006
gripper_video=/dev/video4
docker run --rm -it --pull=never --network host --read-only --shm-size=512m \
  --tmpfs /tmp:rw,exec,nosuid -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=91 \
  -e ROS_LOG_DIR=/tmp/ros-log -e PYTHONDONTWRITEBYTECODE=1 \
  --mount "type=bind,src=$PWD,dst=/repo,readonly" \
  --mount "type=bind,src=$phase_build,dst=/work" \
  --mount "type=bind,src=/dev/bus/usb/$d435_bus,dst=/dev/bus/usb/$d435_bus,readonly" \
  --device-cgroup-rule='c 189:* rw' --device "$gripper_video:$gripper_video" \
  -e GRIPPER_VIDEO="$gripper_video" -w /work --entrypoint bash "$lab_image"
```

Replace the example bus and video path with the observed values. In the test container:

```bash
source /opt/ros/humble/setup.bash
source /work/install/setup.bash
python3 /repo/scripts/benchmark_perception.py --source physical --profile all \
  --configurations A,B,C,D --seconds 60 --warmup 8 --output /work/physical/round1 \
  --extra "gripper_device:=$GRIPPER_VIDEO"

for profile in rgb depth rgbd aligned cloud ir jpeg dual demand; do
  python3 /repo/scripts/benchmark_perception.py --source physical --profile "$profile" \
    --configurations D --seconds 60 --warmup 8 --output /work/physical/round1 \
    --extra "gripper_device:=$GRIPPER_VIDEO"
done
```

Repeat the matrix on the same host, cable/port topology, exposure, scene, profile and fixed ROS settings in a fresh output directory. Capture camera-specific kernel messages and launch logs. Repeat starts and test a long run with RViz and the intended Python consumer. Include a verified calibration as `gripper_intrinsics:=/path/to/fit` when measuring rectification. Keep the optional nominal simulation mounts out of the physical launch.

Use the same domain in a companion shell for the existing ROS probe:

```bash
ros2 run remibot_perception camera_probe --seconds 60 --infrared --output /work/physical/probe.json
```

Record whether D435i RGB, native depth, aligned depth and Microdia RGB each meet 28 FPS at the **subscriber** over repeated windows. Attribute drops with source, slot, stage, publisher and subscriber data before changing DDS settings. Inspect P95 and worst observed latency, source inactivity, CPU/RSS and geometry. If both sensors see a common optical timing event, record it separately to estimate exposure alignment. Avoid comparing physical and simulation FPS as a speedup.

## Launch, visualization and rollback

```bash
# Synthetic sharing and demand demonstration
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=synthetic \
  layout:=shared ipc:=true observer:=true workspace:=/repo

# C++ physical readiness check with cloud computed on subscriber demand
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=physical \
  layout:=split workspace:=/repo gripper_device:="$GRIPPER_VIDEO" infrared:=true

# Existing simulation workflow, in its own domain
ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true workspace:=/repo
ROS_DOMAIN_ID=46 ros2 run remibot_perception camera_probe --mode sim --expect-motion --seconds 8

# After stopping C++, roll back to the Python physical implementation
ros2 launch remibot_perception cameras.launch.py mode:=physical workspace:=/repo \
  gripper_device:="$GRIPPER_VIDEO" infrared:=true
```

Use RViz Image displays with best-effort QoS for each RGB topic. The included [headless smoke configuration](assets/perception_phase1/benchmarks/rviz_smoke.rviz) can be supplied as `rviz2 -d /path/to/rviz_smoke.rviz` in the same ROS domain. Use `external_camera_color_optical_frame` as a fixed frame for the external cloud when there is no measured robot mount TF. The retained Python launch provides the original simulation, nominal-frustum and factory-intrinsics export workflows. [Previous launch workflow](ros_camera_integration.md)

## Phase 1.1–1.2 distribution, fault and soak tests

Use device-free runs, `ROS_LOCALHOST_ONLY=1`, a dedicated DDS domain and the same CPU allocation and shared-memory size for each compared trial. The published distribution trials used CPU set 6–15 and 512 MiB of container shared memory. The soak used CPU set 0–5 on the same host. CPU sets separate scheduling eligibility while host memory and memory bandwidth remain shared. On the host, start the distribution container with this layout. Omit the legacy mount when only running the current overlay.

```bash
lab_image=$(docker inspect --format '{{.Image}}' remibot-camera-candidate)
compare_build=$(mktemp -d)
legacy_build=/tmp/remibot-phase1
docker run --rm -it --pull=never --network none --read-only --shm-size=512m --cpuset-cpus=6-15 \
  --tmpfs /tmp:rw,exec,nosuid --user "$(id -u):$(id -g)" \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=98 -e ROS_LOG_DIR=/tmp/ros-log \
  -e PYTHONDONTWRITEBYTECODE=1 --mount "type=bind,src=$PWD,dst=/repo,readonly" \
  --mount "type=bind,src=$compare_build,dst=/compare" \
  --mount "type=bind,src=$legacy_build,dst=/work,readonly" -w /compare --entrypoint bash "$lab_image"
```

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=3 colcon build --base-paths /repo/src \
  --packages-select remibot_perception_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
source /compare/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=98 OPENCV_FOR_THREADS_NUM=1 OPENBLAS_NUM_THREADS=1
dist=/compare/distribution
bench() {
  python3 /repo/scripts/benchmark_image_distribution.py --output "$dist" --seconds 5 --warmup 4 "$@"
}
for repeat in 1 2; do
  if [ -f /work/install/setup.bash ]; then
    bench --tag "phase1_python_$repeat" --baseline-prefix /work/install
  fi
  bench --tag "phase12_python_$repeat"
  bench --tag "phase12_cpp_$repeat" --reader cpp
  bench --tag "passthrough_$repeat" --output-mode native
  bench --tag "reencode_$repeat" --output-mode reencode
  bench --tag "ai640_$repeat" --output-mode ai --size 640 360
done
bench --tag cpp_cdr --reader cpp-cdr
bench --tag python_cdr --reader python-cdr
bench --tag ai1280 --output-mode ai --size 1280 720
bench --tag ai960 --output-mode ai --size 960 540
bench --tag ai320 --output-mode ai --size 320 180
bench --tag udp_cpp --reader cpp --transport udp
bench --tag shm_udp_cpp --reader cpp --transport shm_udp
bench --tag readers3 --other-readers 2
bench --tag slow_python --delay-ms 65
bench --tag ipc_off --internal --no-ipc
bench --tag ipc_on --internal
bench --tag dual_shared --dual
bench --tag dual_split --dual --layout split
bench --tag dual_hybrid --dual --layout hybrid
python3 /repo/scripts/benchmark_image_distribution.py --output "$dist" --summarize
```

The measured Phase 1 binary overlay was the existing `/tmp/remibot-phase1/install`, visible inside the test container at `/work/install`. Use the original build overlay and its original container path if reproducing that comparison. The `--baseline-prefix` default is omitted for new trials. The driver launches the old publisher with its own sourced environment and keeps the subscriber and probe in the current environment. Serialized reader cases avoid native message materialization and report CDR byte counts. Their age fields are intentionally empty. The typed Python and C++ callbacks both use best-effort depth one. CPU counters include the relevant launched process tree, with Python probe CPU and C++ observer tree CPU recorded separately.

For the combined all-streams retest, use fresh device-free containers with `--shm-size=64m` and `--shm-size=512m`. In each shell, source one revision's overlay only. The published matrix covers the prior overlay at both sizes and the current overlay at 512 MiB.

```bash
revision=prior  # Use current for the new overlay
shm_mb=64       # Set this to the container's actual shared-memory setting
source /opt/ros/humble/setup.bash
if [ "$revision" = prior ]; then source /work/install/setup.bash; else source /compare/install/setup.bash; fi
for repeat in 1 2; do
  ROS_DOMAIN_ID=$((100 + repeat)) python3 /repo/scripts/benchmark_perception.py \
    --profile all --seconds 8 --warmup 5 --configurations B,C \
    --output "/compare/historical/${revision}_${shm_mb}m/repeat${repeat}"
done
```

Fast DDS reference uses its builtin transport configuration. The optional experiments generate UDP-only and explicit UDP plus increased SHM segment profiles in the result directory. Use identical Fast DDS environments and participant settings on both endpoints. These profiles test configurations and do not identify which transport carried an individual message. [Fast DDS SHM transport](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html)

For a source-fault check, have the probe supervise the launch and its shutdown. Repeat using a distinct ROS domain and result folder per layout.

```bash
plan=init:0:450,invalid:1450:350,stale:2000:320,timestamp:2520:320,disconnect:3100:650,timeout:4750:1500,exception:7400:470,processing_delay:8750:420
domain=111
for layout in shared split hybrid; do
  ROS_DOMAIN_ID="$domain" python3 /repo/scripts/soak_perception.py --seconds 13 --window 0.25 \
    --topics external_camera/color/image_raw gripper_camera/color/image_raw \
    --output "/compare/fault_$layout" --launch source:=synthetic --launch workspace:=/repo \
    --launch executor:=single --launch "layout:=$layout" --launch aligned_depth:=false \
    --launch native_depth:=false --launch cloud_hz:=0 --launch "gripper_faults:=$plan" \
    --launch source_timeout_ms:=1000 --launch health_period_ms:=100 --launch retry_initial_ms:=100 \
    --launch retry_max_ms:=300 --launch retry_attempts:=25 --launch recovery_stable_ms:=350 \
    --launch warn_age_ms:=250 --launch error_age_ms:=950
  domain=$((domain+1))
done
```

For the contention comparison, have each probe start its own generated camera launch and allow four seconds of warmup. Use a separate result directory and DDS domain for each run:

```bash
common=(--seconds 15 --window 1 --topics external_camera/color/image_raw gripper_camera/ai/image_raw
        --launch source:=synthetic --launch workspace:=/repo --launch executor:=single
        --launch aligned_depth:=false --launch native_depth:=false --launch cloud_hz:=0
        --launch ai_width:=640 --launch ai_height:=360 --launch gripper_raw:=false)
ROS_DOMAIN_ID=114 python3 /repo/scripts/soak_perception.py "${common[@]}" --output /compare/smoke
ROS_DOMAIN_ID=115 python3 /repo/scripts/soak_perception.py "${common[@]}" --cpu-workers 2 --memory-workers 1 \
  --output /compare/cpu_memory
for depth in 5 1; do
  ROS_DOMAIN_ID=$((116 + depth)) python3 /repo/scripts/soak_perception.py "${common[@]}" \
    --delay-ms 65 --pause-at 3 --pause-seconds 1 --reconnect-at 8 \
    --qos-depth "$depth" --output "/compare/slow_depth$depth"
done
```

For stability testing, use the same device-free container layout with CPU set 0–5, source the current overlay, and set a dedicated domain. Start the camera launch, wait for both camera components to load and run the probe from another shell in that container. The probe defaults to the five image and cloud streams. Stop the launch after the probe completes.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=synthetic workspace:=/repo \
  layout:=shared ipc:=true executor:=single ai_width:=640 ai_height:=360 gripper_raw:=false
```

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
python3 /repo/scripts/soak_perception.py --seconds 1800 --window 30 --output /compare/soak
```

In a companion shell in the same container and ROS domain, record source and publisher stages without adding another image subscriber:

```bash
python3 /repo/scripts/soak_perception.py --diagnostics-only --seconds 1200 --window 30 \
  --output /compare/soak_stages
```

The probe flushes CSV and diagnostics JSON Lines every window. The CPU/RSS/thread sampler reads the camera processes reported in diagnostics. Use the first 20 windows for the ten-minute checkpoint. To regenerate the published figures and summary from the archived evidence, run `python3 scripts/plot_perception_phase12.py` from the checkout in an environment with NumPy and Matplotlib. For hardware, use the separate [physical protocol](perception_physical_validation.md).
