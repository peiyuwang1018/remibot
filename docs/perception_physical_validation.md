# Phase 1 physical camera acceptance

Run the following on a stationary camera bench. Keep robot actuator power, robot execution and control processes outside the camera test. Use a static scene, matched exposure and stream profiles, unchanged calibration exports, a dedicated domain and a writeable results directory. Capture test start and end times in UTC. Physical acceptance remains pending until this protocol has recorded evidence.

## Identify devices and prepare the test container

On the host:

```bash
lsusb -d 8086:0b3a
lsusb -d 0c45:6368
lsusb -t
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id /dev/v4l/by-path
```

Record the D435i serial, USB link speed and topology, plus the Microdia video capture node and a stable link. Confirm that the link identifies the capture interface and resolves to the same camera after reconnect. Record whether the devices share a controller. Use the local Humble image and the isolated build overlay in the [benchmark protocol](perception_benchmark_protocol.md).

The fixed `--device /dev/videoX` shortcut is suitable only for steady-state tests at the current enumeration. For replug tests, use a dynamic directory view for video device nodes, keep unrelated device permissions restricted, and use no network devices. Example host command after setting the lab-image and overlay variables from the benchmark protocol:

```bash
d435_bus=006
gripper_link=/dev/v4l/by-path/REPLACE_WITH_CAPTURE_LINK
test -L "$gripper_link" && test -c "$gripper_link"
docker run --rm -it --pull=never --network none --read-only --shm-size=512m \
  --tmpfs /tmp:rw,exec,nosuid -e ROS_DOMAIN_ID=91 -e ROS_LOCALHOST_ONLY=1 \
  -e ROS_LOG_DIR=/tmp/ros-log -e PYTHONDONTWRITEBYTECODE=1 \
  --mount "type=bind,src=$PWD,dst=/repo,readonly" \
  --mount "type=bind,src=$phase_build,dst=/work" \
  --mount "type=bind,src=/dev,dst=/hostdev,readonly" \
  --mount "type=bind,src=/dev/bus/usb/$d435_bus,dst=/dev/bus/usb/$d435_bus,readonly" \
  --device-cgroup-rule='c 81:* rw' --device-cgroup-rule='c 189:* rw' \
  -e GRIPPER_VIDEO="/hostdev${gripper_link#/dev}" -w /work --entrypoint bash "$lab_image"
```

Replace the example bus and link before running. Stop existing camera readers on the two devices. The directory bind lets the stable V4L2 link resolve to a newly enumerated node. If the D435i moves to a different USB bus, update the bus mapping and record that as a configuration change. Use another terminal on the host for camera USB events, for example `journalctl -k -f` or `udevadm monitor --kernel --subsystem-match=usb`. Keep the camera mount and calibration fixed within a comparison.

## Standalone and ROS transport

Inside the container:

```bash
source /opt/ros/humble/setup.bash
source /work/install/setup.bash
export PYTHONPATH=/repo:$PYTHONPATH
mkdir -p /work/physical/standalone /work/physical/ros_round1
exposure=(--set auto_exposure=1 --set exposure_time_absolute=100
          --set exposure_dynamic_framerate=0 --set power_line_frequency=1)
python3 -m gripper_camera d435 --seconds 60 --output /work/physical/standalone/d435.json
python3 -m gripper_camera bench --device "$GRIPPER_VIDEO" --profile 1080p30-mjpg \
  --seconds 60 "${exposure[@]}" --output /work/physical/standalone/gripper.json
python3 -m gripper_camera dual --device "$GRIPPER_VIDEO" --profile 1080p30-mjpg \
  --seconds 60 "${exposure[@]}" --output /work/physical/standalone/dual.json

python3 /repo/scripts/benchmark_perception.py --workspace /repo --source physical --profile all \
  --configurations A,B,C,D --seconds 60 --warmup 8 --output /work/physical/ros_round1 \
  --extra "gripper_device:=$GRIPPER_VIDEO"

for profile in rgb depth rgbd aligned cloud ir dual all demand; do
  python3 /repo/scripts/benchmark_perception.py --workspace /repo --source physical \
    --profile "$profile" --configurations D --seconds 60 --warmup 8 \
    --output "/work/physical/profile_$profile" --extra "gripper_device:=$GRIPPER_VIDEO"
done
```

Run another round in a fresh directory, reversing layout order where practical. The A–D harness uses an external Python reader in each case. The flags below change source processing and the matching probe subscriptions together. Run each flag independently for paired comparisons against `all`.

```bash
for optional in without-ir without-cloud; do
  python3 /repo/scripts/benchmark_perception.py --workspace /repo --source physical --profile all \
    --configurations A,B,C,D --seconds 60 --warmup 8 --output "/work/physical/$optional" \
    --extra "gripper_device:=$GRIPPER_VIDEO" "--$optional"
done
```
The focused C++ profiles separate IR, registration and cloud cost. Record link enumeration and kernel errors separately from publisher and subscriber loss.

## Raw, native JPEG and scaled output

Start only one of these launch commands per run. Use the same fixed profile and consumer after each launch settles. `gripper_intrinsics:=/read-only/path/to/verified_fit.yaml` is optional and should reference an existing calibration matching the capture profile.

```bash
# Full-resolution RGB
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=physical \
  external:=false workspace:=/repo gripper_device:="$GRIPPER_VIDEO"

# Native MJPEG. Subscribe only to the compressed endpoint for this trial.
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=physical external:=false \
  workspace:=/repo gripper_device:="$GRIPPER_VIDEO" gripper_raw:=false compressed:=true native_mjpeg:=true

# Resized AI branch. Repeat at 1280x720, 960x540, 640x360 and 320x180.
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=physical external:=false \
  workspace:=/repo gripper_device:="$GRIPPER_VIDEO" gripper_raw:=false ai_width:=640 ai_height:=360
```

From a companion shell in the same container and domain, set `topic` and `trial` for each corresponding stream, then run:

```bash
topic=gripper_camera/color/image_raw
trial=raw1080
python3 /repo/scripts/soak_perception.py --seconds 60 --window 5 --topics "$topic" \
  --output "/work/physical/$trial"
```

Use `gripper_camera/color/image_raw/compressed` for native compressed and `gripper_camera/ai/image_raw` for resized output. Compare widths, heights, header stamp monotonicity and optical frame IDs. Check that resized CameraInfo K and P match the output mapping and that raw CameraInfo still describes 1920 × 1080. Decode a sample of received compressed messages with the intended consumer and inspect image geometry and errors. The passthrough-only diagnostic should have native JPEG publications and no decode or encode stage samples. Include the real AI preprocessing workload before choosing a permanent input size.

## Startup, reconnect and soak

Use a shared or split launch with the verified serial and Microdia stable link. In a separate shell in the same container and domain, collect the camera and aggregate health, frame rates and ages:

```bash
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=physical layout:=shared \
  executor:=single workspace:=/repo serial:=YOUR_D435I_SERIAL gripper_device:="$GRIPPER_VIDEO" \
  ai_width:=640 ai_height:=360
```

```bash
python3 /repo/scripts/soak_perception.py --seconds 3600 --window 30 \
  --output /work/physical/soak --topics external_camera/color/image_raw external_camera/depth/image \
  external_camera/aligned_depth/image external_camera/points gripper_camera/color/image_raw
ros2 run remibot_perception camera_probe --seconds 60 --output /work/physical/geometry.json
```

Perform at least five short starts and stops in separate folders. In dedicated interrupted runs, mark the UTC time, unplug only one camera, observe degradation or unavailability, reconnect it to the same port within the retry budget, and confirm that the reconnection counter advances and valid stamps resume in order. Repeat for the other camera and under split layout. Record the timestamp of the last pre-fault frame, first explicit fault, replug, first valid post-replug frame and first fully streaming health sample. Include the hardware udev timestamps. Keep the standard soak uninterrupted. A second soak can intentionally include a slow or interrupted consumer.

## Timing and synchronization

Use the standard dual raw stream launch and a stationary light source visible in both images. Record the stimulus edges with a photodiode or a time-stamped trigger trace on a clock synchronized to the measurement host. Use repeated transitions at intervals that vary relative to the camera frame period. Save both image streams and the header-pairing results. Allow enough disk throughput for two raw streams and keep this recording separate from the CPU and RSS soak.

```bash
mkdir -p /work/physical/timing
ros2 bag record -o /work/physical/timing/optical_events \
  /external_camera/color/image_raw /gripper_camera/color/image_raw /camera_sync
```

End the recording with Ctrl-C after collecting several usable transitions. In each image stream, inspect the same height of the light's image and mark the last pre-transition frame and first post-transition frame. Report the resulting per-camera observation intervals, the between-camera offset and the exposure/readout uncertainty. Take short bursts early and late to check drift. Separately report header deltas from `/camera_sync`, host-mapped age from the regular subscriber and the time from the recorded stimulus edge to the first observable subscriber receipt when both clocks support that comparison.

## Pass criteria

| Acceptance check | Expected observation |
|---|---|
| Source and intended consumer | About 30 FPS acquisition and at least 28 FPS on the required image streams over repeated settled 60 s runs. Use identical consumer type, QoS and optional products when comparing |
| Latency and backpressure | Source age, mapped source-to-publish and consumer-observed age each reported with P50, P95 and max. As a starting target under representative load, seek subscriber P95 below 100 ms and no recurring age ramp. Queue occupancy remains at most one and overload increments replacement counters |
| Startup and teardown | Each normal start reaches streaming with stable geometry. Each stop releases devices and the next start opens them. Kernel or application errors remain attributable |
| Recovery | Faulted source visibly changes state, the other camera continues publishing, resources reopen on the stable identity and healthy stamps resume within the configured retry budget. Record any time spent in a blocking SDK open or driver call |
| Soak | Repeated windows maintain acceptable rates and age. RSS and thread counts level off after initialization, with no persistent unexplained growth. Collect USB, timeout, decode, queue and restart evidence separately |
| Geometry and timing | Exact-stamp CameraInfo and optical TF chain, native and aligned depth conventions, NaN invalid mask and cloud reprojection consistency. Use a shared optically visible timed event to measure exposure offset or drift independently of approximate ROS header pairs |

Roll back by stopping the C++ launch and starting the [Python physical launch](perception_benchmark_protocol.md#launch-visualization-and-rollback) with the same device selection. Archive raw logs and conditions before changing process topology or Fast DDS settings.
