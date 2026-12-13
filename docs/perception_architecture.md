# Remibot6 ROS 2 perception architecture

## Reference implementation

The Python launch runs one `remibot_cameras` process and creates one acquisition and processing thread per enabled physical camera. The main thread runs a single `rclpy.spin_once` loop for graph conflict checks, diagnostics and TF. MuJoCo uses an independent launch mode with `/clock` and joint states. RViz, the Qt preview and other ROS consumers subscribe from separate processes. [Reference launch](../src/remibot_perception/launch/cameras.launch.py) · [Integration guide](ros_camera_integration.md)

```mermaid
flowchart LR
  rs[D435i USB and SDK] --> sync[SDK RGB, Z16 and optional IR frameset]
  sync --> rsa[SDK registration to RGB raster]
  rsa --> native[Native Z16 to metric float]
  rsa --> aligned[Cached RGB ray correction to RGB optical Z]
  rsa --> points[SDK full-grid vertices]
  points --> numpy[NumPy masks, gather, ray correction, stride]
  uvc[Microdia V4L2 mmap] --> jpeg[Drain and copy latest JPEG]
  jpeg --> decode[OpenCV BGR decode and RGB conversion]
  decode --> rect[Optional configured remap]
  native --> pub[NumPy contiguous and tobytes]
  aligned --> pub
  numpy --> pub
  rect --> pub
  decode --> pub
  sync --> pub
  pub --> rcl[rclpy messages and ROS serialization]
  rcl --> dds[DDS best effort depth 1]
  dds --> subs[RViz, Qt preview, Python subscriber]
  sync -. source IDs and time .-> diag[Clock mapping, RGB pairing and diagnostics]
  jpeg -. source IDs and time .-> diag
```

| Stage | Reference behavior and costs |
|---|---|
| D435i source | `RealSenseCamera.poll` acquires an SDK frameset and performs SDK alignment before returning an RGB/depth packet. Raw depth, registered depth, RGB and optional IR are exposed as NumPy views or arrays. The one loop interleaves reading with conversion and publication |
| Depth geometry | The optimized `AlignedMetricDepth` constructs undistorted RGB rays and inverse native-Z factors once per camera. Per frame it scales, subtracts translation, enforces the raw validity mask and multiplies by the precomputed factor |
| Cloud | Python separately asks the SDK for full-frame vertices, gathers nonzero samples, applies its RGB-ray correction, builds masks and copies XYZ/RGB arrays. Stride is applied after projection. This repeats geometry work alongside the already converted aligned image |
| Microdia source | V4L2 mapped buffers are copied into a byte object before being requeued. The worker drains up to five pending frames. It decodes the selected JPEG into BGR, creates RGB and remaps if a calibration was configured |
| Messages | `np.ascontiguousarray` may copy strided arrays. `tobytes` copies each image payload. A Python ROS message wraps those bytes, then rclpy converts them to a C message at publication. The cloud builds packed NumPy data before its byte conversion |
| Timing and scheduling | The worker converts sensor time by domain, counts source sequences and drops stale samples. A shared lock protects metrics and the bounded stamp pairing queue. SDK/V4L2 queues and the best-effort depth-one DDS history bound parts of the path. Long processing can leave the acquisition loop behind |
| ROS transport | Each image has independent image, CameraInfo and timing topics. A publisher can serialize for DDS, and the external reader deserializes and materializes its own message. The campaign measured delivered payload but did not trace middleware serialization or memory ownership |

The Python-specific costs above are locations identified from code. The December campaign measured about 30 FPS standalone and approximately 17–18 FPS on three external-camera ROS image topics with IR and cloud enabled. Differences in workload, USB behavior and ROS stages prevent attribution to any one cost. [Campaign evidence](dual_camera_evaluation_report.md) · [Python physical path](../src/remibot_perception/remibot_perception/physical.py) · [Cloud projection](../perception/pointcloud.py)

## C++ deployment

The opt-in `remibot_perception_cpp` package groups operations by sensor ownership. Each camera has an acquisition worker and one processing worker with a single replacement slot between them. The external worker keeps leased SDK frames until processing releases them. Microdia copies compressed bytes out of its mapped driver buffer before requeueing. It moves the owned JPEG into a standard ROS compressed message when native passthrough is requested. It decodes only for demanded pixel products or the explicit re-encode path. Decoded full-resolution RGB goes into the ROS-owned buffer when requested. An AI-only workload can reuse an RGB scratch raster. Callback groups remain mutually exclusive per node in the multithreaded container. Capture and frame compute use dedicated threads, so executor callbacks can serve diagnostics, synchronization and load/unload requests.

```mermaid
flowchart LR
  subgraph perception[Shared perception process or split camera containers]
    subgraph external[ExternalCamera]
      r[D435i SDK acquisition or synthetic raster] --> e1[Latest frameset slot]
      e1 --> e2[RGB and optional IR copy, native metric conversion]
      e1 --> ea[Demand check, SDK registration, cached RGB Z correction]
      ea --> ef[Optional temporal depth filtering]
      ef --> ep[Demand and rate check, stride and crop, packed cloud]
      eh[External camera watchdog and bounded recovery] -. reopens .-> r
    end
    subgraph gripper[GripperCamera]
      v[V4L2 capture or synthetic JPEG] --> g1[Latest compressed frame slot]
      g1 --> gj[Native JPEG passthrough if requested]
      g1 --> g2[Demand-gated decode and RGB output]
      g2 --> g3[Optional rectification, AI resize and debug]
      gh[Gripper camera watchdog and bounded recovery] -. reopens .-> v
    end
    e2 -. RGB timing .-> s[CameraSync stamp pairing]
    g2 -. RGB timing .-> s
    e2 -->|IPC when composed| o[ImageObserver read-only shared messages]
    g2 -->|IPC when composed| o
    eh --> h[Camera diagnostics and perception health]
    gh --> h
  end
  e2 --> d[DDS when external consumers are present]
  ef --> d
  ep --> d
  gj --> d
  g2 --> d
  g3 --> d
  s --> d
  h --> d
  d --> sub[RViz and Python AI in separate processes]
  sim[Unchanged MuJoCo camera process] --> d
  control[Separate robot control, motion execution and safety]
```

- **Ownership and copying.** Image and cloud publishers move a unique pointer. The observer receives a const shared pointer. The intra-process observer reports ROS message metadata, which identifies IPC deliveries. An external subscriber still requires DDS. Camera acquisition, decoding, conversion, ROS output allocation and middleware buffers can each incur allocations or copies. Format-changing kernels write directly into output storage, and codec scratch buffers are reused when OpenCV can reuse them. The design uses conventional messages and makes no loaned-message or zero-copy claim. [Humble intra-process ownership examples](https://github.com/ros2/demos/tree/humble/intra_process_demo)
- **Depth.** The pipeline can publish native Z independently. Optional registration preserves the SDK projection and reuses the established cached ray correction. The cloud samples the same RGB-axis metric raster before writing packed points, with stride and finite/crop checks before packing. Metric depth is `32FC1` in meters, with invalid pixels as NaN. RGB-axis and native-axis outputs have their respective optical frames and CameraInfo. Optional temporal filtering leaves native raw depth available and clears history at invalid samples. When a rate-limited cloud is the only alignment consumer, the temporal filter updates at the cloud rate. There is no spatial filter or compensation path in the C++ precision product.
- **Optics.** An existing exported calibration must match image geometry and MJPG. The component caches fisheye or pinhole remaps and publishes the output K and dimensions. Cropping adjusts the principal point. AI downsampling uses the configured raw or rectified input with resized intrinsics. Raw full resolution stays available. Debug and optional JPEG transport are independent demand-gated products.
- **Backpressure and timing.** An unread packet is replaced when a newer packet is ready. Driver sequence gaps, replacement, stale rejects and decode rejects are separate diagnostics. A valid-frame watchdog reports a stopped source and hands recovery to that camera's supervisor. SDK hardware or global time and V4L2 monotonic time use bounded conversion rules. Aligned depth and cloud use the depth stamp and report the associated RGB source. Sync uses an eight-stamp queue per camera and the same approximate-pair diagnostic schema. Timing associations cannot observe physical shutter synchronization.
- **Fault isolation.** `layout:=shared` keeps both cameras and optional observer in one process. `layout:=split` places cameras in separate containers. `layout:=standalone` starts independent executables. `layout:=hybrid` runs each source as a standalone process and composes the downstream observer, timing and health management. Topic ownership checks stop the affected source on a conflicting publisher. Device and worker exceptions trigger a bounded source-local reopen even in a shared container. Container separation additionally isolates hard process crashes and shared allocator or executor faults. Motor commands, motion execution and safety logic remain outside these launch files.

## Interfaces

| Interface | Contract |
|---|---|
| `/external_camera/color/image_raw`, `/gripper_camera/color/image_raw` | `rgb8`, full-resolution source frames |
| `/external_camera/depth/image`, `/external_camera/aligned_depth/image` | Native stereo optical Z and RGB optical Z respectively, `32FC1` meters with NaN invalid |
| `/external_camera/left_ir/image_raw`, `/external_camera/right_ir/image_raw` | Optional `mono8` |
| `/external_camera/points` | Finite RGB-optical XYZ and packed RGB, standard `PointCloud2`, rate/stride/crop configurable |
| `/gripper_camera/rectified/image_rect` | Optional calibrated output with adjusted CameraInfo |
| `/<camera>/ai/image_raw` and `/<camera>/debug/image_raw` | Optional resized RGB and full-size RGB debugging stream |
| `/<camera>/color/image_raw/compressed` | Opt-in standard JPEG `CompressedImage` endpoint. Microdia uses native MJPEG by default. CameraInfo and timing retain the same source frame and stamp |
| `/<camera>/<stream>/camera_info`, `/<camera>/<stream>/timing` | Exact stamp and frame for standard images and AI stream. Point cloud also has adjacent timing |
| `/camera_sync`, `/camera_diagnostics` | Existing pairing keys plus stage, process, queue, recovery and source metrics |
| `/perception_health` | Per-camera status and aggregate health, including heartbeat expiry for a missing node |
| `/tf_static` | Sensor-local optical transforms. Native-depth-only acquisition omits the RGB-linked mount transform. Measured mounts require a physical schema with provenance |

The primary image QoS is best effort, volatile, keep-last with configurable depth (default 1). TF static durability remains transient local on DDS. The package uses the original Python launch for MuJoCo simulation, mount visualization and the RealSense factory-intrinsics export workflow. The C++ launch defaults to synthetic data. Switch to physical input explicitly and stop the Python source before using the same ROS domain. [ROS 2 optical frames](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) · [ROS depth image conventions](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst) · [Commands](perception_benchmark_protocol.md)

## Operating profiles

The optional launch profiles use the existing parameter conventions. Explicit parameters override the selected profile.

| Profile | Purpose |
|---|---|
| `normal` | Standard dual-camera topics and demand-gated aligned depth/cloud. Set `source:=physical` for the devices after acceptance |
| `development` | Normal topics plus demand-gated debug RGB |
| `calibration` | Gripper full-resolution RGB with external camera off by default. Use compatible exported calibration files and retain raw pixels |
| `low_bandwidth` | Native Microdia JPEG with full-resolution raw publication disabled, and external alignment and cloud disabled by profile. Request an AI resolution explicitly if needed |
| `cloud` | Demand-gated point cloud at 5 Hz unless overridden |
| `benchmark` | Eager configured processing and observer for repeatable workloads |
| Simulation | Existing `remibot_perception cameras.launch.py mode:=sim` with its independent clock and domain |

The AI output accepts 1920 × 1080, 1280 × 720, 960 × 540, 640 × 360 and 320 × 180 among configurable positive dimensions. Workload measurements use selected sizes, with no default AI resolution. Runtime recovery and profile selection are documented separately. [Fault recovery](perception_fault_recovery.md) · [Physical acceptance](perception_physical_validation.md)
