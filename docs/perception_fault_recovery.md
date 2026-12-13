# Camera fault detection and recovery

Each camera owns its source, one capture worker, one processing worker and a replacement slot of capacity one. A source fault closes only that camera's session. The supervisor stops and joins the processing worker, releases SDK frames and temporal/registration state, and destroys the source before opening another handle. V4L2 teardown stops streaming, unmaps buffers and attempts to restore controls. The other camera has its own supervisor and continues to own its device.

The default backoff starts at 250 ms, doubles up to 5 s and permits eight retries per episode after the initial failure. A session must deliver valid frames for the configured stable interval before it replenishes the retry budget. After exhaustion the source stays in `ERROR` and publishes diagnostics until a component reload or process restart. An invalid static configuration or a duplicate publisher stops the affected source. Recovery never switches to generated imagery. [Recovery policy](../src/remibot_perception_cpp/src/recovery.hpp) · [Camera components](../src/remibot_perception_cpp/src/components.cpp)

```mermaid
stateDiagram-v2
  [*] --> INITIALIZING
  INITIALIZING --> STREAMING: first valid sample
  INITIALIZING --> DEGRADED: startup error
  INITIALIZING --> DISCONNECTED: device unavailable
  STREAMING --> DEGRADED: invalid or stalled stream
  STREAMING --> DISCONNECTED: device removed
  DEGRADED --> RECOVERING: release then backoff
  DISCONNECTED --> RECOVERING: release then backoff
  RECOVERING --> STREAMING: first valid sample
  RECOVERING --> DEGRADED: failed retry
  RECOVERING --> DISCONNECTED: device still absent
  DEGRADED --> ERROR: retry limit
  DISCONNECTED --> ERROR: retry limit
  ERROR --> [*]: unload or stop
```

| Condition | Handling and evidence |
|---|---|
| Initialization, SDK or V4L2 failure | Initialization and acquisition counters distinguish failures before and after a device opens. Explicit unplug signals report `DISCONNECTED`. Other recoverable driver errors report `DEGRADED`. A serial or stable udev path is recommended for deterministic device selection |
| Stalled or continuously invalid source | The default 5 s watchdog checks time since a valid processed sample. Individual defects increment counters. Sustained failure triggers handle release and retry |
| Invalid JPEG | Validate JPEG start and frame header dimensions before passthrough. When decoded pixels are requested, count codec or geometry failures too. Header validation does not certify entropy-coded scan integrity |
| Sequence and time | Count sequence gaps separately from one-slot replacements. Reject known source timestamp regressions within a session and published ROS timestamp regressions across sessions. A device without a known host mapping uses the existing arrival fallback |
| Stale processing | Discard aged frames at processing entry and check age again before publishing. The queue retains only the newest pending packet. Downstream DDS and consumer waiting time remain outside this source-side freshness policy |
| Missing node or process | The monitor emits `UNAVAILABLE` when a configured camera health heartbeat is absent or expires. Component-local retry handles acquired-source faults. A crashing process needs launch or service supervision |
| Device re-enumeration | A new source resolves the device again. A stable path or unique serial is preferred. The container has to see the replacement device node and have matching permissions |

Each camera publishes structured statuses on `/camera_diagnostics` with state, valid-frame ROS stamp and age, calibration availability, timestamp validity, acquisition/processing metrics, retry counters and queue occupancy. The monitor publishes both camera statuses and the aggregate on `/perception_health`. The launch sets heartbeat TTL to at least 3 s and three camera health periods by default. An explicit `health_timeout_ms` must cover at least two periods. Camera `warn_age_ms` and `error_age_ms` default to 500 ms and 3,000 ms. The consumer-facing age uses host-mapped capture time. RGB pairing remains an approximate timestamp association on `/camera_sync`.

## Synthetic injection

The launch arguments `external_faults` and `gripper_faults` accept ordered, non-overlapping `kind:start_ms:duration_ms` intervals, measured from that camera's supervisor startup. The physical source rejects them. Supported kinds are `init`, `timeout`, `disconnect`, `exception`, `invalid`, `stale`, `timestamp` and `processing_delay`. The latter delays that source's worker by 90 ms. No system or kernel faults are injected.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=99
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=synthetic \
  executor:=single source_timeout_ms:=1000 health_period_ms:=100 \
  retry_initial_ms:=100 retry_max_ms:=300 retry_attempts:=25 recovery_stable_ms:=350 \
  gripper_faults:=init:0:450,invalid:1450:350,stale:2000:320,timestamp:2520:320,disconnect:3100:650,timeout:4750:1500,exception:7400:470,processing_delay:8750:420
```

Use a companion `soak_perception.py` probe at a 250 ms or 500 ms interval. Compare raw external and gripper topics. Assess health, recovery and timestamp order separately from subscriber delivery. The graph tests also exercise component unload/reload, subscriber reconnection and retry exhaustion. [Graph tests](../src/remibot_perception_cpp/test/test_graph.py) · [Benchmark commands](perception_benchmark_protocol.md)
