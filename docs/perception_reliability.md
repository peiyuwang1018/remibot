# Perception reliability and configuration

## Fault isolation

A single C++ supervisor owns each camera's device and its processing worker. The same source-local recovery rules apply in shared, split and hybrid layouts. Split gives the camera workers separate container processes. Hybrid keeps camera sources in standalone executables and puts synchronization, health and the optional observer in a composed downstream container. The downstream image connection in hybrid crosses process boundaries. [Recovery state machine](perception_fault_recovery.md) · [Architecture diagram](perception_architecture.md)

In each clean 13-second injection run, the gripper exercised initialization errors, a disconnect, timeout, invalid JPEG, stale frames, timestamp regression, an acquisition exception and a short processing slowdown. The external source stayed streaming. Short 250 ms external subscriber windows varied with arrival phase, so the test uses continuity and state to verify fault isolation.

| Layout | Retry attempts | Reconnected sessions | Invalid / stale / regressing gripper frames | External recovered sessions | Final healthy cameras |
|---|---:|---:|---:|---:|---:|
| Shared | 10 | 4 | 10 / 10 / 10 | 0 | 2 |
| Split | 10 | 4 | 10 / 10 / 10 | 0 | 2 |
| Hybrid | 10 | 4 | 10 / 10 / 10 | 0 | 2 |

The four successful sessions include recovery from the initial open failure. Measured from the first observed disconnect state to the first observed streaming state, the sampled transition took approximately **0.50–0.80 s** across the layouts. From the first timeout-window degradation to streaming it was **1.30–1.36 s**, including the detection window. State logs are snapshots about 250 ms apart. They characterize the synthetic test setup. The automated graph tests further verify an unaffected external camera receives frames throughout faults, a removed source becomes unavailable and resumes on reload, and an exhausted policy stops after the configured attempts. [Fault timelines and counters](assets/perception_phase12/benchmarks/reliability/) · [Regression tests](../src/remibot_perception_cpp/test/test_graph.py)

![Software fault state timelines by layout](assets/perception_phase12/figures/03_recovery.png)

An early shell harness failed to stop all workers before it reused the ROS domain. The duplicate-publisher safeguard blocked the conflicting sources. Those trials were excluded from the fault and stress comparison. The replacement harness starts a process group, checks that the launch stays alive and uses a distinct domain for each scenario. This also reduces interference from prior ROS discovery and shared-memory resources.

## Backpressure and computational load

The smoke and load trials used generated external RGB and a 640 × 360 gripper AI output. CPU/memory load used two arithmetic workers and one continuous 32 MiB array-copy worker. These were fixed 15-second workloads, with no inference models or GPU load.

| Trial | External RGB median FPS | Gripper AI median FPS | Gripper median window P95 age (ms) | Gripper max observed age (ms) |
|---|---:|---:|---:|---:|
| Smoke, ordinary Python reader | 28.76 | 28.76 | 23.22 | 24.72 |
| CPU and memory workers | 25.96 | 29.22 | 23.74 | 26.87 |
| Slow callback, block and reconnect, depth 5 | 14.33 | 14.22 | 192.45 | 248.84 |
| Slow callback, block and reconnect, depth 1 | 14.39 | 14.38 | 47.49 | 66.53 |

The slow test slept 65 ms per gripper callback, temporarily blocked that callback and destroyed/recreated its subscription. Python's single executor also delayed the external RGB subscription. Both camera sources remained streaming and the gripper subscriber resumed. With depth 5, subscriber ages exceeded the 180 ms source freshness gate because consumer queueing and scheduling occur after publication. History depth 1 cut the gripper's median window P95 age from 192.45 ms to 47.49 ms while delivered FPS stayed around 14. Use shallow consumer history and check timestamps when images enter inference. The overload trials missed the 28 FPS target under a slow callback or CPU-contended external reader. [Stress and reconnection measurements](assets/perception_phase12/benchmarks/reliability/)

## Long-duration synthetic stability

![Dual-camera synthetic soak with camera rate, latency, CPU and RSS](assets/perception_phase12/figures/04_soak.png)

The soak subscribes to D435i-equivalent RGB, native depth, aligned depth and 5 Hz cloud plus a 640 × 360 Microdia-equivalent AI image. It uses a shared single-threaded executor with dedicated acquisition and processing workers. The window logs aggregate subscriber FPS, P50/P95/max host-mapped source age, reordered stamps, camera process CPU, RSS and thread count. [Soak files](assets/perception_phase12/benchmarks/soak/) · [Computed summary](assets/perception_phase12/benchmarks/soak_summary.json)

The recorder completed **1,800 seconds** with 60 nearly 30-second windows. The first 20 windows form the 10-minute checkpoint. Every image stream met 28 FPS in every logged window. Point-cloud delivery stayed close to its separate 5 Hz configuration.

| Subscriber stream | First 10 min min–max FPS | Full 30 min min–max FPS | Full range of window P95 age (ms) | Max observed age (ms) |
|---|---:|---:|---:|---:|
| External RGB | 29.09–29.73 | 28.08–29.73 | 2.92–3.97 | 10.65 |
| Native depth | 28.66–29.60 | 28.66–29.76 | 5.38–9.28 | 15.99 |
| Aligned depth | 28.63–29.63 | 28.63–29.73 | 10.05–14.76 | 22.68 |
| Point cloud | 4.67–4.97 | 4.67–4.97 | 11.74–20.48 | 27.17 |
| Gripper AI RGB | 29.30–29.78 | 29.23–29.83 | 16.55–19.97 | 26.79 |

Both cameras stayed in `STREAMING` and the aggregate ended at 2/2 healthy. No reordered image or cloud stamps were observed. Queue snapshots stayed within the one-slot capacity. Diagnostics reported no queue replacements, acquisition or decode errors, source gaps or recoveries in the steady workload. The shared camera process used **71.27–81.72%** of one logical core and **108.59–113.58 MiB RSS**, with a median of **109.0 MiB** and no sustained upward trend. The thread count ranged from **21 to 26** and ended at **26**. These measurements cover generated images, including registration, cloud packing and AI resize. Actual USB reliability and exposure timing remain pending.

A companion recorder sampled 40 source and publisher diagnostic windows over 20 minutes during the same run with no additional image subscriptions. Both sources and their corresponding RGB publishers measured approximately **30 FPS** in every recorded diagnostic sample. External RGB capture-to-publish P95 ranged from **1.01 to 1.68 ms** and gripper AI capture-to-publish P95 ranged from **11.16 to 19.86 ms**. Whole-frame processing P95 ranged from **4.55 to 8.97 ms** for the external source and **11.03 to 19.74 ms** for the gripper. These are ranges of source diagnostic percentiles from the sampled windows. [Source-stage capture](assets/perception_phase12/benchmarks/soak_stages/health.jsonl)

## Recommended deployment

Use the shared layout with `executor:=single` as the starting configuration for normal perception and keep IPC available for local consumers. The tests show source-local recovery in shared layout and favorable delivery under the composed workload. Split is the deployment choice when isolating a full camera process crash has priority. Hybrid is available when source processes must have independent lifecycle or resource management while timing and health remain composed. The measured source faults exercise recoverable software failures. A process kill at the wrong layer or a hardware driver's blocking failure has a different failure boundary.

Treat camera health as availability information for motion planners and AI. Perception has no authority to activate actuators during recovery. Keep the existing safety and motion system separate. Next, establish the physical dual-camera throughput and run controlled replug and repeated start/stop on the real devices. [Acceptance procedure](perception_physical_validation.md)
