# Remibot6 Phase 1 perception performance

## Results at a glance

The C++ pipeline was built and exercised in the existing Humble image. The dual-camera A–D comparison used two generated-stream trials per layout, each with a 5 s warm-up and an 8 s measurement window. The external probe was an independent Python process. The C++ observer remained active in each comparison. Hardware enumeration exposed neither camera during this work, so **physical FPS targets are pending**. [Benchmark CSV and JSON](assets/perception_phase1/benchmarks/) · [Protocol](perception_benchmark_protocol.md)

| Layout | External RGB FPS | Native depth FPS | Aligned depth FPS | Gripper RGB FPS | Cloud Hz | Launched CPU (% of one core) |
|---|---:|---:|---:|---:|---:|---:|
| A · Python reference path | 27.21–29.63 | 28.72–29.00 | 26.24–29.99 | 25.88–26.85 | 4.88–4.99 | 94.11–94.75 |
| B · C++ standalone | 28.26–29.00 | 25.72–27.24 | 20.41–25.21 | 9.19–16.58 | 4.34–4.87 | 98.37–101.16 |
| C · C++ composed, IPC off | 29.75–29.87 | 29.76–29.87 | 29.51–29.62 | 27.24–27.36 | 4.87–5.00 | 87.70–88.12 |
| D · C++ composed, IPC on | 29.51–29.61 | 29.39–29.65 | 28.63–29.28 | 26.23–26.77 | 4.61–4.74 | 88.12–91.30 |

Figures are the smaller and larger observations from the two runs. Camera rates are **external subscriber** rates. CPU is the measured launched process tree, excluding the benchmark subscriber. For D the probe received 285.57–290.45 MB/s across all enabled streams. The launched process tree ended at 279–284 MiB of summed RSS in D, versus 377–378 MiB in B. That RSS method can count shared pages more than once. Python subscriber CPU was 46–56% of one core in D. [Trial 1](assets/perception_phase1/benchmarks/repeat1/synthetic_all.csv) · [Trial 2](assets/perception_phase1/benchmarks/repeat2/synthetic_all.csv)

The previous physical probe received external RGB 17.28 FPS, native depth 18.06 FPS, aligned depth 17.50 FPS, gripper RGB 28.11 FPS and cloud 4.81 Hz. Subscriber payload was 242.10 MB/s and physical process CPU was approximately 288% of one core. The synthetic trials omit USB and SDK alignment, use different scene and codec content, and include an extra observer. They cannot establish a physical throughput or CPU improvement. [December physical probe](../data/camera_evaluation_summary/evidence/ros2/physical-ir.json) · [Evaluation report](dual_camera_evaluation_report.md)

## Incremental effects

- **C++ migration.** Comparing A and B changes the process topology as well as the message construction language. B's camera source and publisher windows stayed near 30 FPS, with no reported sequence, replacement or stale increments in these runs. Its Microdia subscriber received 9.19–16.58 FPS. The pronounced publisher-to-subscriber gap identifies a delivery problem under this workload. It does not isolate a DDS implementation defect, scheduling effect, serialization cost or subscriber backlog. The test did not isolate the C++ language change from those factors. A is the original Python transport and depth-conversion path supplied with an identity-registration fixture and NumPy cloud. A and B also use different OpenCV builds.
- **Composition.** B to C asks the same C++ components to share one process, still with IPC disabled. C received more gripper, native depth and aligned depth frames and used less measured process-tree CPU across both trials. These results favor composition on the tested host and load. A split container remains available when the camera failure domains need to be isolated.
- **Intra-process communication.** C to D changes the IPC flag in the same container. The read-only observer reported **1,355/1,355** and **1,354/1,354** cumulative observations over the four streams through IPC in D, including warm-up. It reported zero intra-process deliveries in A–C. A separate Python client continued receiving images over DDS. D did not give a repeatable increase in external FPS or reduction in CPU compared with C. It gives a verified local ownership path while continuing to support external consumers.
- **Computation stages.** In D, the median across diagnostic windows of JPEG decode P95 was about 14.4–14.5 ms. Native and RGB-axis depth conversion had window P95 medians of about 0.9–1.1 ms each. Gripper publisher source-age P95 window medians were about 20.1–20.3 ms. Timings use separate instrumentation points and should not be added as an end-to-end delay. The synthetic registration stage is an identity-raster handoff.

## Demand, scheduling and optional transport

| Check | Observation |
|---|---|
| Demand gating | With the same external subscriptions and the observer off, eager processing performed 248 registrations and 42 cloud builds by the last diagnostics sample, including warm-up. Gated processing performed neither. The six-second launched-tree CPU changed from 70.97% to 62.00% of one core in this single pair |
| Queue overload | At a generated 120 FPS JPEG input, the source retained approximately 120 FPS, the decoder ran at about 106 FPS and the external subscriber received 88.61 FPS. The bounded slot reported 129 replacements through the last diagnostics sample. Subscriber age P95 was 19.84 ms in the measured window |
| Executor selection | A single-threaded shared executor with the capture and processing workers unchanged delivered 29.62 FPS external RGB, 29.50 FPS aligned depth and 27.21 FPS gripper RGB, with 89.69% launched-tree CPU. This single run overlaps the multithreaded results in CPU and external RGB. Executor sizing needs longer tests with representative callback workloads |
| Split containers | The short split trial received 29.83 FPS external RGB, 23.26 FPS aligned depth and 11.07 FPS gripper RGB. The observer lived in a separate process and recorded DDS delivery. Split layout is available for fault isolation and needs throughput validation before deployment |
| Compressed gripper endpoint | The generated JPEG stream delivered 29.74 FPS at 1.20 MB/s alongside 25.01 FPS raw RGB at 156.71 MB/s. Re-encoding median-window P95 was 6.06 ms. The short raw-only case used 56.82% launched-tree CPU versus 84.80% with the additional encoder and receiver |

The compressed fixture has low spatial complexity. Its ratios do not predict bandwidth on kitchen imagery. The probe counted compressed message bytes without decoding them. A consumer choosing JPEG must budget its own decode latency and assess image quality. The C++ internal path uses decoded buffers. The later Phase 1.1 measurements cover direct Microdia JPEG passthrough for external consumers. See the [data-path optimization report](microdia_data_path_optimization.md). [Demand gated](assets/perception_phase1/benchmarks/demand_gated/synthetic_demand_D.json) · [Demand eager](assets/perception_phase1/benchmarks/demand_eager/synthetic_demand_D.json) · [Overload](assets/perception_phase1/benchmarks/overload/synthetic_jpeg_D.json) · [Single executor](assets/perception_phase1/benchmarks/single_executor/synthetic_all_D.json) · [Split](assets/perception_phase1/benchmarks/split/synthetic_all_D.json) · [Compression](assets/perception_phase1/benchmarks/workloads/synthetic_compressed_D.json)

## Offline recorded-frame computation

| C++ kernel | Synthetic P50 / P95 (ms) | Recorded frame P50 / P95 (ms) |
|---|---:|---:|
| RGB output packing | 0.030 / 0.040 | 0.031 / 0.041 |
| Native Z16 scaling and validity | 0.245 / 0.279 | 0.246 / 0.269 |
| RGB-axis metric conversion | 0.255 / 0.312 | 0.261 / 0.302 |
| Cloud, stride 1 | 3.885 / 4.129 | 3.125 / 3.349 |
| Cloud, stride 2 | 1.052 / 1.112 | 0.842 / 1.013 |

Each result has 300 timed repetitions. The recorded test uses the saved D435i frame from session `20261211T173130.064898Z-depth` and its saved factory calibration and scale. The fixture starts from already registered Z16, so these results isolate conversion/packing and cloud kernels. The stride-2 recorded case reduced P95 cloud time by about 70% while sampling roughly one quarter of the grid. It does not measure feature retention. [Synthetic kernel measurements](assets/perception_phase1/benchmarks/offline_compute_synthetic.csv) · [Recorded kernel measurements](assets/perception_phase1/benchmarks/offline_compute_recorded.csv)

At the end of each combined D trial, the external source reported 519,168,000 explicitly copied bytes across RGB and two IR rasters. The counter includes warm-up. Metric depths, RGB conversion and cloud packing write output data. Middleware, codec scratch, vector initialization and subscriber-side copies are outside the explicit counter. Source and processing pacing, including out-of-window counters, is retained in the JSON diagnostics.

## Software verification and deployment limits

- The Humble build completed for the C++ package, Python reference, description, console and bringup dependency chain. Five C++ product and timing tests and one ROS graph test passed. Five existing Python perception interface tests also passed.
- The graph test verifies dynamic load, unload and reload, both IPC settings, external Python reception, valid image packing, CameraInfo geometry, timestamp pairing, sensor-local TF, same-stamp cloud/raster projection, optional temporal processing and demand-gated rectification. It exercises JPEG, debug, IR and AI output using synthetic fixtures.
- Headless RViz subscribed to both RGB topics while the composed C++ observer remained active. Both generated images were visible and RViz reported healthy global status. [RViz capture](assets/perception_phase1/benchmarks/rviz_smoke.png) · [ROS graph evidence](assets/perception_phase1/benchmarks/rviz_connections.json)
- The unchanged MuJoCo launch passed the existing probe. It delivered 10.45 FPS external RGB, 11.88 native depth, 11.50 aligned depth and 11.57 gripper RGB. It produced 95 exact-stamped RGB pairs, 21 stationary external and 23 moving gripper TF lookups, and a zero P95 Z discrepancy across 1,664 paired cloud samples. These are simulation checks. [Simulation probe](assets/perception_phase1/benchmarks/simulation_probe.json)
- Physical USB starts, cable and hub effects, source-alignment cost, calibrated optical accuracy and the actual external-consumer load remain open. The C++ startup reports source-local faults and does not automatically reopen devices. Investigate controlled restart and RMW/host transport profiles on the physical bench before replacing the Python default.
- Raw depth remains the reference. Temporal processing is explicit, spatial processing is omitted from the C++ precision path and no correction was fitted from the campaign shift. No URDF, mount geometry or calibration values were changed.

Start with the shared C++ container and IPC when an in-process consumer can use it. Keep the Python launch available until the repeated physical protocol succeeds. Add the target AI consumer and RViz to repeatable long-duration trials and profile the external delivery path under load. [Reproduction and rollback commands](perception_benchmark_protocol.md)
