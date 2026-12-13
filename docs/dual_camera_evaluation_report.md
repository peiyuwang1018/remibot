# Remibot6 dual-camera performance evaluation

**Junjie Tang · Remibot6 · December 2026 experimental campaign**

**Preliminary Engineering Performance Evaluation**

## Executive summary

- **D435i depth.** Across 10 retained runs at 200, 300, 400 and 800 mm, raw depth RMSE was **1.43–3.46 mm** against the entered references, with at least **99.95%** valid pixels in the selected regions. At 1,000 mm, raw RMSE reached 4.38–4.59 mm. At 1,500 mm, it varied from 6.64 to 44.94 mm. The target placement, physical measurement datum and setup repeatability limit these results.
- **Depth processing.** Spatial filtering shifted the same samples **+2.78 to +4.20 mm** in all 17 populated runs. A replay of the librealsense integer spatial filter matched all 4,300,800 pixels across 14 saved frames. Carrying fractional values between passes reduced the corresponding ROI shifts to **−0.11 to +0.29 mm**. The result supports using raw depth as the reference and treating temporal filtering as a separate, task-specific option.
- **Microdia optics.** Among the six tested working distances, **200 mm** gave the highest observed sharpness in both captures. On the original 41-image cohort, fisheye gave **0.235 px** held-out RMS versus **0.276 px** for pinhole. Testing the same fits against 23 additional images gave about **1.16 px** versus **1.22 px**. The fisheye fit is a preliminary baseline. Full-field rectification, physical FOV and close-range task performance still require physical validation.
- **Dual capture and integration.** The 60 s standalone dual-camera benchmark delivered 29.98 FPS per D435i stream and 29.78 FPS from Microdia with zero recorded sequence gaps. The physical ROS 2 probe with IR and cloud received 17.28 FPS external RGB, 18.06 FPS native depth and 28.11 FPS gripper RGB. The later USB faults and the gap between capture and ROS 2 rates warrant separate follow-up.
- **Mounting.** The virtual near-tip camera sees its target at 113–136 mm, short of the observed 200 mm focus checkpoint. Retain the candidate as a mechanical starting point and test adjustability, imaging at the approach and final grasp, finger occlusion and cable clearance. Physical camera-to-robot transforms and grasping accuracy remain unmeasured.

[Consolidated results and source inventory](../data/camera_evaluation_summary/results.json) · [中文报告](dual_camera_evaluation_report_CN.md)

## 1. Evidence, scope and methodology

### 1.1 Inventory and data quality

| Original evidence group | Scope | Quality and use |
|---|---|---|
| D435i depth | 18 sessions, 17 × 300 distinct captured frames, 5,100 frame sets in total | Two suspect references and one empty session. 4,500 frames in 15 retained runs. Five paired processing variants on every populated run |
| D435i planes | 14 shared snapshots, five variants each, 70 fits | Independently recomputed residuals from original PLY and saved plane equations. Snapshot distance is raw ROI median Z |
| D435i dimensions | Four point pairs from two frozen captures | Three suspect references or feature correspondences. One 100 mm reference |
| Earlier stereo, RGB-D and cloud checks | Six saved frames, including four in Docker scratch | Scene-specific fill and vertex counts. No comparable metric target or sensor timing record in those folders |
| Microdia focus | 14 windows, 429 frame scores, 14 lossless snapshots | Six entered distances, two ROI sizes, two or three windows per distance. Full sequences of original frames unavailable |
| Microdia intrinsics | 64 PNGs in 11 sessions | Original 41 PNGs in eight sessions, plus 23 PNGs in three later sessions. All 64 files have distinct hashes |
| Capture benchmarks | 12 timed run records and three control records | Original benchmark counters, rates, frame interval summaries and readbacks. Individual frame timestamps unavailable |
| ROS 2 and simulation | Three distinct run probes, one mount evaluation, two launch logs | Physical dual-camera, Microdia-only and simulated results. Duplicate copies of the physical and simulation probes counted once |
| Other diagnostics | Viewer capture and depth-update log, host USB journal excerpt | Short viewer overlap and startup behavior. USB errors show events on the host and do not assign a root cause |

The depth data were stored under `<main-workspace>/data`, the main checkout mounted as `/root/kitchen_arm_ws/data` by Docker. Microdia originals were under this camera worktree’s `data/gripper_optics`. The workspace, main checkout, three Remibot containers and their mounts, ROS logs, scratch data and analysis artifacts were inspected. The December 1 arm recording, synthetic evaluation UI runs and unrelated build logs do not contribute physical camera scores. The [inventory](../data/camera_evaluation_summary/inventory.csv) identifies each session, source folder, counts, conditions, status and source-file hashes. [Evidence notes](../data/camera_evaluation_summary/README.md) identify archive locations and duplicate records.

### 1.2 Metric definitions

- **Depth.** Each observed frame contributes the mean of valid positive samples in a 50 × 50 RGB-grid patch. Bias is the mean frame mean minus the entered axial reference. RMSE and P95 absolute error use the distribution of frame-mean errors. Temporal SD is the population SD of valid frame means, and within-frame spatial SD measures dispersion inside a patch. Valid-depth ratio is the positive-pixel count divided by observed ROI pixels. Cloud variants report point retention against the raw ROI. Between-run ranges are descriptive repeats, with no assumption that consecutive frames or repeated placements are independent.
- **Planes and dimensions.** The recorder fit an Open3D RANSAC plane with 3 points per hypothesis, 500 iterations and a 2 mm inlier threshold. This report verifies all-point and inlier residuals against the stored fit, then evaluates each fit on the same raw point set. Dimensions use the Euclidean separation of two picked RGB-optical XYZ vertices. Local 5 × 5 aligned-depth neighborhoods screen for possible depth changes at the picks.
- **Focus and calibration.** Sharpness is the grayscale Laplacian variance inside the saved ROI. Recompute statistics from each roughly one-second window and cross-check a saved snapshot per window. For intrinsics, fit original corner coordinates and independently redetect them on the PNGs. Use an interleaved 27-corner subset to solve held-out pose and score the other 27 corners in original pixels. The central/peripheral split uses normalized elliptical radius 0.75. Record counts for each split.
- **Timing.** Source-device interval statistics remain distinct from recorder sampling, publisher source-to-publish age and subscriber delivery. Sequence gaps are observable gaps at the measurement point. No benchmark captured USB bus utilization or sensor exposure-to-exposure skew.

## 2. Intel RealSense D435i

### 2.1 Depth accuracy and temporal behavior

All 17 populated depth runs used 640 × 480 at a nominal 30 FPS, enabled emitter with 150 power readback, and 15 filter warm-up frames. ROI positions changed through the campaign. Depth was recorded as **native stereo optical Z registered onto the RGB pixel grid**, at approximately 1 mm per Z16 count. This is the coordinate compared with the entered reference.

| Entered distance (mm) | Retained runs × frames | Raw signed bias (mm) | Raw RMSE (mm) | Temporal SD (mm) | Raw P95 absolute error (mm) | Valid depth (%) |
|---:|:---|---:|---:|---:|---:|---:|
| 200 | 3 × 300 | +1.50 to +2.34 | 1.50–2.34 | 0.06–0.09 | 1.60–2.49 | 99.95–100.00 |
| 300 | 2 × 300 | +2.26 to +3.45 | 2.26–3.46 | 0.13–0.19 | 2.48–3.79 | 100.00 |
| 400 | 2 × 300 | +1.81 to +1.83 | 1.83–1.85 | 0.24–0.25 | 2.19–2.22 | 100.00 |
| 800 | 3 × 300 | −1.70 to −0.37 | 1.43–2.16 | 1.21–1.38 | 2.79–3.85 | 100.00 |
| 1,000 | 2 × 300 | +3.62 to +3.77 | 4.38–4.59 | 2.46–2.62 | 7.61–7.91 | 100.00 |
| 1,500 | 3 × 300 | −8.32 to −2.00 | 6.64–44.94 | 6.15–44.16 | 12.12–13.12 | 99.90–100.00 |

![Depth bias, RMSE, temporal noise and valid-depth ratio versus entered target distance](assets/camera_evaluation/01_depth_accuracy.png)

*Figure 1. Each mark is one run at the entered distance. Overlapping marks indicate similar results. Only pixel-grid variants have a valid-depth ratio. Ranges in the table are across runs. [Per-run depth results](../data/camera_evaluation_summary/depth.csv).*

- **Reference discrepancies.** `175456.268101Z-depth` has 400 mm entered and a 799.62 mm raw mean. A subsequent run with the same ROI has 800 mm entered and a 799.63 mm raw mean. `180319.059566Z-depth` has 800 mm entered and a 1,003.61 mm raw mean. The next same-ROI run has 1,000 mm entered and a 1,003.62 mm raw mean. A stale input is plausible in both cases. The original values remain in the full results. Absolute-accuracy ranges exclude the two sessions, and paired filter differences use the shared samples without altering the references. The 1,500 mm `180752.992281Z-depth` session closed at zero frames. No recordings were found at 500 or 600 mm.
- **Long-distance transient.** Six consecutive frame means in `180851.309477Z-depth` dropped to 1,070–1,431 mm. The transient affected only 2% of frames, so P95 absolute error stayed near 13 mm while RMSE rose to 44.94 mm. The record establishes the transient and leaves its cause unresolved. All six frames stay in the reported metrics.
- **Recorder cadence.** SDK timestamps across the stored samples correspond to 11.81–13.56 recorded FPS and 362–460 omitted sequence values per 300-frame run. The viewer performs full-frame projection and filter comparisons while sampling the latest available frames. These gaps describe the evaluation recorder and could include upstream gaps. The standalone benchmark separately measures near-30 FPS capture.

### 2.2 Paired processing and systematic shift

| Variant | Run mean shift from raw, all 17 runs (mm) | Retained runs with lower frame-mean RMSE | Retained runs with lower temporal SD | Measurement implications |
|---|---:|---:|---:|---|
| Spatial | +2.78 to +4.20 | 3/15 | 11/15 | Within-frame SD fell in 13/15 runs. Shared raw valid mask |
| Temporal | −1.00 to −0.24 | 12/15 | 15/15 | Median run SD fell from 1.21 to 0.57 mm. Shared raw valid mask |
| 5 mm voxel | −0.068 to +0.462 | 5/15 | 4/15 | Retained 0.64–35.98% of raw ROI points in the 15 retained runs |
| Statistical, 20 neighbors, 2 SD | −0.179 to +0.001 | 7/15 | 1/15 | Retained 92.49–95.88% of raw ROI points in the 15 retained runs |

![Paired depth shifts and spatial replay comparison](assets/camera_evaluation/02_filter_comparison.png)

*Figure 2. The left panel shows time-matched ROI frame means, including two sessions with suspect entered references. The right compares the spatial shift on 14 saved frames with the same sweeps without stepwise quantization. [Paired results](../data/camera_evaluation_summary/paired_filters.csv) · [Spatial replay](../data/camera_evaluation_summary/spatial_replay.csv).*

The [acquisition code](../perception/camera.py) applies SDK depth-to-color alignment first. The [evaluation code](../perception/evaluation/analysis.py) then runs spatial and temporal processing **independently**, on the aligned Z16 depth frame before ROI extraction. No depth-to-disparity or disparity-to-depth transform runs on this path. Spatial magnitude is 2, alpha 0.5 and delta 20 Z16 counts (about 20 mm with the saved scale). Temporal alpha is 0.4 and delta is 20. Both use a zero hole-fill parameter, with temporal persistence disabled, and the original zero mask is reapplied. All three raster variants have identical valid-depth masks across every recorded ROI frame. Voxel and statistical filtering start from the raw RGB-optical ROI cloud. Their Z summaries transform points back to the native stereo axis. [Recorded filter metadata and inputs](../data/camera_evaluation_summary/inventory.csv) · [librealsense filter pipeline](https://github.com/realsenseai/librealsense/blob/v2.59.2/doc/post-processing-filters.md).

The confirmed mechanism for these captures is **repeated integer rounding during the spatial sweeps**. The librealsense depth branch sweeps in both directions along rows and columns. With alpha 0.5 and integer neighbors, half-count blends occur and are rounded upward before the next recursive step. Applying the same passes, threshold comparisons and final raw mask yielded **zero pixel disagreements** with all 14 saved filtered rasters. The saved per-snapshot shift was +2.84 to +4.45 mm. Fractional replay produced −0.11 to +0.29 mm on those same ROIs. Alignment, local gradients and discontinuities can influence which blends occur or account for the small fractional residual. A depth/disparity conversion cannot explain this recorded path. The fractional counterfactual does not measure a native disparity-filter pipeline. Any compensation would require independent validation. [librealsense v2.59.2 spatial filter source](https://raw.githubusercontent.com/realsenseai/librealsense/v2.59.2/src/proc/spatial-filter.h).

Median across-run mean processing times were 9.22 ms spatial, 1.01 ms temporal, 45.57 ms voxel and 51.80 ms statistical. Cloud values include the ROI projection cost. Baseline raster processing was recorded as zero by construction. The durations characterize this evaluator and host. [Depth processing results](../data/camera_evaluation_summary/depth.csv).

### 2.3 Plane fits, dimensions and edges

![Plane fitting residuals and inlier ratio by measured raw ROI depth](assets/camera_evaluation/03_plane_fitting.png)

*Figure 3. One point per stored plane fit. The distance axis uses the observed median of the raw aligned ROI. The plane snapshots have no independently recorded reference distance. The inlier cutoff is 2 mm; each common-ROI residual uses the same raw points within a capture. [Plane results](../data/camera_evaluation_summary/plane.csv).*

Raw all-point RMSE was **0.29–0.52 mm** at 202–402 mm observed Z (six snapshots, 99.92–100% inliers), **2.65–4.56 mm** near 800 mm (three, 46.92–61.56%), **5.59–5.95 mm** near 1,000 mm (two, 49.16–53.48%), and **9.96–23.06 mm** near 1,500 mm (three, 16.60–32.56%). Fitted normals were 2.95–48.84° from RGB optical Z, with the largest tilt in a far snapshot. Orientation and scene structure varied alongside distance. The rise in residuals cannot be attributed entirely to distance. At the 2 mm threshold, a low inlier-only RMSE can describe a small subset of the target.

Spatial filtering lowered selected-point RMSE in 13/14 fits (median change −0.56 mm), while its fitted planes raised common-raw-ROI RMSE in 12/14 (median +2.55 mm). Temporal lowered selected-point RMSE in 13/14 (median −0.63 mm), with mixed common-ROI results (median −0.07 mm). Voxel and statistical filtering lowered their selected-point RMSE by median 0.08 and 0.07 mm respectively. Their common-ROI median changes were +0.001 and −0.041 mm. The shared-point check shows how smoothing and sample selection change the fit.

| Session suffix UTC | Entered length (mm) | 3D length (mm) | Signed error (mm) | Absolute endpoint Z separation (mm) |
|---|---:|---:|---:|---:|
| 183051.586732 | 18.32 | 173.22 | +154.90 | 106.07 |
| 183118.339904 | 18.55 | 176.13 | +157.58 | 94.14 |
| 183143.720079 | 18.55 | 62.66 | +44.11 | 31.93 |
| 184106.772586 | 100.00 | 99.85 | −0.15 | 20.10 |

![Signed 3D dimension errors for the recorded endpoint pairs](assets/camera_evaluation/04_dimension_errors.png)

*Figure 4. One manually picked pair per row. Separate scales keep the 100 mm result legible. [Distance results](../data/camera_evaluation_summary/dimensions.csv) · [Endpoint checks](../data/camera_evaluation_summary/dimension_endpoints.csv).*

The three short entered references share a frozen capture and one vertex. Their recorded Z separations alone exceed the entered lengths, so feature correspondence and a reference/unit entry issue are plausible. The evidence does not justify converting the first three values or assigning their discrepancies to depth-edge bias. The 5 × 5 projected endpoint neighborhoods were all valid, with P95–P05 Z spans of 1.0–3.8 mm. This small-window check does not measure lateral edge accuracy or exclude occlusion and alignment errors. No controlled edge-distance, material, orientation or repeated endpoint protocol was recorded. The single 100 mm result cannot establish submillimeter absolute accuracy.

### 2.4 Earlier RGB-D and cloud checks

The six December 10 snapshots include a stereo check with 1.21% native and 0.19% aligned fill, and a later RGB-D sample with 94.95% and 98.55%, respectively. The unrestricted cloud saves contained 106,945 and 288,248 vertices in their respective scenes. The crop and 10 mm voxel checks retained 113/11,946 and 1,668/163,545 raw points on different frames. These outputs verify availability and behavior of the capture and filter controls. Scene changes and emitter differences prevent a controlled fill comparison. The point-cloud guide reports a 62.86 s viewer run at 29.99 camera FPS, 29.54 cloud FPS and 18.79 rendered updates/s, with a 46.7 ms worst frameset gap. An original viewer timing trace for that run was unavailable, so those numbers remain documentation-level evidence. [Snapshot results](../data/camera_evaluation_summary/snapshots.csv) · [Point-cloud guide](point_cloud.md).

## 3. Microdia eye-in-hand camera

### 3.1 Streaming, exposure and image quality

| Requested profile | Negotiated FPS | Delivered FPS | Frames | Device interval SD / P95 (ms) | Camera video payload (Mb/s) |
|---|---:|---:|---:|---:|---:|
| 1080p MJPG at 30, auto, 60 Hz fixed | 30.000 | 24.67 | 741 | 1.31 / 43.96 | 46.84 |
| 720p MJPG at 60, auto | 60.000 | 59.53 | 1,786 | 1.56 / 19.96 | 59.82 |
| 720p MJPG at 30, auto | 60.000 | 59.53 | 1,786 | 1.59 / 20.01 | 60.02 |
| 480p MJPG at 120, auto | 120.101 | 98.81 | 2,965 | 1.98 / 12.17 | 41.26 |
| 480p MJPG at 30, auto | 120.101 | 98.83 | 2,965 | 1.98 / 12.16 | 41.49 |
| 480p YUYV at 30, auto | 30.000 | 24.69 | 741 | 1.33 / 43.97 | 121.34 |
| 1080p MJPG at 30, manual 10 ms, 50 Hz fixed | 30.000 | 29.77 | 894 | 1.91 / 36.12 | 63.79 |

Each row is approximately 30 s. The 720p and 480p MJPG requests for 30 FPS negotiated the device’s higher rates. One early 480p startup timeout is described in the lab notes. The complete repeats recorded no timeouts, V4L2 error buffers, decode or I/O failures, duplicate sequence IDs or sequence gaps. An apparent rate reduction with zero observed gaps can occur when the camera delivers frames more slowly than the negotiated profile. Auto versus manual exposure and anti-flicker controls were tested in ambient lab illumination:

| 1080p request at 30 FPS | Time (s) | Delivered FPS | Central luma mean ± SD (8-bit) |
|---|---:|---:|---:|
| Auto, 60 Hz fixed | 30.03 | 24.67 | 157.92 ± 0.21 |
| Auto, 60 Hz dynamic | 15.03 | 29.75 | 133.97 ± 3.20 |
| Auto, 50 Hz fixed | 15.03 | 20.56 | 172.04 ± 0.10 |
| Manual 10 ms, 50 Hz fixed | 15.02 | 29.76 | 141.72 ± 0.39 |
| Manual 10 ms, 50 Hz fixed repeat | 30.03 | 29.77 | 141.23 ± 1.08 |

1080p MJPG with manual 10 ms, fixed rate and 50 Hz is a repeatable profile for this lighting. The 30 s manual run averaged 13.85 ms JPEG decode (P95 24.80 ms) and 43.1% of one logical CPU core. The saved control reads cover brightness, contrast, saturation, gamma, sharpness and white balance. No focus control was exposed. No test independently varied light level, light spectrum or flicker frequency. Central luma and JPEG imagery characterize these captures and do not establish optical resolution, dynamic range, motion blur or shutter type. A separate 13.01 s physical viewer check decoded 392 frames, observed one sequence gap, and reopened the same profile. During the overlap, 55 polled D435i samples had distinct RGB and depth hashes. This verifies simultaneous updates at a sampled cadence. [Timing results](../data/camera_evaluation_summary/timing.csv) · [Benchmark data](../data/camera_evaluation_summary/evidence/benchmarks/) · [Viewer capture](../data/camera_evaluation_summary/evidence/viewer/physical.log).

### 3.2 Focus and repeatability

| Measured working distance (mm) | Capture windows / scores | ROI size (px) | Range of window medians (gray level²) | Largest within-window SD (gray level²) |
|---:|---:|---:|---:|---:|
| 50 | 2 / 60 | 384 × 216 | 9.81–10.92 | 0.36 |
| 100 | 3 / 90 | 384 × 216 | 36.62–56.24 | 3.50 |
| 150 | 2 / 60 | 384 × 216 | 165.99–202.21 | 37.90 |
| 200 | 2 / 65 | 384 × 216 | 371.68–371.78 | 25.22 |
| 300 | 2 / 60 | 384 × 216 | 174.36–184.06 | 13.71 |
| 500 | 3 / 94 | 192 × 108 | 99.02–104.75 | 8.73 |

![Microdia focus scores and within-window repeatability](assets/camera_evaluation/05_microdia_focus.png)

*Figure 5. Each marker is one capture-window median. The bars show P05 to P95 within a capture. [Focus windows](../data/camera_evaluation_summary/focus_windows.csv).*

![One saved focus ROI per working distance](assets/camera_evaluation/06_focus_roi_examples.png)

*Figure 6. The saved regions change in appearance and scale with distance. Each panel is resized for display; the scores use each native ROI. [Focus capture metadata and image provenance](../data/camera_evaluation_summary/focus.csv).*

All captures recorded 1920 × 1080 MJPG, manual 10 ms and fixed rate. The 200 mm windows differ by 0.10 gray level² in the median, despite within-window SDs of 19.5–25.2. At 150 mm, one window had a 37.9 SD and the two medians differed by 36.2. Mean whole-frame grayscale rose from 86.5–87.6 at 50 mm to 166.0–166.4 at 500 mm despite fixed exposure. Framing, texture, luminance and magnification influence Laplacian variance, and the 500 mm ROI differs. The trial labels also change across distances. **200 mm is the strongest observed checkpoint.** Neither intermediate distances nor a task-specific sharpness threshold were tested densely enough to determine a continuous usable range.

### 3.3 Calibration reproduction, pose sensitivity and field of view

The original analysis used 25 training images from `192312.717362Z-calibration`, with 16 held-out images from seven different sessions. Three later sessions add 4, 3 and 16 images and are evaluated as an additional holdout against the same training fit. The images use 1920 × 1080 MJPG, 30 FPS, manual 10 ms, a laptop-screen 9 × 6 inner-corner checkerboard and nominal 20 mm squares. OpenCV 4.11.0 independently redetected **3,456 corners in 64 images**, matching saved coordinates after allowing reversed ordering. OpenCV 4.6.0 was also checked and differed on several images and on the pinhole fit. The canonical tables use 4.11.0.

![Image-grid heatmaps for training, historical cohort and all captures](assets/camera_evaluation/07_checkerboard_coverage.png)

*Figure 7. The 25 training images occupied 11/16 cells; the 41-image cohort occupied 12/16 cells. All 64 images occupied 16/16 cells, with sparse outer cells and no data at the outermost image edges. Historical bounds were roughly u = 506–1,544 px and v = 198–1,000 px; the expanded bounds are 275–1,606 and 151–1,000 px. [Corner coordinates and detections](../data/camera_evaluation_summary/calibration_views.csv).*

| Comparison and model | Training all / central / peripheral RMS (px) | Held-out all / central / peripheral RMS (px) |
|---|---:|---:|
| Historical · pinhole | 0.236 / 0.236 / 0.238 | 0.276 / 0.278 / 0.219 |
| Historical · fisheye | 0.227 / 0.227 / 0.232 | 0.235 / 0.236 / 0.209 |
| Pose reduced · pinhole | 0.233 / 0.232 / 0.257 | 0.270 / 0.271 / 0.226 |
| Pose reduced · fisheye | 0.226 / 0.223 / 0.269 | 0.233 / 0.232 / 0.253 |
| Later holdout · pinhole | Same historical fit | 1.223 / 0.915 / 2.507 |
| Later holdout · fisheye | Same historical fit | 1.164 / 0.877 / 2.370 |

The historical training set scored 1,350 corners, with 71 peripheral. Held-out scores used 432 corners, with 16 peripheral. At the 20 px adjacent-image displacement threshold, the 25 images split into nine pose groups. Fitting one representative per group and holding out one representative in each outside session scores 486 training and 189 validation corners, of which 27 and 6 are peripheral. The 23 later held-out views have 621 scored corners, with 75 peripheral. Several high-error images come from `193909.983241Z-calibration`; the two models both exceed about 2 px on several views. Sampling and image observations changed together, leaving the relative contributions of model extrapolation, checkerboard appearance and corner localization unresolved. The fisheye model has lower overall RMS in all three comparisons. The small historic peripheral advantage is sensitive to pose selection and offers limited evidence about image boundaries.

![Pinhole and fisheye reprojection errors for the three split protocols](assets/camera_evaluation/08_reprojection_models.png)

*Figure 8. Counts above bars are the scored corners. Aggregate RMS weights by scored corners. [Model scores and counts](../data/camera_evaluation_summary/calibration_errors.csv).*

![Per-image reprojection errors for each held-out cohort](assets/camera_evaluation/09_held_out_images.png)

*Figure 9. One point per held-out image/model, in session/view order. [Per-image scores](../data/camera_evaluation_summary/calibration_per_image.csv).*

| Historical fit at 1920 × 1080 | fx / fy (px) | cx / cy (px) | Distortion coefficients | Estimated raw horizontal × vertical FOV |
|---|---:|---:|---|---|
| Pinhole, radial/tangential | 1338.98 / 1337.43 | 950.33 / 603.92 | `[-0.65162, 0.63502, 0.00452, -0.00459, -0.47667]`, k1 k2 p1 p2 k3 | Boundary inverse fails the round-trip consistency test |
| OpenCV fisheye | 1135.95 / 1135.05 | 939.13 / 615.97 | `[-0.16597, 0.31094, -1.18754, 1.43829]`, k1 k2 k3 k4 | 97.8° × 56.6° |
| Pose-reduced fisheye | 1104.02 / 1103.13 | 939.81 / 616.74 | `[-0.13860, 0.27425, -1.01493, 1.15800]` | 100.1° × 57.9° |

![Raw versus pinhole and fisheye rectification of the same view](assets/camera_evaluation/10_undistortion.png)

*Figure 10. Remaps use the corresponding fitted K and original output dimensions. Borders outside the source raster and different framing are expected. The image is a demonstration of the remaps. Model boundary accuracy requires independent evidence. [Fit parameters and coverage](../data/camera_evaluation_summary/results.json) · [OpenCV fisheye model](https://docs.opencv.org/4.x/db/d58/group__calib3d__fisheye.html).*

Raw FOV is the angle between model rays at image boundary samples. The pose-reduced change of 2.3° horizontally and 1.35° vertically is a model sensitivity check. No physical span-versus-distance FOV record or measured square size was located. A rigid, flat measured target with distinct tilts and views near each edge and corner is needed for full-field use and metric translation estimates.

## 4. Dual-camera system and ROS 2

![Data flow for physical D435i, Microdia and MuJoCo simulation](assets/camera_evaluation/12_dual_camera_architecture.png)

*Figure 11. The physical optical chain and the nominal simulation chain are evaluated independently. [ROS 2 interfaces](ros_camera_integration.md).*

### 4.1 Standalone capture, USB and integrated throughput

| Capture session and stream | Frames | Delivered FPS | Source interval SD / P95 / max (ms) | Sequence gaps |
|---|---:|---:|---:|---:|
| D435i only · RGB | 1,800 | 29.99 | 0.041 / 33.36 / 33.54 | 0 |
| D435i only · depth | 1,800 | 29.99 | 0.041 / 33.36 / 33.54 | 0 |
| Dual · D435i RGB | 1,800 | 29.98 | 0.016 / 33.36 / 33.36 | 0 |
| Dual · D435i depth | 1,800 | 29.98 | 0.016 / 33.36 / 33.36 | 0 |
| Dual · Microdia RGB | 1,787 | 29.78 | 1.924 / 36.12 / 36.42 | 0 |

Both D435i streams were 640 × 480 at 30 FPS, and Microdia was 1080p MJPG with manual 10 ms exposure. The standalone benchmark used no DDS layer. Microdia carried 64.24 Mb/s of compressed video payload in the dual run. The two devices had been observed on one xHCI controller on separate high-speed and SuperSpeed buses. The 480 Mb/s high-speed link rating and app payload exclude bus protocol overhead and bandwidth reservations. CPU load rose from 20.4% to 53.5% of one core and peak RSS from 102.2 to 154.1 MiB between the standalone single and dual runs. [Standalone captures](../data/camera_evaluation_summary/evidence/benchmarks/).

| Physical ROS 2 dual with IR, approximately 12 s | Received | Subscriber FPS / Hz | Subscriber payload (MB/s) | Publisher P95 source age (ms) |
|---|---:|---:|---:|---:|
| External RGB | 201 | 17.28 | 15.44 | 69.62 |
| External native depth | 209 | 18.06 | 21.40 | 72.74 |
| External aligned depth | 202 | 17.50 | 20.68 | 119.48 |
| External left / right IR | 211 / 213 | 18.25 / 18.32 | 5.40 / 5.45 | 124.49 / 124.80 |
| External colored cloud | 54 | 4.81 | 4.74 | 130.05 |
| Microdia RGB | 326 | 28.11 | 168.98 | 60.36 |

The physical dual ROS 2 subscriber received approximately **242.10 MB/s** of image and cloud data payload summed across the listed streams, before DDS overhead. The 168.98 MB/s Microdia subscriber payload is decoded RGB. Its compressed USB payload is measured separately in Mb/s. The publisher reported 145 sequence gaps on each D435i stream and four drained Microdia buffers, about 288% of one logical CPU core and 265.53 MiB peak RSS. The final Microdia-only probe delivered 27.46 FPS over 164 images. Of 326 dual and 164 single Microdia images, 325 and 163 had matching CameraInfo stamps in the respective probe windows. External image streams showed full stamp matches in the dual probe. [Physical ROS 2 dual probe](../data/camera_evaluation_summary/evidence/ros2/physical-ir.json) · [Microdia-only probe](../data/camera_evaluation_summary/evidence/ros2/gripper-final.json).

![Standalone timing distributions and delivered capture or ROS 2 rates](assets/camera_evaluation/11_frame_timing.png)

*Figure 12. The left panel shows device interval mean ± population SD and P95. The right shows delivered FPS or Hz for distinct software paths. These operating profiles differ in duration, transport, workload and resolution. [Timing results](../data/camera_evaluation_summary/timing.csv).*

The host journal identifies D435i `8086:0b3a` at USB path `6-2` and Microdia `0c45:6368` at `5-1.1` during parts of the campaign. It records D435i UVC errors −110 at 18:33:58 and 18:34:04 UTC on December 10, and a −71 address failure followed by disconnection at 18:52:32–33 UTC. The project log reports a subsequent physical-test stall and halted retries. The journal includes separate Microdia reset/enumeration errors during December 11. A short gap-free run shows a working combination. Different causes could underlie the restarts and the throughput difference. The dataset has no bus trace or controlled IR/cloud/cable/port comparison. The optimized alignment path has software and simulation verification, and its physical throughput remains open. [USB events](../data/camera_evaluation_summary/evidence/kernel/usb-camera.log) · [Integration history](ros_camera_integration.md#observed-results).

### 4.2 Time, frames and physical/simulation consistency

- **Time.** RealSense timestamps retain the SDK source clock domain and sequence. SDK system/global clocks map to host time, and hardware-domain mapping uses a receive-offset estimate. V4L2 monotonic timestamps map through a host monotonic anchor. Stale and nonincreasing ROS stamps are dropped. Approximate, one-to-one pairing of the free-running RGB streams uses a 40 ms default tolerance. The probe received 214 pairs with signed gripper-minus-external median −10.83 ms and absolute P95 33.57 ms. The pairing statistics do not observe exposure time and exclude unmatched frames. Physical robot transforms must be available at the corresponding sensor stamp. [Timing source](../src/remibot_perception/remibot_perception/timing.py) · [Physical probe](../data/camera_evaluation_summary/evidence/ros2/physical-ir.json).
- **Geometry.** Mount frames follow +X forward, +Y left and +Z up. Optical frames follow +X right, +Y down and +Z forward. External RGB, aligned depth and cloud use `external_camera_color_optical_frame`. Native depth uses `external_camera_depth_optical_frame`. The ROS adapter corrects registered Z into RGB-axis meters, with invalid samples represented as NaN. Microdia raw and rectified images use `gripper_camera_optical_frame`, with mode-specific CameraInfo. The physical run had uncalibrated gripper K. Exact-stamp checks succeeded at 51 D435i and 82 gripper stamps in the dual probe and 41 gripper stamps in the single probe. These checks cover the sensor-local chain. The physical links to `base_link` and `gripper_base` require measured mount transforms. [Frame and transform code](../src/remibot_perception/remibot_perception/frames.py) · [ROS optical and depth conventions](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) · [REP-118](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst).
- **Simulation.** The software-rendered probe received 10.71 FPS external RGB, 11.98 FPS native/aligned depth, 11.72 FPS Microdia RGB and 4.75 Hz cloud. Its 144 paired images shared exact simulation stamps. In 32 exact-stamp lookups the external camera stayed fixed. The gripper camera moved through 0.200, 0.352 and 0.022 m in X, Y and Z over 35 lookups. The 2,694 matched cloud samples had P95 aligned-Z difference of zero at float precision. The simulator uses ideal, collocated RGB and depth and a common simulation clock with the joint state used for rendering. It does not model real IR patterns, stereo holes, free-running clocks, noise, exposure or Microdia lens distortion by default. [Simulation probe](../data/camera_evaluation_summary/evidence/ros2/sim.json) · [Simulation code](../src/remibot_perception/remibot_perception/sim.py).

### 4.3 Mounting decision

The nominal MuJoCo mount search considered four external and seven gripper candidates. It used three robot poses and three finger openings, with 195 tabletop sample rays per pose/opening and nine rays per target surface. The **elevated-right** external pose `[0.75, −0.45, 0.62] m` relative to `base_link` cleared 77.9% of workspace rays and 93.8% of pick-region rays, with 9.6% self-occlusion. Target range along the camera-to-target line was 0.80–0.98 m and the view was 41–49° from the table normal. The controlled depth test was closer to axial planar sampling. Range, axial Z and oblique tabletop measurements should be compared separately.

The existing **near-tip** Microdia candidate is `[0.072, 0, 0.066] m` relative to `gripper_base`, at 0.821 rad pitch. In simulation it cleared the assumed envelope by at least 28.1 mm, saw the TCP in six of nine conditions, and averaged 55.6% target visibility at 113–136 mm. The prior 30 mm forward and 45 mm up candidate overlapped the envelope by 18.2 mm and averaged 17.3% target visibility. The new candidate improves nominal clearance and view, with substantial full-closure occlusion remaining. For a first physical bracket, keep pitch/standoff adjustable and evaluate the near-tip candidate against a higher-standoff alternative. The two geometries trade clear sightline, finger occlusion, close-up sampling and focus. Compare actual gripper target images from roughly 110–140 mm through the 200 mm checkpoint with a real bracket, cable and representative objects before selecting the mount. [Mount scores and pose records](../data/camera_evaluation_summary/evidence/ros2/comparison.json) · [Simulated mount views](assets/remibot6-camera-mounts.png).

## 5. Engineering recommendations and validation status

![Recommendations and outstanding validation](assets/camera_evaluation/13_validation_status.png)

*Figure 13. Development choices tied to measurements and the evidence still needed.*

| Engineering area | Recommended use now | Next validation |
|---|---|---|
| External operating distance | Trial **0.3–0.8 m axial Z** for precision-sensitive development. Measurements at 0.2 m show good local fill, under the specific close target geometry | Repeat around the actual 0.80–0.98 m mount range and viewing angles with matte and task materials. Include 0.5 and 0.6 m, occlusions, emitter changes and repositioned references |
| Depth products | Use raw depth with explicit invalid masking and an application-specific ROI/range gate. Retain the raw record for comparisons. Evaluate temporal smoothing for static inspection | Measure lag on moving objects and the robot. Compare a native-disparity experiment, then align and test discontinuities. The measured spatial shift alone gives no basis for a production offset |
| Cloud processing | Crop to the task workspace. Use voxel filtering for visualization or throughput with voxel size tied to feature scale. Make statistical outlier removal optional and retain count and common-ROI checks | Profile at operational cloud density and measure edge/feature retention. Fit planes on adequate samples with common-ROI residual reporting |
| Gripper optics and calibration | Use the 1080p manual 10 ms profile in similar lighting. Target **200 mm** for an approach-view study. Use fisheye for preliminary offline rectification | Use a flat measured target with diverse tilts and peripheral coverage. Reserve different physical poses for validation. Measure FOV, thin-feature visibility, and sharpness thresholds for representative tasks and lighting |
| MuJoCo optics | Retain factory D435i RGB intrinsics at 640 × 480 (`fx ≈ 605.0`, `fy ≈ 605.0`, `cx ≈ 320.54`, `cy ≈ 244.33` px). Retain the assumed gripper 640 × 360, 50° vertical for current nominal tests | Compare sensitivity around 50–58° vertical using an ideal perspective camera. A physical-match model should use verified rectified-pixel intrinsics and crop, or an explicit distortion mapping, with scaled focal lengths and principal point. Keep raw fisheye FOV separate from a virtual perspective frustum |
| ROS 2 throughput and timing | Distinguish source counters, acquisition/processing drops and subscriber delivery. Keep cloud rate/stride and IR configurable | On a stable direct connection, compare both cameras with and without IR/cloud and measure optimized CPU, queue drops and subscriber rates in long and repeated starts. Use an optically observed common event to measure timestamp offsets and drift |
| Extrinsics and grasping | Keep nominal mounts for simulation and sensor-local TF for physical acquisition | Establish base-to-external extrinsics and wrist-to-gripper-camera hand-eye calibration using measured geometry and diverse translated/rotated poses. Confirm the TCP, validate on independent poses and measure final task errors before using vision as a quantitative grasp reference |

[Mount and factory-intrinsics configuration](../src/remibot_perception/config/) · [MuJoCo camera model](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera).

## 6. Scientific limitations and conclusion

Manual references have an unquantified reading and positioning uncertainty. The offset between the housing datum and the stereo optical origin was not established. Moving the target and ROI changed viewing geometry and surface sampling. Repeats are uneven and include no documented gauge study or independent uncertainty budget. Focus scores mix ROI/texture changes and distance-related magnification. Screen pattern scale and flatness were unverified, with possible screen pixel, display sampling and reflection artifacts. Calibration coverage at the image boundary is weak despite the extension to more grid cells. FOV values extrapolate the fit. Hand-eye transforms, exposure alignment and end-to-end grasping accuracy were not established.

The campaign supports near-30 FPS standalone dual acquisition during the observed minute, a reproducible explanation of the tested spatial depth shift, a 200 mm Microdia focus checkpoint, and a preliminary fisheye baseline. Hardware integration priorities are stable repeated USB operation, retention of capture rate through the optimized ROS 2 path, and physical validation of optics, the near-tip mount and the camera-to-robot transforms.

## Reproduction and deliverables

Run the [offline entry point](../scripts/analyze_camera_evaluation.py) on a readable staging copy of the originals. The canonical run used Python 3.10.12, NumPy 1.26.4, OpenCV 4.11.0 and Matplotlib 3.10.9. The analysis does not import ROS 2, a GUI, Open3D or camera drivers. It verifies depth/plane calculations against original arrays and residuals, checks picked vertices against PLY, redetects checkerboards, and writes 14 CSV files, consolidated JSON and 13 figures. The source layout and offline container commands are in the [reproduction notes](../data/camera_evaluation_summary/README.md).
