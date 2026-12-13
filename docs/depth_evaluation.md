# D435i depth and geometry evaluation

Use the existing Open3D CPU/Python environment. Install it once as described
in the [point-cloud guide](point_cloud.md) if the candidate does not already
have `/tmp/remibot-cloud-venv`. Matplotlib, Pillow, PySide6 and NumPy come from
that environment and its existing container packages. Close other camera
applications before opening the D435i.

```bash
cd ~/kitchen_arm_ws_camera
docker compose cp perception remibot:/tmp/remibot-perception/
docker compose exec -T -w /tmp/remibot-perception remibot \
  /tmp/remibot-cloud-venv/bin/python -m perception.evaluation \
  --output-dir /root/kitchen_arm_ws/data/depth_experiments
```

## Depth accuracy and temporal repeatability

Click the target on RGB or aligned depth. The default 50×50 pixel ROI moves
inside the image when clicked near an edge. Set a measured reference in mm,
choose a series name, and start a run. The default target is 300 distinct
SDK depth frames after 15 filter warm-up frames. Stop saves a partial run.
Use a new series name if illumination, camera mounting, emitter configuration,
or target material changes. Keep the ROI and filter parameters fixed within a
series if you want the plots to combine multiple distances.

The depth metric compares the ruler/fixture reference with **native stereo
optical Z** registered onto the RGB pixel grid. Measure an axial distance to a
plane perpendicular to the native stereo optical axis. Keep the same documented
camera reference when positioning the target. An unknown offset between the
physical housing datum and stereo optical origin contributes to the measured
bias and should be reported. Off-axis range from a tape or RGB optical Z is a
different quantity. Plane and point-pair tools use RGB optical XYZ in meters.

Raw, spatial, and temporal variants consume the same frames independently.
Spatial and temporal filtering run on registered Z16, with SDK hole filling
and temporal persistence set to zero. The original holes are masked again
before statistics and projection. Voxel and statistical variants operate on
points from the **original raw RGB ROI** and are transformed back to native
stereo Z for their depth summaries. The viewer reports point retention for
cloud filters. Pixel fill is undefined after converting to a point set.
A statistical filter with too few points is skipped and marked in the data.
[RealSense post-processing filters](https://github.com/realsenseai/librealsense/blob/v2.59.2/doc/post-processing-filters.md)

Each frame contributes its mean of valid samples to temporal statistics.
Mean, median, bias, relative error, temporal SD, RMSE, min, max, peak-to-peak
and P95 are over these frame means. The separate mean spatial SD is an average
of the within-frame spatial standard deviations. SD uses the population
convention. Relative error is absolute bias divided by the entered reference.
RMSE and P95 use errors of valid frame means against that reference. Fill
includes all ROI pixels from observed frames in its denominator. An entirely
invalid frame is recorded and counted for coverage, with an empty frame mean.

## Plane and dimension tools

**Fit and save ROI planes** uses one shared snapshot after warm-up. It fits an
Open3D RANSAC plane per variant with the selected threshold in millimeters.
Choose a variant and use **Show selected plane** for green inliers and red
outliers. The normalized equation is `aX + bY + cZ + d = 0`, with XYZ in meters.
The report gives absolute mean, RMSE, and P95 for all selected points and for
inliers, plus a separate RMSE and other residual statistics over the same raw
ROI against each fitted plane. This shows when filtering removed hard samples.
Plane residual is surface consistency against the fitted plane.

**Measure in 3D** opens a frozen RGB-optical point cloud. The existing Open3D
controls also offer **Measure two points** for the displayed raw or filtered
cloud. Switch to **Frozen RGB optical cloud** if it is behind another window.
Hold Shift and left-click each visible endpoint once without dragging. Scroll
to zoom in if the endpoint is hard to hit. The dimension panel shows the
selection count until two points are picked, then shows the distance. Enter a
ruler reference length in mm for comparison, then save. Save clears the picks
for the next pair. Points stay frozen as the underlying view continues acquiring. Use
actual visible surface features and a reference length between the same two
features. [Open3D vertex selection](https://www.open3d.org/docs/release/python_api/open3d.visualization.VisualizerWithVertexSelection.html)

## Physical test procedure

1. Fix the D435i and use a flat matte target larger than the ROI. Keep the
   target perpendicular to the native stereo optical axis. Ensure the camera
   and target stay fixed during each run. Record mounting reference, lighting,
   target material, and nominal emitter settings with your lab notes.
2. Start at **200 mm** and repeat at **300, 400, 500, 600, 800, 1000 and 1500 mm**.
   These are target positions. Enter the actual physically measured value at
   each position, including any additional distances. If an ROI has no valid
   points, retain the result as a coverage failure rather than a zero-depth
   measurement.
3. Keep the same resolution, ROI, emitter, and filter settings for the series.
   Use the same patch away from target edges. Run 300 frames at each distance.
   Repeat each distance, including at least one repositioning, to separate
   within-run repeatability from placement error. Save planes separately at each
   position and note if the scene moved between the depth and plane recordings.
4. Review bias, RMSE, temporal SD, and fill together. For cloud filters, review
   retained count alongside their bias and raw-ROI plane residuals. Changing
   scene, ROI, or settings can change the point population. A lower residual
   alone does not establish improved absolute accuracy.

## Recorded data and synthetic checks

Each completed, stopped, or partially closed depth run goes into a timestamped
directory with entered ground truth, camera settings, intrinsics/extrinsics,
emitter readback, raw RGB and lossless depth, per-frame CSV, summary CSV/JSON,
and plots. Aligned ROI stacks are in Z16 units and cloud-variant raw samples are
in millimeters with per-frame offsets. The last paired ROI cloud and its voxel
and statistical variants are saved as PLY. The plots compare matching saved runs
under the same series, ROI, camera and filter settings. Plane recordings include
variant PLY files and residual CSVs, plots, and filtered aligned snapshots.
Dimension recordings include the frozen PLY, selected XYZ, and results.

Run the synthetic suite without camera hardware or a physical reference:

```bash
docker compose exec -T -w /tmp/remibot-perception -e OMP_NUM_THREADS=2 remibot \
  /tmp/remibot-cloud-venv/bin/python -m unittest -v perception.evaluation.test_evaluation
```

The synthetic checks verified that frame means of 1000 and 1020 mm against a
1000 mm reference give 10 mm absolute bias, 10 mm temporal SD, 14.142 mm RMSE,
and 19 mm P95 absolute error. A third entirely invalid frame contributed to
coverage only. A 72-point fixture with eight 50 mm outliers gave 88.89% plane
inliers, zero inlier RMSE and 16.667 mm all-point RMSE. The point-picking fixture
also verified exact lengths, repeat selection, and PLY/CSV/JSON/plot output.
The synthetic GUI completed the default 300-frame run and saved a stopped
partial run. No physical accuracy data was collected by these checks.
