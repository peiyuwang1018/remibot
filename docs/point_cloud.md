# Real-time workspace point cloud

The fixed external D435i produces a workspace view in its **RGB optical frame**
with X right, Y down, and Z forward. Depth and points are expressed in meters.
Mounting and camera-to-base calibration are separate from this module.

## Install in the existing Docker container

Run from the `feat/camera` worktree. The candidate mounts the original arm
checkout, so copy the package and dependency lock into its scratch directory.
This installation uses the Python 3.10 x86-64 Open3D CPU wheel, pins the extra
packages, and reuses the container's RealSense and Qt installations. The 2D
viewer can still run with the system interpreter.

```bash
docker compose exec -T remibot mkdir -p /tmp/remibot-perception
docker compose cp perception remibot:/tmp/remibot-perception/
docker compose cp requirements-pointcloud.txt remibot:/tmp/remibot-perception/
docker compose exec -T -w /tmp/remibot-perception remibot \
  /usr/bin/python3 -m venv --without-pip --system-site-packages /tmp/remibot-cloud-venv
docker compose exec -T -w /tmp/remibot-perception remibot \
  /tmp/remibot-cloud-venv/bin/python -m pip install --only-binary=:all: -r requirements-pointcloud.txt
```

## Launch

```bash
docker compose exec -T -w /tmp/remibot-perception remibot \
  /tmp/remibot-cloud-venv/bin/python -m perception.cloud_cli \
  --output-dir /root/kitchen_arm_ws/data/cloud_experiments
```

The 3D window uses the container's X11 display with software Mesa rendering.
Use the mouse to rotate, scroll to zoom, and middle-drag to translate in the
Open3D window. The adjacent Qt panel controls point size, viewpoint reset,
pause, workspace bounds, filtering, and capture. The first nonempty frame
starts at the RGB optical origin looking along +Z. Use **F** to fit the
current cloud while retaining the current orientation, or **R** to return
to the RGB optical view. Both shortcuts work from the viewport or control
panel. Frame updates preserve your view. The camera keeps acquiring while
the view is paused. Close the 2D camera viewer before launching 3D.

Leave the workspace field blank for an unrestricted optical frame. Enter
`xmin xmax ymin ymax zmin zmax` in meters for a live crop and bounding box.
The optional depth limits apply to the original metric depth samples. The
separate workspace Z bounds apply to the RGB optical coordinates. The CLI
accepts `--crop`, `--depth-min`, `--depth-max`, `--voxel`, `--statistical`
(neighbor count and standard deviation ratio), and `--radius` (neighbor count
and radius in meters). Filter controls can also be edited in the Qt panel.
The viewer starts with a 0.2–3.0 m depth gate. Workspace cropping, voxel and
outlier filtering are off by default. Clear both depth fields and apply to
remove the depth gate, or use **Show raw cloud** to bypass the selected
filters temporarily. Press **F** if the new extent needs reframing. Headless
capture keeps the original unbounded defaults unless you pass depth limits.

## Headless validation and capture

```bash
docker compose exec -T -w /tmp/remibot-perception remibot \
  /tmp/remibot-cloud-venv/bin/python -m perception.cloud_cli --headless --seconds 60 \
  --capture --output-dir /root/kitchen_arm_ws/data/cloud_experiments
```

The headless check compares RGB associations and sampled cloud coordinates with
the single-pixel method. It reports camera and cloud FPS, cloud processing
latency, process CPU usage (100% is one logical core), and process peak resident
memory. The GUI also reports distinct cloud updates drawn per second, which can
be lower than the monitor refresh rate. Processing latency covers projection
and filtering. The capture-to-cloud display adds queue time after the camera
read returns. Use `--seconds` with the GUI to get a bounded performance run
with a summary at exit.

A capture directory contains the selected colored PLY, original RGB PNG, native
and aligned `uint16` depth arrays, and JSON with intrinsics, RGB-to-native-depth
extrinsics, depth scale, timestamps, filtering parameters, and point counts.
PLY vertices are expressed in the RGB optical frame. Reload with Open3D or any
binary PLY reader. No camera-to-base transform is stored.

## Data flow

`CloudProjector` uses librealsense's distortion-aware vertex generation on the
aligned grid, with NumPy applying a ray correction for the RGB-to-depth
extrinsics and gathering RGB values. It retains source pixel indices and never
edits the depth arrays. For direct use of `CloudProjector` outside the
viewer, open `RealSenseCamera` with `StreamConfig(retain_aligned_depth=True)`.
`FilterSettings` and NumPy point/color arrays are
independent of the UI for later integration with `PointCloud2` and TF2.

The camera and cloud processor run in separate threads. Each handoff retains
only the newest item, so expensive filters can lower cloud FPS without building
a backlog or blocking acquisition. The viewer reports counts before and after
filters. NumPy voxel filtering averages points within each voxel. The outlier
filters use SciPy KD-tree queries so long neighbor searches release the Python
interpreter for camera acquisition. Depth holes are
excluded, and nonzero sensor outliers may remain depending on scene conditions.
Agreement with the SDK and single-pixel measurements tests geometric
consistency. Absolute accuracy requires a physical reference target.

## Framing diagnostics

To report one live frame's counts, settings, depth range, rejection counts and
XYZ distribution, run:

```bash
docker compose exec -T -w /tmp/remibot-perception remibot \
  /tmp/remibot-cloud-venv/bin/python -m perception.cloud_cli \
  --headless --diagnostics --seconds 3 --depth-min 0.2 --depth-max 3.0
```

A pre-fix frame had 23,085 valid raw points, all displayed, and 284,115 zero-depth
pixels. No non-finite projections were observed. It had 3,327 depth returns
above 3.0 m and 787 below 0.2 m. The 0.2–3.0 m test gate kept 18,971 points.
The native depth sample range was 0.157–25.722 m. The workspace crop and both
outlier filters were disabled, and the voxel size was 0 m (disabled).

| XYZ statistic (m) | Raw X / Y / Z | After depth gate X / Y / Z |
|---|---|---|
| Minimum | -11.423 / -6.607 / 0.158 | -0.549 / -0.314 / 0.201 |
| Maximum | 0.682 / 0.047 / 25.734 | 0.362 / 0.047 / 1.249 |
| P1 | -7.050 / -4.065 / 0.180 | -0.537 / -0.287 / 0.234 |
| P50 | -0.152 / -0.151 / 0.589 | -0.137 / -0.137 / 0.575 |
| P95 | 0.021 / -0.017 / 13.140 | 0.007 / -0.019 / 1.162 |
| P99 | 0.491 / 0.031 / 16.692 | 0.118 / 0.035 / 1.222 |
| Bounding box dimensions | 12.104 / 6.654 / 25.575 | 0.911 / 0.362 / 1.047 |

Before receiving a camera frame, Open3D's navigation bounds came from the
0.1 m axis mesh. After the first valid frame, the old reset combined the axes
and the full cloud extent. It used a zoom of 0.7, a 60-degree field of view,
and look-at `(-5.370, -3.253, 12.864)` m. Its front/up vectors already faced
along the RGB optical axes, but its virtual eye backed up to Z = -18.344 m.
Open3D bases view distance on the largest bounding-box extent. The far depth
returns dominated that extent, while the axes made only a small contribution.
[Open3D view control implementation](https://raw.githubusercontent.com/isl-org/Open3D/v0.19.0/cpp/open3d/visualization/visualizer/ViewControl.cpp)

The corrected view uses thin optical axes and builds navigation bounds from the
displayed cloud alone.
On a later same-frame comparison, the in-range points' projected P1–P99 span
in a 950×680 viewport grew from 9.5×3.7 pixels under the old view to
828.2×274.7 pixels under the new RGB optical view. RGB source colors matched
exactly. In-range depth samples of 0.200, 0.531 and 1.255 m agreed with
single-pixel deprojection, including the offset between native depth and RGB
optical Z. These checks verify framing and geometric consistency. The depth
gate is a visualization setting, and the distant returns are not validated
physical distances.

The final viewer ran for 62.86 seconds with 29.99 camera FPS, 29.54 cloud FPS,
and 18.79 Open3D updates per second using software rendering. The maximum
camera frameset gap was 46.7 ms. The final frame had 46,515 raw and 33,714
in-range points. No D435i USB `-71` errors or disconnects were logged.
