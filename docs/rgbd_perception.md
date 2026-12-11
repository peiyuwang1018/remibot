# RealSense active stereo perception

The standalone `perception` package uses the RealSense SDK, NumPy, and PySide6
already installed in the verified Remibot Docker image. Run these commands
from the `feat/camera` worktree. The candidate mounts the original arm checkout,
so copy the package to a scratch location inside the running service.

```bash
docker compose exec -T remibot mkdir -p /tmp/remibot-perception
docker compose cp perception remibot:/tmp/remibot-perception/
docker compose exec -T -w /tmp/remibot-perception remibot \
  /usr/bin/python3 -m perception --headless --seconds 60
docker compose exec -T -w /tmp/remibot-perception remibot \
  /usr/bin/python3 -m perception --output-dir /root/kitchen_arm_ws/data/rgbd_experiments
```

The viewer uses the service's configured X11 display. Close other camera
applications before running it. RGB defaults to 640x480 at 30 FPS. The SDK
profiles determine which native depth and stereo Y8 sizes are available at the
selected FPS. The viewer picks the closest common native size to RGB by default.
Use `--width`, `--height` and `--fps` for RGB, and `--depth-width` and
`--depth-height` together to select a native depth/IR size. Use `--serial` to
select a device, or `--rgbd-only` to run the original two-stream mode.

## Projector and image coordinates

Use **IR projector** to switch between steady active and passive stereo. Adjust
**Laser power** while the projector is enabled. The slider follows the range and
step queried from the depth sensor. The display reports the SDK's current mode
and power setpoint. Manual switching disables alternating emission when active.
Unavailable or read-only controls are disabled. The program restores its changes
on orderly exit. [RealSense SDK option definitions](https://github.com/realsenseai/librealsense/blob/v2.59.2/include/librealsense2/h/rs_option.h)

Click the RGB image to sample a pixel from its displayed frameset. The viewer
marks the same coordinate in RGB and aligned depth. RGB optical axes are X right,
Y down, and Z forward. The readout is held until the next click. Native left and
right IR are shown as grayscale and have their own intrinsics and pixel grids.

Black depth pixels have no aligned sample. The live fill rate is the percentage
of nonzero aligned depth pixels in the latest frameset. Coverage can change with
lighting, range, texture, and occlusion. It does not measure accuracy or reject
nonzero outliers. `--max-depth-m` controls the colormap range while the metric
readout retains the source depth. The FPS readout counts distinct delivered
frames for each stream.

## Record an experiment

**Save screenshot** creates a timestamped directory under `--output-dir`
(default `experiments` relative to the process working directory). It writes
lossless RGB, colorized aligned depth, and native IR PNGs. The native and aligned
depth arrays are stored as `uint16` NumPy files in camera units. Multiply these
arrays by `depth_scale_m_per_unit` from `metadata.json` to get meters. The
metadata also includes each stream's intrinsics, RGB-to-depth extrinsics, host
capture and save timestamps, SDK timestamps and domains, fill rates for both
depth grids, and the emitter settings read back at save time. The button waits a
few frames after applying a projector setting before saving is available again.

## Acquisition and validation

`RealSenseCamera` exposes blocking `read()` and nonblocking `poll()` methods
that return copied NumPy arrays and calibration for one SDK frameset. Use it as
a context manager for deterministic camera shutdown. The SDK registers depth
onto the RGB grid. `measure_pixel()` converts the stored depth units to meters
and uses the sensor extrinsics to intersect the RGB ray with the corresponding
depth plane. Alignment can produce holes and duplicate samples at object edges.

Headless mode checks the alignment profile, a valid metric sample, color
reprojection and depth-plane consistency, continuous delivery, and the actual
frame rates. Qt is imported only for the viewer. To compare active and passive
fill, keep the camera and scene fixed and allow exposure to settle after each
mode change. Repeat the initial mode to check how much the fill varies over time.
