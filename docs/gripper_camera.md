# Microdia gripper camera characterization

The [measured results](gripper_camera_results.md) include all six profiles,
control comparisons, and the 60-second dual-camera test.

The gripper camera is the UVC device with USB ID `0c45:6368`. The second
V4L2 endpoint exposes UVC metadata. This tool selects the primary video
endpoint by USB ID and index, using a stable physical-port link on the host
or `/dev/gripper-rgb` in the test container. It rejects mismatched devices.
The host link may change when the camera moves to a different USB port.

## Run the Remibot6 Eye-in-Hand camera

From the camera worktree, close any application using the Microdia and launch:

```bash
./scripts/run_gripper_camera.sh
```

The launcher identifies the Microdia USB device `0c45:6368` and its primary
capture endpoint through the stable V4L2 links. It resolves the link again
on each run and exposes it inside the existing image as `/dev/gripper-rgb`.
If more than one matching camera is connected, set `GRIPPER_VIDEO_DEVICE`
to the intended `/dev/v4l/by-path/…-video-index0` link. The launcher writes
experiments to `data/gripper_optics` in the camera worktree.

The default [Remibot6 operating profile](../gripper_camera/remibot6_eye_in_hand.yaml)
requests 1920x1080 MJPEG at 30 FPS, manual 10 ms exposure, fixed frame rate,
50 Hz and automatic white balance. The driver reports the factory defaults
for brightness, contrast, saturation, gamma and sharpness. Startup verifies
the negotiated format and each configured control against device readback and
prints the results. A mismatch in the YAML profile or its controls stops
startup and identifies the failing setting. The Camera settings tab still
allows exposure adjustments during capture. Closing the window restores the
pre-launch controls and capture profile.

Inside a running container with the correct device mapping, run
`python3 -m gripper_camera run` from the workspace. Use `--config PATH` for
a different operating YAML, or `--set exposure_time_absolute=110` to request
11 ms for one run. The separate `viewer` command still opens the focus tool
with the same startup profile. The main viewer also offers focus trials and
checkerboard calibration in its tabs.

A checkerboard fit exports `intrinsics.yaml` and `intrinsics.json` into a
timestamped experiment directory. In a later run, choose **Load intrinsics**
on the calibration tab or supply the exported file at startup:

```bash
./scripts/run_gripper_camera.sh --calibration data/gripper_optics/PATH_TO_FIT/intrinsics.yaml
```

Use a fit from the same physical camera with matching capture resolution
and pixel format. Loading a valid fit enables optional side-by-side
undistortion and computes horizontal and vertical FOV from the calibrated
edge rays. The operating profile is stored independently of the fit.

## Start a separate camera-test candidate

Run from the `feat/camera` worktree. The separate Compose project reuses the
verified image, ROS 2 mounts, and RealSense USB bus. It leaves the original
point-cloud container and its temporary packages in place. Close active
camera viewers before exclusive tests, especially both RealSense viewers
when running the single- or dual-camera performance checks.

```bash
cd ~/kitchen_arm_ws_camera
export REMIBOT_CONTAINER_NAME=remibot-gripper-candidate
export GRIPPER_VIDEO_DEVICE="$(readlink -f "$(/usr/bin/python3 -m gripper_camera device)")"
docker compose -p remibot-gripper -f compose.yaml -f compose.gripper.yaml up -d --no-build --pull never
docker exec remibot-gripper-candidate mkdir -p /tmp/remibot-gripper-test
docker cp gripper_camera remibot-gripper-candidate:/tmp/remibot-gripper-test/
docker cp perception remibot-gripper-candidate:/tmp/remibot-gripper-test/
```

Compose receives the resolved device path because V4L2 physical-port aliases
contain colons. The resolution happens at startup. Recreate only this test
candidate if the camera is reconnected and assigned a new node. It uses
one read/write V4L2 mapping and no extra privilege.

## Measure throughput and controls

```bash
camera_test() {
  docker exec -w /tmp/remibot-gripper-test remibot-gripper-candidate \
    /usr/bin/python3 -m gripper_camera "$@"
}

camera_test controls
for profile in 1080p30-mjpg 720p60-mjpg 480p120-mjpg 480p30-yuyv 720p30-mjpg 480p30-mjpg; do
  camera_test bench --profile "$profile" --seconds 30 \
    --set exposure_dynamic_framerate=0 --set power_line_frequency=2 --set auto_exposure=3 \
    --output "/tmp/gripper-results/$profile.json"
done
camera_test d435 --seconds 60 --output /tmp/gripper-results/d435-solo.json
camera_test dual --profile 1080p30-mjpg --seconds 60 \
  --set exposure_dynamic_framerate=0 --set power_line_frequency=1 \
  --set auto_exposure=1 --set exposure_time_absolute=100 \
  --output /tmp/gripper-results/dual-1080.json
```

In `bench` and `dual`, the realized wall-clock rate counts delivered buffers
and decoded images. Frame intervals come from V4L2 buffer timestamps for
Microdia and from SDK timestamps for D435i. Neither measures end-to-end
capture latency. Frame-number gaps indicate missing delivered sequences.
Identical consecutive payloads count exact encoded/raw bytes, which can
occur for a static scene. The payload rate excludes UVC headers, bus framing,
and reserved USB bandwidth. CPU percentage uses 100% for one logical core.
The dual test reports combined process usage. The cameras free-run separately.

Temporary controls use `--set NAME=VALUE`. Order auto-mode changes before their
manual values. For example, `--set auto_exposure=1 --set exposure_time_absolute=100`
selects manual exposure with a 10 ms request. For exposure comparisons, keep the
camera and target stationary. Record normal and dim lighting as separate runs and
change the physical illumination between conditions. At each illumination level,
compare dynamic frame rate `0` and `1`, power-line frequency `1` (50 Hz) and `2`
(60 Hz), and auto exposure `3` versus manual `1`. The tool restores the controls
it changes and checks the restoration on orderly exit.
[Linux V4L2 camera controls](https://www.kernel.org/doc/html/v6.6/userspace-api/media/v4l/ext-ctrls-camera.html)

## Measure focus manually

```bash
camera_test viewer --profile 720p60-mjpg --set exposure_dynamic_framerate=0 \
  --output /root/kitchen_arm_ws/data/gripper_focus_experiments
```

1. Keep the gripper and camera fixed. Move one flat, high-contrast textured
   target by hand. Keep it parallel to the image plane and filling the green
   central ROI at each distance.
2. Measure from the same reference on the lens housing to the target using a
   ruler. Enter each actual distance in centimeters. Test 3, 5, 10, 15, 20, 30,
   and 50 cm if the setup allows those distances safely.
3. Keep the same negotiated profile, target, ROI, and lighting. Use consistent
   camera controls. Let the image settle and then click **Save focus measurement**.
   Repeat each distance three times. For comparison use the recorded median
   Laplacian variance from the last second and inspect the original images for
   readable texture. Noise and exposure also affect the score.
4. Identify the usable range for the actual manipulation target from those
   images. The viewer records the manually measured distance, the two PNGs,
   ROI, camera controls, sharpness, and FPS in each timestamped directory.

## Camera debugging and calibration

Use the existing test container and `camera_test` helper above. Refresh the
source copy before launching. The device mapping must still resolve to the
current Microdia node. If the USB node changed, use the separate test
container procedure below.

```bash
cd ~/kitchen_arm_ws_camera
docker cp gripper_camera remibot-gripper-candidate:/tmp/remibot-gripper-test/
docker exec -w /tmp/remibot-gripper-test remibot-gripper-candidate \
  /usr/bin/python3 -m gripper_camera debug \
  --output /root/kitchen_arm_ws/data/gripper_optics
```

The Eye-in-Hand profile above provides the initial settings. The GUI selects
advertised format/resolution/rate combinations
and displays the negotiated profile. V4L2 supplies each listed control's
valid values, default, and readback. Apply manual exposure or disable
automatic white balance to enable the dependent setting when the device
permits it. Apply changed fields, or refresh to read the current values.
Reset reapplies the launch profile and the driver defaults for active
controls. Save and load writes and reads JSON with the negotiated profile
and device readback. Closing normally restores controls changed by the app
and the capture profile that was active when it opened.
[Linux V4L2 camera controls](https://www.kernel.org/doc/html/v6.6/userspace-api/media/v4l/ext-ctrls-camera.html)

### Refresh a stale device mapping without replacing the earlier container

Close any viewers that use the Microdia first. These commands start a
separate container from the existing image and remove it when stopped.
The camera worktree is bind-mounted so results saved to
`/root/kitchen_arm_ws/data/gripper_optics` persist there.

```bash
cd ~/kitchen_arm_ws_camera
export REALSENSE_USB_BUS=006  # use the current D435i bus for the shared Compose file
export REMIBOT_WORKSPACE="$PWD"
export GRIPPER_VIDEO_DEVICE="$(readlink -f "$(/usr/bin/python3 -m gripper_camera device)")"
docker compose -p remibot-gripper-optics -f compose.yaml -f compose.gripper.yaml \
  run -d --rm --no-deps --pull never --name remibot-gripper-optics remibot bash
docker exec -w /root/kitchen_arm_ws remibot-gripper-optics \
  /usr/bin/python3 -m gripper_camera debug --output /root/kitchen_arm_ws/data/gripper_optics
# After closing the viewer
docker stop remibot-gripper-optics
```

### Read the image quality metrics

Decoded FPS uses frame count and host delivery times over a rolling four
seconds. Interval mean, population standard deviation, min, P95 and max use
the V4L2 timestamps, with host intervals labeled if driver timestamps do not
increase. These timings describe frames delivered to the viewer. Counts
include no delivered buffer for one second, flagged buffers, decode failures,
I/O error notices and V4L2 sequence gaps since the last settings or profile
change. The viewer's processing and synchronous saves can affect delivery.

The histogram and mean use OpenCV 8-bit grayscale over the full decoded
image. Underexposure counts levels 0 through 5, and overexposure counts 250
through 255, including the endpoints. These percentages describe decoded
pixel levels. ROI sharpness is the variance of the grayscale Laplacian;
the live number is the median of a one-second window. Texture, light,
processing, exposure, and noise all affect these metrics. Record image and
quality saves an original decoded PNG and the metrics and histogram.

### Measure the practical focus range

1. Keep the camera and gripper fixed. Use a flat, textured, evenly lit target
   larger than the ROI. On **Image quality, focus and FOV**, set **ROI size**
   as a percentage of the raw image width and height (40% by default). Click
   the raw image to place the ROI, then enable **Lock ROI** to keep its size
   and position fixed. Keep the profile, ROI, lighting and
   actual controls fixed. Use a distinct series name for each experiment.
2. Position the target by hand and measure its perpendicular distance from
   a consistent datum near the lens. Enter the actual distance in mm. Try
   30, 50, 100, 150, 200, 300, and 500 mm if practical. Wait for one second
   of stable capture and save at least three repeats at each distance.
3. Review the original images for task-relevant detail and compare the
   sharpness-versus-distance plot. It includes individual trial medians and
   the median across repeats for matching series, ROI, and camera settings.
   Choose the usable interval using the actual target and a documented
   visual or quantitative criterion.

### Compare standard and fisheye intrinsics

1. Mount a flat, rigid checkerboard with a visible white margin. Enter the
   numbers of **inner** corners and the measured square side on
   **Checkerboard calibration**. Use the intended capture resolution and
   format. Both models use the same subpixel corner observations.
2. Capture roughly 15 to 25 sharp, varied views. Cover the center, all four
   edges, and corners, with several distances and tilts about both axes.
   Review the saved images and remove blurred or redundant views.
3. Select validation images and use **Toggle held-out view** before fitting.
   Include both central and peripheral coverage in the training and held-out
   sets. When there are no explicit marks the tool reserves every fifth saved
   view. A comparison requires at least eight diverse training views and one
   held-out view. The training views must pass the coverage and tilt checks.
4. Choose **Compare models**. View the overall training and held-out RMS and
   corner counts by model. The saved-view list shows each image's RMS and
   split. **Review** breaks each image down into overall, central and
   peripheral RMS. Each held-out image estimates board pose from one
   interleaved set of corners in model-normalized ray coordinates, then
   measures the other set in original image pixels. Held-out images never
   fit the intrinsics. Peripheral means an elliptical radius of at least
   0.75 relative to the raw image center and half-width/half-height.
   Missing coverage appears as no corners. Scoring failures appear on
   the affected view and make that model's aggregate held-out score unavailable.
5. Turn on **Compare live images** to view the same raw frame, standard
   undistortion and fisheye undistortion side by side. **Preserve FOV**
   uses the OpenCV pinhole alpha and fisheye balance controls. **Crop to
   valid center** keeps the largest centered rectangle of valid pixels at
   approximately the original aspect ratio. Each rectified panel displays
   the percentage of the original source area retained, estimated from a
   uniform raw-pixel grid, and the exact percentage of output pixels with
   valid source coordinates. Rectified FOV uses the continuous valid
   principal row and column. The calibration summary also shows raw
   model-estimated FOV. The estimates may be unavailable for an ill-conditioned
   fit or if the edge rays fail the model round trip.
6. Compare held-out errors, especially coverage and error near the edges.
   Select a model explicitly and choose **Export selected model**. The
   timestamped fit directory contains the selected model's YAML and JSON,
   both models' error data and split in `model_comparison.json`, and the
   coverage and per-image RMS plot. The saved session can be resumed to
   compare both models again. Each original capture remains a raw PNG.

The selected export describes **raw pixels** with a model identifier,
intrinsics, and explicit coefficient order. Standard uses `k1, k2, p1, p2, k3`.
Fisheye uses `k1, k2, k3, k4`. For downstream raw-image geometry use
`gripper_camera.camera_model.CameraModel.from_result(export)`, then
`.project(xyz)` or `.rays(uv)` to dispatch to the matching OpenCV model.
For undistorted pixels use `CameraModel.from_result(export["undistorted_output"])`
with the exported output size and crop settings. The undistorted geometry is
pinhole with its own camera matrix and zero distortion. Its principal point
incorporates the crop offset. An older pinhole-only export remains usable,
and loading a selected standalone export previews just that exported model.
[OpenCV pinhole documentation](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).
[OpenCV fisheye documentation](https://docs.opencv.org/4.x/db/d58/group__calib3d__fisheye.html).

### Measure FOV with a physical target

Place a flat perpendicular grid or ruler centered on the camera's optical
axis and large enough to span the raw image. Measure the axial target
distance, the visible width along the horizontal centerline, and the visible
height along the vertical centerline, all in mm. Enter them on the optics tab.
The physical measurement mode computes each angle using
`2 * atan(visible_span / (2 * distance))` and stores the three inputs with the
image. Repeat at several distances. An off-center plane, tilt, a housing
datum offset, and reading the visible edge positions affect the result.
The viewer labels this result separately from the calibrated-model estimate.

### Run automated checks

In the fresh test container described above:

```bash
docker exec -w /root/kitchen_arm_ws remibot-gripper-optics \
  /usr/bin/python3 -m unittest -v gripper_camera.test_optics gripper_camera.test_lens_models
```

This tests projected checkerboards from both models, known intrinsics and
distortion, held-out isolation and regional errors, corner detection,
rectified and cropped geometry, FOV math, recording, session resume, and
image-quality calculations. The synthetic and streaming
checks do not supply a physical calibration or focus range.

### Latest software and hardware checks

Four synthetic tests passed in the existing Docker image. Across 18 noiseless
projected views, reprojection RMS was 0.0000212 px and the largest intrinsic
matrix element error was 0.000146 px. An offscreen Qt test exercised board
capture, review, removal, resume, fit and undistortion. It also checked the
locked ROI, repeated focus recording, and manual FOV using synthetic inputs.

The physical Microdia stream reached 29.79 decoded FPS at 1920x1080 MJPEG
and 59.47 at 1280x720 MJPEG in the debug viewer. The first profile reported
one sequence gap. Both profiles reported zero timeouts, flagged buffers,
decode failures, and I/O errors in the short test. Exposure, brightness,
and backlight changes read back correctly. Reset, configuration save/load,
profile switching, lossless frame capture, shutdown, and reopening passed.
The pre-test controls were restored. The existing six-second benchmark
decoded 179 frames at 29.75 FPS with zero capture failures or sequence gaps.
Physical board calibration, focus range, and FOV remain to be measured.

### Remibot6 operating-profile smoke check

The physical Microdia read back 1920x1080 MJPEG at 30 FPS, manual 10 ms,
fixed frame rate, 50 Hz and automatic white balance. The factory defaults
read back as brightness 0, contrast 32, saturation 50, gamma 100 and
sharpness 2. In a 13-second check it decoded 392 frames and measured
29.78 FPS after the first second, with one sequence gap and zero timeouts,
flagged buffers, decode failures or I/O errors. The existing external
D435i viewer's RGB and depth panes both continued updating throughout the
check. The test verified live exposure changes and restored the original
settings on shutdown. The Microdia reopened and delivered another frame.
No physical checkerboard, focus or field-of-view measurement was made.
