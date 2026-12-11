# Microdia gripper camera results

Tested USB `0c45:6368`, the Sonix USB 2.0 Camera descriptor, with `uvcvideo` on
controller `0000:05:00.4`. It enumerated at 480 Mbps. The primary V4L2 endpoint
carried video and the secondary endpoint carried metadata. The D435i uses the
same controller on its SuperSpeed bus. Device numbers are enumeration details.

## Profiles

The first six runs used aperture-priority exposure, 60 Hz and dynamic frame
rate disabled. The additional manual profile used 10 ms exposure, 50 Hz and
fixed frame rate. Interval columns are driver-timestamp statistics in ms.
CPU is relative to one logical core. The payload rate excludes transport
headers, bus framing, and bandwidth reservation.

| Requested | Negotiated | Seconds | Decoded FPS | Mean / SD / P95 / P99 / max interval (ms) | Sequence gaps / repeated IDs / identical payloads | Payload Mb/s | CPU % / peak MiB | Decode mean / P95 (ms) | Timeout / buffer / decode / I/O failures |
|---|---|---:|---:|---|---|---:|---|---|---|
| 1920×1080 MJPG @30.000 | 1920×1080 MJPG @30.000 | 30.03 | 24.67 | 40.51 / 1.31 / 43.96 / 43.99 / 44.29 | 0 / 0 / 0 | 46.84 | 32.0 / 98.0 | 12.39 / 23.95 | 0 / 0 / 0 / 0 |
| 1280×720 MJPG @60.000 | 1280×720 MJPG @60.000 | 30.00 | 59.53 | 16.80 / 1.56 / 19.96 / 19.99 / 20.38 | 0 / 0 / 0 | 59.82 | 41.4 / 72.1 | 6.37 / 13.41 | 0 / 0 / 0 / 0 |
| 640×480 MJPG @120.000 | 640×480 MJPG @120.101 | 30.01 | 98.81 | 10.12 / 1.98 / 12.17 / 12.26 / 12.47 | 0 / 0 / 0 | 41.26 | 29.4 / 57.9 | 2.69 / 4.39 | 0 / 0 / 0 / 0 |
| 640×480 YUYV @30.000 | 640×480 YUYV @30.000 | 30.02 | 24.69 | 40.51 / 1.33 / 43.97 / 44.23 / 44.44 | 0 / 0 / 0 | 121.34 | 2.1 / 57.1 | 0.57 / 0.73 | 0 / 0 / 0 / 0 |
| 1280×720 MJPG @30.000 | 1280×720 MJPG @60.000 | 30.00 | 59.53 | 16.80 / 1.59 / 20.00 / 20.21 / 20.41 | 0 / 0 / 0 | 60.02 | 34.4 / 72.0 | 5.41 / 9.28 | 0 / 0 / 0 / 0 |
| 640×480 MJPG @30.000 | 640×480 MJPG @120.101 | 30.00 | 98.83 | 10.12 / 1.98 / 12.16 / 12.30 / 12.47 | 0 / 0 / 0 | 41.49 | 30.2 / 57.4 | 2.74 / 4.63 | 0 / 0 / 0 / 0 |
| 1920×1080 MJPG @30.000 | 1920×1080 MJPG @30.000 | 30.03 | 29.77 | 33.58 / 1.91 / 36.12 / 36.29 / 36.40 | 0 / 0 / 0 | 63.79 | 43.1 / 98.1 | 13.85 / 24.80 | 0 / 0 / 0 / 0 |

The advertised 720p and 480p MJPEG intervals are approximately 60 and 120 fps.
Requests for 30 fps at those resolutions negotiated the advertised higher rates.
The first startup check for 480p MJPEG at 30 fps timed out on a single warm-up
read. Full retests with a bounded settling window streamed and decoded for
30 seconds per request. Sequence gaps describe delivered V4L2 counters and
cannot account for frames that the sensor never generated. Frame intervals
and decode durations do not measure exposure-to-output latency.

## Controls and ambient comparison

Brightness, contrast, saturation, gamma, sharpness, and automatic/manual white
balance were changed one step or to a nearby setting and read back. Exposure
mode, absolute exposure, power-line frequency, and dynamic frame rate were
exercised in capture. Neither autofocus nor manual focus was exposed. The final
control snapshot was compared with the starting values.

| 1080p MJPEG settings | Seconds | Decoded FPS | Interval SD / P99 (ms) | Central 8-bit luma mean / SD |
|---|---:|---:|---:|---|
| Auto, fixed, 60 Hz | 30.03 | 24.67 | 1.31 / 43.99 | 157.92 / 0.21 |
| Auto, dynamic, 60 Hz | 15.03 | 29.75 | 1.93 / 36.21 | 133.97 / 3.20 |
| Auto, fixed, 50 Hz | 15.03 | 20.56 | 1.41 / 52.22 | 172.04 / 0.10 |
| Manual 10 ms, fixed, 50 Hz | 15.02 | 29.76 | 1.93 / 36.22 | 141.72 / 0.39 |
| Manual 10 ms, fixed, 50 Hz repeat | 30.03 | 29.77 | 1.91 / 36.29 | 141.23 / 1.08 |

For the tested lighting, 1080p MJPEG with manual 10 ms exposure, dynamic frame
rate disabled and 50 Hz met the 30-FPS target. Exposure must be reassessed if
lighting changes. These runs did not vary physical lighting and do not establish
an anti-flicker advantage at either frequency. A timed low-light comparison is
still needed. The original control values were restored.

## Simultaneous capture

The D435i used RGB and aligned depth at 640×480, 30 fps. Microdia requested
1080p MJPEG at 30 fps with manual 10 ms exposure, fixed rate and 50 Hz.
The two cameras were free-running. Timing summarizes each stream independently.

| Run / stream | Seconds | Measured FPS | Mean / SD / P95 / P99 / max interval (ms) | Sequence gaps / repeats |
|---|---:|---:|---|---|
| D435i alone RGB | 60.02 | 29.99 | 33.35 / 0.04 / 33.36 / 33.37 / 33.54 | 0 / 0 |
| D435i alone depth | 60.02 | 29.99 | 33.35 / 0.04 / 33.36 / 33.37 / 33.54 | 0 / 0 |
| Dual D435i RGB | 60.03 | 29.98 | 33.36 / 0.02 / 33.36 / 33.36 / 33.36 | 0 / 0 |
| Dual D435i depth | 60.03 | 29.98 | 33.36 / 0.02 / 33.36 / 33.36 / 33.36 | 0 / 0 |
| Dual Microdia RGB | 60.01 | 29.78 | 33.58 / 1.92 / 36.12 / 36.24 / 36.42 | 0 / 0 |

Capture-process CPU and peak RSS were 20.4% and 102.2 MiB for the D435i alone, and 53.5% and 154.1 MiB for both cameras. Microdia video payload averaged 64.24 Mb/s in the dual run. Microdia timeouts, V4L2 error buffers, decode failures, and I/O errors were 0, 0, 0, 0, respectively. D435i reported 0 capture errors.

## Focus and calibration status

The offscreen Qt test rendered the live image and ROI, calculated sharpness and
FPS, rejected a missing measured distance, and closed and reopened the camera.
No physical target distances were verified. The usable focus range, field of
view, focal length, distortion parameters, and shutter type remain unverified.
See the [hardware guide](gripper_camera.md) for the manual focus and lighting
trials and the later intrinsics workflow.
