"""Measure capture timing, payload rate, and decode cost separately."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import resource
import threading
import time

import cv2
import numpy as np

from .v4l2 import BUFFER_ERROR, MONOTONIC, TIMESTAMP_MASK, Camera, Profile


PROFILES = {
    "1080p30-mjpg": Profile(1920, 1080, "MJPG", 30),
    "720p60-mjpg": Profile(1280, 720, "MJPG", 60),
    "480p120-mjpg": Profile(640, 480, "MJPG", 120),
    "480p30-yuyv": Profile(640, 480, "YUYV", 30),
    "720p30-mjpg": Profile(1280, 720, "MJPG", 30),
    "480p30-mjpg": Profile(640, 480, "MJPG", 30),
}


def decode(payload, profile, stride):
    data = np.frombuffer(payload, dtype=np.uint8)
    if profile.fourcc == "MJPG":
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
    elif profile.fourcc == "YUYV":
        stride = stride or 2 * profile.width
        rows = data[:stride * profile.height].reshape(profile.height, stride)
        yuyv = rows[:, :2 * profile.width].reshape(profile.height, profile.width, 2)
        image = cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUY2)
    else:
        raise ValueError(f"Unsupported negotiated format {profile.fourcc}")
    if image is None or image.shape[:2] != (profile.height, profile.width):
        raise ValueError("Decoder returned an invalid image")
    return image


def distribution(values):
    if len(values) == 0:
        return None
    mean, std = np.mean(values), np.std(values)
    p95, p99 = np.percentile(values, [95, 99])
    return {key: round(float(value), 4) for key, value in
            (("mean", mean), ("std", std), ("p95", p95), ("p99", p99), ("max", np.max(values)))}


class StreamStats:
    def __init__(self):
        self.sequence = []
        self.timestamps = []

    def add(self, sequence, timestamp):
        self.sequence.append(sequence)
        self.timestamps.append(timestamp)

    def report(self, elapsed, modulo=None):
        sequence_deltas = np.diff(self.sequence)
        if modulo is not None:
            sequence_deltas %= modulo
        intervals = np.diff(self.timestamps)
        elapsed_capture = self.timestamps[-1] - self.timestamps[0] if len(self.timestamps) > 1 else 0
        return {"frames": len(self.timestamps), "fps": len(self.timestamps) / elapsed,
                "timestamp_fps": len(intervals) / elapsed_capture if elapsed_capture > 0 else None,
                "interval_ms": distribution(intervals * 1000),
                "sequence_gaps": int(np.maximum(sequence_deltas - 1, 0).sum()),
                "sequence_duplicates": int(np.count_nonzero(sequence_deltas == 0)),
                "nonincreasing_timestamps": int(np.count_nonzero(intervals <= 0))}


def process_usage(elapsed, cpu_start):
    return {"cpu_percent_one_core": 100 * (time.process_time() - cpu_start) / elapsed,
            "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024}


def collect_microdia(camera, seconds, barrier=None):
    stats = StreamStats()
    timestamps_monotonic = True
    decode_ms, luma = [], []
    errors = {"timeouts": 0, "driver_error_buffers": 0, "decode_failures": 0, "io_errors": 0}
    payload_bytes = payload_duplicates = decoded_frames = 0
    previous_payload = None
    details = []
    if barrier is not None:
        barrier.wait(timeout=10)
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        try:
            frame = camera.read()
        except OSError as exc:
            errors["io_errors"] += 1
            details.append(str(exc))
            break
        if frame is None:
            errors["timeouts"] += 1
            continue
        if frame.flags & BUFFER_ERROR:
            errors["driver_error_buffers"] += 1
            continue
        timestamps_monotonic &= (frame.flags & TIMESTAMP_MASK) == MONOTONIC
        stats.add(frame.sequence, frame.driver_seconds)
        payload_bytes += len(frame.payload)
        payload_duplicates += frame.payload == previous_payload
        previous_payload = frame.payload
        before = time.perf_counter()
        try:
            image = decode(frame.payload, camera.profile, camera.stride)
        except (ValueError, cv2.error):
            errors["decode_failures"] += 1
            continue
        decode_ms.append((time.perf_counter() - before) * 1000)
        decoded_frames += 1
        height, width = image.shape[:2]
        center = image[height // 4:3 * height // 4:8, width // 4:3 * width // 4:8]
        luma.append(float(cv2.mean(cv2.cvtColor(center, cv2.COLOR_BGR2GRAY))[0]))
    elapsed = time.monotonic() - start
    return {**stats.report(elapsed, modulo=2**32), "seconds": elapsed,
            "decoded_frames": decoded_frames, "decoded_fps": decoded_frames / elapsed,
            "driver_clock_monotonic": timestamps_monotonic if stats.timestamps else None,
            "consecutive_identical_payloads": payload_duplicates,
            "video_payload_mbps": payload_bytes * 8 / elapsed / 1e6,
            "decode_ms": distribution(decode_ms), "central_luma_8bit": distribution(luma),
            "capture_failures": errors, "io_error_details": details}


def _prepare(camera, requested, controls):
    actual = camera.start(requested)
    settings = {name: camera.set_control(name, value) for name, value in controls.items()}
    warmup_frames = 0
    deadline = time.monotonic() + 2
    while warmup_frames < 10 and time.monotonic() < deadline:
        warmup_frames += camera.read(timeout_ms=300) is not None
    return {"requested": asdict(requested), "negotiated": asdict(actual),
            "warmup_frames": warmup_frames,
            "control_readback": settings, "active_controls": camera.controls()}


def run_microdia(path, requested, seconds, controls):
    cv2.setNumThreads(1)
    with Camera(path) as camera:
        report = _prepare(camera, requested, controls)
        cpu_start = time.process_time()
        stats = collect_microdia(camera, seconds)
    return {**report, **stats, **process_usage(stats["seconds"], cpu_start)}


def collect_d435(camera, seconds, barrier=None):
    rgb, depth = StreamStats(), StreamStats()
    errors = []
    if barrier is not None:
        barrier.wait(timeout=10)
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        try:
            frame = camera.read(timeout_ms=1500)
        except RuntimeError as exc:
            errors.append(str(exc))
            break
        rgb.add(frame.rgb_frame_number, frame.rgb_timestamp_ms / 1000)
        depth.add(frame.depth_frame_number, frame.depth_timestamp_ms / 1000)
    elapsed = time.monotonic() - start
    return {"seconds": elapsed, "rgb": rgb.report(elapsed), "depth": depth.report(elapsed), "errors": errors}


def run_d435(seconds):
    from perception.camera import RealSenseCamera

    with RealSenseCamera() as camera:
        camera.read()
        cpu_start = time.process_time()
        report = collect_d435(camera, seconds)
    return {**report, **process_usage(report["seconds"], cpu_start)}


def run_dual(path, requested, seconds, controls):
    from perception.camera import RealSenseCamera

    cv2.setNumThreads(1)
    with RealSenseCamera() as depth, Camera(path) as color:
        report = _prepare(color, requested, controls)
        depth.read()
        barrier = threading.Barrier(2)
        cpu_start = time.process_time()
        with ThreadPoolExecutor(max_workers=2) as pool:
            rgb_job = pool.submit(collect_microdia, color, seconds, barrier)
            depth_job = pool.submit(collect_d435, depth, seconds, barrier)
            gripper_result, depth_result = rgb_job.result(), depth_job.result()
    elapsed = max(gripper_result["seconds"], depth_result["seconds"])
    return {"gripper": {**report, **gripper_result}, "d435i": depth_result, **process_usage(elapsed, cpu_start)}
