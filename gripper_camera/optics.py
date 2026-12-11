"""Decoded-image quality and delivered-frame timing measurements."""

from collections import Counter, deque

import cv2
import numpy as np

from .viewer import focus_statistics, laplacian_variance


DARK, BRIGHT = 5, 250


def brightness(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    histogram = np.bincount(gray.ravel(), minlength=256)
    total = gray.size
    return {
        "histogram": histogram.tolist(), "mean_gray_8bit": float(histogram @ np.arange(256) / total),
        "underexposed_pct": float(100 * histogram[:DARK + 1].sum() / total),
        "overexposed_pct": float(100 * histogram[BRIGHT:].sum() / total),
        "dark_threshold": DARK, "bright_threshold": BRIGHT,
    }


class CaptureQuality:
    def __init__(self):
        self.fps_window = deque()
        self.sharpness_window = deque()
        self.failures = Counter({name: 0 for name in ("timeout", "buffer", "decode", "io", "sequence_gaps")})
        self.last_sequence = None
        self.last_quality = None

    def track_sequence(self, sequence):
        if self.last_sequence is not None:
            missing = (sequence - self.last_sequence - 1) & 0xFFFFFFFF
            if missing < 0x80000000:
                self.failures["sequence_gaps"] += missing
        self.last_sequence = sequence

    def update(self, frame, image, bounds):
        self.fps_window.append((frame.host_seconds, frame.driver_seconds))
        self.sharpness_window.append((frame.host_seconds, laplacian_variance(image, bounds)))
        for window, span in ((self.fps_window, 4), (self.sharpness_window, 1)):
            while window and frame.host_seconds - window[0][0] > span:
                window.popleft()
        self.last_quality = brightness(image)

    def report(self):
        timing = None
        if len(self.fps_window) >= 2:
            samples = np.asarray(self.fps_window)
            host, driver = np.diff(samples, axis=0).T
            elapsed = float(host.sum())
            timing = {"decoded_fps": len(host) / elapsed if elapsed > 0 else None}
            # Never mix driver and host intervals in one distribution.
            source, intervals = ("V4L2 buffer", driver) if np.all(driver > 0) else ("host delivery", host)
            ms = intervals * 1000
            timing.update({"timestamp_source": source, "count": len(ms), "mean_ms": float(ms.mean()),
                           "std_ms": float(ms.std()), "min_ms": float(ms.min()),
                           "p95_ms": float(np.percentile(ms, 95)), "max_ms": float(ms.max())})
        return {"timing": timing, "brightness": self.last_quality,
                "sharpness": focus_statistics(self.sharpness_window) if self.sharpness_window else None,
                "capture_failures": dict(self.failures)}
