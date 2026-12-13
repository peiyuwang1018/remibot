"""Qt focus test with a manually measured distance and central ROI."""

from collections import deque
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import sys
import tempfile
import time

import cv2
import numpy as np
from PySide6.QtCore import QRect, Qt, QTimer, Signal
from PySide6.QtGui import QImage, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QHBoxLayout, QLabel, QLineEdit,
                               QPushButton, QVBoxLayout, QWidget)

from .benchmark import decode
from .settings import start_configured
from .v4l2 import BUFFER_ERROR, Camera


def roi_bounds(width, height, *, percent=40, center=None):
    x0, x1 = width * (100 - percent) // 200, width * (100 + percent) // 200
    y0, y1 = height * (100 - percent) // 200, height * (100 + percent) // 200
    if center is None:
        return x0, y0, x1, y1
    roi_width, roi_height = x1 - x0, y1 - y0
    x, y = center
    x0 = min(max(0, x - roi_width // 2), width - roi_width)
    y0 = min(max(0, y - roi_height // 2), height - roi_height)
    return x0, y0, x0 + roi_width, y0 + roi_height


def laplacian_variance(bgr, bounds):
    x0, y0, x1, y1 = bounds
    gray = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def focus_statistics(samples):
    scores = [score for _, score in samples]
    return {"count": len(scores), "median": float(np.median(scores)), "mean": float(np.mean(scores)),
            "std": float(np.std(scores)), "min": float(np.min(scores)), "max": float(np.max(scores))}


def to_image(bgr):
    height, width = bgr.shape[:2]
    return QImage(bgr.data, width, height, bgr.strides[0], QImage.Format.Format_BGR888).copy()


class Preview(QWidget):
    pixel_clicked = Signal(int, int)

    def __init__(self, show_roi=True):
        super().__init__()
        self.image = QImage()
        self.show_roi = show_roi
        self.bounds = None
        self.setMinimumSize(320, 240)

    def destination(self):
        size = self.image.size().scaled(self.size(), Qt.AspectRatioMode.KeepAspectRatio)
        dest = QRect(0, 0, size.width(), size.height())
        dest.moveCenter(self.rect().center())
        return dest

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.GlobalColor.black)
        if self.image.isNull():
            return
        dest = self.destination()
        painter.drawImage(dest, self.image)
        if not self.show_roi:
            return
        x0, y0, x1, y1 = self.bounds or roi_bounds(self.image.width(), self.image.height())
        sx, sy = dest.width() / self.image.width(), dest.height() / self.image.height()
        painter.setPen(QPen(Qt.GlobalColor.green, 2))
        painter.drawRect(dest.x() + round(x0 * sx), dest.y() + round(y0 * sy),
                         round((x1 - x0) * sx), round((y1 - y0) * sy))

    def mousePressEvent(self, event):
        if self.image.isNull() or event.button() != Qt.MouseButton.LeftButton:
            return
        dest = self.destination()
        point = event.position().toPoint()
        if dest.contains(point):
            self.pixel_clicked.emit((point.x() - dest.x()) * self.image.width() // dest.width(),
                                    (point.y() - dest.y()) * self.image.height() // dest.height())


class FocusViewer(QWidget):
    def __init__(self, camera, output_dir):
        super().__init__()
        self.camera = camera
        self.output_dir = Path(output_dir)
        self.setWindowTitle("Remibot Gripper Camera Focus Test")
        self.resize(880, 660)
        self.preview = Preview()
        self.status = QLabel("Waiting for camera")
        self.distance = QLineEdit()
        self.distance.setPlaceholderText("Physically measured distance (cm)")
        self.distance.textChanged.connect(self._reset_samples)
        self.note = QLineEdit()
        self.note.setPlaceholderText("Target and lighting notes")
        self.action = QLabel()
        self.action.setWordWrap(True)
        self.capture = QPushButton("Save focus measurement")
        self.capture.clicked.connect(self.save)
        layout = QVBoxLayout(self)
        layout.addWidget(self.preview, 1)
        layout.addWidget(self.status)
        row = QHBoxLayout()
        row.addWidget(self.distance)
        row.addWidget(self.note)
        row.addWidget(self.capture)
        layout.addLayout(row)
        layout.addWidget(self.action)
        self.rates = deque(maxlen=121)
        self.samples = deque()
        self.last_frame = None
        self.latest_score = None
        self.last_frame_at = time.monotonic()
        self.fps = 0.0
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(5)

    def _reset_samples(self, _):
        self.samples.clear()

    def tick(self):
        try:
            frame = self.camera.read(timeout_ms=0)
            if frame is None:
                if time.monotonic() - self.last_frame_at > 3:
                    raise RuntimeError("No frame received in three seconds")
                return
            if frame.flags & BUFFER_ERROR:
                return
            bgr = decode(frame.payload, self.camera.profile, self.camera.stride)
            self.last_frame = frame
            self.last_frame_at = frame.host_seconds
            self.rates.append(frame.host_seconds)
            if len(self.rates) > 1:
                self.fps = (len(self.rates) - 1) / (self.rates[-1] - self.rates[0])
            height, width = bgr.shape[:2]
            self.latest_score = laplacian_variance(bgr, roi_bounds(width, height))
            self.samples.append((frame.host_seconds, self.latest_score))
            while self.samples and frame.host_seconds - self.samples[0][0] > 1:
                self.samples.popleft()
            self.preview.image = to_image(bgr)
            self.preview.update()
            self.status.setText(f"{width}x{height} {self.camera.profile.fourcc} | {self.fps:.1f} FPS | "
                                f"ROI Laplacian variance {self.summary_score():.2f}")
        except (OSError, RuntimeError, ValueError, cv2.error) as exc:
            self.timer.stop()
            self.action.setText(f"Capture stopped: {exc}")

    def summary_score(self):
        return focus_statistics(self.samples)["median"]

    def save(self):
        try:
            distance = float(self.distance.text())
            if not math.isfinite(distance) or distance <= 0:
                raise ValueError
        except ValueError:
            self.action.setText("Enter a positive distance measured with a ruler.")
            return
        if (self.last_frame is None or not self.samples or time.monotonic() - self.last_frame_at > 1
                or self.samples[-1][0] - self.samples[0][0] < 0.8):
            self.action.setText("Hold the target steady for one second before saving.")
            return
        stamp = datetime.now(timezone.utc)
        profile = self.camera.profile
        try:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            target = self.output_dir / stamp.strftime("%Y%m%dT%H%M%S.%fZ")
            data = {"timestamp_utc": stamp.isoformat(), "measured_distance_cm": distance,
                    "notes": self.note.text(), "negotiated": asdict(profile), "observed_fps": self.fps,
                    "roi_bounds_px": roi_bounds(profile.width, profile.height),
                    "laplacian_variance_snapshot": self.latest_score,
                    "laplacian_variance_median_last_second": self.summary_score(),
                    "sharpness_sample_count": len(self.samples), "v4l2_sequence": self.last_frame.sequence,
                    "controls": self.camera.controls()}
            with tempfile.TemporaryDirectory(prefix=".focus-", dir=self.output_dir) as scratch:
                work = Path(scratch)
                if not self.preview.image.save(str(work / "rgb.png")) or not self.grab().save(str(work / "viewer.png")):
                    raise OSError("Could not save PNG files")
                (work / "metadata.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
                work.rename(target)
            self.action.setText(f"Saved {target}")
        except OSError as exc:
            self.action.setText(f"Save failed: {exc}")


def run_viewer(path, requested, controls, output_dir, *, exact_profile=True):
    cv2.setNumThreads(1)
    app = QApplication([])
    with Camera(path) as camera:
        applied = start_configured(camera, requested, controls, exact_profile=exact_profile)
        print(json.dumps(applied), flush=True)
        window = FocusViewer(camera, output_dir)
        handlers = {sig: signal.signal(sig, lambda *_: app.quit()) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            window.show()
            return app.exec()
        finally:
            window.timer.stop()
            for sig, previous in handlers.items():
                signal.signal(sig, previous)
