"""Qt viewer for RGB and depth registered to the RGB pixel grid."""

from collections import deque
from pathlib import Path
import signal
import sys
import time

import numpy as np
from PySide6.QtCore import QPointF, QRect, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QCheckBox, QGridLayout, QHBoxLayout,
                               QLabel, QPushButton, QSizePolicy, QSlider, QVBoxLayout, QWidget)

from .geometry import depth_fill_rate, measure_pixel
from .recording import save_experiment, to_qimage


PALETTE = np.stack([
    np.interp(np.arange(256), [0, 64, 128, 192, 255], channel)
    for channel in np.array([[255, 202, 68], [255, 104, 60], [152, 74, 160], [46, 99, 167], [20, 33, 72]]).T
], axis=-1).astype(np.uint8)


def colorize_depth(depth, scale, max_m):
    indices = np.minimum(depth * (scale * 255 / max_m), 255).astype(np.uint8)
    colorized = PALETTE[indices]
    colorized[depth == 0] = 0
    return colorized


class ImagePane(QWidget):
    pixel_clicked = Signal(int, int)

    def __init__(self):
        super().__init__()
        self.image = QImage()
        self.marker = None
        self.setMinimumSize(160, 120)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def display(self, image):
        self.image = to_qimage(image)
        self.update()

    def image_rect(self):
        size = self.image.size().scaled(self.size(), Qt.AspectRatioMode.KeepAspectRatio)
        rect = QRect(0, 0, size.width(), size.height())
        rect.moveCenter(self.rect().center())
        return rect

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.GlobalColor.black)
        if self.image.isNull():
            return
        rect = self.image_rect()
        painter.drawImage(rect, self.image)
        if self.marker is not None:
            u, v = self.marker
            x = rect.x() + (u + 0.5) * rect.width() / self.image.width()
            y = rect.y() + (v + 0.5) * rect.height() / self.image.height()
            painter.setPen(QPen(QColor("white"), 2))
            painter.drawEllipse(QPointF(x, y), 5, 5)

    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton or self.image.isNull():
            return
        rect = self.image_rect()
        x = event.position().x() - rect.x()
        y = event.position().y() - rect.y()
        if 0 <= x < rect.width() and 0 <= y < rect.height():
            u = int(x * self.image.width() / rect.width())
            v = int(y * self.image.height() / rect.height())
            self.pixel_clicked.emit(u, v)


class RgbdViewer(QWidget):
    def __init__(self, camera, max_depth_m, output_dir=Path("experiments")):
        super().__init__()
        self.camera = camera
        self.output_dir = output_dir
        self.max_depth_m = max_depth_m
        self.frame = None
        self.colorized = None
        self.timestamps = {}
        self.settle_frames = 0
        self.last_frame_at = time.monotonic()
        self.rgb = ImagePane()
        self.depth = ImagePane()
        self.left_ir = ImagePane() if camera.config.stereo else None
        self.right_ir = ImagePane() if camera.config.stereo else None
        self.fps = QLabel("Waiting for camera")
        self.fill = QLabel()
        self.measurement = QLabel("Click the RGB image to measure a point.")
        self.action_status = QLabel()
        self.action_status.setWordWrap(True)
        self.rgb.pixel_clicked.connect(self.select_pixel)
        self.setWindowTitle("Remibot Active Stereo")
        self.resize(1100, 780)

        layout = QVBoxLayout(self)
        controls = QHBoxLayout()
        self.projector = QCheckBox("IR projector")
        self.projector.toggled.connect(self.set_projector)
        self.power = QSlider(Qt.Orientation.Horizontal)
        self.power.setTracking(False)
        self.power.valueChanged.connect(self.set_laser_power)
        self.emitter_status = QLabel()
        self.screenshot = QPushButton("Save screenshot")
        self.screenshot.setEnabled(False)
        self.screenshot.clicked.connect(self.save_screenshot)
        controls.addWidget(self.projector)
        controls.addWidget(QLabel("Laser power"))
        controls.addWidget(self.power, 1)
        controls.addWidget(self.emitter_status)
        controls.addWidget(self.screenshot)
        layout.addLayout(controls)
        self.refresh_emitter()

        images = QGridLayout()
        panes = [("RGB", self.rgb), (f"Aligned depth (0-{max_depth_m:g} m)", self.depth)]
        if camera.config.stereo:
            panes.extend((("Left IR (native)", self.left_ir), ("Right IR (native)", self.right_ir)))
        for index, (title, pane) in enumerate(panes):
            column = QVBoxLayout()
            column.addWidget(QLabel(title))
            column.addWidget(pane, 1)
            images.addLayout(column, index // 2, index % 2)
        layout.addLayout(images, 1)
        for label in (self.fps, self.fill, self.measurement, self.action_status):
            layout.addWidget(label)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_frame)
        self.timer.start(min(10, max(1, 500 // self.camera.config.fps)))

    def refresh_emitter(self):
        self.projector.setEnabled(False)
        self.power.setEnabled(False)
        try:
            settings = self.camera.emitter.read()
            toggle_range = self.camera.emitter.writable_range("emitter_enabled")
            self.power_range = self.camera.emitter.writable_range("laser_power")
        except (RuntimeError, ValueError) as exc:
            self.emitter_status.setText(f"Projector status unavailable: {exc}")
            return
        mode = settings.get("emitter_enabled")
        mode_label = {0: "Off", 1: "On", 2: "Auto", 3: "LED", None: "Unsupported"}.get(mode, str(mode))
        if settings.get("emitter_on_off"):
            mode_label = f"{mode_label}, alternating"
        power = settings.get("laser_power")
        if mode == 1 and power == 0:
            mode_label = "On mode, zero output"
        power_label = "unavailable" if power is None else f"{power:g} mW (setpoint)"
        self.emitter_status.setText(f"{mode_label} | {power_label}")
        self.projector.blockSignals(True)
        self.projector.setChecked(mode == 1)
        self.projector.blockSignals(False)
        self.projector.setEnabled(toggle_range is not None and toggle_range.accepts(0) and toggle_range.accepts(1))
        limits = self.power_range
        if power is not None and limits is not None and limits.maximum > limits.minimum:
            self.power_step = limits.step or (limits.maximum - limits.minimum) / 100
            self.power.blockSignals(True)
            self.power.setRange(0, round((limits.maximum - limits.minimum) / self.power_step))
            self.power.setValue(round((power - limits.minimum) / self.power_step))
            self.power.blockSignals(False)
            self.power.setEnabled(mode == 1)

    def apply_emitter(self, action, value):
        try:
            action(value)
            self.action_status.clear()
        except (RuntimeError, ValueError) as exc:
            self.action_status.setText(f"Projector setting failed: {exc}")
        finally:
            self.settle_frames = 5
            self.screenshot.setEnabled(False)
            self.refresh_emitter()

    def set_projector(self, enabled):
        self.apply_emitter(self.camera.emitter.set_enabled, enabled)

    def set_laser_power(self, step):
        value = self.power_range.minimum + step * self.power_step
        self.apply_emitter(self.camera.emitter.set_power, min(value, self.power_range.maximum))

    def save_screenshot(self):
        if self.frame is None or self.settle_frames:
            return
        try:
            path = save_experiment(self.output_dir, self.frame, self.colorized,
                                   self.camera.emitter.read(), self.max_depth_m)
            self.action_status.setText(f"Saved {path}")
        except (OSError, RuntimeError) as exc:
            self.action_status.setText(f"Save failed: {exc}")

    def update_frame(self):
        try:
            frame = self.camera.poll()
            now = time.monotonic()
            if frame is None:
                if now - self.last_frame_at > 5:
                    raise RuntimeError("No RGB-D frameset received in five seconds")
                return
            self.last_frame_at = now
            numbers = frame.frame_numbers()
            previous = self.frame.frame_numbers() if self.frame is not None else {}
            if numbers == previous:
                return
            self.frame = frame
            rates = []
            for name, number in numbers.items():
                timestamps = self.timestamps.setdefault(name, deque())
                if number != previous.get(name):
                    timestamps.append(now)
                while timestamps and now - timestamps[0] > 1:
                    timestamps.popleft()
                fps = (len(timestamps) - 1) / (timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0
                rates.append(f"{name} {fps:.1f} FPS")

            self.colorized = colorize_depth(frame.aligned_depth, frame.calibration.depth_scale, self.max_depth_m)
            self.rgb.display(frame.rgb)
            self.depth.display(self.colorized)
            if frame.left_ir is not None:
                self.left_ir.display(frame.left_ir.image)
                self.right_ir.display(frame.right_ir.image)
            height, width = frame.aligned_depth.shape
            native_h, native_w = frame.raw_depth.shape
            self.fps.setText("  |  ".join(rates) + f"  |  RGB/aligned {width}x{height}, native {native_w}x{native_h}")
            fill = depth_fill_rate(frame.aligned_depth)
            self.fill.setText(f"Aligned depth fill {fill:.2f}%  |  Invalid {100 - fill:.2f}%  |  Nonzero availability only")
            self.settle_frames = max(0, self.settle_frames - 1)
            self.screenshot.setEnabled(self.settle_frames == 0)
        except (RuntimeError, ValueError) as exc:
            print(f"RGB-D viewer: {exc}", file=sys.stderr)
            self.timer.stop()
            QApplication.exit(1)

    def select_pixel(self, u, v):
        if self.frame is None:
            return
        sample = measure_pixel(self.frame, u, v)
        for pane in (self.rgb, self.depth):
            pane.marker = (u, v)
            pane.update()
        if sample is None:
            self.measurement.setText(f"Pixel ({u}, {v}) has no valid depth")
            return
        x, y, z = sample.xyz_m
        self.measurement.setText(
            f"Pixel ({u}, {v})  |  Depth {sample.depth_m:.3f} m  |  "
            f"RGB optical XYZ ({x:.3f}, {y:.3f}, {z:.3f}) m"
        )


def run_viewer(camera, max_depth_m, output_dir):
    app = QApplication([])
    window = RgbdViewer(camera, max_depth_m, output_dir)
    previous_handlers = {sig: signal.signal(sig, lambda *_: app.quit())
                         for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        window.show()
        return app.exec()
    finally:
        window.timer.stop()
        for sig, previous in previous_handlers.items():
            signal.signal(sig, previous)
