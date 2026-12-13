"""Interactive camera debugging, focus and intrinsic calibration."""

from functools import partial
from dataclasses import asdict
import json
from pathlib import Path
import math
import signal
import time

import cv2
import numpy as np
from PySide6.QtCore import QRectF, QTimer, Qt
from PySide6.QtGui import QColor, QPainter
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QFileDialog, QFormLayout,
                               QGridLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton,
                               QScrollArea, QSpinBox, QTabWidget, QVBoxLayout, QWidget)

from .benchmark import decode
from .calibration import image_geometry, manual_fov, validate_intrinsics
from .camera_model import MODEL_LABELS
from .calibration_view import CalibrationPane
from .experiments import read_json, record_image, write_json
from .optics import CaptureQuality
from .settings import (LABELS, apply_controls, capture_settings, known_controls,
                       parse_configuration, profile_match, profile_name,
                       read_configuration_file, start_configured)
from .v4l2 import BUFFER_ERROR, CONTROL_UNAVAILABLE, Camera
from .viewer import Preview, roi_bounds, to_image


class Histogram(QWidget):
    def __init__(self):
        super().__init__()
        self.values = []
        self.setMinimumHeight(80)
        self.setToolTip("Full decoded grayscale frame. Red bars mark levels 0-5 and 250-255.")

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#202328"))
        if not self.values:
            return
        scale = (self.height() - 3) / max(max(self.values), 1)
        width = self.width() / len(self.values)
        for level, count in enumerate(self.values):
            height = count * scale
            color = "#f08373" if level <= 5 or level >= 250 else "#9ec8ef"
            painter.fillRect(QRectF(level*width, self.height()-height, width, height), QColor(color))


class DebugViewer(QWidget):
    def __init__(self, camera, output, initial_warning=""):
        super().__init__()
        self.camera = camera
        self.output = output
        self.quality = CaptureQuality()
        self.image = None
        self.frame = None
        self.roi_center = None
        self.last_frame_at = time.monotonic()
        self.next_timeout = self.last_frame_at + 1
        self.next_display = 0.0
        self.next_metrics = 0.0
        self.control_fields = {}
        self.discovered_profiles = list(camera.profiles())
        self.before_profile = camera.profile

        self.setWindowTitle("Remibot6 Eye-in-Hand Camera")
        self.resize(1140, 880)
        self.raw = Preview()
        self.raw.pixel_clicked.connect(self.set_roi_center)
        self.corrected = {model: Preview(show_roi=False) for model in MODEL_LABELS}
        self.corrected_labels = {model: QLabel(f"{label} undistorted") for model, label in MODEL_LABELS.items()}
        for panel in (*self.corrected.values(), *self.corrected_labels.values()):
            panel.hide()
        for label in self.corrected_labels.values():
            label.setWordWrap(True)
        self.actual = QLabel()
        self.metrics = QLabel("Waiting for camera")
        self.metrics.setWordWrap(True)
        self.status = QLabel(initial_warning)
        self.status.setWordWrap(True)
        self.tabs = QTabWidget()
        self.calibration = CalibrationPane(output, partial(capture_settings, camera))
        self.calibration.status.connect(self.status.setText)
        self.calibration.undistort.toggled.connect(self.toggle_undistorted)
        self.calibration.preview_changed.connect(self.toggle_undistorted)
        self.tabs.addTab(self.scroll(self.settings_panel()), "Camera settings")
        self.tabs.addTab(self.scroll(self.optics_panel()), "Image quality, focus and FOV")
        self.calibration_tab = self.scroll(self.calibration)
        self.tabs.addTab(self.calibration_tab, "Checkerboard calibration")
        self.tabs.currentChanged.connect(self.calibration.invalidate_detection)

        self.image_grid = QGridLayout()
        self.image_grid.addWidget(QLabel("Raw"), 0, 0)
        self.image_grid.addWidget(self.raw, 1, 0)
        self.image_grid.setColumnStretch(0, 1)
        for column, model in enumerate(MODEL_LABELS, 1):
            self.image_grid.addWidget(self.corrected_labels[model], 0, column)
            self.image_grid.addWidget(self.corrected[model], 1, column)
        layout = QVBoxLayout(self)
        layout.addWidget(self.actual)
        layout.addLayout(self.image_grid, 1)
        layout.addWidget(self.metrics)
        layout.addWidget(self.tabs)
        layout.addWidget(self.status)
        self.refresh_controls()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(5)

    def scroll(self, widget):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(widget)
        scroll.setMinimumHeight(300)
        scroll.setMaximumHeight(435)
        return scroll

    def button(self, text, action):
        button = QPushButton(text)
        button.clicked.connect(lambda: self.attempt(action))
        return button

    def settings_panel(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        stream = QHBoxLayout()
        self.profiles = QComboBox()
        stream.addWidget(self.profiles, 1)
        stream.addWidget(self.button("Apply stream profile", self.apply_profile))
        layout.addLayout(stream)
        forms = QHBoxLayout()
        self.forms = [QFormLayout(), QFormLayout()]
        for form in self.forms:
            forms.addLayout(form, 1)
        layout.addLayout(forms)
        row = QHBoxLayout()
        for name, action in (("Apply controls", self.apply_edits), ("Read current values", self.refresh_controls),
                             ("Reset to defaults", self.defaults), ("Save configuration", self.save_config),
                             ("Load configuration", self.load_config)):
            row.addWidget(self.button(name, action))
        layout.addLayout(row)
        layout.addStretch()
        return panel

    def optics_panel(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        self.hist = Histogram()
        layout.addWidget(self.hist)
        layout.addWidget(QLabel("Histogram of full-frame grayscale, from 0 to 255"))
        roi = QHBoxLayout()
        self.lock_roi = QCheckBox("Lock ROI")
        self.roi_size = QSpinBox()
        self.roi_size.setRange(5, 100)
        self.roi_size.setSingleStep(5)
        self.roi_size.setSuffix(" %")
        self.roi_size.setValue(40)
        self.roi_size.setToolTip("ROI width and height as a percentage of the raw frame")
        self.roi_size.setKeyboardTracking(False)
        self.roi_size.valueChanged.connect(self.clear_focus)
        self.lock_roi.toggled.connect(self.roi_size.setDisabled)
        roi.addWidget(QLabel("Click the raw preview to reposition the ROI"))
        roi.addWidget(QLabel("ROI size"))
        roi.addWidget(self.roi_size)
        roi.addWidget(self.lock_roi)
        roi.addWidget(self.button("Center ROI", self.center_roi))
        roi.addWidget(self.button("Record image and quality", partial(self.record, "quality")))
        layout.addLayout(roi)
        focus = QHBoxLayout()
        self.focus_distance = QLineEdit()
        self.focus_distance.setPlaceholderText("Measured distance (mm)")
        self.focus_distance.textChanged.connect(self.clear_focus)
        self.series = QLineEdit("focus")
        self.series.setPlaceholderText("Focus series name")
        self.series.textChanged.connect(self.clear_focus)
        self.focus_notes = QLineEdit()
        self.focus_notes.setPlaceholderText("Target and lighting notes")
        for widget in (self.focus_distance, self.series, self.focus_notes,
                       self.button("Save focus trial", partial(self.record, "focus"))):
            focus.addWidget(widget)
        layout.addLayout(focus)
        fov = QHBoxLayout()
        self.fov_fields = [QLineEdit() for _ in range(3)]
        for field, label in zip(self.fov_fields, ("Target distance (mm)", "Visible width (mm)", "Visible height (mm)")):
            field.setPlaceholderText(label)
            fov.addWidget(field)
        fov.addWidget(self.button("Calculate and save manual FOV", partial(self.record, "manual-fov")))
        layout.addLayout(fov)
        self.fov_summary = QLabel()
        layout.addWidget(self.fov_summary)
        return panel

    def attempt(self, action):
        try:
            action()
        except (OSError, ImportError, RuntimeError, TypeError, KeyError, ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            self.status.setText(str(exc))

    def refresh_controls(self):
        self.control_info = known_controls(self.camera)
        for form in self.forms:
            while form.rowCount():
                form.removeRow(0)
        self.control_fields.clear()
        for index, (name, label) in enumerate(LABELS.items()):
            info = self.control_info.get(name)
            if info is None:
                continue
            if "menu" in info:
                field = QComboBox()
                for value, description in info["menu"].items():
                    field.addItem(description, value)
                field.setCurrentIndex(field.findData(info["value"]))
            else:
                field = QSpinBox()
                field.setRange(info["minimum"], info["maximum"])
                field.setSingleStep(max(info["step"], 1))
                field.setValue(info["value"])
                field.setKeyboardTracking(False)
            field.setEnabled(not info["flags"] & CONTROL_UNAVAILABLE)
            label_text = f"{label} (readback {info['value']})"
            if name == "exposure_time_absolute":
                label_text = f"{label} (readback {info['value'] / 10:g} ms)"
            self.forms[index % 2].addRow(label_text, field)
            self.control_fields[name] = field
        unsupported = [label for name, label in LABELS.items() if name not in self.control_info]
        actual = f"Negotiated {profile_name(self.camera.profile)}"
        if unsupported:
            actual += " | Unsupported " + ", ".join(unsupported)
        self.actual.setText(actual)
        self.populate_profiles()

    def populate_profiles(self):
        self.profiles.clear()
        current = self.camera.profile
        profiles = self.discovered_profiles.copy()
        if current.fps is not None and not any(profile_match(current, p) for p in profiles):
            profiles.append(current)
        for profile in profiles:
            self.profiles.addItem(profile_name(profile), profile)
            if profile_match(current, profile):
                self.profiles.setCurrentIndex(self.profiles.count() - 1)

    def apply_edits(self):
        changes = {}
        for name, field in self.control_fields.items():
            value = field.currentData() if isinstance(field, QComboBox) else field.value()
            if field.isEnabled() and value is not None and value != self.control_info[name]["value"]:
                changes[name] = value
        self.apply_settings(changes)

    def apply_settings(self, controls):
        issues = apply_controls(self.camera, controls)
        self.invalidate_capture()
        self.refresh_controls()
        self.status.setText(" | ".join(issues) if issues else "Applied and read back camera controls")

    def apply_profile(self):
        profile = self.profiles.currentData()
        if profile is not None:
            self.change_profile(profile)

    def change_profile(self, requested):
        self.invalidate_capture(reset_roi=True)
        try:
            actual = self.camera.reconfigure(requested)
        finally:
            self.refresh_controls()
        self.status.setText(f"Requested {profile_name(requested)} | Negotiated {profile_name(actual)}")

    def invalidate_capture(self, reset_roi=False):
        self.quality = CaptureQuality()
        self.last_frame_at = time.monotonic()
        self.next_timeout = self.last_frame_at + 1
        if reset_roi:
            self.roi_center = None
        self.calibration.invalidate_detection()

    def defaults(self):
        defaults = {name: info["default"] for name, info in self.control_info.items()}
        self.change_profile(self.before_profile)
        self.apply_settings(defaults)
        self.status.setText("Restored the launch profile and requested driver control defaults. " + self.status.text())

    def save_config(self):
        path, _ = QFileDialog.getSaveFileName(self, "Save camera configuration", str(self.output / "camera.json"),
                                              "JSON (*.json)")
        if path:
            self.write_config(Path(path))

    def write_config(self, path):
        write_json(path, {"schema": 1, **capture_settings(self.camera)})
        self.status.setText(f"Configuration saved in {path}")

    def load_config(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load camera configuration", str(self.output), "JSON (*.json)")
        if path:
            self.read_config(Path(path))

    def read_config(self, path):
        profile, controls = parse_configuration(read_json(path))
        if not any(profile_match(profile, advertised) for advertised in
                   [self.camera.profile, *self.discovered_profiles]):
            raise ValueError(f"{profile_name(profile)} is outside the advertised camera profiles")
        self.change_profile(profile)
        if not profile_match(profile, self.camera.profile):
            raise ValueError(f"Device negotiated {profile_name(self.camera.profile)} for this configuration")
        self.apply_settings(controls)

    def clear_focus(self, *_):
        self.quality.sharpness_window.clear()

    def center_roi(self):
        if not self.lock_roi.isChecked():
            self.roi_center = None
            self.clear_focus()

    def set_roi_center(self, x, y):
        if self.image is None or self.lock_roi.isChecked() or self.tabs.currentWidget() == self.calibration_tab:
            return
        self.roi_center = (x, y)
        self.clear_focus()

    def image_roi(self, image):
        height, width = image.shape[:2]
        return roi_bounds(width, height, percent=self.roi_size.value(), center=self.roi_center)

    def toggle_undistorted(self, *_):
        comparison = self.calibration.display_comparison
        for column, model in enumerate(self.corrected, 1):
            shown = self.calibration.undistort.isChecked() and (model in self.calibration.models or bool(comparison))
            self.image_grid.setColumnStretch(column, int(shown))
            self.corrected[model].setVisible(shown)
            self.corrected_labels[model].setVisible(shown)

    def read_frame(self):
        now = time.monotonic()
        try:
            frame = self.camera.read(timeout_ms=0)
        except OSError as exc:
            if now >= self.next_timeout:
                self.quality.failures["io"] += 1
                self.next_timeout = now + 1
                self.status.setText(f"Camera I/O: {exc}")
            return False
        if frame is None:
            if now >= self.next_timeout:
                self.quality.failures["timeout"] += 1
                self.next_timeout = now + 1
            return False
        self.next_timeout = now + 1
        self.quality.track_sequence(frame.sequence)
        if frame.flags & BUFFER_ERROR:
            self.quality.failures["buffer"] += 1
            return False
        try:
            image = decode(frame.payload, self.camera.profile, self.camera.stride)
        except (cv2.error, ValueError):
            self.quality.failures["decode"] += 1
            return False
        self.image, self.frame = image, frame
        self.last_frame_at = frame.host_seconds
        self.quality.update(frame, image, self.image_roi(image))
        return True

    def tick(self):
        self.attempt(self.calibration.collect_fit)
        now = time.monotonic()
        if self.read_frame():
            self.attempt(partial(self.present, now))
        if now >= self.next_metrics:
            self.update_metrics(now)
            self.next_metrics = now + 0.25

    def present(self, now):
        bounds = self.image_roi(self.image)
        calibration_active = self.tabs.currentWidget() == self.calibration_tab
        if calibration_active:
            self.calibration.observe(self.image, self.quality.report(), bounds)
        if now < self.next_display:
            return
        self.next_display = now + 0.025
        comparing = self.calibration.undistort.isChecked()
        overlay = self.calibration.overlay_image() if calibration_active and not comparing else None
        displayed = self.image if overlay is None else overlay
        self.raw.show_roi = not calibration_active
        self.raw.bounds = bounds
        self.raw.image = to_image(displayed)
        self.raw.update()
        if comparing:
            self.present_rectified()

    def present_rectified(self):
        source = self.calibration.model_profile
        width, height = self.image.shape[1::-1]
        compatible = (width, height, self.camera.profile.fourcc) == image_geometry(source)
        for model, panel in self.corrected.items():
            label = self.corrected_labels[model]
            title = MODEL_LABELS[model] + " undistorted"
            preview = self.calibration.previews.get(model)
            if compatible and preview:
                maps, info = preview
                panel.image = to_image(cv2.remap(self.image, *maps, cv2.INTER_LINEAR))
                fov = info["estimated_fov_deg"]
                angles = f"{fov['horizontal']:.1f} x {fov['vertical']:.1f} deg" if fov else "FOV unavailable"
                label.setText(f"{title} | {angles} | {info['retained_source_pct']:.1f}% source retained"
                              f" | {info['valid_output_pct']:.1f}% output valid")
            else:
                panel.image = type(self.raw.image)()
                reason = "Requires calibrated resolution and format" if not compatible else "Preview unavailable"
                label.setText(f"{title} | {reason}")
            panel.update()

    def update_metrics(self, now):
        stats = self.quality.report()
        timing, brightness, sharpness = (stats[key] for key in ("timing", "brightness", "sharpness"))
        metrics = []
        if timing and timing["decoded_fps"] is not None and now - self.last_frame_at < 1:
            metrics.append(f"Decoded {timing['decoded_fps']:.2f} FPS | {timing['timestamp_source']} interval "
                           f"mean {timing['mean_ms']:.2f}, SD {timing['std_ms']:.2f}, "
                           f"min/P95/max {timing['min_ms']:.2f}/{timing['p95_ms']:.2f}/{timing['max_ms']:.2f} ms")
        elif now - self.last_frame_at >= 1:
            metrics.append("Waiting for a fresh camera frame")
        if brightness and sharpness:
            metrics.append(f"ROI sharpness {sharpness['median']:.1f} (1 s median) | Mean gray "
                           f"{brightness['mean_gray_8bit']:.1f}/255 | Dark {brightness['underexposed_pct']:.2f}% "
                           f"| Bright {brightness['overexposed_pct']:.2f}%")
            self.hist.values = brightness["histogram"]
            self.hist.update()
        failures = stats["capture_failures"]
        metrics.append(f"Capture counts  timeout {failures['timeout']} | buffer {failures['buffer']} | "
                       f"decode {failures['decode']} | I/O {failures['io']} | sequence gaps {failures['sequence_gaps']}")
        self.metrics.setText("\n".join(metrics))
        if self.tabs.currentWidget() == self.calibration_tab:
            self.calibration.refresh_status()

    def record(self, kind):
        if self.image is None or time.monotonic() - self.last_frame_at > 1:
            raise ValueError("Wait for a fresh camera frame")
        quality = self.quality.report()
        details = {"sequence": self.frame.sequence, "v4l2_timestamp_seconds": self.frame.driver_seconds}
        if kind == "focus":
            try:
                distance = float(self.focus_distance.text())
            except ValueError:
                distance = 0
            if not math.isfinite(distance) or distance <= 0 or not self.series.text().strip():
                raise ValueError("Enter a positive measured distance in millimeters and a focus series name")
            samples = self.quality.sharpness_window
            if not samples or samples[-1][0] - samples[0][0] < 0.8:
                raise ValueError("Hold the target steady for one second before saving")
            details["focus"] = {"measured_distance_mm": distance, "notes": self.focus_notes.text(),
                                "series": self.series.text().strip(), "sharpness": quality["sharpness"],
                                "window": [[sample_at - samples[0][0], score] for sample_at, score in samples]}
        if kind == "manual-fov":
            try:
                distance, width, height = [float(field.text()) for field in self.fov_fields]
            except ValueError as exc:
                raise ValueError("Enter measured target distance, visible width and visible height in millimeters") from exc
            angles = manual_fov(distance, width, height)
            details["manual_fov"] = {"centered_planar_estimate_deg": angles,
                                     "measured_distance_mm": distance, "visible_width_mm": width,
                                     "visible_height_mm": height}
            self.fov_summary.setText(f"FOV from physical measurements  {angles['horizontal']:.2f} deg H x "
                                     f"{angles['vertical']:.2f} deg V")
        roi = self.image_roi(self.image)
        path = record_image(self.output, kind, self.image, self.camera, quality, roi, details)
        self.status.setText(f"Saved {path}")
        if kind == "focus":
            self.clear_focus()

    def shutdown(self):
        self.timer.stop()
        self.calibration.close()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)


def run_debug_viewer(path, requested, controls, output_dir, intrinsics=None, *, exact_profile=True):
    cv2.setNumThreads(1)
    if intrinsics is not None:
        intrinsics = read_configuration_file(intrinsics)
    app = QApplication([])
    output_dir.mkdir(parents=True, exist_ok=True)
    with Camera(path) as camera:
        applied = start_configured(camera, requested, controls, exact_profile=exact_profile)
        if intrinsics is not None:
            intrinsics = validate_intrinsics(intrinsics, asdict(camera.profile))
        print(json.dumps(applied), flush=True)
        window = DebugViewer(camera, output_dir, "Operating profile applied and verified")
        if intrinsics is not None:
            window.calibration.use_intrinsics(intrinsics, intrinsics["profile"])
            window.calibration.undistort.setChecked(True)
        handlers = {sig: signal.signal(sig, lambda *_: app.quit()) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            window.show()
            return app.exec()
        finally:
            window.shutdown()
            for sig, previous in handlers.items():
                signal.signal(sig, previous)
