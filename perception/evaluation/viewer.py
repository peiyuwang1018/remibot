"""Interactive ROI capture and plane evaluation using one RealSense pipeline."""

from dataclasses import replace
from pathlib import Path
import signal
from time import monotonic, perf_counter

import numpy as np
from PySide6.QtCore import QRectF, QTimer, Qt
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox, QFormLayout, QHBoxLayout,
                               QLabel, QLineEdit, QPlainTextEdit, QProgressBar, QPushButton,
                               QSpinBox, QVBoxLayout, QWidget)

from ..pointcloud import CloudProjector
from ..viewer import ImagePane, colorize_depth
from .analysis import Comparisons, DepthRun, EvaluationSettings
from .metrics import ROI, fit_plane, positive
from .recording import save_depth, save_planes
from .views import DimensionDialog, PlaneWindow


class RoiPane(ImagePane):
    roi = None

    def paintEvent(self, event):
        super().paintEvent(event)
        if self.roi is None or self.image.isNull():
            return
        painter = QPainter(self)
        painter.setPen(QPen(QColor("#5eff9e"), 2))
        dest = self.image_rect()
        sx, sy = dest.width() / self.image.width(), dest.height() / self.image.height()
        roi = self.roi
        painter.drawRect(QRectF(dest.x() + roi.x * sx, dest.y() + roi.y * sy, roi.width * sx, roi.height * sy))


def _spin(low, high, value):
    field = QSpinBox()
    field.setRange(low, high)
    field.setValue(value)
    return field


def _decimal(low, high, value):
    field = QDoubleSpinBox()
    field.setDecimals(2)
    field.setRange(low, high)
    field.setValue(value)
    return field


def _number(value):
    return "n/a" if value is None else f"{value:.3f}"


class EvaluationViewer(QWidget):
    def __init__(self, camera, output):
        super().__init__()
        self.camera = camera
        self.config = replace(camera.config, serial=camera.device_serial)
        self.output = Path(output)
        self.frame = None
        self.last_depth_number = None
        self.last_frame_at = monotonic()
        self.center = (camera.config.width // 2, camera.config.height // 2)
        self.run = None
        self.run_stopped = False
        self.pending_plane = None
        self.plane_window = None
        self.dimension = None
        self.plane_clouds, self.plane_fits = {}, {}
        self.warmup = 0
        self.setWindowTitle("Remibot D435i Depth Evaluation")
        self.resize(1100, 850)
        layout = QVBoxLayout(self)
        images = QHBoxLayout()
        self.rgb, self.depth = RoiPane(), RoiPane()
        for name, pane in (("RGB (click to center ROI)", self.rgb), ("Aligned depth (0-3 m display range)", self.depth)):
            column = QVBoxLayout()
            column.addWidget(QLabel(name))
            column.addWidget(pane, 1)
            images.addLayout(column, 1)
        layout.addLayout(images, 1)
        self.rgb.pixel_clicked.connect(self.select_roi)
        self.depth.pixel_clicked.connect(self.select_roi)

        self.width = _spin(1, camera.config.width, 50)
        self.height = _spin(1, camera.config.height, 50)
        self.sample_count = _spin(1, 2000, 300)
        self.threshold = _decimal(0.01, 1000, 2)
        self.voxel = _decimal(0.01, 1000, 5)
        self.neighbors = _spin(1, 1000, 20)
        self.std_ratio = _decimal(0.01, 100, 2)
        self.truth = QLineEdit()
        self.truth.setPlaceholderText("Measured native stereo axial depth")
        self.series = QLineEdit("workspace-plane")
        fields = QHBoxLayout()
        for column in ((
            ("ROI width (px)", self.width), ("ROI height (px)", self.height), ("Samples", self.sample_count),
            ("Ground truth (mm)", self.truth), ("Series", self.series),
        ), (
            ("RANSAC threshold (mm)", self.threshold), ("Voxel size (mm)", self.voxel),
            ("Statistical neighbors", self.neighbors), ("Statistical std ratio", self.std_ratio),
        )):
            form = QFormLayout()
            fields.addLayout(form)
            for name, widget in column:
                form.addRow(name, widget)
        layout.addLayout(fields)

        self.start_button = QPushButton("Start depth measurement")
        self.stop_button = QPushButton("Stop and save")
        self.plane_button = QPushButton("Fit and save ROI planes")
        self.dimension_button = QPushButton("Measure in 3D")
        self.plane_choice = QComboBox()
        self.show_plane_button = QPushButton("Show selected plane")
        actions = QHBoxLayout()
        for widget in (self.start_button, self.stop_button, self.plane_button, self.dimension_button,
                       self.plane_choice, self.show_plane_button):
            actions.addWidget(widget)
        layout.addLayout(actions)
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(lambda: self.finish("stopped"))
        self.plane_button.clicked.connect(self.queue_plane)
        self.dimension_button.clicked.connect(self.open_dimension)
        self.show_plane_button.clicked.connect(self.show_plane)
        self.progress = QProgressBar()
        layout.addWidget(self.progress)
        self.status = QLabel("Waiting for a camera frame")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.results = QPlainTextEdit(readOnly=True)
        self.results.setMaximumHeight(175)
        layout.addWidget(self.results)
        self._refresh_controls()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(min(10, max(1, 500 // self.config.fps)))

    def _refresh_controls(self):
        busy = self.run is not None or self.pending_plane is not None
        self.start_button.setEnabled(not busy)
        self.stop_button.setEnabled(self.run is not None)
        self.plane_button.setEnabled(not busy)
        self.dimension_button.setEnabled(not busy)
        self.show_plane_button.setEnabled(bool(self.plane_fits))
        for field in (self.width, self.height, self.sample_count, self.truth, self.series, self.threshold,
                      self.voxel, self.neighbors, self.std_ratio):
            field.setEnabled(not busy)

    def select_roi(self, u, v):
        if self.run is None and self.pending_plane is None:
            self.center = (u, v)

    def _roi(self):
        return ROI.centered(*self.center, self.width.value(), self.height.value(), self.frame.aligned_depth.shape)

    def _prepare(self):
        if self.frame is None:
            raise ValueError("Wait for a live RGB-D frame")
        self.comparisons = Comparisons(EvaluationSettings(self.voxel.value(), self.neighbors.value(), self.std_ratio.value()))
        self.warmup = self.comparisons.settings.temporal_warmup_frames
        try:
            self.emitter = self.camera.emitter.read()
        except RuntimeError:
            self.emitter = None

    def start(self):
        try:
            truth = positive(float(self.truth.text()), "Ground truth")
        except ValueError:
            self.status.setText("Enter a measured positive ground truth in mm.")
            return
        try:
            self._prepare()
            self.run = DepthRun(self._roi(), truth, self.sample_count.value())
            self.run_stopped = False
            self.run_frame = replace(self.frame, sdk_aligned_depth=None)
            self.run_series = self.series.text().strip() or "workspace-plane"
            self.progress.setRange(0, self.run.target_frames)
            self.progress.setValue(0)
            self.results.clear()
            self._refresh_controls()
        except (RuntimeError, ValueError) as exc:
            self.status.setText(str(exc))

    def finish(self, reason):
        if self.run is None:
            return True
        self.run_stopped = True
        try:
            output = save_depth(self.output, self.run_frame, self.config, self.emitter, self.run,
                                self.comparisons.metadata(), self.run_series, reason)
        except (OSError, RuntimeError, ValueError) as exc:
            self.status.setText(f"Save failed: {exc}. Use Stop to retry.")
            return False
        self.results.setPlainText(self._depth_results())
        self.status.setText(f"Saved depth experiment to {output}")
        self.run = None
        self.run_frame = None
        self.comparisons = None
        self._refresh_controls()
        return True

    def _depth_results(self):
        labels = {"mean_mm": "Mean (mm)", "median_mm": "Median (mm)", "absolute_bias_mm": "Absolute bias (mm)",
                  "relative_error_percent": "Relative error (%)", "temporal_std_mm": "Temporal SD (mm)",
                  "rmse_mm": "RMSE (mm)", "min_mm": "Min (mm)", "max_mm": "Max (mm)",
                  "peak_to_peak_mm": "Peak-to-peak (mm)", "p95_absolute_error_mm": "P95 abs. error (mm)",
                  "valid_depth_percent": "Depth fill (%)", "mean_spatial_std_mm": "Mean spatial SD (mm)",
                  "point_retained_percent": "Point retention (%)", "mean_processing_ms": "Processing mean (ms)"}
        summaries = self.run.summaries()
        lines = [f"{'ROI frame means':24s}" + "".join(f"{name:>12s}" for name in summaries)]
        lines.extend(f"{label:24s}" + "".join(f"{_number(summary[key]):>12s}" for summary in summaries.values())
                     for key, label in labels.items())
        return "\n".join(lines)

    def queue_plane(self):
        try:
            self._prepare()
            self.pending_plane = (self._roi(), self.threshold.value())
            self.status.setText("Warming up depth filters for a shared plane snapshot")
            self._refresh_controls()
        except (RuntimeError, ValueError) as exc:
            self.status.setText(str(exc))

    def _measure_planes(self, frames, timings):
        roi, threshold = self.pending_plane
        self.pending_plane = None
        clouds, elapsed = self.comparisons.planes(frames, timings, roi)
        self.plane_fits, errors = {}, {}
        for name, cloud in clouds.items():
            start = perf_counter()
            try:
                summary, mask, distances = fit_plane(cloud, threshold, clouds["raw"].xyz)
            except ValueError as exc:
                errors[name] = str(exc)
                continue
            summary["processing_ms"] = elapsed[name] + (perf_counter() - start) * 1000
            summary["filter_applied"] = not (name == "statistical" and
                                              len(clouds["raw"]) <= self.comparisons.settings.neighbors)
            summary["valid_depth_percent"] = (
                100 * np.count_nonzero(roi.pixels(frames[name].aligned_depth)) / (roi.width * roi.height)
                if name in frames else None)
            self.plane_fits[name] = summary, mask, distances
        self.plane_clouds = clouds
        output = save_planes(self.output, frames["raw"], self.config, self.emitter, roi, threshold,
                             self.comparisons.metadata(), frames, clouds, self.plane_fits, errors)
        self.plane_choice.clear()
        self.plane_choice.addItems(list(self.plane_fits))
        rows = ["Variant       Points   Inliers %   All mean/RMSE/P95 (mm)   Inlier mean/RMSE/P95 (mm)"]
        for name, (fit, _, _) in self.plane_fits.items():
            stats = [" / ".join(_number(fit[group][key]) for key in ("mean_mm", "rmse_mm", "p95_mm"))
                     for group in ("selected", "inliers")]
            rows.append(f"{name:12s} {fit['point_count']:7d} {100 * fit['inlier_ratio']:10.2f}   "
                        f"{stats[0]:26s} {stats[1]}")
            rows.append(f"  Plane [a,b,c,d] {np.round(fit['equation'], 6).tolist()}; normal = [a,b,c]")
        rows.extend(f"{name} fit unavailable: {error}" for name, error in errors.items())
        self.results.setPlainText("\n".join(rows))
        self.status.setText(f"Saved plane experiment to {output}")
        self.comparisons = None
        self._refresh_controls()

    def show_plane(self):
        name = self.plane_choice.currentText()
        if name not in self.plane_fits:
            return
        if self.plane_window is not None:
            self.plane_window.close()
        try:
            self.plane_window = PlaneWindow(self, self.plane_clouds[name], self.plane_fits[name][1],
                                            f"{name} plane | green inliers, red outliers")
        except RuntimeError as exc:
            self.status.setText(str(exc))

    def open_dimension(self):
        if self.frame is None:
            self.status.setText("Wait for a live RGB-D frame")
            return
        if self.dimension is not None and self.dimension.isVisible():
            self.dimension.raise_()
            return
        try:
            cloud = CloudProjector().project(self.frame).points
            try:
                emitter = self.camera.emitter.read()
            except RuntimeError:
                emitter = None
            self.dimension = DimensionDialog(self, self.output, replace(self.frame, sdk_aligned_depth=None), self.config, emitter,
                                             cloud, {"variant": "raw", "roi": None})
            self.dimension.show()
        except (RuntimeError, ValueError) as exc:
            self.status.setText(str(exc))

    def tick(self):
        try:
            frame = self.camera.poll()
            if frame is None:
                if monotonic() - self.last_frame_at > 5:
                    raise RuntimeError("No camera frame in five seconds")
                return
            self.last_frame_at = monotonic()
            if frame.depth_frame_number == self.last_depth_number:
                return
            if self.last_depth_number is not None and frame.depth_frame_number < self.last_depth_number:
                raise RuntimeError("Depth frame counter regressed")
            self.last_depth_number = frame.depth_frame_number
            if self.frame is None:
                self.status.setText("Select the target ROI and enter a measured depth, or fit the ROI plane")
            self.frame = frame
            roi = self.run.roi if self.run is not None else self.pending_plane[0] if self.pending_plane else self._roi()
            self.rgb.roi = self.depth.roi = roi
            self.rgb.display(frame.rgb)
            self.depth.display(colorize_depth(frame.aligned_depth, frame.calibration.depth_scale, 3))
            if self.pending_plane is None and (self.run is None or self.run_stopped):
                return
            frames, timings = self.comparisons.depth_frames(frame)
            if self.warmup:
                self.warmup -= 1
                self.status.setText(f"Temporal warm-up: {self.warmup} frames remaining")
                return
            if self.pending_plane:
                self._measure_planes(frames, timings)
                return
            self.run.add(frames, timings, self.comparisons)
            self.run_frame = replace(frame, sdk_aligned_depth=None)
            self.progress.setValue(self.run.frame_count)
            self.status.setText(f"Sampled {self.run.frame_count}/{self.run.target_frames} distinct depth frames")
            if self.run.frame_count % 15 == 1:
                self.results.setPlainText(self._depth_results())
            if self.run.frame_count >= self.run.target_frames:
                self.finish("completed")
        except (OSError, RuntimeError, ValueError) as exc:
            if self.run is not None:
                self.finish("failed")
            self.pending_plane = None
            self.timer.stop()
            self.status.setText(f"Evaluation interrupted: {exc}")
            self._refresh_controls()

    def closeEvent(self, event):
        if not self.finish("closed"):
            event.ignore()
            return
        self.timer.stop()
        if self.plane_window is not None:
            self.plane_window.close()
        if self.dimension is not None:
            self.dimension.close()
        super().closeEvent(event)


def run_evaluation(camera, output):
    app = QApplication([])
    window = EvaluationViewer(camera, output)
    handlers = {sig: signal.signal(sig, lambda *_: window.close()) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        window.show()
        return app.exec()
    finally:
        for sig, previous in handlers.items():
            signal.signal(sig, previous)
