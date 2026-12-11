"""Checkerboard capture, session review and calibration controls."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import time

import cv2
import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDialog, QFileDialog, QDoubleSpinBox, QFormLayout,
                               QHBoxLayout, QLabel, QListWidget, QPushButton, QSlider, QSpinBox,
                               QVBoxLayout, QWidget)

from .calibration import Checkerboard, compare_models, detect_corners, split_views, validate_intrinsics
from .camera_model import MODEL_LABELS, rectification
from .experiments import CalibrationSession
from .settings import read_configuration_file
from .viewer import Preview, to_image


def coverage_image(points, size):
    width, height = size
    h = max(1, round(360 * height / width))
    image = np.full((h, 360, 3), 25, np.uint8)
    for x in range(1, 4):
        cv2.line(image, (90*x, 0), (90*x, h), (64, 64, 64))
        cv2.line(image, (0, h*x//4), (359, h*x//4), (64, 64, 64))
    for view in points:
        corners = np.round(view / (width, height) * (360, h)).astype(int)
        for corner in corners:
            cv2.circle(image, tuple(corner), 2, (70, 195, 115), -1)
    return image


class CalibrationPane(QWidget):
    status = Signal(str)
    preview_changed = Signal()

    def __init__(self, output, camera_metadata):
        super().__init__()
        self.output = output
        self.camera_metadata = camera_metadata
        self.session = None
        self.detection = None
        self.detection_job = None
        self.fit_job = None
        self.generation = 0
        self.last_submit = 0.0
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="checkerboard")
        self.columns = QSpinBox()
        self.rows = QSpinBox()
        for spin, value in ((self.columns, 9), (self.rows, 6)):
            spin.setRange(3, 30)
            spin.setValue(value)
            spin.valueChanged.connect(self.invalidate_detection)
        self.square = QDoubleSpinBox()
        self.square.setRange(0.01, 1000)
        self.square.setDecimals(3)
        self.square.setSuffix(" mm")
        self.square.setValue(20)
        self.square.valueChanged.connect(self.invalidate_detection)
        self.summary = QLabel("Live detection runs while this tab is open.")
        self.summary.setWordWrap(True)
        self.fit_summary = QLabel()
        self.fit_summary.setWordWrap(True)
        self.views = QListWidget()
        self.views.setMinimumHeight(98)
        self.views.itemDoubleClicked.connect(lambda _: self.review())
        self.coverage = Preview(show_roi=False)
        self.coverage.setMinimumSize(250, 140)
        self.undistort = QCheckBox("Compare live images")
        self.undistort.setEnabled(False)
        self.overlay = QCheckBox("Show detected corners on matching frame")
        self.overlay.setChecked(True)
        self.models = {}
        self.display_comparison = None
        self.model_profile = None
        self.previews = {}
        self.preview_errors = {}
        self.preserve = QSlider(Qt.Orientation.Horizontal)
        self.preserve.setRange(0, 100)
        self.preserve.setValue(50)
        self.preserve.setToolTip("Lower values favor cropping. Higher values preserve more raw field of view.")
        self.crop = QCheckBox("Crop to valid center")
        self.preview_timer = QTimer(self)
        self.preview_timer.setSingleShot(True)
        self.preview_timer.timeout.connect(self.rebuild_previews)
        self.preserve.valueChanged.connect(lambda _: self.preview_timer.start(150))
        self.crop.toggled.connect(lambda _: self.preview_timer.start(150))
        self.export_model = QComboBox()
        self.select_export_models({})
        self.add_button = self.button("Capture board", self.add)
        self.remove_button = self.button("Remove", self.remove)
        self.fit_button = self.button("Compare models", self.fit)
        self.mark_button = self.button("Toggle held-out view", self.mark_held_out)
        self.export_button = self.button("Export selected model", self.export)
        self.new_button = self.button("New session", self.new)
        self.resume_button = self.button("Resume session", self.choose_session)
        self.import_button = self.button("Load intrinsics", self.choose_intrinsics)
        board = QFormLayout()
        board.addRow("Inner columns", self.columns)
        board.addRow("Inner rows", self.rows)
        board.addRow("Measured square side", self.square)
        actions = QHBoxLayout()
        for button in (self.add_button, self.button("Review", self.review), self.remove_button,
                       self.mark_button, self.fit_button, self.new_button, self.resume_button):
            actions.addWidget(button)
        previews = QHBoxLayout()
        previews.addWidget(self.views, 1)
        previews.addWidget(self.coverage, 1)
        layout = QVBoxLayout(self)
        layout.addLayout(board)
        layout.addWidget(self.overlay)
        layout.addLayout(actions)
        layout.addWidget(self.summary)
        layout.addLayout(previews)
        layout.addWidget(self.fit_summary)
        preview_actions = QHBoxLayout()
        preview_actions.addWidget(self.import_button)
        preview_actions.addWidget(self.undistort)
        preview_actions.addWidget(QLabel("Preserve FOV"))
        preview_actions.addWidget(self.preserve, 1)
        preview_actions.addWidget(self.crop)
        layout.addLayout(preview_actions)
        exports = QHBoxLayout()
        exports.addWidget(self.export_model, 1)
        exports.addWidget(self.export_button)
        layout.addLayout(exports)

    def button(self, label, action):
        button = QPushButton(label)
        button.clicked.connect(lambda: self.attempt(action))
        return button

    def attempt(self, action):
        try:
            action()
        except (OSError, RuntimeError, TypeError, KeyError, ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            self.status.emit(str(exc))

    def board(self):
        return Checkerboard(self.columns.value(), self.rows.value(), self.square.value())

    def invalidate_detection(self, *_):
        self.generation += 1
        self.detection = None

    def observe(self, image, quality, roi):
        if self.detection_job and self.detection_job[0].done():
            future, generation, started, snapshot = self.detection_job
            self.detection_job = None
            if generation == self.generation:
                points = future.result()
                self.detection = (started, snapshot, points)
        now = time.monotonic()
        if self.fit_job is None and self.detection_job is None and now - self.last_submit >= 0.30:
            future = self.pool.submit(detect_corners, image, self.board())
            self.detection_job = (future, self.generation, now, (image, quality, roi))
            self.last_submit = now

    def detection_ready(self):
        return (self.detection is not None and time.monotonic() - self.detection[0] < 1
                and self.detection[2] is not None)

    def overlay_image(self):
        if not self.overlay.isChecked() or not self.detection_ready():
            return None
        _, (image, _, _), points = self.detection
        overlay = image.copy()
        cv2.drawChessboardCorners(overlay, self.board().shape, points.reshape(-1, 1, 2), True)
        return overlay

    def add(self):
        if self.fit_job is not None:
            raise ValueError("Wait for calibration to finish")
        if not self.detection_ready():
            raise ValueError("Hold a complete checkerboard in view before capturing")
        _, (image, quality, roi), points = self.detection
        metadata = self.camera_metadata()
        if self.session is None:
            self.session = CalibrationSession.new(self.output, self.board(), metadata["profile"])
        if len(self.session.views) >= 100:
            raise ValueError("Session has 100 views. Remove weaker views or start a new session.")
        self.session.add(image, points, metadata, quality, roi)
        self.invalidate_detection()
        self.refresh()
        self.status.emit(f"Saved board image {len(self.session.views)} in {self.session.path}")

    def new(self):
        if self.fit_job is not None:
            return
        self.session = None
        self.invalidate_detection()
        self.refresh()
        self.status.emit("Set the board dimensions and capture an image to start a new saved session.")

    def choose_session(self):
        if self.fit_job is not None:
            return
        name, _ = QFileDialog.getOpenFileName(self, "Resume calibration", str(self.output), "Session (session.json)")
        if name:
            self.resume(Path(name))

    def resume(self, manifest):
        session = CalibrationSession.open(manifest)
        self.session = session
        self.columns.setValue(session.board.columns)
        self.rows.setValue(session.board.rows)
        self.square.setValue(session.board.square_mm)
        self.invalidate_detection()
        self.refresh()
        self.status.emit(f"Resumed {session.path}")

    def choose_intrinsics(self):
        name, _ = QFileDialog.getOpenFileName(self, "Load gripper intrinsics", str(self.output),
                                              "Calibration (*.yaml *.yml *.json)")
        if name:
            path = Path(name)
            result = validate_intrinsics(read_configuration_file(path), self.camera_metadata()["profile"])
            self.use_intrinsics(result, result["profile"])
            self.undistort.setChecked(True)
            self.status.emit(f"Loaded intrinsics from {path}")

    def refresh(self):
        self.views.clear()
        points = self.session.points if self.session else []
        image = coverage_image(points, self.session.size if self.session else (16, 9))
        self.coverage.image = to_image(image)
        self.coverage.update()
        for widget in (self.columns, self.rows, self.square):
            widget.setEnabled(self.session is None)
        comparison = self.session.comparison if self.session else None
        result = self.session.result if self.session else None
        models = comparison["models"] if comparison else ({result["model"]: result} if result else {})
        display_split = set()
        if self.session:
            try:
                _, held_out = split_views(len(points), self.marked_views())
                display_split = set(held_out)
            except ValueError:
                pass
        for index, view in enumerate(self.session.views if self.session else []):
            role = "Held out (marked)" if view.get("held_out") else (
                "Held out (automatic)" if index in display_split else "Training")
            errors = self.image_scores(index, models, detailed=False)
            self.views.addItem(f"View {index + 1} | {role}" + (f" | {errors}" if errors else ""))
        self.select_export_models(models if comparison else {})
        self.set_models(models, self.session.profile if models else None, comparison)

    def select_export_models(self, models):
        self.export_model.clear()
        self.export_model.addItem("Select a model for export", None)
        for model in models:
            self.export_model.addItem(MODEL_LABELS[model], model)

    def use_intrinsics(self, result, profile):
        self.select_export_models({})
        preview = result.get("undistorted_output")
        if preview:
            self.preserve.setValue(round(preview["preserve_fov"] * 100))
            self.crop.setChecked(preview["crop_valid_center"])
        self.set_models({result["model"]: result}, profile)

    def set_models(self, models, profile, comparison=None):
        self.models = models
        self.display_comparison = comparison
        self.model_profile = profile
        if not models:
            self.undistort.setChecked(False)
        self.undistort.setEnabled(bool(models))
        self.rebuild_previews()

    def rebuild_previews(self):
        self.preview_timer.stop()
        self.previews.clear()
        self.preview_errors.clear()
        if self.models:
            size = self.model_profile["width"], self.model_profile["height"]
            for model, result in self.models.items():
                try:
                    self.previews[model] = rectification(result, size, self.preserve.value() / 100, self.crop.isChecked())
                except (ValueError, cv2.error) as exc:
                    self.preview_errors[model] = str(exc)
        self.refresh_fit_summary()
        self.preview_changed.emit()

    @staticmethod
    def score_text(score):
        if score is None:
            return "unavailable"
        return ", ".join(f"{key} {values['rms_px']:.3f} px ({values['corners']})"
                         if values["rms_px"] is not None else f"{key} no corners"
                         for key, values in score.items())

    def refresh_fit_summary(self):
        comparison = self.display_comparison
        lines = []
        if comparison:
            lines.append(f"{len(comparison['training_indices'])} training views, "
                         f"{len(comparison['held_out_indices'])} held out. RMS with corner counts in parentheses.")
        for model, fit in self.models.items():
            fov = fit["estimated_fov_deg"]
            fov_text = (f"raw FOV {fov['horizontal']:.1f} x {fov['vertical']:.1f} deg"
                        if fov else "raw FOV unavailable")
            evaluation = fit.get("evaluation")
            if evaluation:
                summary = evaluation["summary"]
                lines.append(f"{MODEL_LABELS[model]} | {fov_text}\n"
                             f"Training {self.score_text(summary['training'])}\n"
                             f"Held out {self.score_text(summary['held_out'])}")
            else:
                lines.append(f"{MODEL_LABELS[model]} | fit RMS {fit['rms_px']:.3f} px | {fov_text}")
            if model in self.preview_errors:
                lines.append(f"Preview unavailable for {MODEL_LABELS[model]}: {self.preview_errors[model]}")
        if comparison:
            for model, error in comparison["errors"].items():
                lines.append(f"{MODEL_LABELS[model]} fit failed: {error}")
        self.fit_summary.setText("\n".join(lines))

    def image_scores(self, index, models, detailed):
        lines = []
        for model, fit in models.items():
            label = MODEL_LABELS[model]
            if detailed and "evaluation" in fit:
                score = fit["evaluation"]["per_image"][index]
                if "error" in score:
                    lines.append(f"{label} | {score['error']}")
                else:
                    regions = {name: score[name] for name in ("overall", "central", "peripheral")}
                    lines.append(f"{label} ({score['split']}) | {self.score_text(regions)}")
            else:
                value = fit["per_image_rms_px"][index]
                text = f"{value:.3f} px" if value is not None else "unavailable"
                lines.append(f"{label} {text}")
        return ("\n" if detailed else " | ").join(lines)

    def refresh_status(self):
        label = "Checkerboard detected" if self.detection_ready() else "Searching for complete checkerboard"
        if self.session:
            marked = len(self.marked_views())
            split_text = f"{marked} marked held out" if marked else "Every fifth view automatically held out"
            label += (f" | {len(self.session.views)} views | {split_text}"
                      f" | Session {self.session.size[0]}x{self.session.size[1]} {self.session.profile['fourcc']}")
        self.summary.setText(label)

    def marked_views(self):
        return [i for i, view in enumerate(self.session.views) if view.get("held_out")]

    def mark_held_out(self):
        index = self.views.currentRow()
        if self.session is None or index < 0:
            raise ValueError("Select a saved view")
        self.session.mark_held_out(index, index not in self.marked_views())
        self.refresh()
        self.views.setCurrentRow(index)
        self.status.emit("Held-out assignment saved. Compare models to recompute the fits.")

    def review(self):
        index = self.views.currentRow()
        if self.session is None or index < 0:
            raise ValueError("Select a saved view")
        view = self.session.views[index]
        image = cv2.imread(str(self.session.path / view["file"]))
        if image is None:
            raise OSError("Could not read the saved calibration image")
        dialog = QDialog(self)
        dialog.setWindowTitle(f"Calibration view {index + 1}")
        dialog.resize(850, 540)
        preview = Preview(show_roi=False)
        cv2.drawChessboardCorners(image, self.session.board.shape,
                                  np.asarray(view["corners_px"], np.float32).reshape(-1, 1, 2), True)
        preview.image = to_image(image)
        layout = QVBoxLayout(dialog)
        layout.addWidget(preview)
        comparison = self.session.comparison
        current = self.session.result
        models = comparison["models"] if comparison else ({current["model"]: current} if current else {})
        if models:
            label = QLabel(self.image_scores(index, models, detailed=True))
            label.setWordWrap(True)
            layout.addWidget(label)
        layout.addWidget(QLabel(str(self.session.path / view["file"])))
        dialog.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        dialog.open()

    def remove(self):
        if self.fit_job is not None:
            return
        index = self.views.currentRow()
        if self.session is None or index < 0:
            raise ValueError("Select a saved view")
        self.session.remove(index)
        self.refresh()
        self.status.emit("Removed from the fit. The original image remains in the session directory.")

    def fit(self):
        if self.session is None:
            raise ValueError("Capture calibration images first")
        if self.fit_job is not None:
            return
        split_views(len(self.session.views), self.marked_views())
        self.fit_job = self.pool.submit(compare_models, self.session.board, self.session.size,
                                        self.session.points, self.marked_views())
        for button in self.lock_during_fit():
            button.setEnabled(False)
        self.status.emit("Fitting both models and evaluating held-out images")

    def lock_during_fit(self):
        return (self.add_button, self.fit_button, self.remove_button, self.new_button, self.resume_button,
                self.mark_button, self.import_button, self.export_button)

    def collect_fit(self):
        if self.fit_job is None or not self.fit_job.done():
            return
        future, self.fit_job = self.fit_job, None
        for button in self.lock_during_fit():
            button.setEnabled(True)
        result = future.result()
        self.session.save_comparison(result)
        self.refresh()
        self.undistort.setChecked(bool(result["models"]))
        self.status.emit("Comparison saved. Review held-out errors before selecting an export model.")

    def export(self):
        selected = self.export_model.currentData()
        if selected is None or self.session is None or self.session.comparison is None:
            raise ValueError("Compare the models, then select which one to export")
        fit = self.session.comparison["models"][selected]
        if self.models.get(selected) is fit:
            # Apply slider changes even if the debounce timer is still pending.
            if self.preview_timer.isActive():
                self.rebuild_previews()
            preview = self.previews.get(selected)
        else:
            preview = None
        target = self.session.export(fit, preview[1] if preview else None)
        self.status.emit(f"Exported {MODEL_LABELS[selected]} intrinsics to {target}")

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        return super().close()
