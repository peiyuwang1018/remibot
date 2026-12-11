"""Open3D viewport with a Qt panel for live workspace and filter settings."""

from dataclasses import asdict
import json
import resource
import signal
from time import perf_counter, process_time

import numpy as np
import open3d as o3d
from PySide6.QtCore import QTimer
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (QApplication, QCheckBox, QDoubleSpinBox, QFormLayout,
                               QLabel, QLineEdit, QPushButton, QVBoxLayout, QWidget)

from .cloud_filters import FilterSettings, as_open3d
from .cloud_recording import save_cloud


class CloudControls(QWidget):
    def __init__(self, pipeline, output_dir, point_size):
        super().__init__()
        self.pipeline = pipeline
        self.output_dir = output_dir
        self.result = None
        self.dimension_dialog = None
        self.rendered = 0
        self._dirty = False
        self._closing = False
        self._added = False
        self._crop = None
        self._box = None
        self._error = None
        self._report_start = self._last_report = perf_counter()
        self._report_cpu = process_time()
        self._last_counts = (0, 0, 0)
        self.setWindowTitle("Remibot Point Cloud Controls")
        self.visualizer = o3d.visualization.VisualizerWithKeyCallback()
        screen = QApplication.primaryScreen().availableGeometry()
        width = max(320, min(950, screen.width() - 380))
        height = max(320, min(680, screen.height() - 100))
        if not self.visualizer.create_window("Remibot RGB Optical Point Cloud", width, height,
                                             screen.x() + 10, screen.y() + 40):
            raise RuntimeError("Open3D could not create a window on the current X11 display")
        self.move(screen.x() + width + 20, screen.y() + 40)
        self.geometry = o3d.geometry.PointCloud()
        # Thin optical axes stay legible when the virtual eye is at their origin.
        axes = o3d.geometry.LineSet(
            o3d.utility.Vector3dVector([[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]),
            o3d.utility.Vector2iVector([[0, 1], [0, 2], [0, 3]]),
        )
        axes.colors = o3d.utility.Vector3dVector(np.eye(3))
        self.visualizer.add_geometry(axes, reset_bounding_box=False)
        render = self.visualizer.get_render_option()
        render.point_size = point_size
        render.background_color = np.array([0.06, 0.07, 0.09])
        for key, action in (("F", self.fit_scene), ("R", self.reset_view)):
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.activated.connect(action)

            def callback(_, action=action):
                action()
                return False

            self.visualizer.register_key_callback(ord(key), callback)

        layout = QVBoxLayout(self)
        self.status = QLabel("Waiting for camera")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.paused = QCheckBox("Pause display")
        self.paused.toggled.connect(self._request_render)
        self.raw = QCheckBox("Show raw cloud")
        self.raw.toggled.connect(self._request_render)
        layout.addWidget(self.paused)
        layout.addWidget(self.raw)
        form = QFormLayout()
        layout.addLayout(form)
        self.fields = {}
        current = pipeline.settings
        for key, label, value, hint in (
            ("crop", "Workspace (m)", current.crop, "xmin xmax ymin ymax zmin zmax"),
            ("depth_min", "Minimum depth (m)", current.depth_min, "Optional"),
            ("depth_max", "Maximum depth (m)", current.depth_max, "Optional"),
            ("voxel", "Voxel size (m)", current.voxel or None, "Optional"),
            ("statistical", "Statistical outliers", current.statistical, "neighbors std_ratio"),
            ("radius", "Radius outliers", current.radius, "neighbors radius_m"),
        ):
            text = "" if value is None else " ".join(map(str, value)) if isinstance(value, tuple) else str(value)
            editor = QLineEdit(text)
            editor.setPlaceholderText(hint)
            self.fields[key] = editor
            form.addRow(label, editor)
        size = QDoubleSpinBox()
        size.setRange(1, 25)
        size.setValue(point_size)
        size.valueChanged.connect(self._set_point_size)
        form.addRow("Point size", size)
        for label, action in (("Apply filters", self.apply_filters), ("Fit to Scene (F)", self.fit_scene),
                              ("Reset RGB View (R)", self.reset_view),
                              ("Capture PLY and RGB-D", self.capture), ("Measure two points", self.measure_dimension)):
            button = QPushButton(label)
            button.clicked.connect(action)
            layout.addWidget(button)
        self.feedback = QLabel()
        self.feedback.setWordWrap(True)
        layout.addWidget(self.feedback)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(10)

    def _request_render(self, _):
        self._dirty = True

    def _set_point_size(self, size):
        self.visualizer.get_render_option().point_size = size
        self.visualizer.update_renderer()

    def apply_filters(self):
        fields = {key: editor.text().split() for key, editor in self.fields.items()}
        try:
            parsed = {}
            for key, values in fields.items():
                if not values:
                    continue
                if key == "crop":
                    parsed[key] = tuple(map(float, values))
                elif key in ("statistical", "radius"):
                    neighbors, scale = values
                    parsed[key] = (int(neighbors), float(scale))
                else:
                    value, = values
                    parsed[key] = float(value)
            self.pipeline.settings = FilterSettings(**parsed)
            self.feedback.setText("Filters applied when capture display resumes" if self.paused.isChecked() else "Filters applied")
        except ValueError as exc:
            self.feedback.setText(str(exc))

    def _frame_view(self, optical):
        if self.result is None or not len(self.geometry.points):
            self.feedback.setText("Waiting for nonempty point cloud")
            return
        points = np.asarray(self.geometry.points)
        view = self.visualizer.get_view_control()
        camera = view.convert_to_pinhole_camera_parameters()
        width, height = camera.intrinsic.width, camera.intrinsic.height
        half = np.array([width, height]) * 0.45
        if optical:
            rgb = self.result.frame.calibration.color_intrinsics
            focal = rgb.fy * min(width / rgb.width, height / rgb.height)
            extent = np.max(np.abs(points[:, :2] / points[:, 2, None]), axis=0)
            focal = min(focal, float(np.min(half / np.maximum(extent, 1e-8))))
            extrinsic = np.eye(4)
        else:
            focal = camera.intrinsic.intrinsic_matrix[1, 1]
            extrinsic = camera.extrinsic.copy()
            rotated = points @ extrinsic[:3, :3].T
            center = (rotated.min(axis=0) + rotated.max(axis=0)) / 2
            offsets = rotated - center
            setback = max(0.01 - offsets[:, 2].min(),
                          float(np.max(np.abs(offsets[:, :2]) * focal / half - offsets[:, 2, None])))
            extrinsic[:3, 3] = np.array([0, 0, setback]) - center

        # Open3D uses its navigation bounds to derive zoom and the orbit pivot.
        # Set them from the displayed cloud alone, without axes or crop-box lines.
        status = json.loads(self.visualizer.get_view_status())
        state = status["trajectory"][0]
        low, high = points.min(axis=0), points.max(axis=0)
        state["boundingbox_min"] = low.tolist()
        state["boundingbox_max"] = np.maximum(high, low + 0.001).tolist()
        self.visualizer.set_view_status(json.dumps(status))
        camera.intrinsic = o3d.camera.PinholeCameraIntrinsic(width, height, focal, focal,
                                                            width / 2 - 0.5, height / 2 - 0.5)
        camera.extrinsic = extrinsic
        view.convert_from_pinhole_camera_parameters(camera, allow_arbitrary=True)
        self.visualizer.update_renderer()

    def fit_scene(self):
        self._frame_view(optical=False)

    def reset_view(self):
        self._frame_view(optical=True)

    def capture(self):
        if self.result is None:
            self.feedback.setText("Waiting for a point cloud")
            return
        try:
            path = save_cloud(self.output_dir, self.result, raw=self.raw.isChecked())
            self.feedback.setText(f"Saved {path}")
        except (OSError, ValueError, RuntimeError) as exc:
            self.feedback.setText(f"Capture failed: {exc}")

    def measure_dimension(self):
        if self.result is None:
            self.feedback.setText("Waiting for a point cloud")
            return
        if self.dimension_dialog is not None and self.dimension_dialog.isVisible():
            self.dimension_dialog.raise_()
            return
        from .evaluation.views import DimensionDialog

        raw = self.raw.isChecked()
        cloud = self.result.raw.points if raw else self.result.filtered
        try:
            self.dimension_dialog = DimensionDialog(
                self, self.output_dir, self.result.frame, self.pipeline.capture_config,
                self.pipeline.emitter_settings, cloud,
                {"variant": "raw" if raw else "filtered", "settings": asdict(self.result.settings)},
            )
            self.dimension_dialog.show()
        except (RuntimeError, ValueError) as exc:
            self.feedback.setText(str(exc))

    def _render(self):
        result = self.result
        crop = result.settings.crop
        if crop != self._crop:
            if self._box is not None:
                self.visualizer.remove_geometry(self._box, reset_bounding_box=False)
                self._box = None
            if crop is not None:
                bounds = o3d.geometry.AxisAlignedBoundingBox(crop[::2], crop[1::2])
                self._box = o3d.geometry.LineSet.create_from_axis_aligned_bounding_box(bounds)
                self._box.paint_uniform_color([1, 0.65, 0.05])
                self.visualizer.add_geometry(self._box, reset_bounding_box=False)
            self._crop = crop
        cloud = result.raw.points if self.raw.isChecked() else result.filtered
        converted = as_open3d(cloud)
        self.geometry.points, self.geometry.colors = converted.points, converted.colors
        if self._added:
            self.visualizer.update_geometry(self.geometry)
        elif len(cloud):
            self._added = self.visualizer.add_geometry(self.geometry, reset_bounding_box=False)
            self.reset_view()
        self.visualizer.update_renderer()
        if self.visualizer.poll_events():
            self.rendered += 1
        else:
            self.close()

    def tick(self):
        try:
            if not self.visualizer.poll_events():
                self.close()
                return
            self.pipeline.check()
            if not self.paused.isChecked():
                latest = self.pipeline.latest()
                if latest is not None:
                    self.result = latest
                    self._dirty = True
            if self._dirty and self.result is not None:
                self._dirty = False
                self._render()
            now = perf_counter()
            elapsed = now - self._last_report
            if elapsed >= 1 and self.result is not None:
                counts = (*self.pipeline.counts(), self.rendered)
                fps = [(current - old) / elapsed for current, old in zip(counts, self._last_counts)]
                self._last_counts = counts
                self._last_report = now
                settings = self.result.settings
                mode = "Raw view (filters bypassed)" if self.raw.isChecked() else "Filtered view"
                lower = "open" if settings.depth_min is None else f"{settings.depth_min:g}"
                upper = "open" if settings.depth_max is None else f"{settings.depth_max:g}"
                crop = "off" if settings.crop is None else " / ".join(
                    f"{lo:g} to {hi:g}" for lo, hi in zip(settings.crop[::2], settings.crop[1::2]))
                self.status.setText(f"Camera {fps[0]:.1f} FPS | Cloud {fps[1]:.1f} FPS | View {fps[2]:.1f} FPS\n"
                                    f"{len(self.result.raw.points):,} raw | {len(self.result.filtered):,} filtered points\n"
                                    f"Processing {self.result.processing_ms:.2f} ms | "
                                    f"Capture to cloud {self.result.capture_to_cloud_ms:.2f} ms\n"
                                    f"{mode} | Depth {lower} to {upper} m | Voxel {settings.voxel:g} m\n"
                                    f"Crop XYZ (m) {crop}\n"
                                    f"Statistical {settings.statistical or 'off'} | Radius {settings.radius or 'off'}")
        except RuntimeError as exc:
            self._error = exc
            self.close()

    def closeEvent(self, event):
        if not self._closing:
            self._closing = True
            self.timer.stop()
            if self.dimension_dialog is not None:
                self.dimension_dialog.close()
            self.visualizer.destroy_window()
        super().closeEvent(event)

    def summary(self):
        elapsed = perf_counter() - self._report_start
        out = self.pipeline.summary()
        out.update({"seconds": elapsed, "cloud_fps": out["cloud_frames"] / elapsed,
                    "visualization_fps": self.rendered / elapsed,
                    "processing_cpu_percent": (process_time() - self._report_cpu) / elapsed * 100,
                    "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024})
        if self.result is not None:
            out.update({"raw_points": len(self.result.raw.points), "filtered_points": len(self.result.filtered)})
        return out


def run_viewer(pipeline, output_dir, point_size, seconds=None):
    app = QApplication([])
    panel = CloudControls(pipeline, output_dir, point_size)
    handlers = {sig: signal.signal(sig, lambda *_: panel.close()) for sig in (signal.SIGINT, signal.SIGTERM)}
    if seconds is not None:
        QTimer.singleShot(round(seconds * 1000), panel.close)
    try:
        panel.show()
        app.exec()
    finally:
        panel.close()
        for sig, previous in handlers.items():
            signal.signal(sig, previous)
    if panel._error is not None:
        raise panel._error
    if panel.result is None:
        raise RuntimeError("No point cloud was rendered")
    return panel.summary()
