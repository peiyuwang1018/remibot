"""Frozen Open3D plane and point-picking windows, polled by Qt."""

import numpy as np
import open3d as o3d
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QDialog, QLabel, QLineEdit, QPushButton, QVBoxLayout

from ..cloud_filters import as_open3d
from ..pointcloud import PointCloud
from .metrics import measure_distance
from .recording import save_dimension


def _open(visualizer, title, size=4):
    if not visualizer.create_window(title, width=900, height=660):
        raise RuntimeError("Open3D could not open a window on the current display")
    options = visualizer.get_render_option()
    options.background_color = np.array([0.06, 0.07, 0.09])
    options.point_size = size


def _aim(visualizer):
    view = visualizer.get_view_control()
    view.set_front([0, 0, -1])
    view.set_up([0, -1, 0])
    visualizer.update_renderer()


class PlaneWindow:
    def __init__(self, parent, cloud, inliers, title):
        self.viewer = o3d.visualization.Visualizer()
        _open(self.viewer, title)
        colors = np.where(inliers[:, None], [57, 214, 141], [251, 100, 91]).astype(np.uint8)
        self.viewer.add_geometry(as_open3d(PointCloud(cloud.xyz, colors)))
        _aim(self.viewer)
        self.timer = QTimer(parent)
        self.timer.timeout.connect(self.poll)
        self.timer.start(15)

    def poll(self):
        if self.viewer is not None and not self.viewer.poll_events():
            self.close()

    def close(self):
        if self.viewer is not None:
            self.timer.stop()
            self.timer.deleteLater()
            self.viewer.destroy_window()
            self.viewer = None


class DimensionDialog(QDialog):
    def __init__(self, parent, output, frame, config, emitter, cloud, filters):
        super().__init__(parent)
        if len(cloud) < 2:
            raise ValueError("The displayed cloud needs at least two valid points")
        self.recording = (output, frame, config, emitter, cloud)
        self.filters = filters
        self.cloud = cloud
        self.setWindowTitle("Point-to-point dimension")
        self.viewer = o3d.visualization.VisualizerWithVertexSelection()
        _open(self.viewer, "Frozen RGB optical cloud - Shift+left-click two points")
        self.viewer.add_geometry(as_open3d(cloud))
        self.viewer.register_selection_moved_callback(self.clear_picks)
        _aim(self.viewer)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("Shift+left-click two points in the Open3D window."))
        self.truth = QLineEdit()
        self.truth.setPlaceholderText("Measured reference length in mm (optional)")
        layout.addWidget(self.truth)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.feedback = QLabel()
        self.feedback.setWordWrap(True)
        layout.addWidget(self.status)
        button = QPushButton("Save dimension")
        button.clicked.connect(self.save)
        layout.addWidget(button)
        reset = QPushButton("Clear picks")
        reset.clicked.connect(self.clear_picks)
        layout.addWidget(reset)
        layout.addWidget(self.feedback)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(15)
        self.finished.connect(self._destroy)

    def clear_picks(self):
        if self.viewer is not None:
            self.viewer.clear_picked_points()

    def _destroy(self, _):
        self.timer.stop()
        if self.viewer is not None:
            self.viewer.destroy_window()
            self.viewer = None

    def _measurement(self):
        indices = [point.index for point in self.viewer.get_picked_points()]
        text = self.truth.text().strip()
        return measure_distance(self.cloud.xyz, indices, float(text) if text else None)

    def poll(self):
        if not self.viewer.poll_events():
            self.close()
            return
        try:
            measurement = self._measurement()
            text = f"Distance {measurement['distance_mm']:.3f} mm"
            if measurement["signed_error_mm"] is not None:
                text += (f" | Reference {measurement['ground_truth_mm']:g} mm | "
                         f"Signed error {measurement['signed_error_mm']:+.3f} mm")
            self.status.setText(text)
        except ValueError as exc:
            self.status.setText(str(exc))

    def save(self):
        try:
            path = save_dimension(*self.recording, self._measurement(), self.filters)
            self.feedback.setText(f"Saved {path}")
            self.viewer.clear_picked_points()
        except (ValueError, RuntimeError, OSError) as exc:
            self.feedback.setText(str(exc))
