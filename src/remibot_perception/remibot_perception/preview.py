"""Qt previews of the ROS camera streams without opening either camera."""

import signal
import time

import numpy as np
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QHBoxLayout, QLabel, QVBoxLayout, QWidget
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from perception.viewer import ImagePane, colorize_depth
from .nodes import SENSOR


class PreviewWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle("Remibot6 ROS camera previews")
        self.resize(1140, 390)
        layout = QHBoxLayout(self)
        self.streams = {}
        for topic, title, encoding in (
                ("/external_camera/color/image_raw", "External RGB", "rgb8"),
                ("/external_camera/aligned_depth/image", "External depth (0-3 m)", "32FC1"),
                ("/gripper_camera/color/image_raw", "Gripper RGB", "rgb8")):
            pane, label = ImagePane(), QLabel(title + " | waiting for frames")
            column = QVBoxLayout()
            column.addWidget(label)
            column.addWidget(pane, 1)
            layout.addLayout(column, 1)
            self.streams[topic] = pane, label, title, 0.0
            node.create_subscription(Image, topic, lambda msg, t=topic, e=encoding: self.present(t, e, msg), SENSOR)

    def present(self, topic, encoding, msg):
        pane, label, title, previous = self.streams[topic]
        if msg.encoding != encoding or not msg.width or not msg.height or len(msg.data) != msg.step * msg.height:
            return
        if encoding == "rgb8" and msg.step == msg.width * 3:
            frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        elif encoding == "32FC1" and msg.step == msg.width * 4:
            depth = np.frombuffer(msg.data, dtype=">f4" if msg.is_bigendian else "<f4").reshape(msg.height, msg.width)
            frame = colorize_depth(np.where(np.isfinite(depth) & (depth > 0), depth, 0), 1.0, 3.0)
        else:
            return
        pane.display(frame)
        if not previous:
            self.node.get_logger().info(f"Preview received {topic} ({msg.width}x{msg.height})")
        label.setText(f"{title} | {msg.width}x{msg.height}")
        self.streams[topic] = pane, label, title, time.monotonic()

    def update_status(self):
        for _, label, title, update in self.streams.values():
            if update and time.monotonic() - update > 1:
                label.setText(title + " | stream stale")


def main():
    rclpy.init()
    node = Node("remibot_camera_preview")
    app = QApplication([])
    window = PreviewWindow(node)

    def spin():
        if not rclpy.ok():
            app.quit()
            return
        for _ in range(3):
            rclpy.spin_once(node, timeout_sec=0)
        window.update_status()

    timer = QTimer()
    timer.timeout.connect(spin)
    timer.start(15)
    signals = {signum: signal.signal(signum, lambda *_: app.quit())
               for signum in (signal.SIGINT, signal.SIGTERM)}
    try:
        window.show()
        node.get_logger().info("Camera preview window is ready")
        return app.exec()
    finally:
        timer.stop()
        node.destroy_node()
        rclpy.try_shutdown()
        for signum, previous in signals.items():
            signal.signal(signum, previous)
