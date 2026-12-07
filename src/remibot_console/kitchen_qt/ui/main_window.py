"""Qt main window for the kitchen arm operator console."""

from __future__ import annotations

import math
from functools import partial
from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QPushButton,
    QRadioButton,
    QSizePolicy,
    QScrollArea,
    QSlider,
    QSplitter,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from ..backend.base import ArmBackend, StateBackend
from ..config import ARM, CONTROL_MODES, JOINT_LIMITS_RAD, JOINTS, ROS_JOINT_NAMES, SPEED_LEVELS, TOOLS, UI_HZ, find_urdf
from ..models import RobotState
from ..storage import JsonStore
from .history_panel import HistoryPanel
from .feedback_panel import FeedbackTorquePanel, verdict_style
from .state_graph_panel import StateGraphPanel
from .system_state_panels import (
    EmergencyStopPanel,
    QuickActionBar,
    StateControlPanel,
    SystemStateHeader,
)
from .theme import LIGHT_STYLE_SHEET
from .trajectory_library_panel import TrajectoryLibraryPanel
from .widgets.arm_view import ArmView
from .widgets.mujoco_viewport import MujocoViewport
from .widgets.plot import MultiLinePlot

# Scope signals: history key, label with the unit shown (angles in degrees).
SIGNALS = [("Current", "Current (A)"), ("Position", "Position (°)"), ("Velocity", "Velocity (°/s)")]


STATUS_COLORS = {"READY": "#66c9a4", "HOMING": "#e8b955", "ESTOP": "#d66c75", "TEACHING": "#7ab2f0"}
CONTACT_COLORS = {"No Contact": "#66c9a4", "Contact": "#e8b955", "Wedged": "#e0845d"}
HOMING_COLORS = {"pending": "#8c99ad", "in_progress": "#e8b955", "done": "#66c9a4", "failed": "#d66c75"}
LIGHT_HOMING_COLORS = {"pending": "#667085", "in_progress": "#9a6700", "done": "#047857", "failed": "#b42318"}
WORLD_COLORS = {"SimulationOnly": "#7ab2f0", "HardwareConnected": "#e8b955", "HardwareLive": "#66c9a4", "HybridMirror": "#b58cff"}
HARDWARE_COLORS = {"Disconnected": "#8c99ad", "Mock": "#7ab2f0", "ROS graph": "#e8b955", "Connected": "#66c9a4", "Fault": "#d66c75"}
AUTHORITY_COLORS = {"GUI": "#7ab2f0", "Joystick": "#e8b955", "Planner": "#b58cff", "TeachingDrag": "#66c9a4", "Safety": "#d66c75"}
LIGHT_WORLD_COLORS = {"SimulationOnly": "#155eef", "HardwareConnected": "#9a6700", "HardwareLive": "#047857", "HybridMirror": "#7c3aed"}
LIGHT_HARDWARE_COLORS = {"Disconnected": "#667085", "Mock": "#155eef", "ROS graph": "#9a6700", "Connected": "#047857", "Fault": "#b42318"}
LIGHT_AUTHORITY_COLORS = {"GUI": "#155eef", "Joystick": "#9a6700", "Planner": "#7c3aed", "TeachingDrag": "#047857", "Safety": "#b42318"}
LIGHT_STATUS_COLORS = {"READY": "#047857", "HOMING": "#9a6700", "ESTOP": "#b42318", "TEACHING": "#155eef"}
LIGHT_CONTACT_COLORS = {"No Contact": "#047857", "Contact": "#9a6700", "Wedged": "#b54708"}


class MainWindow(QMainWindow):
    def __init__(
        self,
        state: RobotState,
        backend: ArmBackend,
        store: JsonStore,
        data_dir: Path,
        mjcf_path: str | None = None,
        state_backend: StateBackend | None = None,
        editor: bool = True,
        operator_mode: bool = False,
    ) -> None:
        """operator_mode: the state manager is in charge (hardware). The console then
        opens on System State, shows only the status that is live, and leaves out the
        Workbench controls that command the arm directly (sliders, waypoints, homing,
        tool, PID) - they bypass the state manager and most of them are not wired to
        the hardware. --legacy-workbench brings them back."""
        super().__init__()
        self.editor_requested = editor
        self.operator_mode = operator_mode and state_backend is not None
        self.arm_views: list = []
        self.state = state
        self.backend = backend
        self.state_backend = state_backend
        self.store = store
        self.data_dir = data_dir
        self.mjcf_path = mjcf_path
        self.dark_theme = False
        self.setWindowTitle("Kitchen Arm Operator Console - Qt")
        self._apply_window_geometry()
        self.setStyleSheet(LIGHT_STYLE_SHEET)

        self.backend.state_changed.connect(self.refresh)
        self.backend.visualization_frame.connect(self._set_visualization_frame)
        self.refresh_timer = QTimer(self)
        self.refresh_timer.timeout.connect(self.refresh)
        self.refresh_timer.start(int(1000 / UI_HZ))

        self._build()
        self._apply_plot_theme()
        self.backend.start()
        if self.state_backend is not None and self.state_backend is not self.backend:
            start_state_backend = getattr(self.state_backend, "start", None)
            if callable(start_state_backend):
                start_state_backend()

    def _build_trajectory_editor(self):
        """The editor tab, or None. A failure here must not take the console down:
        recording, the library and replay work without it."""
        try:
            from .trajectory_editor_panel import TrajectoryEditorPanel
            preview = getattr(self.state_backend, "preview_trajectory", None)
            editor = TrajectoryEditorPanel(directory=self.trajectory_library.directory, preview=preview)
        except Exception as exc:  # noqa: BLE001 - keep the console usable
            self.state.log(f"Trajectory editor not available: {type(exc).__name__}: {exc}")
            return None
        self.tabs.addTab(editor, "Trajectory Editor")
        self.trajectory_library.edit_requested.connect(self._edit_trajectory)
        editor.saved.connect(self._trajectory_version_saved)
        return editor

    def _edit_trajectory(self, name: str) -> None:
        if self.trajectory_editor is not None and self.trajectory_editor.open_recording(name):
            self.tabs.setCurrentWidget(self.trajectory_editor)

    def _trajectory_version_saved(self, name: str) -> None:
        self.trajectory_library.refresh()
        self.trajectory_library.select(name)

    def _apply_window_geometry(self) -> None:
        screen = QApplication.primaryScreen()
        if screen is None:
            self.setMinimumSize(1280, 720)
            self.resize(1440, 840)
            return
        available = screen.availableGeometry()
        desired_w = min(1680, max(1180, int(available.width() * 0.92)))
        desired_h = min(940, max(680, int(available.height() * 0.92)))
        min_w = min(desired_w, max(1100, int(available.width() * 0.70)))
        min_h = min(desired_h, max(640, int(available.height() * 0.70)))
        self.setMinimumSize(min_w, min_h)
        self.resize(desired_w, desired_h)

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt API
        if hasattr(self, "history_panel"):
            self.history_panel.shutdown()
        if self.state_backend is not None and self.state_backend is not self.backend:
            stop_state_backend = getattr(self.state_backend, "stop", None)
            if callable(stop_state_backend):
                stop_state_backend()
        self.backend.stop()
        super().closeEvent(event)

    def _build(self) -> None:
        root = QWidget()
        layout = QVBoxLayout(root)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(8)
        # kept in the layout even when hidden: refresh() updates its pills
        self.top_bar = self._build_top_bar()
        layout.addWidget(self.top_bar)
        if self.state_backend is not None:
            self.system_state_header = SystemStateHeader(self.state_backend)
        if self.operator_mode:
            # one header: live status pills beside the title, no separate I/O bar
            self.system_state_header.add_status_widgets(
                [self.feedback_label, self.backend_label, self.motors_ready_label, self.joy_label])
            self.top_bar.hide()
        if self.state_backend is not None:
            layout.addWidget(self.system_state_header)

        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(True)
        workbench = self._workbench_tab()
        if self.state_backend is not None:
            self.system_state_page = self._system_state_tab()
            self.quick_actions = QuickActionBar(self.state_control_panel, self.state_backend)
            self.system_state_header.set_quick_actions(self.quick_actions)
        self.trajectory_library = TrajectoryLibraryPanel(self.state_backend)
        self.tuning_page = self._tuning_tab()
        self.history_panel = HistoryPanel(backend=self.backend)
        if self.operator_mode:
            self.tabs.addTab(self.system_state_page, "System State")
            self.tabs.addTab(self.trajectory_library, "Trajectories")
            self.trajectory_editor = self._build_trajectory_editor() if self.editor_requested else None
            self.tabs.addTab(workbench, "Joints and Scope")
            self.tuning_page.setParent(self)      # not shown, but refresh() still updates it
            self.tuning_page.hide()
        else:
            self.tabs.addTab(workbench, "Workbench")
            if self.state_backend is not None:
                self.tabs.addTab(self.system_state_page, "System State")
            self.tabs.addTab(self.trajectory_library, "Trajectories")
            self.trajectory_editor = self._build_trajectory_editor() if self.editor_requested else None
            self.tabs.addTab(self.tuning_page, "Motors and Tuning")
        self.trajectory_library.set_editor_available(self.trajectory_editor is not None)
        # operator mode: say what it is, next to the teach recordings in Trajectories
        self.tabs.addTab(self.history_panel, "Data Recorder" if self.operator_mode else "History")
        self.tabs.addTab(self._logs_tab(), "Logs")
        if self.state_backend is not None and (self.operator_mode or self.backend.name == "mock"):
            self.tabs.setCurrentWidget(self.system_state_page)
        layout.addWidget(self.tabs, 1)
        if self.state_backend is not None:
            self.estop_panel = EmergencyStopPanel(self.state_backend)
            layout.addWidget(self.estop_panel)
            self.quick_actions.add_source("reset_button", self.estop_panel.reset_button)
        self.setCentralWidget(root)

    def _system_state_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        splitter = QSplitter(Qt.Horizontal)

        left = QWidget()
        left.setMinimumWidth(520)
        left_layout = QVBoxLayout(left)
        self.state_control_panel = StateControlPanel(self.state_backend, left,
                                                     show_tools=not self.operator_mode)
        self.feedback_panel = FeedbackTorquePanel(live_ros=self.backend.name == "ros2")
        left_layout.addWidget(self.state_control_panel, 0)
        left_layout.addWidget(self.feedback_panel, 0)
        left_layout.addStretch(1)
        # Scroll instead of overlapping when the window is shorter than the panels.
        left_scroll = QScrollArea()
        left_scroll.setWidget(left)
        left_scroll.setWidgetResizable(True)
        left_scroll.setFrameShape(QFrame.NoFrame)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll.setMinimumWidth(540)
        splitter.addWidget(left_scroll)

        self.state_graph_panel = StateGraphPanel(self.state_backend)
        if self.operator_mode:
            right = QSplitter(Qt.Vertical)
            arm_frame, arm_layout = self._panel("Arm (live)")
            self.state_arm_view = self._arm_view()
            arm_layout.addWidget(self.state_arm_view, 1)
            right.addWidget(arm_frame)
            right.addWidget(self.state_graph_panel)
            right.setStretchFactor(0, 3)
            right.setStretchFactor(1, 2)
            right.setSizes([520, 340])
            splitter.addWidget(right)
        else:
            splitter.addWidget(self.state_graph_panel)
        splitter.setStretchFactor(0, 2)
        splitter.setStretchFactor(1, 3)
        splitter.setSizes([600, 1000])
        layout.addWidget(splitter)
        return page

    def _panel(self, title: str | None = None) -> tuple[QFrame, QVBoxLayout]:
        frame = QFrame()
        frame.setObjectName("Panel")
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)
        if title:
            label = QLabel(title)
            label.setObjectName("SectionTitle")
            layout.addWidget(label)
        return frame, layout

    def _scroll_column(self, frame: QFrame, min_width: int) -> QScrollArea:
        scroll = QScrollArea()
        scroll.setWidget(frame)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setMinimumWidth(min_width)
        scroll.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        return scroll

    def _build_top_bar(self) -> QFrame:
        bar = QFrame()
        bar.setObjectName("TopBar")
        outer_layout = QVBoxLayout(bar)
        outer_layout.setContentsMargins(14, 8, 14, 8)
        outer_layout.setSpacing(6)
        title = QLabel("Runtime / I/O")
        title.setObjectName("SectionTitle")
        outer_layout.addWidget(title)

        layout = QHBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(12)
        outer_layout.addLayout(layout)

        self.status_label = self._pill("READY")
        self.world_label = self._pill("World Sim")
        self.hardware_label = self._pill("HW Off")
        self.homing_state_label = self._pill("Home --")
        self.motors_ready_label = self._pill("Motors Not Ready")
        self.feedback_label = self._pill("Feedback --")
        self.joy_label = self._pill("Joy --")
        self.authority_label = self._pill("Authority GUI")
        self.backend_label = self._pill("mock off")
        self.contact_label = self._pill("No Contact")
        self.mode_combo = QComboBox()
        for mode in CONTROL_MODES:
            self.mode_combo.addItem(f"Motor: {mode}", mode)
        self.mode_combo.setToolTip("Low-level motor control algorithm")
        self.mode_combo.setMaximumWidth(190)
        self.mode_combo.currentIndexChanged.connect(self._request_motor_mode)

        for widget in [
            self.world_label,
            self.hardware_label,
            self.homing_state_label,
            self.motors_ready_label,
            self.feedback_label,
            self.backend_label,
            self.joy_label,
            self.mode_combo,
            self.authority_label,
            self.contact_label,
        ]:
            widget.setMinimumWidth(0)
            widget.setMaximumWidth(170)
            widget.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
            layout.addWidget(widget)
        self.hardware_label.setMaximumWidth(210)
        layout.addStretch(1)
        return bar

    def _pill(self, text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("Pill")
        return label

    def _subhead(self, text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("SectionTitle")
        return label

    def _state_color(self, dark: dict[str, str], light: dict[str, str], key: str, default: str = "#1f2328") -> str:
        return (dark if self.dark_theme else light).get(key, default)

    def _short_world(self, value: str) -> str:
        return {
            "SimulationOnly": "Sim",
            "HardwareConnected": "HW Conn",
            "HardwareLive": "HW Live",
            "HybridMirror": "Hybrid",
        }.get(value, value)

    def _short_hardware(self, value: str) -> str:
        return {
            "Disconnected": "Off",
            "Mock": "Mock",
            "ROS graph": "ROS",
            "Connected": "On",
            "Fault": "Fault",
        }.get(value, value)

    def _short_contact(self, value: str) -> str:
        return {"No Contact": "Free"}.get(value, value)

    def _section(self, builder, layout: QVBoxLayout, visible: bool = True) -> QWidget:
        """Build a group of controls into its own widget, so it can be left out."""
        box = QWidget()
        inner = QVBoxLayout(box)
        inner.setContentsMargins(0, 0, 0, 0)
        inner.setSpacing(10)
        builder(inner)
        box.setVisible(visible)
        layout.addWidget(box)
        return box

    def _workbench_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        direct = not self.operator_mode       # controls that command the arm directly

        left, left_layout = self._panel()
        left.setMinimumWidth(0)
        self._section(self._build_joint_command_panel, left_layout, direct)
        self._build_joint_telemetry_panel(left_layout)
        self._section(self._build_manual_operation_panel, left_layout, direct)
        left_layout.addStretch(1)
        left_scroll = self._scroll_column(left, 400)

        center, center_layout = self._panel("Scope And Visualization")
        center.setMinimumWidth(340)
        center.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._build_scope_visualization_panel(center_layout)
        center_scroll = self._scroll_column(center, 340)

        right, right_layout = self._panel("Workflow")
        right.setMinimumWidth(0)
        self._build_waypoint_panel(right_layout)
        right_layout.addSpacing(8)
        self._build_homing_summary_panel(right_layout)
        right_layout.addSpacing(8)
        self._build_tool_summary_panel(right_layout)
        right_scroll = self._scroll_column(right, 400)
        right_scroll.setVisible(direct)

        layout.addWidget(left_scroll)
        layout.addWidget(center_scroll)
        layout.addWidget(right_scroll)
        layout.setStretch(0, 2)
        layout.setStretch(1, 3 if direct else 5)
        layout.setStretch(2, 2)
        return page

    def _build_joint_telemetry_panel(self, layout: QVBoxLayout) -> None:
        layout.addWidget(self._subhead("Joint State"))
        self.joint_table = QTableWidget(len(JOINTS), 6)
        self.joint_table.setHorizontalHeaderLabels(["Joint", "I (A)", "q (°)", "dq (°/s)", "T (°C)", "Fault"])
        self.joint_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.joint_table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.joint_table.verticalHeader().setVisible(False)
        self.joint_table.setAlternatingRowColors(True)
        self.joint_table.setMinimumHeight(190)
        self.joint_table.setMaximumHeight(240)
        layout.addWidget(self.joint_table, 0)
        self.pose_label = QLabel("xyz: --\nrpy: --")
        self.pose_label.setObjectName("Pill")
        layout.addWidget(self.pose_label)
        self.signal_combo = QComboBox()
        for key, label in SIGNALS:
            self.signal_combo.addItem(label, key)
        layout.addWidget(self.signal_combo)

    def _build_scope_visualization_panel(self, layout: QVBoxLayout) -> None:
        self.signal_plot = MultiLinePlot()
        self.signal_plot.setMinimumHeight(180)
        self.signal_plot.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout.addWidget(self.signal_plot, 1)
        if self.operator_mode:
            # the live arm from the measured angles; the MuJoCo modes below simulate
            # their own arm and need an MJCF, so they stay in the legacy layout only
            self.scope_arm_view = self._arm_view()
            layout.addWidget(self.scope_arm_view, 2)
        mode_box = QWidget()
        mode_row = QHBoxLayout(mode_box)
        mode_row.setContentsMargins(0, 0, 0, 0)
        mode_row.addWidget(QLabel("View"))
        self.visualization_mode = QComboBox()
        self.visualization_mode.addItems(
            [
                "3D Follow",
                "3D Sim",
                "3D Gravity Comp",
                "3D Gravity Comp (SIL)",
                "2D Fallback",
            ]
        )
        self.visualization_mode.currentTextChanged.connect(self._set_visualization_mode)
        mode_row.addWidget(self.visualization_mode)
        mode_row.addStretch(1)
        layout.addWidget(mode_box)
        self.sim_controller_status = QLabel("")
        self.sim_controller_status.setObjectName("Pill")
        layout.addWidget(self.sim_controller_status)
        self.visualization_frame = MujocoViewport(self.mjcf_path)
        layout.addWidget(self.visualization_frame, 0)
        if self.operator_mode:
            for widget in (mode_box, self.sim_controller_status, self.visualization_frame):
                widget.hide()
            self.visualization_mode.setCurrentText("2D Fallback")   # stops the MuJoCo timer
        self._set_visualization_mode(self.visualization_mode.currentText())

    def _arm_view(self) -> ArmView:
        view = ArmView(find_urdf(None, self.data_dir), [ROS_JOINT_NAMES[j] for j in JOINTS],
                       tip_link=getattr(ARM, "tip_link", None))
        self.arm_views.append(view)
        state_backend = getattr(self, "state_backend", None)
        if state_backend is not None:
            state_backend.subscribe_state(view.set_operation)
        return view

    def _build_manual_operation_panel(self, layout: QVBoxLayout) -> None:
        layout.addWidget(self._subhead("Control Source"))
        self.data_source_label = self._pill("Data: sim")
        layout.addWidget(self.data_source_label)
        authority_row = QHBoxLayout()
        gui_authority = QPushButton("Use GUI")
        gui_authority.clicked.connect(lambda: self.backend.request_control_authority("GUI"))
        joy_authority = QPushButton("Use Joystick")
        joy_authority.clicked.connect(lambda: self.backend.request_control_authority("Joystick"))
        authority_row.addWidget(gui_authority)
        authority_row.addWidget(joy_authority)
        layout.addLayout(authority_row)
        mode_row = QHBoxLayout()
        self.cartesian_radio = QRadioButton("Cartesian")
        self.joint_radio = QRadioButton("Joint")
        self.cartesian_radio.setChecked(True)
        mode_row.addWidget(self.cartesian_radio)
        mode_row.addWidget(self.joint_radio)
        layout.addLayout(mode_row)
        speed_row = QHBoxLayout()
        for speed in SPEED_LEVELS:
            button = QRadioButton(speed)
            button.setChecked(speed == "Slow")
            speed_row.addWidget(button)
        layout.addLayout(speed_row)
        quick_row = QHBoxLayout()
        for text, slot in [
            ("Enter Teaching", self._enter_teaching),
            ("Exit Teaching", self._exit_teaching),
            ("Start Homing", self.backend.start_homing),
        ]:
            btn = QPushButton(text)
            btn.clicked.connect(slot)
            quick_row.addWidget(btn)
        layout.addLayout(quick_row)

    def _build_joint_command_panel(self, layout: QVBoxLayout) -> None:
        layout.addWidget(self._subhead("Joint Command"))
        self.manual_sliders: dict[str, QSlider] = {}
        self.manual_slider_angles: dict[str, QLabel] = {}
        for joint in JOINTS:
            row = QHBoxLayout()
            label = QLabel(joint)
            label.setFixedWidth(32)
            row.addWidget(label)
            slider = QSlider(Qt.Horizontal)
            lower, upper = JOINT_LIMITS_RAD[joint]
            slider.setRange(int(lower * 1000), int(upper * 1000))
            slider.setToolTip(f"{joint}: {math.degrees(lower):+.1f}° to {math.degrees(upper):+.1f}°")
            slider.sliderReleased.connect(self._preview_slider_pose)
            slider.valueChanged.connect(partial(self._show_slider_angle, joint))
            self.manual_sliders[joint] = slider
            row.addWidget(slider, 1)
            angle = QLabel(f"{math.degrees(slider.value() / 1000.0):+.1f}°")
            angle.setFixedWidth(56)
            angle.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.manual_slider_angles[joint] = angle
            row.addWidget(angle)
            layout.addLayout(row)
        preview = QPushButton("Preview Sliders in Sim")
        preview.clicked.connect(self._preview_slider_pose)
        layout.addWidget(preview)
        send_row = QHBoxLayout()
        self.manual_joint = QComboBox()
        self.manual_joint.addItems(JOINTS)
        self.manual_joint.currentTextChanged.connect(self._update_manual_target_range)
        self.manual_target = QDoubleSpinBox()
        self.manual_target.setDecimals(1)
        self.manual_target.setSingleStep(1.0)
        self.manual_target.setSuffix("°")
        self.manual_target.setButtonSymbols(QDoubleSpinBox.NoButtons)
        self._update_manual_target_range(self.manual_joint.currentText())
        send = QPushButton("Send Target")
        send.clicked.connect(self._send_manual_target)
        send_row.addWidget(self.manual_joint)
        send_row.addWidget(self.manual_target)
        send_row.addWidget(send)
        layout.addLayout(send_row)

    def _build_waypoint_panel(self, layout: QVBoxLayout) -> None:
        layout.addWidget(self._subhead("Waypoints"))
        self.wp_name = QLineEdit()
        self.wp_name.setPlaceholderText("Waypoint name")
        self.wp_desc = QLineEdit()
        self.wp_desc.setPlaceholderText("Description")
        save = QPushButton("Save Current Pose")
        save.clicked.connect(self._save_waypoint)
        layout.addWidget(self.wp_name)
        layout.addWidget(self.wp_desc)
        layout.addWidget(save)
        self.waypoint_list = QListWidget()
        self.waypoint_list.setMinimumHeight(150)
        self.waypoint_list.setMaximumHeight(260)
        layout.addWidget(self.waypoint_list, 0)
        buttons = QHBoxLayout()
        preview = QPushButton("Preview (Sim)")
        preview.clicked.connect(self._preview_selected_waypoint)
        execute = QPushButton("Plan/Execute")
        execute.clicked.connect(self._execute_selected_waypoint)
        delete = QPushButton("Delete")
        delete.clicked.connect(self._delete_selected_waypoint)
        buttons.addWidget(preview)
        buttons.addWidget(execute)
        buttons.addWidget(delete)
        layout.addLayout(buttons)
        layout.addWidget(self._subhead("Teaching Drag"))
        self.teaching_mode_label = self._pill("Teaching: inactive")
        self.recording_label = self._pill("Recording: inactive - 0 points")
        layout.addWidget(self.teaching_mode_label)
        toggle = QPushButton("Start/Stop Recording")
        toggle.clicked.connect(self._toggle_recording)
        enter_teaching = QPushButton("Enter Teaching Drag")
        enter_teaching.clicked.connect(self._enter_teaching)
        exit_teaching = QPushButton("Exit Teaching")
        exit_teaching.clicked.connect(self._exit_teaching)
        save_rec = QPushButton("Save Recording")
        save_rec.clicked.connect(self._save_recording)
        clear_rec = QPushButton("Clear Recording")
        clear_rec.clicked.connect(self._clear_recording)
        layout.addWidget(self.recording_label)
        teach_buttons = QHBoxLayout()
        teach_buttons.addWidget(enter_teaching)
        teach_buttons.addWidget(exit_teaching)
        layout.addLayout(teach_buttons)
        rec_buttons = QHBoxLayout()
        rec_buttons.addWidget(toggle)
        rec_buttons.addWidget(save_rec)
        rec_buttons.addWidget(clear_rec)
        layout.addLayout(rec_buttons)

    def _build_homing_summary_panel(self, layout: QVBoxLayout) -> None:
        layout.addWidget(self._subhead("Homing"))
        self.workbench_homing_summary = self._pill("not homed")
        layout.addWidget(self.workbench_homing_summary)
        self.workbench_homing_labels: dict[str, QLabel] = {}
        homing_grid = QGridLayout()
        for row, step in enumerate(self.state.homing_steps):
            homing_grid.addWidget(QLabel(step), row, 0)
            label = self._pill("pending")
            self.workbench_homing_labels[step] = label
            homing_grid.addWidget(label, row, 1)
        layout.addLayout(homing_grid)
        start = QPushButton("Start Homing")
        start.clicked.connect(self.backend.start_homing)
        layout.addWidget(start)

    def _build_tool_summary_panel(self, layout: QVBoxLayout) -> None:
        layout.addWidget(self._subhead("Tool"))
        self.workbench_tool_combo = QComboBox()
        self.workbench_tool_combo.addItems(TOOLS)
        self.workbench_tool_combo.currentTextChanged.connect(self._set_tool)
        self.workbench_tool_summary = self._pill("Tool: --")
        identify = QPushButton("Identify Selected Tool")
        identify.clicked.connect(self._identify_current_tool)
        layout.addWidget(self.workbench_tool_combo)
        layout.addWidget(self.workbench_tool_summary)
        layout.addWidget(identify)

    def _monitor_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        left, left_layout = self._panel("Joint Telemetry")
        left.setMinimumWidth(500)
        self.joint_table = QTableWidget(len(JOINTS), 6)
        self.joint_table.setHorizontalHeaderLabels(["Joint", "I (A)", "q (rad)", "dq (rad/s)", "Temp", "Fault"])
        self.joint_table.horizontalHeader().setSectionResizeMode(QHeaderView.Interactive)
        for col, width in enumerate([56, 78, 86, 92, 70, 62]):
            self.joint_table.setColumnWidth(col, width)
        self.joint_table.verticalHeader().setVisible(False)
        self.joint_table.setAlternatingRowColors(True)
        left_layout.addWidget(self.joint_table)
        self.pose_label = QLabel("xyz: --\nrpy: --")
        self.pose_label.setObjectName("Pill")
        left_layout.addWidget(self.pose_label)
        self.signal_combo = QComboBox()
        self.signal_combo.addItems(["Current", "Position", "Velocity"])
        left_layout.addWidget(self.signal_combo)

        right, right_layout = self._panel("Rolling Signal Plot")
        self.signal_plot = MultiLinePlot()
        right_layout.addWidget(self.signal_plot, 1)
        layout.addWidget(left, 0)
        layout.addWidget(right, 1)
        return page

    def _teleop_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        left, left_layout = self._panel("Manual Operation")
        left_layout.addWidget(QLabel("Control space"))
        self.cartesian_radio = QRadioButton("Cartesian")
        self.joint_radio = QRadioButton("Joint")
        self.cartesian_radio.setChecked(True)
        left_layout.addWidget(self.cartesian_radio)
        left_layout.addWidget(self.joint_radio)
        left_layout.addWidget(QLabel("Speed"))
        for speed in SPEED_LEVELS:
            button = QRadioButton(speed)
            button.setChecked(speed == "Slow")
            left_layout.addWidget(button)
        left_layout.addSpacing(10)
        left_layout.addWidget(QLabel("Control source"))
        self.joystick_label = self._pill("Joystick: unknown")
        self.control_source_label = self._pill("Active: GUI")
        left_layout.addWidget(self.joystick_label)
        left_layout.addWidget(self.control_source_label)
        left_layout.addStretch(1)
        for text, slot in [
            ("Enter Teaching", self._enter_teaching),
            ("Exit Teaching", self._exit_teaching),
            ("Start Homing", self.backend.start_homing),
        ]:
            btn = QPushButton(text)
            btn.clicked.connect(slot)
            left_layout.addWidget(btn)

        right, right_layout = self._panel("Joint Command")
        self.manual_sliders: dict[str, QSlider] = {}
        for joint in JOINTS:
            row = QHBoxLayout()
            row.addWidget(QLabel(joint))
            slider = QSlider(Qt.Horizontal)
            slider.setRange(-3140, 3140)
            slider.sliderReleased.connect(self._preview_slider_pose)
            self.manual_sliders[joint] = slider
            row.addWidget(slider, 1)
            right_layout.addLayout(row)
        preview = QPushButton("Preview Sliders in Sim")
        preview.clicked.connect(self._preview_slider_pose)
        right_layout.addWidget(preview)
        send_row = QHBoxLayout()
        self.manual_joint = QComboBox()
        self.manual_joint.addItems(JOINTS)
        self.manual_target = QDoubleSpinBox()
        self.manual_target.setRange(-3.14, 3.14)
        self.manual_target.setDecimals(3)
        self.manual_target.setSingleStep(0.01)
        send = QPushButton("Send Target")
        send.clicked.connect(self._send_manual_target)
        send_row.addWidget(self.manual_joint)
        send_row.addWidget(self.manual_target)
        send_row.addWidget(send)
        right_layout.addLayout(send_row)
        layout.addWidget(left, 0)
        layout.addWidget(right, 1)
        return page

    def _waypoint_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        left, left_layout = self._panel("Save Current Pose")
        self.wp_name = QLineEdit()
        self.wp_name.setPlaceholderText("Waypoint name")
        self.wp_desc = QLineEdit()
        self.wp_desc.setPlaceholderText("Description")
        save = QPushButton("Save Waypoint")
        save.clicked.connect(self._save_waypoint)
        left_layout.addWidget(self.wp_name)
        left_layout.addWidget(self.wp_desc)
        left_layout.addWidget(save)
        left_layout.addSpacing(12)
        self.recording_label = self._pill("Inactive - 0 points")
        toggle = QPushButton("Start/Stop Recording")
        toggle.clicked.connect(self._toggle_recording)
        save_rec = QPushButton("Save Recording")
        save_rec.clicked.connect(self._save_recording)
        clear_rec = QPushButton("Clear Recording")
        clear_rec.clicked.connect(self._clear_recording)
        left_layout.addWidget(QLabel("Teaching Recording"))
        left_layout.addWidget(self.recording_label)
        left_layout.addWidget(toggle)
        left_layout.addWidget(save_rec)
        left_layout.addWidget(clear_rec)
        left_layout.addStretch(1)

        right, right_layout = self._panel("Pose Library")
        self.waypoint_list = QListWidget()
        right_layout.addWidget(self.waypoint_list, 1)
        buttons = QHBoxLayout()
        preview = QPushButton("Preview")
        preview.setFixedWidth(130)
        preview.clicked.connect(self._preview_selected_waypoint)
        execute = QPushButton("Plan/Execute")
        execute.setFixedWidth(130)
        execute.clicked.connect(self._execute_selected_waypoint)
        delete = QPushButton("Delete")
        delete.setFixedWidth(130)
        delete.clicked.connect(self._delete_selected_waypoint)
        buttons.addWidget(preview)
        buttons.addWidget(execute)
        buttons.addWidget(delete)
        buttons.addStretch(1)
        right_layout.addLayout(buttons)
        layout.addWidget(left, 0)
        layout.addWidget(right, 1)
        return page

    def _homing_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        panel, panel_layout = self._panel("Homing State Machine")
        start = QPushButton("Start Homing Sequence")
        start.clicked.connect(self.backend.start_homing)
        panel_layout.addWidget(start)
        self.homing_grid = QGridLayout()
        self.homing_labels: dict[str, QLabel] = {}
        for row, step in enumerate(self.state.homing_steps):
            self.homing_grid.addWidget(QLabel(step), row, 0)
            label = self._pill("pending")
            self.homing_labels[step] = label
            self.homing_grid.addWidget(label, row, 1)
        panel_layout.addLayout(self.homing_grid)
        panel_layout.addStretch(1)
        layout.addWidget(panel)
        return page

    def _tuning_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        left, left_layout = self._panel("PID Template Values (not device readback)")
        self.pid_joint = QComboBox()
        self.pid_joint.addItems(JOINTS)
        self.pid_kp = self._spin(18.0, 0.0, 500.0)
        self.pid_ki = self._spin(0.0, 0.0, 100.0)
        self.pid_kd = self._spin(0.8, 0.0, 100.0)
        for label, widget in [("Joint", self.pid_joint), ("Kp", self.pid_kp), ("Ki", self.pid_ki), ("Kd", self.pid_kd)]:
            left_layout.addWidget(QLabel(label))
            left_layout.addWidget(widget)
        self.write_pid_button = QPushButton("Write PID")
        self.write_pid_button.clicked.connect(self._write_pid)
        left_layout.addWidget(self.write_pid_button)
        self.step_amp = self._spin(0.15, 0.0, 1.0)
        left_layout.addWidget(QLabel("Step amplitude"))
        left_layout.addWidget(self.step_amp)
        self.run_step_button = QPushButton("Run Step Test")
        self.run_step_button.clicked.connect(self._run_step)
        left_layout.addWidget(self.run_step_button)
        if self.backend.name == "ros2":
            self.write_pid_button.setEnabled(False)
            self.run_step_button.setEnabled(False)
            unavailable = QLabel("Not connected (Iteration 4)")
            unavailable.setObjectName("Muted")
            left_layout.addWidget(unavailable)
        self.step_result = self._pill("No step result")
        left_layout.addWidget(self.step_result)
        self.pid_history_list = QListWidget()
        left_layout.addWidget(self.pid_history_list, 1)

        right, right_layout = self._panel("Step Response")
        self.step_plot = MultiLinePlot()
        right_layout.addWidget(self.step_plot, 1)
        layout.addWidget(left, 0)
        layout.addWidget(right, 1)
        return page

    def _tools_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)
        left, left_layout = self._panel("Tool Identification")
        self.tool_id_combo = QComboBox()
        self.tool_id_combo.addItems(TOOLS)
        identify = QPushButton("Identify Tool")
        identify.clicked.connect(self._identify_tool)
        self.tool_info = self._pill("Mass: --\nCOM: --\nResidual: --")
        left_layout.addWidget(self.tool_id_combo)
        left_layout.addWidget(identify)
        left_layout.addWidget(self.tool_info)
        left_layout.addStretch(1)

        right, right_layout = self._panel("Tool Library")
        self.tool_list = QListWidget()
        right_layout.addWidget(self.tool_list, 1)
        layout.addWidget(left, 0)
        layout.addWidget(right, 1)
        return page

    def _visualization_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        panel, panel_layout = self._panel("Visualization Host")
        text = QLabel(
            "MuJoCo is the preferred embedded 3D viewport for the console.\n\n"
            "RViz should remain an external MoveIt planning/debug tool. Window capture is available only as an opt-in bridge."
        )
        text.setAlignment(Qt.AlignCenter)
        text.setWordWrap(True)
        text.setObjectName("Pill")
        panel_layout.addWidget(text, 1)
        layout.addWidget(panel)
        return page

    def _logs_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        clear = QPushButton("Clear Log")
        clear.clicked.connect(self._clear_logs)
        layout.addWidget(self.log_box, 1)
        layout.addWidget(clear, 0, Qt.AlignLeft)
        return page

    def _spin(self, value: float, minimum: float, maximum: float) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(minimum, maximum)
        spin.setDecimals(3)
        spin.setSingleStep(0.1)
        spin.setValue(value)
        return spin

    def refresh(self) -> None:
        snap = self.state.snapshot()
        if hasattr(self, "feedback_panel"):
            self.feedback_panel.update_robot_state(snap)
            verdict = self.feedback_panel.verdict
            self.feedback_label.setText(verdict.text)
            self.feedback_label.setToolTip(verdict.detail or verdict.text)
            self.feedback_label.setStyleSheet(verdict_style(verdict))
        self.status_label.setText(snap["status"])
        self.status_label.setStyleSheet(f"color: {self._state_color(STATUS_COLORS, LIGHT_STATUS_COLORS, snap['status'])};")
        self.world_label.setText(f"World {self._short_world(snap['world'])}")
        self.world_label.setStyleSheet(f"color: {self._state_color(WORLD_COLORS, LIGHT_WORLD_COLORS, snap['world'])};")
        is_mock = snap["backend"] == "mock"
        hardware_text = (
            "Mock"
            if is_mock
            else self._short_hardware(snap["hardware"])
        )
        self.hardware_label.setText(f"HW {hardware_text}")
        self.hardware_label.setStyleSheet(f"color: {self._state_color(HARDWARE_COLORS, LIGHT_HARDWARE_COLORS, snap['hardware'])};")
        homing_text = "homed" if snap["homed"] else ("homing" if snap["homing_active"] else "not homed")
        self.homing_state_label.setText(f"Home {homing_text}")
        homing_color = ("#66c9a4" if self.dark_theme else "#047857") if snap["homed"] else (("#e8b955" if self.dark_theme else "#9a6700") if snap["homing_active"] else ("#8c99ad" if self.dark_theme else "#667085"))
        self.homing_state_label.setStyleSheet(f"color: {homing_color};")
        motors_ready_color = ("#66c9a4" if self.dark_theme else "#047857") if snap["motors_ready"] else ("#8c99ad" if self.dark_theme else "#667085")
        self.motors_ready_label.setText("Motors Ready" if snap["motors_ready"] else "Motors Not Ready")
        self.motors_ready_label.setStyleSheet(f"color: {motors_ready_color};")
        if hasattr(self, "workbench_homing_summary"):
            self.workbench_homing_summary.setText(homing_text)
            self.workbench_homing_summary.setStyleSheet(f"color: {homing_color};")
        self.authority_label.setText(f"Authority {snap['control_source']}")
        self.authority_label.setStyleSheet(f"color: {self._state_color(AUTHORITY_COLORS, LIGHT_AUTHORITY_COLORS, snap['control_source'])};")
        self.backend_label.setText(f"{snap['backend']} {'ok' if snap['connected'] else 'off'}")
        contact_text = self._short_contact(snap["contact"])
        if is_mock:
            contact_text = f"{contact_text} (mock)"
        self.contact_label.setText(contact_text)
        self.contact_label.setStyleSheet(f"color: {self._state_color(CONTACT_COLORS, LIGHT_CONTACT_COLORS, snap['contact'])};")
        if is_mock:
            joy_text, joy_live = "Joy N/A", False
        elif not snap["joystick_connected"]:
            joy_text, joy_live = "Joy disconnected", False
        else:
            joy_text = "Joy active" if snap["joystick_active"] else "Joy idle"
            joy_live = True
        self.joy_label.setText(joy_text)
        self.joy_label.setToolTip(
            "Joystick link (/joy heartbeat) and input activity"
            + (" — not available with the mock backend" if is_mock else "")
        )
        self.joy_label.setStyleSheet(
            f"color: {('#66c9a4' if self.dark_theme else '#047857') if joy_live else ('#8c99ad' if self.dark_theme else '#667085')};"
        )
        self.data_source_label.setText(f"Data: {snap['data_source']}")
        self.data_source_label.setStyleSheet(f"color: {('#66c9a4' if self.dark_theme else '#047857') if snap['data_source'] == 'real_teaching' else ('#7ab2f0' if self.dark_theme else '#155eef')};")
        self._set_combo_data_silent(self.mode_combo, snap["mode"])
        if hasattr(self, "workbench_tool_combo"):
            self._set_combo_silent(self.workbench_tool_combo, snap["tool"])

        for row, joint in enumerate(JOINTS):
            js = snap["joints"][joint]
            values = [joint, f"{js.current:+.2f}", f"{math.degrees(js.position):+.1f}",
                      f"{math.degrees(js.velocity):+.1f}", f"{js.temperature:.1f}", js.fault]
            for col, value in enumerate(values):
                item = self.joint_table.item(row, col)
                if item is None:
                    item = QTableWidgetItem()
                    self.joint_table.setItem(row, col, item)
                item.setText(value)
                item.setTextAlignment(Qt.AlignCenter)
                if col == 5:
                    item.setForeground(QColor(("#047857" if not self.dark_theme else "#66c9a4") if value == "OK" else ("#9a6700" if not self.dark_theme else "#e8b955")))
            slider = self.manual_sliders[joint]
            if not slider.isSliderDown():
                slider.setValue(max(slider.minimum(), min(slider.maximum(), int(js.position * 1000))))

        if hasattr(self, "visualization_frame") and hasattr(self.visualization_frame, "set_joint_states"):
            self.visualization_frame.set_joint_states(snap["joints"])
        if self.arm_views:
            positions = {ROS_JOINT_NAMES[j]: snap["joints"][j].position for j in JOINTS}
            positions.update(snap.get("extra_joints", {}))     # the gripper fingers, if published
            status = self.feedback_label.text() if hasattr(self, "feedback_panel") else ""
            for view in self.arm_views:
                view.set_positions(positions)
                view.set_status(status)

        pose = snap["pose"]
        self.pose_label.setText(
            f"xyz: {pose.xyz[0]:+.3f}, {pose.xyz[1]:+.3f}, {pose.xyz[2]:+.3f} m\n"
            f"rpy: {math.degrees(pose.rpy[0]):+.1f}°, {math.degrees(pose.rpy[1]):+.1f}°, {math.degrees(pose.rpy[2]):+.1f}°"
        )
        signal = self.signal_combo.currentData() or self.signal_combo.currentText()
        series = snap["histories"][signal]
        if signal in {"Position", "Velocity"}:
            series = {name: [math.degrees(v) for v in values] for name, values in series.items()}
        self.signal_plot.set_series(series)
        self.step_plot.set_series(snap["step_history"])

        self.teaching_mode_label.setText("Teaching: active" if snap["teaching_active"] else "Teaching: inactive")
        self.teaching_mode_label.setStyleSheet(
            f"color: {('#66c9a4' if self.dark_theme else '#047857') if snap['teaching_active'] else ('#8c99ad' if self.dark_theme else '#667085')};"
        )
        self.recording_label.setText(("Recording" if snap["recording"] else "Recording: inactive") + f" - {snap['recorded_count']} points")
        for step, status in snap["homing_steps"].items():
            for labels in [getattr(self, "homing_labels", {}), getattr(self, "workbench_homing_labels", {})]:
                if step in labels:
                    label = labels[step]
                    label.setText(status)
                    label.setStyleSheet(
                        f"color: {self._state_color(HOMING_COLORS, LIGHT_HOMING_COLORS, status)};"
                    )

        if snap["step_results"]:
            result = snap["step_results"]
            self.step_result.setText(
                f"rise={result['rise_time_s']:.2f}s  overshoot={result['overshoot_pct']:.1f}%  settle={result['settling_time_s']:.2f}s"
            )
        elif snap["step_running"]:
            self.step_result.setText("Running...")

        self._refresh_waypoints(snap)
        self._refresh_pid_history(snap)
        self._refresh_tools(snap)
        self._refresh_sim_controller_status()
        self.log_box.setPlainText("\n".join(entry.text for entry in snap["logs"][-180:]))

    def _refresh_sim_controller_status(self) -> None:
        if not hasattr(self, "sim_controller_status") or not hasattr(self, "visualization_frame"):
            return
        controllers = getattr(self.visualization_frame, "_controllers", {})
        sil = controllers.get("gravity_comp_sil") if isinstance(controllers, dict) else None
        if sil is None:
            self.sim_controller_status.setText("")
            self.sim_controller_status.setStyleSheet("")
        elif getattr(sil, "is_ready", False):
            self.sim_controller_status.setText("SIL: Pinocchio ready")
            self.sim_controller_status.setStyleSheet("color: #66c9a4;" if self.dark_theme else "color: #047857;")
        else:
            self.sim_controller_status.setText("SIL: Pinocchio not available (pip install pin or set REMIBOT_URDF)")
            self.sim_controller_status.setStyleSheet("color: #e8b955;" if self.dark_theme else "color: #9a6700;")

    def _set_combo_silent(self, combo: QComboBox, value: str) -> None:
        if combo.currentText() == value:
            return
        combo.blockSignals(True)
        combo.setCurrentText(value)
        combo.blockSignals(False)

    def _set_combo_data_silent(self, combo: QComboBox, value: str) -> None:
        index = combo.findData(value)
        if index < 0:
            return
        combo.blockSignals(True)
        combo.setCurrentIndex(index)
        combo.blockSignals(False)

    def _request_motor_mode(self, index: int) -> None:
        mode = self.mode_combo.itemData(index)
        if mode is not None:
            self.backend.request_mode(str(mode))

    def _set_tool(self, tool: str) -> None:
        with self.state.lock:
            self.state.tool = tool
        self.state.log(f"Current tool selected: {tool}")
        self.refresh()

    def _update_manual_target_range(self, joint: str) -> None:
        lower, upper = JOINT_LIMITS_RAD.get(joint, (-3.1416, 3.1416))
        self.manual_target.setRange(math.degrees(lower), math.degrees(upper))
        self.manual_target.setToolTip(f"{joint}: {math.degrees(lower):+.1f}° to {math.degrees(upper):+.1f}° (sent in rad)")

    def _show_slider_angle(self, joint: str, value: int) -> None:
        label = self.manual_slider_angles.get(joint)
        if label is not None:
            label.setText(f"{math.degrees(value / 1000.0):+.1f}°")

    def _set_visualization_frame(self, image) -> None:
        if hasattr(self, "visualization_frame"):
            if hasattr(self.visualization_frame, "set_fallback_frame"):
                self.visualization_frame.set_fallback_frame(image)
            else:
                self.visualization_frame.set_frame(image)

    def _set_visualization_mode(self, mode: str) -> None:
        if not hasattr(self, "visualization_frame"):
            return
        if hasattr(self.visualization_frame, "set_display_mode"):
            self.visualization_frame.set_display_mode(mode)

    def _send_manual_target(self) -> None:
        if not self._gui_command_allowed():
            return
        # The spin box is in degrees; backends take radians.
        self.backend.send_joint_target(self.manual_joint.currentText(), math.radians(self.manual_target.value()))

    def _preview_slider_pose(self) -> None:
        if not self._gui_command_allowed():
            return
        targets = {joint: slider.value() / 1000.0 for joint, slider in self.manual_sliders.items()}
        self.backend.preview_joint_targets(targets)

    def _gui_command_allowed(self) -> bool:
        if self.state.snapshot()["control_source"] == "Joystick":
            self.state.log("GUI command blocked while joystick authority is active", "WARN")
            self.refresh()
            return False
        return True

    def _save_waypoint(self) -> None:
        name = self.wp_name.text().strip()
        if not name:
            self.state.log("Waypoint name is required", "WARN")
            self.refresh()
            return
        snap = self.state.snapshot()
        with self.state.lock:
            self.state.waypoints[name] = {
                "q": [snap["joints"][joint].position for joint in JOINTS],
                "pose_xyz": snap["pose"].xyz,
                "desc": self.wp_desc.text().strip(),
                "tags": ["operator"],
            }
        self.store.save_waypoints(self.state)
        self.state.log(f"Waypoint saved: {name}")
        self.refresh()

    def _refresh_waypoints(self, snap: dict) -> None:
        selected = self._selected_waypoint_name()
        self.waypoint_list.clear()
        for index, (name, wp) in enumerate(snap["waypoints"].items(), start=1):
            item = QListWidgetItem(f"{index}. {name}  -  {wp.get('desc', '')}")
            item.setData(Qt.UserRole, name)
            self.waypoint_list.addItem(item)
            if name == selected:
                self.waypoint_list.setCurrentItem(item)

    def _selected_waypoint_name(self) -> str:
        item = self.waypoint_list.currentItem()
        return item.data(Qt.UserRole) if item else ""

    def _selected_waypoint_targets(self) -> dict[str, float]:
        name = self._selected_waypoint_name()
        waypoint = self.state.snapshot()["waypoints"].get(name)
        if not waypoint:
            return {}
        return {joint: float(target) for joint, target in zip(JOINTS, waypoint["q"])}

    def _preview_selected_waypoint(self) -> None:
        name = self._selected_waypoint_name()
        targets = self._selected_waypoint_targets()
        if not targets:
            return
        if not self._gui_command_allowed():
            return
        self.backend.preview_joint_targets(targets)
        self.state.log(f"Waypoint preview sent: {name}")
        self.refresh()

    def _execute_selected_waypoint(self) -> None:
        name = self._selected_waypoint_name()
        targets = self._selected_waypoint_targets()
        if not targets:
            return
        if not self._gui_command_allowed():
            return
        self.backend.execute_joint_targets(targets)
        self.state.log(f"Waypoint plan/execute sent: {name}")
        self.refresh()

    def _delete_selected_waypoint(self) -> None:
        name = self._selected_waypoint_name()
        if not name:
            return
        with self.state.lock:
            self.state.waypoints.pop(name, None)
        self.store.save_waypoints(self.state)
        self.state.log(f"Waypoint deleted: {name}")
        self.refresh()

    def _state_request(self, target: str) -> None:
        accepted, reason = self.state_backend.request_transition(target)
        self.state.log(f"{'Accepted' if accepted else 'Rejected'}: {reason}", "INFO" if accepted else "WARN")
        self.refresh()

    def _enter_teaching(self) -> None:
        # With the ROS state manager, teaching is a Layer 2 state driven by
        # scripts/teach_controller.py; the backend method is the mock fallback.
        if self.state_backend is not None and self.backend.name != "mock":
            self._state_request("TEACHING")
        else:
            self.backend.enter_teaching()

    def _exit_teaching(self) -> None:
        if self.state_backend is not None and self.backend.name != "mock":
            self._state_request("STOWED")
        else:
            self.backend.exit_teaching()

    def _toggle_recording(self) -> None:
        if self.state_backend is not None and self.backend.name != "mock":
            recording = self.state_backend.state_snapshot().teach_recording
            self._state_request("TEACH_RECORD_STOP" if recording else "TEACH_RECORD_START")
            return
        snap = self.state.snapshot()
        if not snap["teaching_active"]:
            self.backend.enter_teaching()
        self.backend.set_recording(not snap["recording"])

    def _save_recording(self) -> None:
        if self.state_backend is not None and self.backend.name != "mock":
            self.state.log("Teaching recordings are saved automatically to ~/remibot_teach when recording stops")
            self.refresh()
            return
        with self.state.lock:
            points = list(self.state.recorded_points)
        if not points:
            self.state.log("No teaching points to save", "WARN")
            self.refresh()
            return
        path = self.store.save_teaching(points)
        self.state.log(f"Teaching trajectory saved: {path}")
        self.refresh()

    def _clear_recording(self) -> None:
        with self.state.lock:
            self.state.recorded_points.clear()
        self.state.log("Teaching recording cleared")
        self.refresh()

    def _write_pid(self) -> None:
        self.backend.write_pid(self.pid_joint.currentText(), self.pid_kp.value(), self.pid_ki.value(), self.pid_kd.value())
        self.store.save_pid_history(self.state)
        self.refresh()

    def _run_step(self) -> None:
        self.backend.run_step_test(self.pid_joint.currentText(), self.step_amp.value())

    def _refresh_pid_history(self, snap: dict) -> None:
        self.pid_history_list.clear()
        for item in reversed(snap["pid_history"][-12:]):
            self.pid_history_list.addItem(
                f"{item.get('time', '')}  {item.get('joint')}  Kp={item.get('kp')} Ki={item.get('ki')} Kd={item.get('kd')}"
            )

    def _identify_tool(self) -> None:
        tool = self.tool_id_combo.currentText() if hasattr(self, "tool_id_combo") else self.state.snapshot()["tool"]
        self.backend.identify_tool(tool)
        self.store.save_tools(self.state)
        self.refresh()

    def _identify_current_tool(self) -> None:
        self.backend.identify_tool(self.state.snapshot()["tool"])
        self.store.save_tools(self.state)
        self.refresh()

    def _refresh_tools(self, snap: dict) -> None:
        if hasattr(self, "tool_list"):
            self.tool_list.clear()
            for name, info in snap["tools"].items():
                self.tool_list.addItem(f"{name}  mass={info.get('mass', '--')} kg  residual={info.get('residual', '--')}")
        if hasattr(self, "tool_info") and hasattr(self, "tool_id_combo"):
            info = snap["tools"].get(self.tool_id_combo.currentText(), {})
            self.tool_info.setText(f"Mass: {info.get('mass', '--')} kg\nCOM: {info.get('com', '--')}\nResidual: {info.get('residual', '--')} Nm")
        if hasattr(self, "workbench_tool_summary"):
            current_info = snap["tools"].get(snap["tool"], {})
            self.workbench_tool_summary.setText(
                f"{snap['tool']}  mass={current_info.get('mass', '--')} kg  residual={current_info.get('residual', '--')}"
            )

    def _clear_logs(self) -> None:
        with self.state.lock:
            self.state.logs.clear()
        self.state.log("Log cleared")
        self.refresh()

    def _apply_plot_theme(self) -> None:
        for plot in [getattr(self, "signal_plot", None), getattr(self, "step_plot", None)]:
            if plot is not None:
                plot.set_theme(not self.dark_theme)


def run_qt_app(window: MainWindow) -> int:
    app = QApplication.instance()
    owns_app = app is None
    if app is None:
        app = QApplication([])
    window.show()
    return app.exec() if owns_app else 0
