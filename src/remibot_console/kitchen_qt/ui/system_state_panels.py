"""System-state status, controls, dialogs, and ESTOP widgets."""

from __future__ import annotations

from functools import partial

import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from ..backend.base import StateBackend, SystemStateSnapshot
from .mode_style import OFF_POSE_STYLE, OPERATION_STYLES, operation_key, pill_css


LAYER2_STATES = (
    "BOOT",
    "WAITING_MANUAL_INIT",
    "CALIBRATING",
    "STOWED",
    "MOVING_TO_HOME",
    "READY",
    "TEACH_ENTERING",
    "TEACHING",
    "TEACH_EXITING",
    "EMERGENCY_STOP",
)
LAYER2_TOOLTIPS = {
    "BOOT": "ROS2 nodes are starting.",
    "WAITING_MANUAL_INIT": "Waiting for manual alignment to mechanical zero markers.",
    "CALIBRATING": "Confirming the home pose; after drive feedback loss this also re-zeroes and re-enables the drives (keep the arm still).",
    "STOWED": "Arm is at home; READY substates are disabled.",
    "MOVING_TO_HOME": "Moving the arm home before stowing.",
    "READY": "Working state; the READY substate machine is active.",
    "TEACH_ENTERING": "Switching the drives to IMPEDANCE at home, then moving to prep, where teaching starts.",
    "TEACHING": "Drag teaching: move the arm by hand; it floats with gravity and friction compensation.",
    "TEACH_EXITING": "Returning home and switching the drives back to POSITION_PID there.",
    "EMERGENCY_STOP": "Emergency stop is latched. Reset moves home if the drives kept their calibration; after drive feedback loss it returns to manual init at the home markers.",
}
LAYER2_LABELS = {
    "BOOT": "BOOT",
    "WAITING_MANUAL_INIT": "MANUAL INIT",
    "CALIBRATING": "CALIB",
    "STOWED": "STOWED",
    "MOVING_TO_HOME": "MOV→HOME",
    "READY": "READY",
    "TEACH_ENTERING": "→TEACH",
    "TEACHING": "TEACHING",
    "TEACH_EXITING": "TEACH→",
    "EMERGENCY_STOP": "ESTOP",
}
LAYER3_STATES = (
    "IDLE",
    "PREP_POSE",
    "OVER_POT",
    "STIRRING",
    "APPROACHING_TOOL_1",
    "APPROACHING_TOOL_2",
    "APPROACHING_TOOL_3",
    "DOCKING",
    "UNDOCKING",
    "HOLDING_TOOL",
    "REPLAYING",
)
LAYER3_TOOLTIPS = {
    "IDLE": "Arm is at home inside READY.",
    "PREP_POSE": "Ready-to-work hub pose.",
    "OVER_POT": "Arm is at the pre-coded pose above the pot.",
    "STIRRING": "One atomic stirring rotation is in progress.",
    "APPROACHING_TOOL_1": "Moving to the SPOON rack waypoint.",
    "APPROACHING_TOOL_2": "Moving to the GRIPPER rack waypoint.",
    "APPROACHING_TOOL_3": "Moving to the SPATULA rack waypoint.",
    "DOCKING": "Executing the fixed tool docking trajectory.",
    "UNDOCKING": "Executing the fixed tool release trajectory.",
    "HOLDING_TOOL": "PREP_POSE with an attached tool.",
    "REPLAYING": "Replaying a taught trajectory, then back to PREP_POSE.",
}
TOOL_NAMES = {0: "NONE", 1: "SPOON", 2: "GRIPPER", 3: "SPATULA"}


class StatePillStrip(QWidget):
    def __init__(
        self,
        states: tuple[str, ...],
        tooltips: dict[str, str],
        labels: dict[str, str] | None = None,
    ) -> None:
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        self.pills: dict[str, QLabel] = {}
        for state in states:
            pill = QLabel((labels or {}).get(state, state))
            pill.setAlignment(Qt.AlignCenter)
            pill.setToolTip(f"{state}\n{tooltips[state]}")
            pill.setMinimumHeight(28)
            pill.setStyleSheet(self._style(False))
            layout.addWidget(pill)
            self.pills[state] = pill

    @staticmethod
    def _style(active: bool) -> str:
        if active:
            return (
                "background:#e8f0fb;color:#1d4f91;border:1px solid #2f6fb3;"
                "border-radius:4px;padding:3px 7px;font-weight:700;font-size:10px;"
            )
        return (
            "background:#f6f7f9;color:#9aa3ae;border:1px solid #e3e6ea;"
            "border-radius:4px;padding:3px 7px;font-size:10px;"
        )

    def set_current(self, state: str | None) -> None:
        for name, pill in self.pills.items():
            pill.setStyleSheet(self._style(name == state))


class RecordingIndicator(QLabel):
    """A blinking red dot and the elapsed time while a teach recording runs, like the
    REC light of a camera. The time is counted here from when recording was seen to
    start, so it is the console's view, within one state update (about 0.5 s)."""

    STYLE = ("QLabel { background:#fdecea; border:1px solid #e3a9a4; border-radius:4px;"
             " color:#b42318; font-weight:700; padding:3px 9px; }")

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setStyleSheet(self.STYLE)
        self.setTextFormat(Qt.RichText)
        self.setToolTip("Recording the drag demonstration (Stop Recording or joystick L1 ends it).")
        self.started: float | None = None
        self.lit = True
        self.clock = time.monotonic
        self.timer = QTimer(self)
        self.timer.setInterval(500)
        self.timer.timeout.connect(self._blink)
        self.hide()

    def set_recording(self, recording: bool) -> None:
        if recording and self.started is None:
            self.started, self.lit = self.clock(), True
            self.timer.start()
            self.show()
            self._draw()
        elif not recording and self.started is not None:
            self.started = None
            self.timer.stop()
            self.hide()

    def elapsed(self) -> float:
        return 0.0 if self.started is None else self.clock() - self.started

    def _blink(self) -> None:
        self.lit = not self.lit
        self._draw()

    def _draw(self) -> None:
        seconds = int(self.elapsed())
        dot = "#e5484d" if self.lit else "#f6c4c1"
        self.setText(f"<span style='color:{dot}'>●</span>&nbsp;REC&nbsp;{seconds // 60}:{seconds % 60:02d}")


class SystemStateHeader(QFrame):
    def __init__(self, state_backend: StateBackend) -> None:
        super().__init__()
        self.setObjectName("Panel")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 7, 10, 7)
        layout.setSpacing(5)

        title_row = QHBoxLayout()
        title = QLabel("System State")
        title.setObjectName("SectionTitle")
        self.mode_label = QLabel("Operation: AUTO")
        self.mode_label.setObjectName("Pill")
        self.mode_label.setToolTip(
            "AUTO (blue): buttons start preset moves · MANUAL joint jog (amber): the sticks drive "
            "single joints · MANUAL tool jog (teal): the sticks drive the gripper · PS switches the jog"
        )
        self.off_pose_label = QLabel("")
        self.off_pose_label.setStyleSheet(pill_css(*OFF_POSE_STYLE))
        self.off_pose_label.setToolTip(
            "Jogged away from the pose the state names. Request that state again "
            "(Back to Prep Pose, Triangle, Cross, Square) to move back; stirring and replay wait until then."
        )
        self.off_pose_label.setVisible(False)
        self.tool_label = QLabel("TOOL ◇ NONE")
        self.tool_label.setObjectName("Pill")
        self.sim_label = QLabel("SIMULATION · no drives")
        self.sim_label.setObjectName("SimPill")
        self.sim_label.setToolTip(
            "No drives are connected: motions run on MoveIt's fake hardware (mock profile) "
            "or in the console's own mock. Nothing here moves the real arm."
        )
        self.sim_label.setVisible(False)
        title_row.addWidget(title)
        self.status_row = QHBoxLayout()
        self.status_row.setSpacing(8)
        title_row.addSpacing(10)
        title_row.addLayout(self.status_row)
        self.rec = RecordingIndicator()
        title_row.addSpacing(6)
        title_row.addWidget(self.rec)
        title_row.addStretch(1)
        title_row.addWidget(self.sim_label)
        title_row.addWidget(self.off_pose_label)
        title_row.addWidget(self.mode_label)
        title_row.addWidget(self.tool_label)
        layout.addLayout(title_row)

        self.layer2_strip = StatePillStrip(
            LAYER2_STATES,
            LAYER2_TOOLTIPS,
            LAYER2_LABELS,
        )
        layer2_scroll = QScrollArea()
        layer2_scroll.setWidget(self.layer2_strip)
        layer2_scroll.setWidgetResizable(True)
        layer2_scroll.setFrameShape(QFrame.NoFrame)
        layer2_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        layer2_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        layer2_scroll.setFixedHeight(34)
        self.strip_row = QHBoxLayout()
        self.strip_row.setSpacing(10)
        self.strip_row.addWidget(layer2_scroll, 1)
        layout.addLayout(self.strip_row)

        self.layer3_container = QWidget()
        layer3_layout = QHBoxLayout(self.layer3_container)
        layer3_layout.setContentsMargins(0, 0, 0, 0)
        layer3_layout.addWidget(QLabel("READY:"))
        self.operation_phase_label = QLabel()
        self.operation_phase_label.setObjectName("Pill")
        layer3_layout.addWidget(self.operation_phase_label)
        self.layer3_strip = StatePillStrip(LAYER3_STATES, LAYER3_TOOLTIPS)
        layer3_layout.addWidget(self.layer3_strip, 1)
        layout.addWidget(self.layer3_container)
        state_backend.subscribe_state(self.update_state)

    def add_status_widgets(self, widgets) -> None:
        """Connection and feedback pills, shown in the title row."""
        for widget in widgets:
            self.status_row.addWidget(widget)

    def set_quick_actions(self, bar: QWidget) -> None:
        """The actions valid in the current state, right of the state strip."""
        self.strip_row.addWidget(bar, 0)

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        self.rec.set_recording(snapshot.teach_recording)
        self.sim_label.setVisible(snapshot.simulated)
        self.layer2_strip.set_current(snapshot.layer2_state)
        layer3_state = snapshot.layer3_state
        if layer3_state == "PREP_POSE" and snapshot.current_tool != 0:
            layer3_state = "HOLDING_TOOL"
        self.layer3_strip.set_current(layer3_state)
        self.layer3_container.setVisible(snapshot.layer2_state == "READY")
        phase = snapshot.operation_phase.replace("_", " ")
        self.operation_phase_label.setText(f"Phase: {phase}")
        self.operation_phase_label.setVisible(bool(phase))
        key = operation_key(snapshot)
        label, text, background, border = OPERATION_STYLES[key]
        if key != getattr(self, "_operation_key", None):
            self._operation_key = key
            self.mode_label.setStyleSheet(pill_css(text, background, border))
        self.mode_label.setText(f"Operation: {label}")
        self.off_pose_label.setVisible(bool(snapshot.off_pose))
        self.off_pose_label.setText(f"Jogged off {snapshot.layer3_state}" if snapshot.off_pose else "")
        self.tool_label.setText(
            f"TOOL ◇ {TOOL_NAMES.get(snapshot.current_tool, 'UNKNOWN')}"
        )


class InitCalibrationDialog(QDialog):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Initialize System")
        self.setModal(True)
        layout = QVBoxLayout(self)
        text = QLabel(
            "Please manually move each arm joint to its init position "
            "(align with mechanical zero markers). Confirm the arm is stable, "
            "then click Zero."
        )
        text.setWordWrap(True)
        layout.addWidget(text)
        buttons = QHBoxLayout()
        cancel = QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        self.zero_button = QPushButton("Zero")
        buttons.addStretch(1)
        buttons.addWidget(cancel)
        buttons.addWidget(self.zero_button)
        layout.addLayout(buttons)


def restyle(button: QPushButton, name: str) -> None:
    """Switch a button's style class (Primary, Caution, Attention or plain)."""
    if button.objectName() != name:
        button.setObjectName(name)
        button.style().unpolish(button)
        button.style().polish(button)


class StateControlPanel(QFrame):
    def __init__(self, state_backend: StateBackend, parent: QWidget | None = None,
                 show_tools: bool = True) -> None:
        """show_tools: the Dock/Undock row; the hardware demo has no tool changer."""
        super().__init__(parent)
        self.setObjectName("Panel")
        self.state_backend = state_backend
        self.snapshot = state_backend.state_snapshot()
        layout = QVBoxLayout(self)
        title = QLabel("State Controls")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        # Group name in a narrow first column, buttons in three columns to its right:
        # one row less per group than a heading above the buttons.
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        self._group("Start and stop", grid, 0)
        self.initialize_button = self._button("Initialize System", grid, 0, 1)
        self.enter_working_button = self._button("Enter Working State", grid, 0, 2)
        self.stow_button = self._button("Stow", grid, 0, 3)
        self.shutdown_button = self._button("Shut Down", grid, 1, 1)
        self.shutdown_button.setObjectName("Caution")      # red outline: stops everything
        self.shutdown_button.setToolTip(
            "Stop the whole stack (all tmux panes). From STOWED, MANUAL INIT or ESTOP it stops at "
            "once (in ESTOP support the arm first); from READY at IDLE or PREP_POSE the arm is "
            "stowed first."
        )
        self.toggle_mode_button = self._button("Toggle AUTO/MANUAL", grid, 1, 2, 1, 2)
        self.toggle_mode_button.setToolTip("AUTO: preset motions from buttons and joystick; "
                                           "MANUAL: continuous joystick control.")
        self._group("Drag teaching", grid, 2)
        self.teach_button = self._button("Enter Teaching", grid, 2, 1)
        self.teach_button.setToolTip(
            "From STOWED: switch to IMPEDANCE at home and drag the arm by hand. Joystick: Share."
        )
        self.record_button = self._button("Start Recording", grid, 2, 2)
        self.record_button.setToolTip("While TEACHING: record joint angles, velocities and torques at 100 Hz. Joystick: L1.")
        self.replay_button = self._button("Replay Latest", grid, 2, 3)
        self.replay_button.setToolTip(
            "From PREP_POSE (AUTO): replay the newest recording in POSITION_PID, then back to prep. "
            "Any other recording: Trajectories tab. Joystick: Share."
        )
        self._group("Working poses", grid, 3)
        self.prep_button = self._button("Enter Prep Pose", grid, 3, 1)
        self.over_pot_button = self._button("Go to Over Pot", grid, 3, 2)
        self.stir_button = self._button("Start Stirring", grid, 3, 3)
        self.tools_label = self._group("Tools", grid, 4)
        self.dock_buttons = {
            tool: self._button(f"Dock {TOOL_NAMES[tool]}", grid, 4, tool)
            for tool in (1, 2, 3)
        }
        self.undock_button = self._button("Undock", grid, 5, 1)
        self.undock_button.setToolTip("Tool docking is not available in the limited hardware demo.")
        self.tool_widgets = [self.tools_label, *self.dock_buttons.values(), self.undock_button]
        for widget in self.tool_widgets:
            widget.setVisible(show_tools)
        for column in (1, 2, 3):
            grid.setColumnStretch(column, 1)
        layout.addLayout(grid)
        self.result_label = QLabel("Ready for state requests")
        self.result_label.setWordWrap(True)
        self.result_label.setObjectName("Muted")
        layout.addWidget(self.result_label)

        self.init_dialog = InitCalibrationDialog(self)
        self.init_dialog.zero_button.clicked.connect(self._confirm_init)

        self.initialize_button.clicked.connect(self.init_dialog.open)
        self.enter_working_button.clicked.connect(lambda: self._request("READY"))
        self.prep_button.clicked.connect(lambda: self._request("PREP_POSE"))
        self.over_pot_button.clicked.connect(lambda: self._request("OVER_POT"))
        self.stir_button.clicked.connect(self._stir_or_stop)
        self.stow_button.clicked.connect(lambda: self._request("STOWED"))
        self.toggle_mode_button.clicked.connect(self._toggle_mode)
        for tool, button in self.dock_buttons.items():
            button.clicked.connect(partial(self._request, f"APPROACHING_TOOL_{tool}"))
        self.undock_button.clicked.connect(self._undock)
        self.teach_button.clicked.connect(self._teach)
        self.record_button.clicked.connect(self._record)
        self.replay_button.clicked.connect(lambda: self._request("REPLAYING"))
        self.shutdown_button.clicked.connect(self._shutdown)
        state_backend.subscribe_state(self.update_state)
        state_backend.subscribe_request_result(self._show_result)

    @staticmethod
    def _group(text: str, layout: QGridLayout, row: int) -> QLabel:
        label = QLabel(text)
        label.setObjectName("Muted")
        label.setWordWrap(True)
        label.setFixedWidth(64)
        layout.addWidget(label, row, 0, Qt.AlignVCenter)
        return label

    @staticmethod
    def _button(
        text: str,
        layout: QGridLayout,
        row: int,
        column: int,
        row_span: int = 1,
        column_span: int = 1,
    ) -> QPushButton:
        button = QPushButton(text)
        layout.addWidget(button, row, column, row_span, column_span)
        return button

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        self.snapshot = snapshot
        layer2 = snapshot.layer2_state
        layer3 = snapshot.layer3_state
        auto = snapshot.mode == "AUTO"
        ready = layer2 == "READY"
        self.initialize_button.setEnabled(layer2 == "WAITING_MANUAL_INIT" and auto)
        self.enter_working_button.setEnabled(layer2 == "STOWED" and auto)
        off = snapshot.off_pose   # jogged away: the pose the state names is a target again
        self.prep_button.setEnabled(
            ready and (layer3 in {"IDLE", "OVER_POT"} or (off and layer3 == "PREP_POSE")) and auto
        )
        self.prep_button.setText("Back to Prep Pose" if off and layer3 == "PREP_POSE" else "Enter Prep Pose")
        self.over_pot_button.setEnabled(ready and (layer3 == "PREP_POSE" or (off and layer3 == "OVER_POT")) and auto)
        can_stir = (ready and layer3 == "OVER_POT" and auto and snapshot.current_tool in {0, 1}
                    and not off)
        stop_stir = ready and layer3 == "STIRRING"
        self.stir_button.setText("Stop Stirring" if stop_stir else "Start Stirring")
        self.stir_button.setEnabled(can_stir or stop_stir)
        self.stow_button.setEnabled(ready and auto and layer3 != "REPLAYING")   # a replay returns to prep itself
        stable_layer2 = layer2 == "STOWED"
        stable_ready = ready and layer3 in {
            "IDLE",
            "PREP_POSE",
            "OVER_POT",
            "HOLDING_TOOL",
        }
        self.toggle_mode_button.setEnabled(stable_layer2 or stable_ready)
        can_dock = ready and layer3 == "PREP_POSE" and snapshot.current_tool == 0 and auto
        for button in self.dock_buttons.values():
            button.setEnabled(can_dock)
        self.undock_button.setEnabled(
            ready and layer3 == "PREP_POSE" and snapshot.current_tool != 0 and auto
        )
        teaching = layer2 == "TEACHING"
        self.teach_button.setText("Exit Teaching" if teaching else "Enter Teaching")
        self.teach_button.setEnabled((layer2 == "STOWED" and auto) or teaching)
        self.record_button.setText("Stop Recording" if snapshot.teach_recording else "Start Recording")
        restyle(self.record_button, "Caution" if snapshot.teach_recording else "")
        self.record_button.setEnabled(teaching)
        self.replay_button.setEnabled(ready and layer3 == "PREP_POSE" and auto and not off)
        self.shutdown_button.setEnabled(self.can_shut_down(snapshot))
        self.shutdown_button.setText("Shutting Down..." if snapshot.shutting_down else "Shut Down")

    @staticmethod
    def can_shut_down(snapshot: SystemStateSnapshot) -> bool:
        if snapshot.shutting_down:
            return False
        if snapshot.layer2_state in {"STOWED", "BOOT", "WAITING_MANUAL_INIT", "EMERGENCY_STOP"}:
            return True
        return (
            snapshot.layer2_state == "READY"
            and snapshot.layer3_state in {"IDLE", "PREP_POSE"}
            and snapshot.mode == "AUTO"
        )

    def _shutdown(self) -> None:
        state = self.snapshot.layer2_state
        if state == "EMERGENCY_STOP" or self.snapshot.emergency_stop:
            text = ("Emergency stop is active. Every process of the stack stops; the drives are "
                    "released, so a joint that is not resting can drop.\n\nSupport the arm or make "
                    "sure it rests at home before you continue.")
        elif state == "READY":
            text = "The arm moves home first (Stow), then every process of the stack stops."
        elif state in {"BOOT", "WAITING_MANUAL_INIT"}:
            text = ("The drives are not initialised yet. Every process of the stack stops (MoveIt, "
                    "drives bridge, state manager, this console).")
        else:
            text = ("The arm is at home. Every process of the stack stops (MoveIt, drives "
                    "bridge, state manager, this console).")
        answer = QMessageBox.question(
            self,
            "Shut down the stack?",
            text + "\n\nThe drives stay powered; switch the supply off afterwards if you are done.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer == QMessageBox.StandardButton.Yes:
            self._request("SHUTDOWN")

    def _confirm_init(self) -> None:
        self.init_dialog.accept()
        self._request("CALIBRATING")

    def _stir_or_stop(self) -> None:
        self._request("OVER_POT" if self.snapshot.layer3_state == "STIRRING" else "STIRRING")

    def _teach(self) -> None:
        self._request("STOWED" if self.snapshot.layer2_state == "TEACHING" else "TEACHING")

    def _record(self) -> None:
        self._request("TEACH_RECORD_STOP" if self.snapshot.teach_recording else "TEACH_RECORD_START")

    def _undock(self) -> None:
        self._request(f"APPROACHING_TOOL_{self.snapshot.current_tool}")

    def _toggle_mode(self) -> None:
        accepted, reason = self.state_backend.toggle_mode()
        self._show_result(accepted, reason)

    def _request(self, target: str) -> None:
        accepted, reason = self.state_backend.request_transition(target)
        self._show_result(accepted, reason)

    def _show_result(self, accepted: bool, reason: str) -> None:
        prefix = "Accepted" if accepted else "Rejected"
        self.result_label.setText(f"{prefix}: {reason}")


class QuickActionBar(QWidget):
    """The State Controls that are valid right now, as buttons beside the state strip,
    so the usual steps (Initialize, Enter Teaching, Start Recording, ...) need no tab
    switch. Each button clicks the matching State Controls button, so rules, dialogs
    and confirmations stay in one place."""

    ORDER = ("initialize_button", "enter_working_button", "teach_button", "record_button",
             "prep_button", "replay_button", "over_pot_button", "stir_button", "stow_button")
    MAX_SHOWN = 4

    def __init__(self, controls: StateControlPanel, state_backend: StateBackend,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controls = controls
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        self.hint = QLabel("Next:")
        self.hint.setObjectName("Muted")
        layout.addWidget(self.hint)
        self.buttons: dict = {}
        self.order = list(self.ORDER)
        for key in self.ORDER:
            button = QPushButton()
            button.setFixedHeight(30)
            button.clicked.connect(partial(self._click, key))
            button.hide()
            layout.addWidget(button)
            self.buttons[key] = button
        self.sources = {key: getattr(controls, key) for key in self.ORDER}
        self.result_label = QLabel("")
        self.result_label.setObjectName("Muted")
        self.result_label.setMaximumWidth(260)
        layout.addWidget(self.result_label)
        self.state_backend = state_backend
        state_backend.subscribe_state(self.update_state)
        state_backend.subscribe_request_result(lambda _ok, _reason: self._mirror_result())

    def add_source(self, key: str, source: QPushButton, first: bool = True) -> None:
        """Offer another panel's button too (the ESTOP reset). The bar re-reads the
        buttons after that panel has updated, so it subscribes once more here."""
        button = QPushButton()
        button.setFixedHeight(30)
        button.clicked.connect(partial(self._click, key))
        button.hide()
        self.layout().insertWidget(1 if first else self.layout().count() - 1, button)
        self.buttons[key] = button
        self.sources[key] = source
        self.order = ([key] if first else []) + list(self.order) + ([] if first else [key])
        self.state_backend.subscribe_state(lambda snapshot: self.update_state(snapshot))

    def update_state(self, _snapshot: SystemStateSnapshot | None = None) -> None:
        shown = 0
        for key in self.order:
            source = self.sources[key]
            button = self.buttons[key]
            visible = source.isEnabled() and shown < self.MAX_SHOWN
            button.setText(source.text())
            button.setToolTip(source.toolTip())
            # the first valid action is the usual next step: give it the accent; a
            # button with a warning style of its own (reset, stop recording) keeps it
            own = source.objectName() if source.objectName() in ("Caution", "Attention") else ""
            restyle(button, own or ("Primary" if visible and shown == 0 else ""))
            button.setVisible(visible)
            shown += visible
        self.hint.setVisible(shown > 0)

    def shown(self) -> list:
        return [b.text() for b in self.buttons.values() if not b.isHidden()]

    def _click(self, key: str) -> None:
        self.sources[key].click()
        self._mirror_result()
        self.update_state()

    def _mirror_result(self) -> None:
        text = self.controls.result_label.text()
        self.result_label.setText(text)
        self.result_label.setToolTip(text)


class EmergencyStopPanel(QFrame):
    def __init__(self, state_backend: StateBackend) -> None:
        super().__init__()
        self.setObjectName("Panel")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 6)
        self.indicator = QLabel("ESTOP CLEAR")
        self.indicator.setAlignment(Qt.AlignCenter)
        self.indicator.setMinimumWidth(150)
        self.emergency_button = QPushButton("Emergency Stop")
        self.emergency_button.setObjectName("Danger")
        self.reset_button = QPushButton("Reset from ESTOP")
        self.reset_button.setObjectName("Attention")        # amber when there is something to reset
        self.emergency_button.clicked.connect(state_backend.request_estop)
        self.reset_button.clicked.connect(state_backend.reset_from_estop)
        self.reason_label = QLabel("")
        self.reason_label.setWordWrap(True)
        self.reason_label.setStyleSheet("color:#b42318;")
        layout.addWidget(self.indicator)
        layout.addWidget(self.reason_label, 1)
        layout.addWidget(self.emergency_button)
        layout.addWidget(self.reset_button)
        state_backend.subscribe_state(self.update_state)

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        active = snapshot.layer2_state == "EMERGENCY_STOP" or snapshot.emergency_stop
        self.indicator.setText("EMERGENCY STOP ACTIVE" if active else "ESTOP CLEAR")
        self.indicator.setToolTip(snapshot.estop_reason if active else "")
        self.reason_label.setText(snapshot.estop_reason if active else "")
        if active and snapshot.calibration_valid and not snapshot.drive_reinit_required:
            self.reset_button.setText("Reset (arm moves home)")
            self.reset_button.setToolTip(
                "Drives kept their calibration: reset plans the arm back home via MoveIt."
            )
        elif active:
            self.reset_button.setText("Reset (re-init at home markers)")
            self.reset_button.setToolTip(
                "Drive calibration is lost: after reset, rest the arm at the home "
                "markers and press Initialize to re-zero and re-enable the drives."
            )
        else:
            self.reset_button.setText("Reset from ESTOP")
            self.reset_button.setToolTip("")
        self.indicator.setStyleSheet(
            "background:#c62828;color:white;border-radius:4px;padding:7px;font-weight:800;"
            if active
            else "background:#e6f4ea;color:#1e6b3a;border:1px solid #cfe8d6;border-radius:4px;padding:7px;"
        )
        self.emergency_button.setEnabled(not active)
        self.reset_button.setEnabled(active)
