"""Trajectory library tab: taught recordings, their titles, a preview, and replay.

Reads and edits ~/remibot_teach on this computer (the console runs on the lab PC
next to the teach controller). Recorded data are never changed here: only the title
and description, and deleting moves a file to .trash/. Replay is a request to the
state manager with the recording's id, allowed from PREP_POSE in AUTO.
"""

from __future__ import annotations

import time
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QFileSystemWatcher, Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from remibot_console import teach_recording as tr

from ..backend.base import StateBackend, SystemStateSnapshot
from .widgets.trajectory_plot import TrajectoryPlot
from ..config import JOINTS

JOINT_LABELS = tuple(JOINTS)  # J1..J5 or J1..J6, from the arm configuration
NEW_RECORDING_SEC = 60.0      # a file this young after recording stopped gets the name prompt
SHOWN_EVENTS = {"CATCH": "catch", "HOLD": "hold", "LOST": "lost", "FAULT": "fault"}


def created_text(entry: tr.LibraryEntry) -> str:
    try:
        return datetime.fromisoformat(entry.created).strftime("%d %b %H:%M")
    except ValueError:
        return entry.created or "-"


class InfoDialog(QDialog):
    """Title and description of a recording."""

    def __init__(self, entry: tr.LibraryEntry, new: bool, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Name the new recording" if new else "Title and description")
        self.setMinimumWidth(460)
        layout = QVBoxLayout(self)
        if new:
            hint = QLabel(f"Saved as {entry.name}. Give it a title for the library; "
                          "the recorded data stay as they are.")
            hint.setWordWrap(True)
            hint.setObjectName("Muted")
            layout.addWidget(hint)
        form = QFormLayout()
        self.title_edit = QLineEdit(entry.title)
        self.title_edit.setMaxLength(tr.TITLE_MAX)
        self.title_edit.setPlaceholderText("e.g. stir once, clockwise")
        self.description_edit = QPlainTextEdit(entry.description)
        self.description_edit.setPlaceholderText("What was demonstrated, set-up, anything to remember")
        self.description_edit.setFixedHeight(90)
        form.addRow("Title", self.title_edit)
        form.addRow("Description", self.description_edit)
        layout.addLayout(form)
        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.title_edit.setFocus()

    def values(self) -> tuple:
        return self.title_edit.text(), self.description_edit.toPlainText()


class TrajectoryLibraryPanel(QWidget):
    edit_requested = Signal(str)       # recording name, for the editor tab

    def __init__(self, state_backend: StateBackend | None = None,
                 directory: Path | None = None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.state_backend = state_backend
        self.directory = Path(directory) if directory is not None else tr.TEACH_DIR
        self.entries: list = []
        self.snapshot: SystemStateSnapshot | None = None
        self.selected: tr.Recording | None = None
        self.replay_ok = False
        self._cache: dict = {}
        self._was_recording = False
        self._recording_stopped_at: float | None = None
        self.ask_for_title = True          # tests switch the modal prompt off
        self._replay = None                 # (name, first, last, duration, started, lead_in)
        self._replay_timer = QTimer(self)
        self._replay_timer.setInterval(40)
        self._replay_timer.timeout.connect(self._sweep)
        self.clock = time.monotonic
        self.editor_available = False

        layout = QHBoxLayout(self)
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_list())
        splitter.addWidget(self._build_details())
        splitter.setStretchFactor(0, 2)
        splitter.setStretchFactor(1, 3)
        splitter.setSizes([560, 900])
        layout.addWidget(splitter)

        self.watcher = QFileSystemWatcher(self)
        self.watcher.directoryChanged.connect(lambda _path: self._refresh_soon.start())
        self._refresh_soon = QTimer(self)
        self._refresh_soon.setSingleShot(True)
        self._refresh_soon.setInterval(300)
        self._refresh_soon.timeout.connect(self.refresh)
        if state_backend is not None:
            state_backend.subscribe_state(self.update_state)
            state_backend.subscribe_request_result(self._show_result)
        self.refresh()

    # --- layout ------------------------------------------------------------------

    def _build_list(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("Panel")
        layout = QVBoxLayout(frame)
        header = QHBoxLayout()
        title = QLabel("Trajectory Library")
        title.setObjectName("SectionTitle")
        header.addWidget(title)
        header.addStretch(1)
        self.refresh_button = QPushButton("Refresh")
        self.refresh_button.clicked.connect(self.refresh)
        header.addWidget(self.refresh_button)
        layout.addLayout(header)
        self.folder_label = QLabel(str(self.directory))
        self.folder_label.setObjectName("Muted")
        layout.addWidget(self.folder_label)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Title", "Recorded", "Duration", "Samples"])
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        for column in (1, 2, 3):
            self.table.horizontalHeader().setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setAlternatingRowColors(True)
        self.table.itemSelectionChanged.connect(self._selection_changed)
        self.table.itemDoubleClicked.connect(lambda _item: self.edit_info())
        layout.addWidget(self.table, 1)
        return frame

    def _build_details(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("Panel")
        layout = QVBoxLayout(frame)
        self.title_label = QLabel("No recording selected")
        self.title_label.setObjectName("SectionTitle")
        layout.addWidget(self.title_label)
        self.description_label = QLabel("")
        self.description_label.setWordWrap(True)
        self.description_label.setObjectName("Muted")
        layout.addWidget(self.description_label)

        grid = QGridLayout()
        self.info = {}
        for row, (key, text) in enumerate((("id", "Id"), ("created", "Recorded"),
                                           ("length", "Length"), ("data", "Data"),
                                           ("events", "Events"), ("replay", "Replay"))):
            name = QLabel(text)
            name.setObjectName("Muted")
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextSelectableByMouse)
            value.setWordWrap(True)
            grid.addWidget(name, row, 0, Qt.AlignTop)
            grid.addWidget(value, row, 1)
            self.info[key] = value
        grid.setColumnStretch(1, 1)
        layout.addLayout(grid)

        self.plot = TrajectoryPlot()
        layout.addWidget(self.plot, 1)

        buttons = QHBoxLayout()
        self.edit_button = QPushButton("Title and Description…")
        self.edit_button.clicked.connect(self.edit_info)
        self.open_editor_button = QPushButton("Edit Trajectory…")
        self.open_editor_button.setToolTip("Open in the Trajectory Editor; saving there makes a new version.")
        self.open_editor_button.clicked.connect(self._request_edit)
        self.open_editor_button.setVisible(False)
        self.delete_button = QPushButton("Move to Trash…")
        self.delete_button.clicked.connect(self.delete_selected)
        self.preview_button = QPushButton("Preview in RViz")
        self.preview_button.setToolTip("Plays the replay once in RViz (MotionPlanning, Planned Path). "
                                       "The arm does not move.")
        self.preview_button.clicked.connect(self.preview_selected)
        self.replay_button = QPushButton("Replay")
        self.replay_button.clicked.connect(self.replay_selected)
        buttons.addWidget(self.edit_button)
        buttons.addWidget(self.open_editor_button)
        buttons.addWidget(self.delete_button)
        buttons.addStretch(1)
        buttons.addWidget(self.preview_button)
        buttons.addWidget(self.replay_button)
        layout.addLayout(buttons)
        self.result_label = QLabel("")
        self.result_label.setWordWrap(True)
        self.result_label.setObjectName("Muted")
        layout.addWidget(self.result_label)
        return frame

    # --- data --------------------------------------------------------------------

    def refresh(self) -> None:
        keep = self.selected_entry().name if self.selected_entry() else None
        self.entries = tr.list_library(self.directory)
        if self.directory.is_dir() and str(self.directory) not in self.watcher.directories():
            self.watcher.addPath(str(self.directory))
        self.table.blockSignals(True)
        self.table.setRowCount(len(self.entries))
        row_to_select = None
        for row, entry in enumerate(self.entries):
            values = ([entry.name, "-", "-", "unreadable"] if entry.error else
                      [entry.label, created_text(entry), f"{entry.duration:.1f} s", str(entry.samples)])
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column == 0:
                    item.setData(Qt.UserRole, entry.name)
                    item.setToolTip(entry.error or entry.description or entry.name)
                if column in (2, 3):
                    item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.table.setItem(row, column, item)
            if entry.name == keep:
                row_to_select = row
        self.table.blockSignals(False)
        if row_to_select is None and self.entries:
            row_to_select = 0
        if row_to_select is not None:
            self.table.selectRow(row_to_select)
        self._selection_changed()
        self._maybe_ask_for_title()

    def selected_entry(self) -> tr.LibraryEntry | None:
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        if not rows or rows[0].row() >= len(self.entries):
            return None
        return self.entries[rows[0].row()]

    def _load(self, entry: tr.LibraryEntry) -> tr.Recording:
        key = (str(entry.path), entry.path.stat().st_mtime_ns)
        if key not in self._cache:
            self._cache = {key: tr.load_recording(entry.path)}   # keep one: files can be MBs
        return self._cache[key]

    def _selection_changed(self) -> None:
        entry = self.selected_entry()
        self.selected, self.replay_ok = None, False
        if entry is None:
            self.title_label.setText("No recording selected" if self.entries else
                                     "No recordings yet: Enter Teaching, then Start Recording")
            self.description_label.setText("")
            for value in self.info.values():
                value.setText("-")
            self.plot.clear("No recording selected" if self.entries else "Library is empty")
        elif entry.error:
            self.title_label.setText(entry.name)
            self.description_label.setText("")
            self.plot.clear("Cannot read this file")
            for value in self.info.values():
                value.setText("-")
            self.info["replay"].setText(entry.error)
        else:
            try:
                rec = self._load(entry)
            except (tr.RecordingError, OSError) as exc:
                self.plot.clear("Cannot read this file")
                self.info["replay"].setText(str(exc))
            else:
                self._show(entry, rec)
        self._update_buttons()

    def _show(self, entry: tr.LibraryEntry, rec: tr.Recording) -> None:
        self.selected = rec
        self.title_label.setText(rec.label)
        self.description_label.setText(rec.description or "No description")
        source = rec.meta.get("derived_from") if isinstance(rec.meta, dict) else None
        edits = rec.meta.get("edits") if isinstance(rec.meta, dict) else None
        self.info["id"].setText(rec.name + (f" (edited from {source}, {len(edits or [])} edits)" if source else ""))
        self.info["created"].setText(rec.created.replace("T", " ") or "-")
        self.info["length"].setText(f"{rec.duration:.1f} s, {len(rec.times)} samples"
                                    + (f" at {rec.rate_hz:g} Hz" if rec.rate_hz else ""))
        channels = ["angles"]
        if rec.velocities is not None:
            channels.append("velocities")
        if rec.torques is not None:
            channels.append("torques")
        self.info["data"].setText(", ".join(channels) + f" (format {entry.format})")
        counts: dict = {}
        for _t, phase, _detail in rec.events:
            counts[phase] = counts.get(phase, 0) + 1
        self.info["events"].setText(", ".join(f"{n} × {SHOWN_EVENTS.get(p, p.lower())}"
                                              for p, n in counts.items()) or "none")
        ok, note, _duration = tr.check_replay(rec)
        self.replay_ok = ok
        self.info["replay"].setText(note if ok else f"not possible: {note}")
        markers = [(t, SHOWN_EVENTS[p]) for t, p, _d in rec.events if p in SHOWN_EVENTS]
        self.plot.set_trajectory(rec.times, rec.positions, [f"{j} (°)" for j in JOINT_LABELS], markers)

    # --- state -------------------------------------------------------------------

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        previous = self.snapshot
        self.snapshot = snapshot
        self._follow_replay(previous, snapshot)
        if self._was_recording and not snapshot.teach_recording:
            self._recording_stopped_at = time.time()
            self._refresh_soon.start()
        self._was_recording = snapshot.teach_recording
        self._update_buttons()

    # --- replay cursor -------------------------------------------------------------

    def _follow_replay(self, previous, snapshot: SystemStateSnapshot) -> None:
        """Sweep a time line over the plot while the replay trajectory runs. The state
        manager says when the trajectory goal goes out (phase REPLAY_RUN); the cursor
        maps that clock back onto the recording, so it starts after the still start
        and the lead-in and moves at the replay's (possibly slowed) pace."""
        running = snapshot.layer3_state == "REPLAYING" and snapshot.operation_phase == "REPLAY_RUN"
        was = previous is not None and previous.layer3_state == "REPLAYING" and previous.operation_phase == "REPLAY_RUN"
        if running and not was and snapshot.replay_name:
            self.start_replay_cursor(snapshot.replay_name, snapshot.replay_lead_in)
        elif not running and self._replay is not None:
            self.stop_replay_cursor()

    def start_replay_cursor(self, name: str, lead_in: float = 0.0) -> bool:
        entry = next((e for e in self.entries if e.name == name), None)
        if entry is None:
            self.refresh()
            entry = next((e for e in self.entries if e.name == name), None)
        if entry is None or entry.error:
            return False
        if self.selected_entry() is None or self.selected_entry().name != name:
            self.select(name)
        try:
            first, last, duration = tr.replay_timing(self._load(entry))
        except (tr.RecordingError, OSError):
            return False
        self._replay = (name, first, last, duration, self.clock(), lead_in)
        self._replay_timer.start()
        self._sweep()
        return True

    def stop_replay_cursor(self) -> None:
        self._replay = None
        self._replay_timer.stop()
        self.plot.set_cursor(None)

    def replay_position(self) -> float | None:
        """Where the replay is, on the recording's time axis."""
        if self._replay is None:
            return None
        _name, first, last, duration, started, lead_in = self._replay
        played = max(0.0, self.clock() - started - lead_in)
        if duration <= 0:
            return last
        return min(last, first + played * (last - first) / duration)

    def _sweep(self) -> None:
        if self._replay is None:
            return
        name, first, last, duration, started, lead_in = self._replay
        shown = self.selected_entry()
        if shown is None or shown.name != name:     # another recording is on display
            self.plot.set_cursor(None)
            return
        played = max(0.0, self.clock() - started - lead_in)
        self.plot.set_cursor(self.replay_position(), f"replaying {min(played, duration):.1f} / {duration:.1f} s")

    def can_replay(self) -> bool:
        s = self.snapshot
        return (s is not None and s.layer2_state == "READY" and s.layer3_state == "PREP_POSE"
                and not s.off_pose
                and s.mode == "AUTO" and not s.emergency_stop)

    def _update_buttons(self) -> None:
        entry = self.selected_entry()
        usable = entry is not None and not entry.error
        self.edit_button.setEnabled(usable)
        self.open_editor_button.setEnabled(usable)
        self.delete_button.setEnabled(entry is not None)
        replayable = usable and self.replay_ok and self.state_backend is not None
        self.preview_button.setEnabled(replayable)
        self.replay_button.setEnabled(replayable and self.can_replay())
        if replayable and not self.can_replay():
            self.replay_button.setToolTip("Replay starts from PREP_POSE in AUTO mode.")
        else:
            self.replay_button.setToolTip("Move from PREP_POSE to the start, replay, return to PREP_POSE.")

    def _maybe_ask_for_title(self) -> None:
        stopped = self._recording_stopped_at
        if stopped is None or not self.entries:
            return
        newest = self.entries[0]
        try:
            fresh = newest.path.stat().st_mtime >= stopped - NEW_RECORDING_SEC
        except OSError:
            fresh = False
        if not fresh or newest.error or newest.title:
            return
        self._recording_stopped_at = None
        self.table.selectRow(0)
        if self.ask_for_title:
            self.edit_info(new=True)

    # --- actions -----------------------------------------------------------------

    def set_editor_available(self, available: bool) -> None:
        self.editor_available = available
        self.open_editor_button.setVisible(available)

    def select(self, name: str) -> None:
        for row, entry in enumerate(self.entries):
            if entry.name == name:
                self.table.selectRow(row)
                return

    def _request_edit(self) -> None:
        entry = self.selected_entry()
        if entry is not None and not entry.error and self.editor_available:
            self.edit_requested.emit(entry.name)

    def edit_info(self, new: bool = False) -> None:
        entry = self.selected_entry()
        if entry is None or entry.error:
            return
        dialog = InfoDialog(entry, new, self)
        if dialog.exec() != QDialog.Accepted:
            return
        title, description = dialog.values()
        self.apply_info(entry.name, title, description)

    def apply_info(self, name: str, title: str, description: str) -> bool:
        try:
            tr.update_info(name, title=title, description=description, directory=self.directory)
        except (tr.RecordingError, OSError) as exc:
            self._show_result(False, str(exc))
            return False
        self._show_result(True, "saved title and description")
        self.refresh()
        return True

    def delete_selected(self) -> None:
        entry = self.selected_entry()
        if entry is None:
            return
        answer = QMessageBox.question(
            self, "Move to trash",
            f"Move “{entry.label}” to {self.directory / tr.TRASH}? It can be moved back by hand.",
            QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
        if answer == QMessageBox.Yes:
            self.delete(entry.name)

    def delete(self, name: str) -> bool:
        try:
            target = tr.delete_recording(name, self.directory)
        except (tr.RecordingError, OSError) as exc:
            self._show_result(False, str(exc))
            return False
        self._show_result(True, f"moved to {target.parent.name}/{target.name}")
        self.refresh()
        return True

    def preview_selected(self) -> bool:
        """Show the replay of the selected recording in RViz; the arm does not move."""
        if self.selected is None or self.state_backend is None:
            return False
        try:
            points = tr.replay_points(self.selected)
        except tr.RecordingError as exc:
            self._show_result(False, str(exc))
            return False
        ok, message = self.state_backend.preview_trajectory(
            list(tr.JOINTS), [t for t, _ in points], [q for _, q in points])
        self._show_result(ok, message)
        return ok

    def replay_selected(self) -> None:
        entry = self.selected_entry()
        if entry is None or self.state_backend is None:
            return
        accepted, reason = self.state_backend.request_transition("REPLAYING", name=entry.name)
        self._show_result(accepted, reason)

    def _show_result(self, accepted: bool, reason: str) -> None:
        self.result_label.setText(("" if accepted else "Rejected: ") + reason)
