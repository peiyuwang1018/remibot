"""Trajectory editor tab: turn a taught recording into a clean version for the library.

The recording itself is never changed. Edits are a list of operations on the raw
recording (trim, cut, shorten pauses, freeze a joint, smooth, change speed), shown
live on per-joint lanes; the result is resampled, slowed if needed to the replay speed
limit and checked against the drive limits. Saving writes a new library file
<recording>_vN whose meta keeps the source and the edit list, so a saved version
reopens on its raw recording with its edits and can be edited further.

The console can start without this tab (--no-editor, or REMIBOT_EDITOR=0), which
leaves recording, the library and replay as they are.
"""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
from pathlib import Path

from PySide6.QtCore import QProcess, Qt, Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from remibot_console import teach_recording as tr
from remibot_console import trajectory_edit as te

from .widgets.trajectory_lanes import TrajectoryLanes
from ..config import JOINTS

JOINT_LABELS = tuple(JOINTS)  # J1..J5 or J1..J6, from the arm configuration
SHOWN_EVENTS = {"CATCH": "catch", "HOLD": "hold", "LOST": "lost", "FAULT": "fault"}
LEVEL_STYLE = {"error": ("#c0392b", "Error"), "warning": ("#b7791f", "Warning"), "info": ("#6b7280", "Note")}
COLLISION_SCRIPT = "trajectory_collision_check.py"


def find_collision_script() -> Path | None:
    candidates = []
    if os.environ.get("REMIBOT_WS"):
        candidates.append(Path(os.environ["REMIBOT_WS"]) / "scripts" / COLLISION_SCRIPT)
    candidates.append(Path.home() / "kitchen_arm_ws" / "scripts" / COLLISION_SCRIPT)
    candidates.extend(parent / "scripts" / COLLISION_SCRIPT for parent in Path(__file__).resolve().parents)
    return next((c for c in candidates if c.is_file()), None)


def spin(lo: float, hi: float, value: float, step: float, decimals: int, suffix: str) -> QDoubleSpinBox:
    box = QDoubleSpinBox()
    box.setRange(lo, hi)
    box.setDecimals(decimals)
    box.setSingleStep(step)
    box.setValue(value)
    box.setSuffix(suffix)
    box.setKeyboardTracking(False)
    return box


def section(title: str) -> QLabel:
    label = QLabel(title)
    label.setObjectName("SectionTitle")
    return label


class TrajectoryEditorPanel(QWidget):
    saved = Signal(str)          # name of the new library file

    def __init__(self, directory: Path | None = None, preview=None, parent: QWidget | None = None) -> None:
        """preview: callable(joint_names, times, positions) -> (ok, message), usually the
        state backend's preview_trajectory; None hides the RViz preview."""
        super().__init__(parent)
        self.preview = preview
        self.directory = Path(directory) if directory is not None else tr.TEACH_DIR
        self.source: tr.Recording | None = None      # raw recording the edits apply to
        self.opened_name = ""
        self.base: te.Track | None = None
        self.ops: list = []
        self.track: te.Track | None = None
        self.previous: te.Track | None = None
        self.result: te.Result | None = None
        self.error = ""
        self.dirty = False
        self.confirm_discard = True                  # tests switch the modal prompt off
        self.collision_script = find_collision_script()
        self.process: QProcess | None = None
        self._collision_file: Path | None = None

        layout = QHBoxLayout(self)
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_main())
        side_panel = self._build_side()
        side = QScrollArea()
        side.setWidget(side_panel)
        side.setWidgetResizable(True)
        side.setFrameShape(QFrame.NoFrame)
        side.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        side.setMinimumWidth(side_panel.minimumSizeHint().width() + 16)
        splitter.addWidget(side)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([1000, 420])
        layout.addWidget(splitter)
        self.refresh_sources()
        self._update_all()

    # --- layout ------------------------------------------------------------------

    def _build_main(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("Panel")
        layout = QVBoxLayout(frame)
        header = QHBoxLayout()
        header.addWidget(section("Trajectory Editor"))
        header.addStretch(1)
        self.source_combo = QComboBox()
        self.source_combo.setMinimumWidth(320)
        self.source_combo.setToolTip("Recordings and edited versions in the library")
        self.open_button = QPushButton("Open")
        self.open_button.clicked.connect(self._open_from_combo)
        header.addWidget(self.source_combo)
        header.addWidget(self.open_button)
        layout.addLayout(header)
        self.source_label = QLabel("Open a recording from the list, or use Edit… in the Trajectories tab.")
        self.source_label.setObjectName("Muted")
        self.source_label.setWordWrap(True)
        layout.addWidget(self.source_label)

        self.lanes = TrajectoryLanes(JOINT_LABELS)
        self.lanes.selection_changed.connect(self._selection_from_lanes)
        layout.addWidget(self.lanes, 1)

        row = QHBoxLayout()
        hint = QLabel("Selection")
        hint.setObjectName("Muted")
        row.addWidget(hint)
        self.sel_start = spin(0.0, 1e5, 0.0, 0.1, 2, " s")
        self.sel_end = spin(0.0, 1e5, 0.0, 0.1, 2, " s")
        self.sel_start.valueChanged.connect(self._selection_from_spins)
        self.sel_end.valueChanged.connect(self._selection_from_spins)
        row.addWidget(self.sel_start)
        row.addWidget(QLabel("to"))
        row.addWidget(self.sel_end)
        self.keep_button = QPushButton("Keep Only Selection")
        self.keep_button.setToolTip("Trim: drop everything before and after the selection.")
        self.keep_button.clicked.connect(self.keep_selection)
        self.cut_button = QPushButton("Cut Out Selection")
        self.cut_button.setToolTip("Remove the selection and join both sides with a smooth move "
                                   "within the replay speed limits.")
        self.cut_button.clicked.connect(self.cut_selection)
        self.clear_sel_button = QPushButton("Clear")
        self.clear_sel_button.clicked.connect(lambda: self.lanes.set_selection(None))
        row.addStretch(1)
        row.addWidget(self.keep_button)
        row.addWidget(self.cut_button)
        row.addWidget(self.clear_sel_button)
        layout.addLayout(row)
        drag_hint = QLabel("Drag across the lanes to select a time range; hover to read the angles. "
                           "Grey lines show the trajectory before the last edit.")
        drag_hint.setObjectName("Muted")
        drag_hint.setWordWrap(True)
        layout.addWidget(drag_hint)
        return frame

    def _build_side(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("Panel")
        layout = QVBoxLayout(frame)

        layout.addWidget(section("Tools"))
        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        self.pause_min = spin(0.2, 10.0, 0.6, 0.1, 1, " s")
        self.pause_keep = spin(0.0, 2.0, 0.2, 0.1, 1, " s")
        self.pause_button = QPushButton("Shorten Pauses")
        self.pause_button.setToolTip("Every stretch where all joints stand still for at least "
                                     "the first value is shortened to the second.")
        self.pause_button.clicked.connect(self.shorten_pauses)
        grid.addWidget(QLabel("Pauses ≥"), 0, 0)
        grid.addWidget(self.pause_min, 0, 1)
        grid.addWidget(QLabel("→"), 0, 2)
        grid.addWidget(self.pause_keep, 0, 3)
        grid.addWidget(self.pause_button, 0, 4)
        self.smooth_ms = spin(10.0, 500.0, 50.0, 10.0, 0, " ms")
        self.smooth_button = QPushButton("Smooth")
        self.smooth_button.setToolTip("Gaussian smoothing of all angles; first and last pose stay.")
        self.smooth_button.clicked.connect(self.smooth)
        grid.addWidget(QLabel("Smoothing σ"), 1, 0)
        grid.addWidget(self.smooth_ms, 1, 1, 1, 3)
        grid.addWidget(self.smooth_button, 1, 4)
        self.speed_factor = spin(0.1, 4.0, 1.0, 0.1, 2, " ×")
        self.speed_button = QPushButton("Set Speed")
        self.speed_button.setToolTip("Play faster (> 1) or slower (< 1). The replay speed limit "
                                     "still applies: a version is never faster than it allows.")
        self.speed_button.clicked.connect(self.change_speed)
        grid.addWidget(QLabel("Speed"), 2, 0)
        grid.addWidget(self.speed_factor, 2, 1, 1, 3)
        grid.addWidget(self.speed_button, 2, 4)
        self.freeze_joint = QComboBox()
        self.freeze_joint.addItems(JOINT_LABELS)
        self.freeze_button = QPushButton("Freeze Joint")
        self.freeze_button.setToolTip("The joint stays at its first angle for the whole trajectory.")
        self.freeze_button.clicked.connect(self.freeze)
        grid.addWidget(QLabel("Joint"), 3, 0)
        grid.addWidget(self.freeze_joint, 3, 1, 1, 3)
        grid.addWidget(self.freeze_button, 3, 4)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        layout.addLayout(grid)

        layout.addWidget(section("Edits"))
        self.ops_list = QListWidget()
        self.ops_list.setMaximumHeight(120)
        self.ops_list.setSelectionMode(QAbstractItemView.NoSelection)
        layout.addWidget(self.ops_list)
        ops_row = QHBoxLayout()
        self.undo_button = QPushButton("Undo Last")
        self.undo_button.clicked.connect(self.undo)
        self.reset_button = QPushButton("Reset")
        self.reset_button.clicked.connect(self.reset)
        ops_row.addWidget(self.undo_button)
        ops_row.addWidget(self.reset_button)
        ops_row.addStretch(1)
        layout.addLayout(ops_row)

        layout.addWidget(section("Result"))
        self.summary_label = QLabel("-")
        self.summary_label.setWordWrap(True)
        layout.addWidget(self.summary_label)
        self.peaks = QTableWidget(len(JOINT_LABELS), 4)
        self.peaks.setHorizontalHeaderLabels(["Joint", "Range", "Max speed", "Max accel."])
        self.peaks.verticalHeader().setVisible(False)
        self.peaks.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.peaks.setSelectionMode(QAbstractItemView.NoSelection)
        self.peaks.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.peaks.setFixedHeight(self.peaks.horizontalHeader().sizeHint().height()
                                  + 5 * self.peaks.verticalHeader().defaultSectionSize() + 4)
        layout.addWidget(self.peaks)
        self.issues_label = QLabel("")
        self.issues_label.setWordWrap(True)
        self.issues_label.setTextFormat(Qt.RichText)
        layout.addWidget(self.issues_label)
        coll_row = QHBoxLayout()
        self.preview_button = QPushButton("Preview in RViz")
        self.preview_button.setToolTip("Plays the version once in RViz (MotionPlanning, Planned Path) "
                                       "at replay speed. The arm does not move.")
        self.preview_button.clicked.connect(self.preview_in_rviz)
        self.preview_button.setVisible(self.preview is not None)
        self.collision_button = QPushButton("Check Self-Collision")
        self.collision_button.clicked.connect(self.check_collisions)
        coll_row.addWidget(self.preview_button)
        coll_row.addWidget(self.collision_button)
        coll_row.addStretch(1)
        layout.addLayout(coll_row)
        self.preview_label = QLabel("")
        self.preview_label.setWordWrap(True)
        self.preview_label.setObjectName("Muted")
        layout.addWidget(self.preview_label)
        self.collision_label = QLabel("")
        self.collision_label.setWordWrap(True)
        self.collision_label.setObjectName("Muted")
        layout.addWidget(self.collision_label)

        layout.addWidget(section("Save"))
        form = QFormLayout()
        self.title_edit = QLineEdit()
        self.title_edit.setMaxLength(tr.TITLE_MAX)
        self.description_edit = QPlainTextEdit()
        self.description_edit.setFixedHeight(60)
        form.addRow("Title", self.title_edit)
        form.addRow("Description", self.description_edit)
        layout.addLayout(form)
        save_row = QHBoxLayout()
        save_row.addStretch(1)
        self.save_button = QPushButton("Save as New Version")
        self.save_button.setToolTip("Writes <recording>_vN to the library; the recording stays as it is.")
        self.save_button.clicked.connect(self.save)
        save_row.addWidget(self.save_button)
        layout.addLayout(save_row)
        self.status_label = QLabel("")
        self.status_label.setWordWrap(True)
        self.status_label.setObjectName("Muted")
        layout.addWidget(self.status_label)
        layout.addStretch(1)
        return frame

    # --- sources -----------------------------------------------------------------

    def refresh_sources(self) -> None:
        current = self.source_combo.currentData()
        self.source_combo.blockSignals(True)
        self.source_combo.clear()
        for entry in tr.list_library(self.directory):
            if entry.error:
                continue
            text = entry.name if entry.label == entry.name else f"{entry.label}  ·  {entry.name}"
            self.source_combo.addItem(text, entry.name)
        index = self.source_combo.findData(current)
        if index >= 0:
            self.source_combo.setCurrentIndex(index)
        self.source_combo.blockSignals(False)
        self.open_button.setEnabled(self.source_combo.count() > 0)

    def _open_from_combo(self) -> None:
        name = self.source_combo.currentData()
        if name:
            self.open_recording(name)

    def open_recording(self, name: str) -> bool:
        if self.dirty and self.confirm_discard:
            answer = QMessageBox.question(self, "Discard edits",
                                          "The current edits are not saved. Discard them?",
                                          QMessageBox.Discard | QMessageBox.Cancel, QMessageBox.Cancel)
            if answer != QMessageBox.Discard:
                return False
        try:
            opened = tr.load_recording(tr.resolve_recording(name, self.directory))
            root, ops = te.root_and_ops(opened, self.directory)
            base = te.from_recording(root)
        except (tr.RecordingError, OSError, ValueError) as exc:
            self._status(f"Cannot open {name}: {exc}")
            return False
        self.source, self.base, self.ops, self.opened_name = root, base, ops, opened.name
        self.previous = None
        self.dirty = False
        if opened.name != root.name:
            self.title_edit.setText(opened.title)
            self.description_edit.setPlainText(opened.description)
            where = f"Edited version {opened.name} of “{root.label}” ({root.name}), reopened with its {len(ops)} edits."
        else:
            self.title_edit.setText(f"{root.label} (edited)"[:tr.TITLE_MAX])
            self.description_edit.setPlainText(root.description)
            where = f"Recording “{root.label}” ({root.name}), {root.duration:.1f} s."
        self.source_label.setText(where + " The recording itself is never changed.")
        self.refresh_sources()
        index = self.source_combo.findData(opened.name)
        if index >= 0:
            self.source_combo.setCurrentIndex(index)
        self.lanes.cursor = None
        self.lanes.set_selection(None)
        self._recompute()
        self._update_all()
        self._status("")
        return True

    # --- edits -------------------------------------------------------------------

    def selection(self) -> tuple | None:
        return self.lanes.selection

    def push(self, op: dict) -> bool:
        if self.base is None:
            return False
        before = self.track
        self.ops.append(op)
        if not self._recompute():
            self.ops.pop()
            self._recompute()
            return False
        self.previous = before
        self.dirty = True
        self.lanes.set_selection(None)
        self._update_all()
        return True

    def keep_selection(self) -> None:
        sel = self.selection()
        if sel:
            self.push({"op": "trim", "start": round(sel[0], 3), "end": round(sel[1], 3)})

    def cut_selection(self) -> None:
        sel = self.selection()
        if sel:
            self.push({"op": "cut", "start": round(sel[0], 3), "end": round(sel[1], 3)})

    def shorten_pauses(self) -> None:
        self.push({"op": "cut_pauses", "min": round(self.pause_min.value(), 2),
                   "keep": round(self.pause_keep.value(), 2), "speed": 0.03})

    def smooth(self) -> None:
        self.push({"op": "smooth", "sigma": round(self.smooth_ms.value() / 1000.0, 3)})

    def change_speed(self) -> None:
        self.push({"op": "speed", "factor": round(self.speed_factor.value(), 3)})

    def freeze(self) -> None:
        self.push({"op": "freeze", "joint": self.freeze_joint.currentIndex()})

    def undo(self) -> None:
        if self.ops:
            self.ops.pop()
            self.previous = self.track
            self.dirty = True
            self._recompute()
            self._update_all()

    def reset(self) -> None:
        if self.ops:
            self.ops = []
            self.previous = self.track
            self.dirty = True
            self._recompute()
            self._update_all()

    def _recompute(self) -> bool:
        self.error = ""
        self._collision_done("")
        if hasattr(self, "preview_label"):
            self.preview_label.setText("")
        if self.base is None:
            self.track = self.result = None
            return True
        try:
            self.track = te.apply(self.base, self.ops)
            self.result = te.finalize(self.track)
        except te.EditError as exc:
            self.error = str(exc)
            self._status(f"Not applied: {exc}")
            return False
        self._show_track()
        return True

    # --- display -----------------------------------------------------------------

    def _show_track(self) -> None:
        if self.track is None:
            self.lanes.clear("Open a recording to edit it")
            return
        frozen = {int(op["joint"]) for op in self.ops if op.get("op") == "freeze"}
        markers = [(t, SHOWN_EVENTS[p]) for t, p, _d in self.track.events if p in SHOWN_EVENTS]
        ghost = None
        if self.previous is not None and abs(self.previous.duration - self.track.duration) < 1e-3:
            ghost = (self.previous.t, self.previous.q)
        self.lanes.set_track(self.track.t, self.track.q, frozen, markers, ghost)

    def _update_all(self) -> None:
        has = self.base is not None
        sel = self.selection() is not None
        self.ops_list.clear()
        for op in self.ops:
            self.ops_list.addItem(te.describe(op))
        if has and not self.ops:
            self.ops_list.addItem("No edits yet: the raw recording, resampled")
        for w in (self.pause_button, self.smooth_button, self.speed_button, self.freeze_button):
            w.setEnabled(has)
        self.keep_button.setEnabled(has and sel)
        self.cut_button.setEnabled(has and sel)
        self.clear_sel_button.setEnabled(sel)
        self.undo_button.setEnabled(bool(self.ops))
        self.reset_button.setEnabled(bool(self.ops))
        ok = has and self.result is not None and self.result.ok
        self.save_button.setEnabled(ok)
        self.save_button.setToolTip("Writes <recording>_vN to the library; the recording stays as it is."
                                    if ok else "Fix the errors listed under Result first.")
        self.preview_button.setEnabled(has and self.result is not None and self.preview is not None)
        self.collision_button.setEnabled(has and self.result is not None and self.collision_script is not None
                                         and self.process is None)
        if self.collision_script is None:
            self.collision_button.setToolTip(f"scripts/{COLLISION_SCRIPT} not found "
                                             "(looked in $REMIBOT_WS and ~/kitchen_arm_ws).")
        self._show_result()

    def _show_result(self) -> None:
        r = self.result
        if r is None or self.source is None:
            self.summary_label.setText("-")
            self.issues_label.setText("")
            for row in range(self.peaks.rowCount()):
                for column in range(4):
                    self.peaks.setItem(row, column, QTableWidgetItem("" if column else JOINT_LABELS[row]))
            return
        raw = self.base.duration
        edited = self.track.duration
        text = (f"Recording {raw:.1f} s → edited {edited:.1f} s → replays in "
                f"<b>{r.track.duration:.1f} s</b>")
        if r.slowed > 1.0 + 1e-6:
            text += f" (slowed × {r.slowed:.2f} to the replay speed limit)"
        self.summary_label.setText(text)
        q = r.track.q
        for k, name in enumerate(JOINT_LABELS):
            lo, hi = math.degrees(float(q[:, k].min())), math.degrees(float(q[:, k].max()))
            values = [name, f"{lo:.1f}…{hi:.1f}°", f"{math.degrees(r.peak_speed[k]):.0f}°/s",
                      f"{math.degrees(r.peak_accel[k]):.0f}°/s²"]
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column:
                    item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.peaks.setItem(k, column, item)
        issues = [i for i in r.issues if i[0] != "info"]     # the slow-down is in the summary
        if not issues:
            self.issues_label.setText("<span style='color:#1e8e5a'>✓ Within the drive limits, no jumps, "
                                      "ends at rest.</span>")
            return
        rows = []
        for level, message in sorted(issues, key=lambda i: ("error", "warning", "info").index(i[0])):
            colour, word = LEVEL_STYLE.get(level, ("#6b7280", level))
            rows.append(f"<span style='color:{colour}'><b>{word}:</b></span> {message}")
        self.issues_label.setText("<br>".join(rows))

    def _status(self, text: str) -> None:
        self.status_label.setText(text)

    # --- selection ---------------------------------------------------------------

    def _selection_from_lanes(self, a: float, b: float) -> None:
        if b > a >= 0.0:          # a cleared selection leaves the boxes as they were
            for box, value in ((self.sel_start, a), (self.sel_end, b)):
                box.blockSignals(True)
                box.setValue(value)
                box.blockSignals(False)
        self._update_all()

    def _selection_from_spins(self) -> None:
        if self.track is None:
            return
        a, b = self.sel_start.value(), self.sel_end.value()
        self.lanes.set_selection((a, b) if b > a else None)

    # --- RViz preview ------------------------------------------------------------

    def preview_points(self) -> list:
        """What the replay would send: the version through the replay planner (still ends
        trimmed); a version the planner rejects is shown as it is, every 0.05 s."""
        track = self.result.track
        rec = tr.Recording(name=self.opened_name or "preview", path=Path("preview.json"),
                           times=tuple(float(t) for t in track.t),
                           positions=tuple(tuple(float(v) for v in q) for q in track.q))
        try:
            return tr.replay_points(rec)
        except tr.RecordingError:
            coarse = te.resample(track, tr.REPLAY_DT_SEC)
            return [(float(t), tuple(float(v) for v in q)) for t, q in zip(coarse.t, coarse.q)]

    def preview_in_rviz(self) -> bool:
        if self.preview is None or self.result is None:
            return False
        points = self.preview_points()
        ok, message = self.preview(list(tr.JOINTS), [t for t, _ in points], [q for _, q in points])
        note = "" if self.result.ok else " (shown although the checks failed)"
        self.preview_label.setText((message + note) if ok else f"Preview not sent: {message}")
        return ok

    # --- collision check ---------------------------------------------------------

    def check_collisions(self) -> None:
        if self.result is None or self.collision_script is None or self.process is not None:
            return
        handle, path = tempfile.mkstemp(prefix="remibot_edit_", suffix=".json")
        os.close(handle)
        path = Path(path)
        tr.save_recording([(float(t), tuple(q), None, None) for t, q in zip(self.result.track.t, self.result.track.q)],
                          path.parent, name=path.stem)
        self._collision_file = path
        self.process = QProcess(self)
        self.process.finished.connect(self._collision_finished)
        self.process.start(sys.executable, [str(self.collision_script), str(path), "--json"])
        self.collision_label.setText("Checking the URDF meshes along the trajectory…")
        self._update_all()

    def _collision_finished(self, _code: int = 0, _status=None) -> None:
        out = bytes(self.process.readAllStandardOutput()).decode(errors="replace").strip()
        self.process.deleteLater()
        self.process = None
        if self._collision_file is not None:
            self._collision_file.unlink(missing_ok=True)
            self._collision_file = None
        try:
            data = json.loads(out.splitlines()[-1])
        except (ValueError, IndexError):
            data = {"error": out or "the check did not answer"}
        self._collision_done(self.collision_text(data))
        self._update_all()

    @staticmethod
    def collision_text(data: dict) -> str:
        if "error" in data:
            return f"Collision check not possible: {data['error']}"
        rows = data.get("closest", [])
        if not rows:
            return "No link pairs to check."
        worst = rows[0]
        verdict = "Clear" if data.get("ok") else "Too close"
        return (f"{verdict}: closest {worst['pair']} {worst['distance'] * 1000:.0f} mm at {worst['at']:.1f} s "
                f"(margin {data.get('margin', 0.01) * 1000:.0f} mm). Not covered: {data.get('not_covered', '')}.")

    def _collision_done(self, text: str) -> None:
        if hasattr(self, "collision_label"):
            self.collision_label.setText(text)

    # --- save --------------------------------------------------------------------

    def save(self) -> Path | None:
        if self.source is None or self.result is None:
            return None
        title = self.title_edit.text().strip() or f"{self.source.label} (edited)"
        try:
            path = te.save_version(self.source, self.ops, self.result, title,
                                   self.description_edit.toPlainText(), directory=self.directory)
        except (te.EditError, tr.RecordingError, OSError) as exc:
            self._status(f"Not saved: {exc}")
            return None
        self.dirty = False
        self.opened_name = path.stem
        self.refresh_sources()
        self._status(f"Saved as {path.stem} in the library.")
        self.saved.emit(path.stem)
        return path
