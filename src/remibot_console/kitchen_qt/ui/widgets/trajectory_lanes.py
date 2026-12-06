"""Per-joint lanes of a trajectory on one shared time axis, for the trajectory editor.

One lane per joint, each with its own angle scale (degrees), so a small J5 motion is
as readable as a large J1 one. Drag across the lanes to select a time range, click to
place the cursor; hovering shows every joint's angle at that time. An optional ghost
(the trajectory before the last edit) is drawn in grey under the current one.
Dependency-free (QPainter); colours as in TrajectoryPlot.
"""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QWidget

from .trajectory_plot import AXIS, GRID, MARKER, SERIES_COLORS, SURFACE, TEXT, nice_step

GHOST = "#c3c8d0"
SELECTION = QColor(37, 125, 224, 34)
SELECTION_EDGE = "#257de0"
CURSOR = "#374151"
FROZEN = "#9aa1ab"
GUTTER = 70
MAX_POINTS = 1500
DRAG_PX = 4


def thin(times, values, limit: int = MAX_POINTS) -> tuple:
    n = len(times)
    if n <= limit:
        return list(times), list(values)
    k = math.ceil(n / limit)
    idx = list(range(0, n, k))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return [times[i] for i in idx], [values[i] for i in idx]


def interp(times, values, t: float) -> float:
    if not times:
        return 0.0
    if t <= times[0]:
        return values[0]
    if t >= times[-1]:
        return values[-1]
    lo, hi = 0, len(times) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if times[mid] <= t:
            lo = mid
        else:
            hi = mid
    a, b = times[lo], times[hi]
    s = 0.0 if b == a else (t - a) / (b - a)
    return values[lo] + s * (values[hi] - values[lo])


class TrajectoryLanes(QWidget):
    selection_changed = Signal(float, float)     # start, end in s; (-1, -1) = none
    cursor_moved = Signal(float)

    def __init__(self, labels=None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        if labels is None:
            from ...config import JOINTS
            labels = JOINTS
        self.labels = list(labels)
        self.setMinimumHeight(280)
        self.setMouseTracking(True)
        self.times: list = []
        self.lanes: list = []          # per joint: degrees
        self.ghost: tuple | None = None
        self.frozen: set = set()
        self.events: list = []
        self.selection: tuple | None = None
        self.cursor: float | None = None
        self.hover: float | None = None
        self.message = "Open a recording to edit it"
        self._press_x: float | None = None
        self._dragging = False

    # --- data --------------------------------------------------------------------

    def clear(self, message: str) -> None:
        self.times, self.lanes, self.ghost, self.events = [], [], None, []
        self.selection = self.cursor = self.hover = None
        self.message = message
        self.update()

    def set_track(self, times, positions_rad, frozen=(), events=(), ghost=None) -> None:
        times = [float(t) for t in times]
        self.times = times
        self.lanes = []
        for k in range(len(self.labels)):
            t, v = thin(times, [math.degrees(row[k]) for row in positions_rad])
            self.lanes.append((t, v))
        self.ghost = None
        if ghost is not None:
            gt = [float(t) for t in ghost[0]]
            self.ghost = [thin(gt, [math.degrees(row[k]) for row in ghost[1]]) for k in range(len(self.labels))]
        self.frozen = set(frozen)
        self.events = [(float(t), str(label)) for t, label in events]
        self.message = ""
        if self.selection and (self.selection[1] > self.duration or self.selection[0] >= self.duration):
            self.set_selection(None)
        if self.cursor is not None and self.cursor > self.duration:
            self.cursor = None
        self.update()

    @property
    def duration(self) -> float:
        return self.times[-1] - self.times[0] if len(self.times) > 1 else 0.0

    def set_selection(self, selection) -> None:
        if selection is not None:
            a, b = sorted(selection)
            a, b = max(0.0, a), min(self.duration, b)
            selection = (a, b) if b - a > 1e-6 else None
        self.selection = selection
        self.selection_changed.emit(*(selection or (-1.0, -1.0)))
        self.update()

    def values_at(self, t: float) -> list:
        return [interp(lt, lv, t) for lt, lv in self.lanes]

    # --- geometry ----------------------------------------------------------------

    def _plot_rect(self) -> QRectF:
        return QRectF(GUTTER, 8, max(10.0, self.width() - GUTTER - 12), max(10.0, self.height() - 34))

    def _x(self, t: float) -> float:
        r = self._plot_rect()
        span = self.duration or 1.0
        return r.left() + r.width() * (t - (self.times[0] if self.times else 0.0)) / span

    def _t(self, x: float) -> float:
        r = self._plot_rect()
        span = self.duration or 1.0
        return min(self.duration, max(0.0, (x - r.left()) / r.width() * span))

    # --- mouse -------------------------------------------------------------------

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt API
        if event.button() == Qt.LeftButton and self.times:
            self._press_x = event.position().x()
            self._dragging = False

    def mouseMoveEvent(self, event) -> None:  # noqa: N802 - Qt API
        if not self.times:
            return
        x = event.position().x()
        self.hover = self._t(x) if self._plot_rect().contains(event.position()) else None
        if self._press_x is not None and abs(x - self._press_x) > DRAG_PX:
            self._dragging = True
            self.set_selection((self._t(self._press_x), self._t(x)))
        self.update()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802 - Qt API
        if self._press_x is None:
            return
        if not self._dragging:
            self.cursor = self._t(event.position().x())
            self.cursor_moved.emit(self.cursor)
            self.set_selection(None)
        self._press_x = None
        self._dragging = False
        self.update()

    def leaveEvent(self, event) -> None:  # noqa: N802 - Qt API
        self.hover = None
        self.update()
        super().leaveEvent(event)

    # --- painting ----------------------------------------------------------------

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt API
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(SURFACE))
        font = QFont(self.font())
        font.setPointSizeF(max(8.0, font.pointSizeF() - 1))
        p.setFont(font)
        fm = p.fontMetrics()
        r = self._plot_rect()
        if not self.times or not self.lanes:
            p.setPen(QColor(TEXT))
            p.drawText(r, Qt.AlignCenter, self.message)
            return
        n = len(self.lanes)
        gap = 6.0
        lane_h = (r.height() - gap * (n - 1)) / n

        # selection band under everything
        if self.selection:
            a, b = self.selection
            band = QRectF(self._x(a), r.top(), self._x(b) - self._x(a), r.height())
            p.fillRect(band, SELECTION)
            p.setPen(QPen(QColor(SELECTION_EDGE), 1))
            p.drawLine(QPointF(band.left(), r.top()), QPointF(band.left(), r.bottom()))
            p.drawLine(QPointF(band.right(), r.top()), QPointF(band.right(), r.bottom()))

        for k, (lt, lv) in enumerate(self.lanes):
            top = r.top() + k * (lane_h + gap)
            lane = QRectF(r.left(), top, r.width(), lane_h)
            values = list(lv)
            if self.ghost:
                values += self.ghost[k][1]
            lo, hi = min(values), max(values)
            if hi - lo < 4.0:
                mid = (hi + lo) / 2
                lo, hi = mid - 2.0, mid + 2.0
            pad = 0.08 * (hi - lo)
            lo, hi = lo - pad, hi + pad

            def y(v, lane=lane, lo=lo, hi=hi):
                return lane.bottom() - lane.height() * (v - lo) / (hi - lo)

            p.setPen(QPen(QColor(GRID), 1))
            p.drawRect(lane)
            # gutter: joint name and the lane's range
            colour = FROZEN if k in self.frozen else SERIES_COLORS[k % len(SERIES_COLORS)]
            p.fillRect(QRectF(6, top + 4, 3, lane_h - 8), QColor(colour))
            p.setPen(QColor(TEXT))
            name = self.labels[k] + (" (frozen)" if k in self.frozen else "")
            p.drawText(QRectF(14, top, GUTTER - 18, lane_h), Qt.AlignLeft | Qt.AlignVCenter, name)
            p.drawText(QRectF(14, top + 1, GUTTER - 18, fm.height()), Qt.AlignRight | Qt.AlignTop,
                       f"{hi:.0f}°")
            p.drawText(QRectF(14, lane.bottom() - fm.height() - 1, GUTTER - 18, fm.height()),
                       Qt.AlignRight | Qt.AlignBottom, f"{lo:.0f}°")

            if self.ghost:
                gt, gv = self.ghost[k]
                path = QPainterPath(QPointF(self._x(gt[0]), y(gv[0])))
                for tt, vv in zip(gt[1:], gv[1:]):
                    path.lineTo(self._x(tt), y(vv))
                p.setPen(QPen(QColor(GHOST), 1.5))
                p.drawPath(path)
            path = QPainterPath(QPointF(self._x(lt[0]), y(lv[0])))
            for tt, vv in zip(lt[1:], lv[1:]):
                path.lineTo(self._x(tt), y(vv))
            p.setPen(QPen(QColor(colour), 2))
            p.drawPath(path)

        # phase markers
        for t, label in self.events:
            if not 0.0 <= t <= self.duration:
                continue
            p.setPen(QPen(QColor(MARKER), 1, Qt.DashLine))
            p.drawLine(QPointF(self._x(t), r.top()), QPointF(self._x(t), r.bottom()))
            p.setPen(QColor(TEXT))
            p.drawText(QPointF(self._x(t) + 3, r.top() + fm.ascent()), label)

        # time axis
        p.setPen(QPen(QColor(AXIS), 1))
        p.drawLine(QPointF(r.left(), r.bottom()), QPointF(r.right(), r.bottom()))
        step = nice_step(self.duration, max(2, int(r.width() / 90)))
        t = 0.0
        p.setPen(QColor(TEXT))
        while t <= self.duration + 1e-9:
            p.drawText(QRectF(self._x(t) - 30, r.bottom() + 4, 60, 16), Qt.AlignHCenter | Qt.AlignTop,
                       f"{t:g} s")
            t += step

        # cursor and hover readout
        if self.cursor is not None:
            p.setPen(QPen(QColor(CURSOR), 1))
            p.drawLine(QPointF(self._x(self.cursor), r.top()), QPointF(self._x(self.cursor), r.bottom()))
        if self.hover is not None:
            x = self._x(self.hover)
            p.setPen(QPen(QColor(AXIS), 1, Qt.DotLine))
            p.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()))
            lines = [f"{self.hover:.2f} s"] + [f"{name} {v:6.1f}°" for name, v in
                                               zip(self.labels, self.values_at(self.hover))]
            w = max(fm.horizontalAdvance(s) for s in lines) + 16
            h = fm.height() * len(lines) + 10
            bx = x + 12 if x + 12 + w < r.right() else x - 12 - w
            box = QRectF(bx, r.top() + 6, w, h)
            p.setPen(QPen(QColor(AXIS), 1))
            p.setBrush(QColor(255, 255, 255, 235))
            p.drawRoundedRect(box, 6, 6)
            p.setBrush(Qt.NoBrush)
            for i, s in enumerate(lines):
                p.setPen(QColor(TEXT if i == 0 else "#1f2937"))
                p.drawText(QPointF(box.left() + 8, box.top() + 5 + fm.ascent() + i * fm.height()), s)
