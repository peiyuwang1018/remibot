"""Live 3D view of the arm drawn from the URDF and the measured joint angles.

Mirrors /joint_states in the console without RViz, MuJoCo or OpenGL: the URDF's
visual meshes (binary STL) are thinned once to a few thousand triangles (or, where
the description ships one, a pre-decimated <mesh>_view.stl is used as is), and every
frame is a numpy forward-kinematics pass plus flat-shaded triangles drawn back to
front with QPainter. It redraws only when an angle or the view changed, at most
MAX_FPS times a second.

Drag to orbit, Shift-drag or middle-drag to pan, wheel to zoom, double-click to reset.
"""

from __future__ import annotations

import math
import struct
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

MAX_TRIANGLES = 3000          # all links together, after thinning
MAX_VIEW_TRIANGLES = 12000    # cap for pre-decimated <mesh>_view.stl files (about 10k on six axes)
MAX_FPS = 15                  # enough to follow a hand-guided arm, keeps the GUI thread light
ANGLE_EPS = math.radians(0.1)
REACH = 0.30                  # m, about the arm's reach: sets the default zoom
BACKGROUND = "#ffffff"
FLOOR = "#eceef1"
TEXT = "#6b7280"
LIGHT = np.array([0.35, -0.45, 0.82])
LIGHT = LIGHT / np.linalg.norm(LIGHT)
DEFAULT_YAW = math.radians(-60.0)
DEFAULT_PITCH = math.radians(22.0)
LINK_COLOURS = {            # body grey, joints a shade lighter: reads like the real arm
    "base_link": (70, 74, 80),
    "link1": (92, 97, 104),
    "link2": (60, 64, 70),
    "link3": (92, 97, 104),
    "link4": (60, 64, 70),
    "link5": (110, 116, 124),
}


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    t = 1 - c
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


def read_stl(path: Path) -> np.ndarray:
    """(n, 3, 3) triangle vertices of a binary or ASCII STL."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * count == len(data):
            records = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                                          ("a", "<u2")]), count=count, offset=84)
            return records["v"].astype(float)
    vertices = [list(map(float, line.split()[1:4])) for line in data.decode(errors="ignore").splitlines()
                if line.strip().startswith("vertex")]
    return np.array(vertices, dtype=float).reshape(-1, 3, 3)


def thin(triangles: np.ndarray, target: int) -> np.ndarray:
    """Vertex clustering: snap vertices to a grid sized so about target triangles
    survive, drop triangles that collapse. Keeps the silhouette, loses fine detail."""
    if len(triangles) <= target:
        return triangles
    lo, hi = triangles.reshape(-1, 3).min(axis=0), triangles.reshape(-1, 3).max(axis=0)
    span = float((hi - lo).max()) or 1.0
    best = triangles
    for cells in (64, 48, 40, 32, 26, 20, 16, 12):
        size = span / cells
        snapped = (np.round((triangles - lo) / size) * size) + lo
        a, b, c = snapped[:, 0], snapped[:, 1], snapped[:, 2]
        area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
        kept = snapped[area > 1e-12]
        best = kept
        if len(kept) <= target:
            break
    return best


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    xyz: np.ndarray
    rot: np.ndarray
    axis: np.ndarray | None          # None: fixed


@dataclass
class LinkMesh:
    name: str
    triangles: np.ndarray            # (n, 3, 3) in the link frame
    colour: tuple
    centre: np.ndarray = field(default_factory=lambda: np.zeros(3))


def _floats(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


def mesh_candidates(filename: str, urdf: Path) -> list:
    name = Path(filename.replace("package://", "")).name
    here = Path(__file__).resolve()
    out = [urdf.parent.parent / "meshes" / name, urdf.parent.parent / "mujoco" / "meshes" / name]
    out += [p / "assets" / "mujoco" / "meshes" / name for p in here.parents]
    out += [p / "kitchen_arm.SLDASM" / "meshes" / name for p in here.parents]
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("remibot_console"))
        out.append(share / "assets" / "mujoco" / "meshes" / name)
    except Exception:  # noqa: BLE001 - no ROS, or not installed
        pass
    return out


class ArmModel:
    """Kinematic chain and thinned visual meshes from a URDF."""

    def __init__(self, urdf: Path, max_triangles: int = MAX_TRIANGLES) -> None:
        root = ET.parse(str(urdf)).getroot()
        self.joints: list = []
        children = set()
        for j in root.findall("joint"):
            origin = j.find("origin")
            axis = j.find("axis")
            kind = j.get("type", "fixed")
            joint = Joint(
                name=j.get("name"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                xyz=_floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
                rot=rpy_matrix(*_floats(origin.get("rpy") if origin is not None else None, (0, 0, 0))),
                axis=None if kind == "fixed" else _floats(axis.get("xyz") if axis is not None else None, (1, 0, 0)))
            self.joints.append(joint)
            children.add(joint.child)
        self.root = next(l.get("name") for l in root.findall("link") if l.get("name") not in children)
        raw = {}
        prepared: set = set()          # links whose triangles come from a *_view.stl
        urdf_colours: dict = {}
        self.missing = []
        for link in root.findall("link"):
            visual = link.find("visual")
            mesh = visual.find("geometry/mesh") if visual is not None else None
            if mesh is None:
                continue
            path = next((p for p in mesh_candidates(mesh.get("filename"), urdf) if p.is_file()), None)
            if path is None:
                self.missing.append(link.get("name"))
                continue
            view_mesh = path.with_name(f"{path.stem}_view{path.suffix}")
            if view_mesh.is_file():
                path = view_mesh
                prepared.add(link.get("name"))
            colour = visual.find("material/color")
            if colour is not None:
                # URDF colours (0..1), pulled into the range the flat shading below expects.
                rgba = _floats(colour.get("rgba"), (0.5, 0.5, 0.5, 1.0))[:3]
                urdf_colours[link.get("name")] = tuple(int(45 + 95 * c) for c in rgba)
            origin = visual.find("origin")
            tris = read_stl(path)
            rot = rpy_matrix(*_floats(origin.get("rpy") if origin is not None else None, (0, 0, 0)))
            xyz = _floats(origin.get("xyz") if origin is not None else None, (0, 0, 0))
            raw[link.get("name")] = tris @ rot.T + xyz
        if raw and prepared == set(raw):
            # Every link has a decimated view mesh: keep it, only cap the total.
            max_triangles = max(max_triangles, MAX_VIEW_TRIANGLES)
        total = sum(len(t) for t in raw.values()) or 1
        self.meshes = []
        for name, tris in raw.items():
            share = max(60, int(max_triangles * len(tris) / total))
            thinned = thin(tris, share)
            if prepared == set(raw):   # a description made for this view: its own colours
                colour = urdf_colours.get(name) or LINK_COLOURS.get(name, (90, 95, 102))
            else:
                colour = LINK_COLOURS.get(name) or urdf_colours.get(name, (90, 95, 102))
            self.meshes.append(LinkMesh(name, thinned, colour, thinned.reshape(-1, 3).mean(axis=0)))
        self.triangle_count = sum(len(m.triangles) for m in self.meshes)
        # Default zoom from the chain length; never closer than the five-axis REACH.
        chain = sum(float(np.linalg.norm(j.xyz)) for j in self.joints)
        self.reach = max(REACH, 0.5 * chain)

    def poses(self, q: dict) -> dict:
        """link -> (R, p) in the base frame for joint angles q (rad, by URDF joint name)."""
        pose = {self.root: (np.eye(3), np.zeros(3))}
        for joint in self.joints:
            r_parent, p_parent = pose[joint.parent]
            r = r_parent @ joint.rot
            p = p_parent + r_parent @ joint.xyz
            if joint.axis is not None:
                r = r @ axis_angle(joint.axis, q.get(joint.name, 0.0))
            pose[joint.child] = (r, p)
        return pose


class ArmView(QWidget):
    def __init__(self, urdf: Path | str | None, joint_names=None,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(240, 160)
        if joint_names is None:
            from ...config import ROS_JOINT_NAMES
            joint_names = ROS_JOINT_NAMES.values()
        self.joint_names = list(joint_names)
        self.q = {name: 0.0 for name in self.joint_names}
        self.model: ArmModel | None = None
        self.message = ""
        try:
            if urdf is None:
                raise FileNotFoundError("no URDF found")
            self.model = ArmModel(Path(urdf))
            if not self.model.meshes:
                self.message = "URDF has no meshes that could be found"
            elif self.model.missing:
                self.message = "meshes not found: " + ", ".join(self.model.missing)
        except Exception as exc:  # noqa: BLE001 - the console must start anyway
            self.model = None
            self.message = f"3D view unavailable: {exc}"
        self.yaw, self.pitch = DEFAULT_YAW, DEFAULT_PITCH
        self.zoom = 1.0
        self.pan = QPointF(0.0, 0.0)
        self._drag: QPointF | None = None
        self._drag_pan = False
        self._dirty = True
        self._last_draw = 0.0
        self.last_frame_ms = 0.0
        self.has_data = False
        self.status = ""
        self._timer = QTimer(self)
        self._timer.setInterval(int(1000 / MAX_FPS))
        self._timer.timeout.connect(self._tick)
        self._timer.start()
        self.setMouseTracking(False)
        self.setToolTip("Drag: orbit · Shift-drag: pan · wheel: zoom · double-click: reset view")

    # --- input -------------------------------------------------------------------

    def set_positions(self, positions: dict) -> None:
        """positions: URDF joint name -> rad. Redraws only if something moved."""
        moved = False
        for name, value in positions.items():
            if name in self.q and abs(self.q[name] - float(value)) > ANGLE_EPS:
                self.q[name] = float(value)
                moved = True
        if not self.has_data:
            self.has_data = True
            moved = True
        if moved:
            self._dirty = True

    def set_status(self, text: str) -> None:
        """Shown in the corner, e.g. the feedback verdict, so a frozen view is not trusted."""
        if text != self.status:
            self.status = text
            self._dirty = True

    def _tick(self) -> None:
        if self._dirty and self.isVisible():
            self.update()

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt API
        self._drag = event.position()
        self._drag_pan = bool(event.modifiers() & Qt.ShiftModifier) or event.button() == Qt.MiddleButton

    def mouseMoveEvent(self, event) -> None:  # noqa: N802 - Qt API
        if self._drag is None:
            return
        d = event.position() - self._drag
        self._drag = event.position()
        if self._drag_pan:
            self.pan += d
        else:
            self.yaw -= d.x() * 0.01
            self.pitch = max(-1.4, min(1.4, self.pitch + d.y() * 0.01))
        self._dirty = True

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802 - Qt API
        self._drag = None

    def wheelEvent(self, event) -> None:  # noqa: N802 - Qt API
        self.zoom = max(0.3, min(5.0, self.zoom * (1.0015 ** event.angleDelta().y())))
        self._dirty = True

    def mouseDoubleClickEvent(self, event) -> None:  # noqa: N802 - Qt API
        self.yaw, self.pitch, self.zoom, self.pan = DEFAULT_YAW, DEFAULT_PITCH, 1.0, QPointF(0, 0)
        self._dirty = True

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt API
        self._dirty = True
        super().resizeEvent(event)

    # --- drawing -----------------------------------------------------------------

    def view_matrix(self) -> np.ndarray:
        """World -> camera: x right, y up, z towards the viewer (z up in the world)."""
        cy, sy, cp, sp = math.cos(self.yaw), math.sin(self.yaw), math.cos(self.pitch), math.sin(self.pitch)
        yaw = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        # look along -x of the yawed frame, tilted down by pitch
        base = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=float)
        tilt = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
        return tilt @ base @ yaw.T

    def frame_triangles(self):
        """(screen-space triangles (n,3,2), depth (n,), colour (n,3)) for the current pose."""
        poses = self.model.poses(self.q)
        view = self.view_matrix()
        tris, colours = [], []
        for mesh in self.model.meshes:
            if mesh.name not in poses:
                continue
            r, p = poses[mesh.name]
            world = mesh.triangles @ r.T + p
            tris.append(world @ view.T)
            colours.append(np.broadcast_to(np.array(mesh.colour, dtype=float), (len(world), 3)))
        cam = np.concatenate(tris)
        colour = np.concatenate(colours)
        normal = np.cross(cam[:, 1] - cam[:, 0], cam[:, 2] - cam[:, 0])
        length = np.linalg.norm(normal, axis=1)
        keep = length > 1e-15
        cam, colour, normal = cam[keep], colour[keep], normal[keep] / length[keep, None]
        facing = normal[:, 2] > 0                      # back faces skipped
        cam, colour, normal = cam[facing], colour[facing], normal[facing]
        light = view @ LIGHT
        shade = 0.38 + 0.62 * np.clip(normal @ light, 0.0, 1.0)
        colour = np.clip(colour * shade[:, None] * 1.6, 0, 255)
        depth = cam[:, :, 2].mean(axis=1)
        order = np.argsort(depth)                      # far first
        return cam[order][:, :, :2], depth[order], colour[order]

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt API
        started = time.perf_counter()
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(BACKGROUND))
        font = QFont(self.font())
        font.setPointSizeF(max(8.0, font.pointSizeF() - 1))
        p.setFont(font)
        if self.model is None or not self.model.meshes:
            p.setPen(QColor(TEXT))
            p.drawText(self.rect(), Qt.AlignCenter | Qt.TextWordWrap, self.message or "No model")
            return
        p.setRenderHint(QPainter.Antialiasing, False)
        scale = 0.45 * min(self.width(), self.height()) / self.model.reach * self.zoom   # px per m
        cx = self.width() / 2 + self.pan.x()
        cy = self.height() * 0.62 + self.pan.y()
        view = self.view_matrix()

        # floor grid, 5 cm
        p.setPen(QPen(QColor(FLOOR), 1))
        for k in range(-6, 7):
            for a, b in (((k * 0.05, -0.3, 0), (k * 0.05, 0.3, 0)), ((-0.3, k * 0.05, 0), (0.3, k * 0.05, 0))):
                pa, pb = view @ np.array(a), view @ np.array(b)
                p.drawLine(QPointF(cx + pa[0] * scale, cy - pa[1] * scale),
                           QPointF(cx + pb[0] * scale, cy - pb[1] * scale))

        tris, _depth, colour = self.frame_triangles()
        xs = cx + tris[:, :, 0] * scale
        ys = cy - tris[:, :, 1] * scale
        p.setPen(Qt.NoPen)
        last = None
        for i in range(len(xs)):
            rgb = (int(colour[i, 0]), int(colour[i, 1]), int(colour[i, 2]))
            if rgb != last:
                p.setBrush(QColor(*rgb))
                last = rgb
            p.drawPolygon(QPolygonF((QPointF(xs[i, 0], ys[i, 0]), QPointF(xs[i, 1], ys[i, 1]),
                                     QPointF(xs[i, 2], ys[i, 2]))))

        # base frame axes
        for vec, col in (((0.06, 0, 0), "#e5484d"), ((0, 0.06, 0), "#30a46c"), ((0, 0, 0.06), "#3e63dd")):
            tip = view @ np.array(vec)
            p.setPen(QPen(QColor(col), 2))
            p.drawLine(QPointF(cx, cy), QPointF(cx + tip[0] * scale, cy - tip[1] * scale))

        p.setPen(QColor(TEXT))
        status = self.status or ("joint angles" if self.has_data else "waiting for joint angles")
        p.drawText(QRectF(8, 6, self.width() - 16, 18), Qt.AlignLeft | Qt.AlignTop,
                   f"{status} · drag to orbit, wheel to zoom")
        if self.message:
            p.drawText(QRectF(8, self.height() - 22, self.width() - 16, 18), Qt.AlignLeft, self.message)
        p.end()
        self._dirty = False
        self.last_frame_ms = (time.perf_counter() - started) * 1000.0
