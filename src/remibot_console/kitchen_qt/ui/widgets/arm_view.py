"""Live 3D view of the arm drawn from the URDF and the measured joint angles.

Mirrors /joint_states in the console without RViz, MuJoCo or OpenGL: the URDF's
visual meshes (binary STL) are thinned once to a few thousand triangles (or, where
the description ships one, a pre-decimated <mesh>_view.stl is used as is), and every
frame is a numpy forward-kinematics pass plus flat-shaded triangles drawn back to
front with QPainter. It redraws only when an angle or the view changed, at most
MAX_FPS times a second.

Drag to orbit, Shift-drag or middle-drag to pan, wheel to zoom, double-click to reset.

On top of the arm: the tool frame at the tip link (tcp on six axes), a readout of its
position and orientation in base_link, and while the tool moves, its motion estimated
from successive joint angles: a translucent arrow along the velocity, and for a rotation
the rotation axis through the tool with a curved arrow around it (right-hand rule).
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
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

MAX_TRIANGLES = 3000          # all links together, after thinning
MAX_VIEW_TRIANGLES = 12000    # cap for pre-decimated <mesh>_view.stl files (about 10k on six axes)
MAX_FPS = 15                  # enough to follow a hand-guided arm, keeps the GUI thread light
ANGLE_EPS = math.radians(0.1)
SLIDE_EPS = 0.0003            # m, for prismatic joints (the gripper fingers)
REACH = 0.30                  # m, about the arm's reach: sets the default zoom
BACKGROUND = "#ffffff"
FLOOR = "#eceef1"
TEXT = "#6b7280"
LIGHT = np.array([0.35, -0.45, 0.82])
LIGHT = LIGHT / np.linalg.norm(LIGHT)
DEFAULT_YAW = math.radians(-60.0)
DEFAULT_PITCH = math.radians(22.0)
# Tool overlay
MOTION_SMOOTHING = 0.15       # s, time constant of the velocity estimate
MOTION_HOLD = 0.3             # s without a new angle before the motion arrows go away
MIN_SPEED = 0.006             # m/s: slower translations draw no arrow (sag, noise)
MIN_TURN = 0.03               # rad/s: slower rotations draw no arrow
ARROW_SECONDS = 1.5           # translation arrow length: where the tool is in this long, ...
ARROW_LENGTH = (0.08, 0.15)   # ... clamped to this range (m)
TURN_RADIUS = 0.035           # m, radius of the rotation arrow
TRIAD = 0.035                 # m, tool frame axes
MOVE_COLOUR = (147, 51, 234)  # translation arrow, drawn translucent (violet: the gripper is blue)
TURN_COLOUR = (234, 88, 12)   # rotation axis and arrow, drawn translucent
AXIS_COLOURS = ("#e5484d", "#30a46c", "#3e63dd")
ROTATION_NAMES = ("roll", "pitch", "yaw")   # about the tool's x, y, z, as in the tool jog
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


def rotation_log(r: np.ndarray) -> np.ndarray:
    """Rotation vector (axis * angle) of a rotation matrix."""
    cos = max(-1.0, min(1.0, (float(np.trace(r)) - 1.0) / 2.0))
    angle = math.acos(cos)
    vee = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-6:
        return vee / 2.0
    if math.pi - angle < 1e-4:
        axis = np.sqrt(np.clip((np.diag(r) + 1.0) / 2.0, 0.0, None))
        axis = axis * np.where(vee >= 0, 1.0, -1.0)
        return axis / (np.linalg.norm(axis) or 1.0) * angle
    return vee * (angle / (2.0 * math.sin(angle)))


def rpy_of(r: np.ndarray) -> tuple:
    """Roll, pitch, yaw (fixed x-y-z, as URDF rpy) of a rotation matrix."""
    pitch = math.asin(max(-1.0, min(1.0, -float(r[2, 0]))))
    if abs(math.cos(pitch)) < 1e-6:
        return 0.0, pitch, math.atan2(-float(r[0, 1]), float(r[1, 1]))
    return (math.atan2(float(r[2, 1]), float(r[2, 2])), pitch,
            math.atan2(float(r[1, 0]), float(r[0, 0])))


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
    prismatic: bool = False
    limits: tuple | None = None      # (lower, upper) from <limit>
    mimic: tuple | None = None       # (joint, multiplier, offset)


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
            limit, mimic = j.find("limit"), j.find("mimic")
            joint = Joint(
                name=j.get("name"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                xyz=_floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
                rot=rpy_matrix(*_floats(origin.get("rpy") if origin is not None else None, (0, 0, 0))),
                axis=None if kind == "fixed" else _floats(axis.get("xyz") if axis is not None else None, (1, 0, 0)),
                prismatic=kind == "prismatic",
                limits=(float(limit.get("lower", 0)), float(limit.get("upper", 0))) if limit is not None else None,
                mimic=(mimic.get("joint"), float(mimic.get("multiplier", 1)), float(mimic.get("offset", 0)))
                if mimic is not None else None)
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
        self.links = {j.child for j in self.joints} | {self.root}
        # Default zoom from the chain length; never closer than the five-axis REACH.
        chain = sum(float(np.linalg.norm(j.xyz)) for j in self.joints)
        self.reach = max(REACH, 0.5 * chain)

    def poses(self, q: dict) -> dict:
        """link -> (R, p) in the base frame for joint values q (rad or m, by URDF joint name).
        Mimic joints follow their joint; prismatic joints slide along their axis."""
        pose = {self.root: (np.eye(3), np.zeros(3))}
        for joint in self.joints:
            r_parent, p_parent = pose[joint.parent]
            r = r_parent @ joint.rot
            p = p_parent + r_parent @ joint.xyz
            if joint.axis is not None:
                if joint.mimic is not None:
                    source, multiplier, offset = joint.mimic
                    value = multiplier * q.get(source, 0.0) + offset
                else:
                    value = q.get(joint.name, 0.0)
                if joint.prismatic:
                    p = p + r @ (joint.axis * value)
                else:
                    r = r @ axis_angle(joint.axis, value)
            pose[joint.child] = (r, p)
        return pose

    def joint(self, name: str) -> "Joint | None":
        return next((j for j in self.joints if j.name == name), None)


class ArmView(QWidget):
    def __init__(self, urdf: Path | str | None, joint_names=None,
                 parent: QWidget | None = None, tip_link: str | None = None) -> None:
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
        self._sliding: set = set()
        if self.model is not None:
            for j in self.model.joints:
                if j.axis is not None and j.mimic is None:
                    self.q.setdefault(j.name, 0.0)
                    if j.prismatic:
                        self._sliding.add(j.name)
        self.tip = self._pick_tip(tip_link)
        self.badges: list = []                   # [(text, text colour, background, border)], top right
        self.tip_pose: tuple | None = None       # (R, p) of the tip link in base_link
        self.linear_velocity = np.zeros(3)       # m/s in base_link, estimated
        self.angular_velocity = np.zeros(3)      # rad/s in base_link, estimated
        self._last_sample: tuple | None = None   # (time, R, p)
        self._last_motion_at = 0.0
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

    def _pick_tip(self, tip_link: str | None) -> str | None:
        """The link the tool overlay follows: tip_link, else tcp, else the last arm joint's child."""
        if self.model is None:
            return None
        for name in (tip_link, "tcp"):
            if name and name in self.model.links:
                return name
        children = [j.child for j in self.model.joints if j.name in self.joint_names]
        return children[-1] if children else None

    # --- input -------------------------------------------------------------------

    def set_positions(self, positions: dict, now: float | None = None) -> None:
        """positions: URDF joint name -> rad. Redraws only if something moved."""
        moved = False
        for name, value in positions.items():
            eps = SLIDE_EPS if name in self._sliding else ANGLE_EPS
            if name in self.q and abs(self.q[name] - float(value)) > eps:
                self.q[name] = float(value)
                moved = True
        if not self.has_data:
            self.has_data = True
            moved = True
        if moved:
            self._dirty = True
            self._update_tool(time.monotonic() if now is None else float(now))

    def _update_tool(self, now: float) -> None:
        """Tip pose for the readout, and its velocity from the previous sample."""
        if self.model is None or self.tip is None:
            return
        r, p = self.model.poses(self.q)[self.tip]
        self.tip_pose = (r, p)
        if self._last_sample is not None:
            t0, r0, p0 = self._last_sample
            dt = now - t0
            if 1e-3 < dt < 0.5:
                alpha = min(1.0, dt / MOTION_SMOOTHING)
                self.linear_velocity += alpha * ((p - p0) / dt - self.linear_velocity)
                self.angular_velocity += alpha * (rotation_log(r @ r0.T) / dt - self.angular_velocity)
                self._last_motion_at = now
            elif dt >= 0.5:
                self.linear_velocity[:] = 0.0
                self.angular_velocity[:] = 0.0
        self._last_sample = (now, r, p)

    def motion(self) -> tuple:
        """(linear m/s, angular rad/s) worth drawing, zeros below the thresholds."""
        v = self.linear_velocity if np.linalg.norm(self.linear_velocity) >= MIN_SPEED else np.zeros(3)
        w = self.angular_velocity if np.linalg.norm(self.angular_velocity) >= MIN_TURN else np.zeros(3)
        return v, w

    def set_status(self, text: str) -> None:
        """Shown in the corner, e.g. the feedback verdict, so a frozen view is not trusted."""
        if text != self.status:
            self.status = text
            self._dirty = True

    def set_operation(self, snapshot) -> None:
        """Badge for how the arm is being driven (colours from mode_style), from a state snapshot."""
        from ..mode_style import OFF_POSE_STYLE, OPERATION_STYLES, operation_key

        label, text, background, border = OPERATION_STYLES[operation_key(snapshot)]
        badges = [(label, text, background, border)]
        if getattr(snapshot, "off_pose", False):
            badges.append((f"jogged off {snapshot.layer3_state}", *OFF_POSE_STYLE))
        if badges != self.badges:
            self.badges = badges
            self._dirty = True

    def _tick(self) -> None:
        now = time.monotonic()
        if (self.linear_velocity.any() or self.angular_velocity.any()) and now - self._last_motion_at > MOTION_HOLD:
            self.linear_velocity[:] = 0.0      # the arm stopped: no new angles arrive
            self.angular_velocity[:] = 0.0
            self._dirty = True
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

        self._draw_tool(p, view, scale, cx, cy)

        p.setPen(QColor(TEXT))
        status = self.status or ("joint angles" if self.has_data else "waiting for joint angles")
        p.drawText(QRectF(8, 6, self.width() - 16, 18), Qt.AlignLeft | Qt.AlignTop,
                   f"{status} · drag to orbit, wheel to zoom")
        if self.message:
            p.drawText(QRectF(8, self.height() - 22, self.width() - 16, 18), Qt.AlignLeft, self.message)
        self._draw_readout(p)
        self._draw_badge(p)
        p.end()
        self._dirty = False
        self.last_frame_ms = (time.perf_counter() - started) * 1000.0

    # --- tool overlay ------------------------------------------------------------

    def _draw_tool(self, p: QPainter, view: np.ndarray, scale: float, cx: float, cy: float) -> None:
        if self.tip_pose is None:
            return
        r, origin = self.tip_pose

        def screen(point) -> QPointF:
            c = view @ np.asarray(point, dtype=float)
            return QPointF(cx + c[0] * scale, cy - c[1] * scale)

        p.setRenderHint(QPainter.Antialiasing, True)
        tip = screen(origin)
        for k, colour in enumerate(AXIS_COLOURS):           # tool frame
            p.setPen(QPen(QColor(colour), 2))
            p.drawLine(tip, screen(origin + r[:, k] * TRIAD))
        p.setPen(QPen(QColor("#111827"), 1))
        p.setBrush(QColor("#ffffff"))
        p.drawEllipse(tip, 3.5, 3.5)

        v, w = self.motion()
        speed = float(np.linalg.norm(v))
        if speed > 0.0:
            length = min(ARROW_LENGTH[1], max(ARROW_LENGTH[0], speed * ARROW_SECONDS))
            end = origin + v / speed * length
            self._arrow(p, [screen(origin), screen(end)], MOVE_COLOUR, 7.0)
        turn = float(np.linalg.norm(w))
        if turn > 0.0:
            axis = w / turn
            colour = QColor(*TURN_COLOUR, 170)
            pen = QPen(colour, 2, Qt.DashLine)
            p.setPen(pen)
            p.drawLine(screen(origin - axis * 0.06), screen(origin + axis * 0.07))
            # Arc counterclockwise about +axis (right-hand rule), around the axis just past the tool.
            u = np.cross(axis, [0.0, 0.0, 1.0])
            if np.linalg.norm(u) < 0.2:
                u = np.cross(axis, [1.0, 0.0, 0.0])
            u = u / np.linalg.norm(u)
            v2 = np.cross(axis, u)
            centre = origin + axis * 0.02
            points = [screen(centre + TURN_RADIUS * (math.cos(a) * u + math.sin(a) * v2))
                      for a in np.linspace(0.0, math.radians(280), 29)]
            self._arrow(p, points, TURN_COLOUR, 5.0)
        p.setRenderHint(QPainter.Antialiasing, False)

    @staticmethod
    def _arrow(p: QPainter, points: list, rgb: tuple, width: float) -> None:
        """Translucent polyline with a filled head at its last point."""
        colour = QColor(*rgb, 140)
        pen = QPen(colour, width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        head = 3.2 * width
        a, b = points[-2], points[-1]
        dx, dy = b.x() - a.x(), b.y() - a.y()
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            return
        ux, uy = dx / norm, dy / norm
        base = QPointF(b.x() - ux * head, b.y() - uy * head)
        line = QPolygonF(points[:-1] + [base])
        p.setPen(QPen(QColor(255, 255, 255, 150), width + 4, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(line)                      # light halo: readable over dark and blue links
        p.setPen(pen)
        p.drawPolyline(line)
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(QColor(*rgb, 170)))
        p.drawPolygon(QPolygonF([b, QPointF(base.x() - uy * head * 0.6, base.y() + ux * head * 0.6),
                                 QPointF(base.x() + uy * head * 0.6, base.y() - ux * head * 0.6)]))

    def readout_lines(self) -> list:
        """Text of the tool readout: position, orientation and, while moving, the motion."""
        if self.tip_pose is None:
            return []
        r, origin = self.tip_pose
        roll, pitch, yaw = (math.degrees(a) for a in rpy_of(r))
        x, y, z = (1000.0 * c for c in origin)
        lines = [f"{self.tip}  x {x:+6.1f}  y {y:+6.1f}  z {z:+6.1f} mm",
                 f"rpy  {roll:+6.1f}  {pitch:+6.1f}  {yaw:+6.1f} deg"]
        v, w = self.motion()
        moving = []
        finger = self.model.joint("finger_left") if self.model is not None else None
        if finger is not None and finger.limits and finger.limits[1] > finger.limits[0]:
            lower, upper = finger.limits
            share = (self.q.get("finger_left", 0.0) - lower) / (upper - lower)
            lines[1] += f"   gripper {100.0 * share:3.0f} % open"
        if v.any():
            k = int(np.argmax(np.abs(v)))
            along = f" (mostly {'+' if v[k] > 0 else '-'}{'xyz'[k]})" if abs(v[k]) > 0.8 * np.linalg.norm(v) else ""
            moving.append(f"moving {1000.0 * np.linalg.norm(v):.0f} mm/s{along}")
        if w.any():
            local = r.T @ w                                   # about the tool's own axes
            k = int(np.argmax(np.abs(local)))
            about = f" ({ROTATION_NAMES[k]} {'+' if local[k] > 0 else '-'})" if abs(local[k]) > 0.8 * np.linalg.norm(w) else ""
            moving.append(f"turning {math.degrees(np.linalg.norm(w)):.0f} deg/s{about}")
        if moving:
            lines.append(" · ".join(moving))
        return lines

    def _draw_readout(self, p: QPainter) -> None:
        lines = self.readout_lines()
        if not lines:
            return
        font = QFont(p.font())
        font.setFamily("monospace")
        font.setStyleHint(QFont.Monospace)
        p.setFont(font)
        metrics = p.fontMetrics()
        width = max(metrics.horizontalAdvance(line) for line in lines) + 16
        height = metrics.height() * len(lines) + 10
        box = QRectF(self.width() - width - 8, self.height() - height - 8, width, height)
        p.setPen(QPen(QColor("#d1d5db"), 1))
        p.setBrush(QColor(255, 255, 255, 215))
        p.drawRoundedRect(box, 6, 6)
        p.setPen(QColor("#374151"))
        for i, line in enumerate(lines):
            p.drawText(QRectF(box.left() + 8, box.top() + 5 + i * metrics.height(), width, metrics.height()),
                       Qt.AlignLeft | Qt.AlignVCenter, line)

    def _draw_badge(self, p: QPainter) -> None:
        if not self.badges:
            return
        font = QFont(self.font())
        font.setBold(True)
        p.setFont(font)
        metrics = p.fontMetrics()
        p.setRenderHint(QPainter.Antialiasing, True)
        top = 6.0
        for label, text, background, border in self.badges:
            width = metrics.horizontalAdvance(label) + 18
            box = QRectF(self.width() - width - 8, top, width, metrics.height() + 8)
            p.setPen(QPen(QColor(border), 1))
            p.setBrush(QColor(background))
            p.drawRoundedRect(box, 5, 5)
            p.setPen(QColor(text))
            p.drawText(box, Qt.AlignCenter, label)
            top += box.height() + 4
        p.setRenderHint(QPainter.Antialiasing, False)
