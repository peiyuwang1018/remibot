"""Explainer videos of task A episodes: the arm on the left, the joint errors on the right.

    video = EpisodeVideo(env, "out/eval/expert.mp4")
    video.begin("Episode 1/4 · seed 10000", "expert", t_end=8.0)
    ...  env.on_substep = video.on_substep  while the episode runs ...
    video.status("SUCCESS: within 0.02 rad for 0.5 s", "success")
    video.hold(1.0)
    video.close()

Left: the simulated arm, drawn solid, and the goal pose as a translucent green ghost, from a
three-quarter view. Right: |q - q_goal| of every joint in degrees on a log axis, with the success
band; the curves fall below the band and stay there when an episode succeeds. Frames are taken
from the physics steps at the video rate, so the video plays in real time. Needs ffmpeg and an
OpenGL context (MUJOCO_GL=egl without a display).
"""

from __future__ import annotations

import math
import subprocess
from pathlib import Path
from typing import Optional

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, LEFT_W = 1280, 720, 760
PLOT = (850, 150, 1255, 540)       # x0, y0, x1, y1 of the plot area
Y_MIN, Y_MAX = 0.01, 200.0          # deg, log axis
JOINT_COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]
STATUS_COLORS = {"moving": "#257de0", "holding": "#d28e05", "success": "#008a17", "failure": "#c62828"}
GHOST_RGBA = (0.0, 0.72, 0.58, 0.22)


def _font(size: int, bold: bool = False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    for folder in ("/usr/share/fonts/truetype/dejavu/", ""):
        try:
            return ImageFont.truetype(folder + name, size)
        except OSError:
            continue
    return ImageFont.load_default(size=size)


class EpisodeVideo:
    def __init__(self, env, path, fps: int = 30, title: str = "Task A: random start pose  →  prep pose") -> None:
        self.env, self.fps, self.title = env, fps, title
        model = env.arm.model
        self.renderer = mujoco.Renderer(model, H, LEFT_W)
        self.camera = mujoco.MjvCamera()
        self.camera.azimuth, self.camera.elevation, self.camera.distance = 135.0, -22.0, 1.15
        self.camera.lookat[:] = (0.12, 0.0, 0.2)
        self.option, self.perturb = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.ghost = mujoco.MjData(model)
        self.fonts = {"title": _font(26, True), "text": _font(22), "small": _font(18), "tick": _font(15)}
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.path = Path(path)
        self.ffmpeg = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
             "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
             "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)
        self.heading, self.label, self.label_color = "", "", "#257de0"
        self.state, self.state_text = "moving", ""
        self.t0, self.t_end, self.next_t = 0.0, 1.0, 0.0
        self.ts: list[float] = []
        self.errors: list[np.ndarray] = []
        self.frames = 0

    # --- episode bookkeeping ----------------------------------------------------

    def begin(self, heading: str, label: str, t_end: float, label_color: str = "#257de0",
              status_text: str = "policy moving (20 Hz joint targets)") -> None:
        """Call right after env.reset: fixes the goal ghost and starts a new error plot."""
        arm = self.env.arm
        self.ghost.qpos[:] = arm.data.qpos
        self.ghost.qpos[arm.qpos_index] = self.env.goal
        mujoco.mj_forward(arm.model, self.ghost)
        self.heading, self.label, self.label_color = heading, label, label_color
        self.state, self.state_text = "moving", status_text
        self.t0, self.t_end, self.next_t = arm.data.time, max(t_end, 1.0), 0.0
        self.ts, self.errors = [], []
        self.frame()

    def status(self, text: str, state: str) -> None:
        self.state_text, self.state = text, state

    def on_substep(self, t, q, qdot, target) -> None:
        """Use as env.on_substep; writes a frame whenever the next video time is reached."""
        if t - self.t0 >= self.next_t - 1e-9:
            self.frame()

    def hold(self, seconds: float) -> None:
        for _ in range(int(round(seconds * self.fps))):
            self.frame(advance=False)

    def close(self) -> Path:
        self.ffmpeg.stdin.close()
        self.ffmpeg.wait()
        self.renderer.close()
        return self.path

    # --- drawing ----------------------------------------------------------------

    def frame(self, advance: bool = True) -> None:
        arm = self.env.arm
        if advance:
            self.ts.append(arm.data.time - self.t0)
            self.errors.append(np.degrees(np.abs(arm.q() - self.env.goal)))
            self.next_t += 1.0 / self.fps
        image = Image.new("RGB", (W, H), "white")
        image.paste(Image.fromarray(self._render_arm()), (0, 0))
        draw = ImageDraw.Draw(image)
        f = self.fonts
        draw.text((20, 16), self.title, font=f["title"], fill="#222")
        draw.text((20, 52), "solid arm: simulation   ·   green ghost: the goal pose", font=f["small"], fill="#555")
        draw.text((LEFT_W + 10, 20), self.heading, font=f["title"], fill="#222")
        draw.text((LEFT_W + 10, 58), self.label, font=f["text"], fill=self.label_color)
        self._draw_plot(draw)
        t = self.ts[-1] if self.ts else 0.0
        draw.text((LEFT_W + 10, 610), f"t = {t:4.2f} s", font=f["text"], fill="#222")
        draw.text((LEFT_W + 10, 646), self.state_text, font=f["text"], fill=STATUS_COLORS.get(self.state, "#222"))
        self.ffmpeg.stdin.write(image.tobytes())
        self.frames += 1

    def _render_arm(self) -> np.ndarray:
        r = self.renderer
        r.update_scene(self.env.arm.data, camera=self.camera)
        first = r.scene.ngeom
        mujoco.mjv_addGeoms(self.env.arm.model, self.ghost, self.option, self.perturb,
                            mujoco.mjtCatBit.mjCAT_DYNAMIC, r.scene)
        for i in range(first, r.scene.ngeom):
            r.scene.geoms[i].rgba[:] = GHOST_RGBA
        return r.render()

    def _xy(self, t: float, e: float):
        x0, y0, x1, y1 = PLOT
        x = x0 + (x1 - x0) * min(max(t / self.t_end, 0.0), 1.0)
        e = min(max(e, Y_MIN), Y_MAX)
        frac = (math.log10(e) - math.log10(Y_MIN)) / (math.log10(Y_MAX) - math.log10(Y_MIN))
        return x, y1 - (y1 - y0) * frac

    def _draw_plot(self, draw: ImageDraw.ImageDraw) -> None:
        x0, y0, x1, y1 = PLOT
        f = self.fonts
        draw.text(((x0 + x1) / 2, y0 - 34), "distance of each joint from the goal", font=f["small"],
                  fill="#222", anchor="mm")
        for exp in range(-2, 3):
            _, y = self._xy(0, 10.0 ** exp)
            draw.line([(x0, y), (x1, y)], fill="#e4e4e4", width=1)
            draw.text((x0 - 8, y), f"{10.0 ** exp:g}", font=f["tick"], fill="#555", anchor="rm")
        step = 1 if self.t_end <= 8 else 2 if self.t_end <= 16 else 5
        for s in range(0, int(self.t_end) + 1, step):
            x, _ = self._xy(s, Y_MIN)
            draw.line([(x, y1), (x, y1 + 5)], fill="#555")
            draw.text((x, y1 + 8), str(s), font=f["tick"], fill="#555", anchor="mt")
        draw.text(((x0 + x1) / 2, y1 + 32), "time (s)", font=f["tick"], fill="#555", anchor="mt")
        draw.text((x0 - 50, y0 - 18), "deg", font=f["tick"], fill="#555")
        draw.line([(x0, y0), (x0, y1), (x1, y1)], fill="#555", width=1)
        _, yb = self._xy(0, math.degrees(self.env.config.success_tolerance))
        for xa in range(x0, x1, 12):
            draw.line([(xa, yb), (min(xa + 6, x1), yb)], fill="#444", width=1)
        draw.text((x0 + 6, yb - 4), f"success band {math.degrees(self.env.config.success_tolerance):.2f}°",
                  font=f["tick"], fill="#444", anchor="lb")
        if len(self.ts) > 1:
            errors = np.array(self.errors)
            for j, color in enumerate(JOINT_COLORS[: errors.shape[1]]):
                points = [self._xy(t, e) for t, e in zip(self.ts, errors[:, j])]
                draw.line(points, fill=color, width=3, joint="curve")
        for j, color in enumerate(JOINT_COLORS):
            lx = x0 + 10 + j * 66
            draw.line([(lx, y0 - 10), (lx + 18, y0 - 10)], fill=color, width=3)
            draw.text((lx + 22, y0 - 10), f"J{j + 1}", font=f["tick"], fill="#333", anchor="lm")


def attach(env, video: Optional[EpisodeVideo]):
    """Set env.on_substep to the video's frame grabber (or clear it)."""
    env.on_substep = None if video is None else video.on_substep
