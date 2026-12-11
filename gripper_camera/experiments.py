"""Timestamped experiment storage and resumable checkerboard sessions."""

from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile
from uuid import uuid4

import cv2
import numpy as np

from .calibration import Checkerboard
from .camera_model import MODEL_LABELS
from .settings import capture_settings


def timestamp():
    return datetime.now(timezone.utc)


def stamped_name(kind):
    return timestamp().strftime("%Y%m%dT%H%M%S.%fZ") + "-" + kind


def write_json(path, data):
    path = Path(path)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as handle:
        scratch = Path(handle.name)
        try:
            json.dump(data, handle, indent=2, allow_nan=False)
            handle.write("\n")
            handle.close()
            scratch.replace(path)
        finally:
            scratch.unlink(missing_ok=True)


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write_png(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Could not write {path}")


def figure():
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    fig = Figure(figsize=(7, 4), layout="constrained")
    FigureCanvasAgg(fig)
    return fig


def record_image(root, kind, image, camera, quality, roi, details=None):
    root.mkdir(parents=True, exist_ok=True)
    target = root / stamped_name(kind)
    info = {"timestamp_utc": timestamp().isoformat(), "kind": kind, "camera": capture_settings(camera),
            "image_quality": quality, "roi_bounds_px": roi, **(details or {})}
    with tempfile.TemporaryDirectory(prefix=".capture-", dir=root) as scratch:
        work = Path(scratch)
        write_png(work / "rgb.png", image)
        write_json(work / "metadata.json", info)
        if quality["brightness"] is not None:
            fig = figure()
            axis = fig.subplots()
            axis.step(np.arange(256), quality["brightness"]["histogram"], where="mid")
            axis.set(xlabel="Decoded grayscale level", ylabel="Pixel count", xlim=(0, 255))
            fig.savefig(work / "brightness_histogram.png")
        if kind == "focus":
            matching = [info]
            for previous in root.glob("*-focus/metadata.json"):
                try:
                    other = read_json(previous)
                    if (other["focus"]["series"] == info["focus"]["series"]
                            and other["camera"] == info["camera"] and other["roi_bounds_px"] == list(roi)):
                        matching.append(other)
                except (OSError, ValueError, KeyError, TypeError):
                    continue
            grouped = {}
            for entry in matching:
                focus = entry["focus"]
                grouped.setdefault(focus["measured_distance_mm"], []).append(focus["sharpness"]["median"])
            fig = figure()
            axis = fig.subplots()
            for distance, scores in sorted(grouped.items()):
                axis.scatter([distance] * len(scores), scores, color="tab:blue")
            axis.plot(sorted(grouped), [np.median(grouped[x]) for x in sorted(grouped)], color="tab:orange",
                      marker="o", label="Median across captures")
            axis.set(xlabel="Measured target distance (mm)", ylabel="ROI Laplacian variance (gray level^2)",
                     title="Each dot is the median of one capture window")
            axis.legend()
            fig.savefig(work / "sharpness_vs_distance.png")
            write_json(work / "focus_series.json", [{"measured_distance_mm": distance, "capture_medians": scores}
                                                   for distance, scores in sorted(grouped.items())])
        work.rename(target)
    return target


class CalibrationSession:
    def __init__(self, path, board, profile, views=(), result=None, comparison=None):
        self.path = Path(path)
        self.board = board
        self.profile = profile
        self.views = list(views)
        self.result = result
        self.comparison = comparison

    @property
    def size(self):
        return self.profile["width"], self.profile["height"]

    @property
    def points(self):
        return [np.asarray(view["corners_px"], np.float32) for view in self.views]

    @classmethod
    def new(cls, root, board, profile):
        path = root / stamped_name("calibration")
        path.mkdir(parents=True)
        session = cls(path, board, profile)
        session.save()
        return session

    @classmethod
    def open(cls, manifest):
        data = read_json(manifest)
        if not isinstance(data, dict) or data.get("schema") != 1:
            raise ValueError("Unsupported calibration session schema")
        session = cls(Path(manifest).parent, Checkerboard(**data["checkerboard"]),
                      data["profile"], data["views"], data.get("result"), data.get("comparison"))
        if (any(type(dimension) is not int or dimension <= 0 for dimension in session.size)
                or session.profile["fourcc"] not in ("MJPG", "YUYV")):
            raise ValueError("Invalid calibration session profile")
        for entry, points in zip(session.views, session.points):
            name = Path(entry["file"])
            if name.name != str(name) or name.suffix != ".png" or not (session.path / name).is_file():
                raise ValueError("A calibration image is missing or has an invalid filename")
            if (points.shape != (session.board.rows * session.board.columns, 2) or not np.isfinite(points).all()
                    or np.any(points < 0) or np.any(points >= np.asarray(session.size))):
                raise ValueError("Calibration session contains invalid corner positions")
        if session.result and len(session.result["per_image_rms_px"]) != len(session.views):
            raise ValueError("Calibration result does not match the saved views")
        for fit in session.comparison["models"].values() if session.comparison else ():
            if len(fit["per_image_rms_px"]) != len(session.views):
                raise ValueError("Model comparison does not match the saved views")
        return session

    def save(self):
        write_json(self.path / "session.json", {"schema": 1, "checkerboard": asdict(self.board),
                                               "profile": self.profile, "views": self.views, "result": self.result,
                                               "comparison": self.comparison})

    def add(self, image, points, configuration, quality, roi):
        if image.shape[1::-1] != self.size or configuration["profile"]["fourcc"] != self.profile["fourcc"]:
            raise ValueError("Calibration capture requires the same image size and format as the session")
        if (points.shape != (self.board.columns * self.board.rows, 2) or not np.isfinite(points).all()
                or np.any(points < 0) or np.any(points >= np.asarray(self.size))):
            raise ValueError("Capture requires a complete, valid checkerboard detection")
        name = f"board-{uuid4().hex[:12]}.png"
        write_png(self.path / name, image)
        entry = {"timestamp_utc": timestamp().isoformat(), "file": name, "corners_px": points.tolist(),
                 "camera": configuration, "image_quality": quality, "roi_bounds_px": roi}
        self._commit(self.views + [entry], None)

    def remove(self, index):
        self._commit(self.views[:index] + self.views[index + 1:], None)

    def mark_held_out(self, index, enabled):
        views = self.views.copy()
        views[index] = {**views[index], "held_out": enabled}
        self._commit(views, None)

    def save_comparison(self, comparison):
        self._commit(self.views, None, comparison)

    def _commit(self, views, result, comparison=None):
        previous = self.views, self.result, self.comparison
        self.views, self.result, self.comparison = views, result, comparison
        try:
            self.save()
        except (OSError, ValueError):
            self.views, self.result, self.comparison = previous
            raise

    def export(self, result, rectified=None):
        target = self.path / stamped_name("fit")
        payload = {**result, "schema": 1, "timestamp_utc": timestamp().isoformat(), "image_size_px": self.size,
                   "checkerboard": asdict(self.board), "profile": self.profile,
                   "images": [{"file": view["file"], "camera": view["camera"],
                               "reprojection_rms_px": error}
                              for view, error in zip(self.views, result["per_image_rms_px"])]}
        if rectified is not None:
            payload["undistorted_output"] = rectified
        with tempfile.TemporaryDirectory(prefix=".fit-", dir=self.path) as scratch:
            work = Path(scratch)
            write_json(work / "intrinsics.json", payload)
            if self.comparison is not None:
                write_json(work / "model_comparison.json", {
                    **self.comparison, "selected_model": result["model"],
                    "image_files": [view["file"] for view in self.views],
                })
            with (work / "intrinsics.yaml").open("w", encoding="utf-8") as handle:
                # JSON-compatible flow sequences and maps are valid YAML 1.2.
                for key, value in payload.items():
                    handle.write(f"{key}: {json.dumps(value, ensure_ascii=True, allow_nan=False)}\n")
            fig = figure()
            coverage_axes, errors = fig.subplots(1, 2)
            for view in self.points:
                coverage_axes.scatter(*view.T, s=2, alpha=0.4)
            coverage_axes.set(xlim=(0, self.size[0]), ylim=(self.size[1], 0), aspect="equal",
                              xlabel="Image x (px)", ylabel="Image y (px)", title="Checkerboard coverage")
            models = self.comparison["models"] if self.comparison else {result["model"]: result}
            for model, fit in models.items():
                values = np.asarray(fit["per_image_rms_px"], np.float64)
                errors.plot(np.arange(1, len(values) + 1), values, "o", label=MODEL_LABELS[model])
            if self.comparison:
                for index in self.comparison["held_out_indices"]:
                    errors.axvspan(index + 0.6, index + 1.4, color="#eeeeee", zorder=0)
            errors.set(xlabel="View (shaded = held out)", ylabel="Reprojection RMS (px)")
            errors.legend()
            fig.savefig(work / "coverage_and_errors.png")
            work.rename(target)
        self._commit(self.views, result, self.comparison)
        return target
