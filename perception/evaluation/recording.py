"""Write self-contained, timestamped evaluation experiments and plots."""

from contextlib import contextmanager
import csv
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
import numpy as np
import open3d as o3d
from PIL import Image

from ..camera import intrinsics_metadata
from ..cloud_filters import as_open3d


@contextmanager
def _experiment(root, kind, frame, config, emitter, metadata):
    root = Path(root)
    root.mkdir(exist_ok=True, parents=True)
    stamp = datetime.now(timezone.utc)
    destination = root / (stamp.strftime("%Y%m%dT%H%M%S.%fZ") + f"-{kind}")
    calibration = frame.calibration
    metadata.update({
        "kind": kind, "saved_at": stamp.isoformat(), "captured_at": frame.captured_at.isoformat(),
        "frame_numbers": frame.frame_numbers(), "sdk_depth_timestamp_ms": frame.depth_timestamp_ms,
        "sdk_depth_timestamp_domain": str(frame.depth_timestamp_domain),
        "camera_configuration": asdict(config), "emitter_settings": emitter,
        "depth_scale_m_per_unit": calibration.depth_scale,
        "depth_reference": "native_depth_optical_Z_registered_to_RGB_pixels", "cloud_frame": "rgb_optical_frame",
        "intrinsics": {"rgb": intrinsics_metadata(calibration.color_intrinsics),
                       "native_depth": intrinsics_metadata(calibration.native_depth_intrinsics)},
        "rgb_to_native_depth_extrinsics": {"rotation_column_major": list(calibration.color_to_depth.rotation),
                                           "translation_m": list(calibration.color_to_depth.translation)},
    })
    with tempfile.TemporaryDirectory(prefix=".evaluation-", dir=root) as scratch:
        work = Path(scratch)
        Image.fromarray(frame.rgb).save(work / "rgb.png")
        Image.fromarray(frame.aligned_depth).save(work / "aligned_depth_z16.png")
        np.save(work / "native_depth_z16.npy", frame.raw_depth, allow_pickle=False)
        np.save(work / "aligned_depth_z16.npy", frame.aligned_depth, allow_pickle=False)
        (work / "metadata.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        yield work, destination
        work.rename(destination)


def _write_csv(path, rows, columns=None):
    columns = list(rows[0]) if rows and columns is None else columns or []
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def _plot(path, x_label, y_label, draw):
    figure = Figure(figsize=(7, 4), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.add_subplot()
    draw(axes)
    axes.set(xlabel=x_label, ylabel=y_label)
    if axes.get_legend_handles_labels()[0]:
        axes.legend()
    figure.savefig(path)


def _trend_runs(root, current):
    keys = ("series", "camera_configuration", "emitter_settings", "comparison_filters", "roi")
    runs = [current]
    for path in sorted(Path(root).glob("*-depth/metadata.json")):
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if record.get("kind") == "depth" and all(record.get(key) == current[key] for key in keys):
            runs.append(record)
    return runs


def _depth_plots(root, work, rows, metadata):
    def temporal(axes):
        for name, run in rows.items():
            axes.plot([row["elapsed_s"] for row in run], [row["frame_mean_mm"] for row in run], label=name)
        axes.axhline(metadata["ground_truth_mm"], linestyle="--", color="gray", label="Entered reference")

    _plot(work / "temporal_depth.png", "SDK time from first sample (s)", "ROI frame mean (mm)", temporal)
    runs = _trend_runs(root, metadata)
    names = sorted({name for run in runs for name in run["variants"]})

    def compare(axes, field):
        for name in names:
            pairs = [(run["ground_truth_mm"], run["variants"].get(name, {}).get(field)) for run in runs]
            pairs = [pair for pair in pairs if pair[1] is not None]
            if pairs:
                axes.scatter(*zip(*pairs), label=name)
        if field == "mean_mm":
            low, high = axes.get_xlim()
            axes.plot([low, high], [low, high], "--", color="gray", label="Ideal")
        else:
            axes.axhline(0, color="gray", linestyle="--")

    _plot(work / "measured_vs_ground_truth.png", "Entered ground-truth depth (mm)", "Measured mean (mm)",
          lambda axes: compare(axes, "mean_mm"))
    _plot(work / "depth_error_vs_distance.png", "Entered ground-truth depth (mm)", "Signed mean bias (mm)",
          lambda axes: compare(axes, "signed_bias_mm"))


def save_depth(root, frame, config, emitter, run, comparisons, series, completion):
    summaries = run.summaries()
    raw_rows = run.rows.get("raw", [])
    frame_numbers = [row["depth_frame_number"] for row in raw_rows]
    gaps = sum(max(new - old - 1, 0) for old, new in zip(frame_numbers, frame_numbers[1:]))
    metadata = {"depth_sequence_gaps": gaps, "series": series, "roi": asdict(run.roi), "ground_truth_mm": run.truth_mm,
                "requested_frames": run.target_frames, "observed_frames": run.frame_count,
                "completion": completion, "comparison_filters": comparisons, "variants": summaries}
    with _experiment(root, "depth", frame, config, emitter, metadata) as (work, destination):
        rows = [{"variant": name, **row} for name, value in run.rows.items() for row in value]
        _write_csv(work / "per_frame.csv", rows)
        _write_csv(work / "summary.csv", [{"variant": k, **v} for k, v in summaries.items()])
        for name, samples in run.samples.items():
            if name in ("raw", "spatial", "temporal"):
                np.save(work / f"{name}_roi_z16.npy", np.stack(samples), allow_pickle=False)
            else:
                offsets = np.concatenate(([0], np.cumsum([len(sample) for sample in samples])))
                np.savez(work / f"{name}_roi_depth_mm.npz", values=np.concatenate(samples), offsets=offsets)
        for name, cloud in run.latest_clouds.items():
            _write_cloud(work / f"{name}_last_roi.ply", cloud)
        _depth_plots(root, work, run.rows, metadata)
    return destination


def _write_cloud(path, points):
    if len(points) and not o3d.io.write_point_cloud(str(path), as_open3d(points)):
        raise OSError(f"Failed to write {path.name}")


def save_planes(root, frame, config, emitter, roi, threshold, comparisons, depth_frames, clouds, fits, errors):
    metadata = {"roi": asdict(roi), "plane_threshold_mm": threshold, "ransac_samples": 3, "ransac_iterations": 500, "comparison_filters": comparisons,
                "variants": {name: result[0] for name, result in fits.items()}, "errors": errors}
    with _experiment(root, "plane", frame, config, emitter, metadata) as (work, destination):
        for name, variant in depth_frames.items():
            if name != "raw":
                np.save(work / f"{name}_aligned_depth_z16.npy", variant.aligned_depth, allow_pickle=False)
        for name, cloud in clouds.items():
            _write_cloud(work / f"{name}.ply", cloud)
        for name, (_, mask, residuals) in fits.items():
            _write_csv(work / f"{name}_residuals.csv",
                       [{"point_index": i, "inlier": int(valid), "absolute_residual_mm": distance}
                        for i, (valid, distance) in enumerate(zip(mask, residuals))])
        _write_csv(work / "summary.csv", [
            {"variant": name, "set": subset, **result[subset]}
            for name, (result, _, _) in fits.items()
            for subset in ("selected", "inliers", "raw_roi_reference") if subset in result])

        def plot(axes):
            for name, (_, mask, residuals) in fits.items():
                axes.hist(residuals, bins=40, histtype="step", label=f"{name} all")
                axes.hist(residuals[mask], bins=40, histtype="step", linestyle="--", label=f"{name} inliers")
            axes.set_yscale("symlog", linthresh=1)

        _plot(work / "plane_residuals.png", "Absolute plane residual (mm)", "Point count", plot)
    return destination


def save_dimension(root, frame, config, emitter, cloud, measurement, filters):
    with _experiment(root, "dimension", frame, config, emitter,
                     {"measurement": measurement, "filters": filters}) as (work, destination):
        _write_cloud(work / "selected_cloud.ply", cloud)
        _write_csv(work / "measurement.csv", [{key: value for key, value in measurement.items()
                                               if key not in ("indices", "endpoints_xyz_m")}])
        _write_csv(work / "endpoints.csv", [{"index": index, "x_m": xyz[0], "y_m": xyz[1], "z_m": xyz[2]}
                                            for index, xyz in zip(measurement["indices"], measurement["endpoints_xyz_m"])])
    return destination
