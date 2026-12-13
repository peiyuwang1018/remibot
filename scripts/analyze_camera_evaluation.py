#!/usr/bin/env python3
"""Regenerate the December 2026 camera evaluation from saved files only."""

import argparse
import csv
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gripper_camera.calibration import compare_models, detect_corners, undistortion_maps
from gripper_camera.experiments import CalibrationSession

VARIANTS = ("raw", "spatial", "temporal", "voxel", "statistical")
COLORS = dict(zip(VARIANTS, ("#24374b", "#bb5729", "#237f80", "#7569a7", "#5a7728")))
REFERENCE_FLAGS = {"20261211T175456.268101Z-depth": "suspect_400mm_reference",
                   "20261211T180319.059566Z-depth": "suspect_800mm_reference"}
PRIMARY = "20261211T192312.717362Z-calibration"
SECONDARY_START = "20261211T193818.157052Z"
FIGURE_STYLE = {
    "font.family": "DejaVu Sans", "font.size": 10, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.22,
    "axes.titleweight": "bold", "legend.frameon": False, "pdf.fonttype": 42,
}


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def write_results(output, name, rows):
    columns = list(dict.fromkeys(key for row in rows for key in row))
    with (output / f"{name}.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        writer.writerows({
            key: json.dumps(value, ensure_ascii=False) if isinstance(value, (dict, list)) else value
            for key, value in row.items()
        } for row in rows)


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for block in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def source(inventory, directory, kind, n, unit, status, conditions):
    inventory.append({"session": directory.name, "kind": kind, "samples": n, "sample_unit": unit,
                      "status": status, "source": f"{directory.parent.name}/{directory.name}",
                      "conditions": conditions,
                      "files": {p.name: {"bytes": p.stat().st_size, "sha256": sha(p)}
                                for p in sorted(directory.iterdir()) if p.is_file()}})


def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def interval_stats(ms):
    return {"interval_count": len(ms), "interval_mean_ms": float(np.mean(ms)),
            "interval_std_ms": float(np.std(ms)), "interval_p95_ms": float(np.percentile(ms, 95)),
            "interval_max_ms": float(np.max(ms))}


def depth_analysis(root, inventory):
    results, paired = [], []
    for path in sorted(root.glob("*-depth")):
        m = read_json(path / "metadata.json")
        n = m["observed_frames"]
        truth = m["ground_truth_mm"]
        status = REFERENCE_FLAGS.get(path.name, "complete" if n else "empty_closed")
        source(inventory, path, "depth", n, "distinct recorded depth frames", status,
               {"reference_mm": truth, "roi": m["roi"], "series": m["series"],
                "requested_frames": m["requested_frames"], "filters": m["comparison_filters"],
                "profile": m["camera_configuration"], "emitter": m["emitter_settings"]})
        if not n:
            continue
        records = read_csv(path / "per_frame.csv")
        raw_rows = [r for r in records if r["variant"] == "raw"]
        ms = np.diff([float(r["depth_timestamp_ms"]) for r in raw_rows])
        ids = np.array([int(r["depth_frame_number"]) for r in raw_rows])
        raw_valid = None
        for variant in VARIANTS:
            rows = [r for r in records if r["variant"] == variant]
            assert len(rows) == n == len(raw_rows)
            assert all(a["depth_frame_number"] == b["depth_frame_number"] for a, b in zip(rows, raw_rows))
            if variant in ("raw", "spatial", "temporal"):
                stack = np.load(path / f"{variant}_roi_z16.npy", allow_pickle=False)
                samples = stack.reshape(n, -1) * (m["depth_scale_m_per_unit"] * 1000)
                if variant == "raw":
                    raw_valid = stack != 0
                else:
                    assert np.array_equal(raw_valid, stack != 0), (path, variant)
            else:
                with np.load(path / f"{variant}_roi_depth_mm.npz", allow_pickle=False) as archive:
                    samples = np.split(archive["values"], archive["offsets"][1:-1])
            finite = [a[np.isfinite(a) & (a > 0)] for a in samples]
            counts = np.asarray([len(a) for a in finite])
            means = np.asarray([a.mean() if len(a) else np.nan for a in finite])
            assert np.array_equal(counts, [int(r["valid_samples"]) for r in rows])
            assert np.allclose(means, [float(r["frame_mean_mm"] or "nan") for r in rows], equal_nan=True)
            valid = means[np.isfinite(means)]
            errors = valid - truth
            bias = float(errors.mean()) if len(valid) else None
            roi = m["roi"]
            pixel_variant = variant in ("raw", "spatial", "temporal")
            depth_fill = 100 * int(counts.sum()) / (n * roi["width"] * roi["height"])
            denom = sum(int(r["raw_point_count"] or 0) for r in rows)
            proc = [float(r["processing_ms"]) for r in rows]
            result = {
                "session": path.name, "variant": variant, "quality": status, "reference_mm": truth,
                "roi": list(roi.values()), "frames": n, "valid_frames": len(valid),
                "valid_samples": int(counts.sum()), "mean_mm": float(valid.mean()) if len(valid) else None,
                "bias_mm": bias, "absolute_bias_mm": abs(bias) if bias is not None else None,
                "relative_error_pct": 100 * abs(bias) / truth if bias is not None else None,
                "rmse_mm": rms(errors) if len(valid) else None,
                "temporal_sd_mm": float(valid.std()) if len(valid) else None,
                "p95_absolute_error_mm": float(np.percentile(abs(errors), 95)) if len(valid) else None,
                "median_mm": float(np.median(valid)) if len(valid) else None,
                "peak_to_peak_mm": float(np.ptp(valid)) if len(valid) else None,
                "mean_within_frame_sd_mm": float(np.mean([a.std() for a in finite if len(a)])) if len(valid) else None,
                "valid_depth_pct": depth_fill if pixel_variant else None,
                "retained_points_pct": 100 * int(counts.sum()) / denom if denom else None,
                "mean_processing_ms": float(np.mean(proc)), "p95_processing_ms": float(np.percentile(proc, 95)),
                "sequence_gaps": int(np.maximum(np.diff(ids) - 1, 0).sum()),
                "recorded_fps": (n - 1) * 1000 / float(ms.sum()), **interval_stats(ms),
            }
            for field, saved in {"bias_mm": "signed_bias_mm", "rmse_mm": "rmse_mm",
                                 "temporal_sd_mm": "temporal_std_mm", "p95_absolute_error_mm": "p95_absolute_error_mm"}.items():
                assert np.isclose(result[field], m["variants"][variant][saved])
            results.append(result)
            if variant == "raw":
                baseline = means
            else:
                delta = (means - baseline)
                delta = delta[np.isfinite(delta)]
                paired.append({"session": path.name, "variant": variant, "quality": status, "reference_mm": truth,
                               "paired_frames": len(delta), "shift_mean_mm": float(np.mean(delta)),
                               "shift_sd_mm": float(delta.std()), "shift_min_mm": float(delta.min()),
                               "shift_max_mm": float(delta.max())})
    return results, paired


def read_xyz(path):
    """Read the binary vertex-only PLY schema emitted by the project recorder."""
    schema = {"double": "<f8", "float": "<f4", "uchar": "u1"}
    with path.open("rb") as file:
        if file.readline().strip() != b"ply":
            raise ValueError(f"Invalid PLY: {path}")
        assert file.readline().strip() == b"format binary_little_endian 1.0"
        properties, count = [], 0
        for line in file:
            tokens = line.decode("ascii").split()
            if tokens[:2] == ["element", "vertex"]:
                count = int(tokens[2])
            elif tokens[0] == "element":
                raise ValueError(f"Unexpected PLY element: {tokens}")
            elif tokens[0] == "property":
                properties.append((tokens[2], schema[tokens[1]]))
            elif tokens[0] == "end_header":
                break
        vertices = np.fromfile(file, dtype=np.dtype(properties), count=count)
    assert len(vertices) == count
    return np.column_stack([vertices[k] for k in ("x", "y", "z")])


def spatial_replay(raw, alpha, delta, iterations, half_up):
    """Replay the 2.59.2 Z16 passes with hole filling disabled.

    The counterfactual keeps the same sweeps and depth gate comparisons but
    carries fractional values between steps. It is not the SDK disparity path.
    """
    data = raw.astype(np.float32)
    height, width = data.shape

    def blend(current, prior, mask):
        mixed = current * alpha + prior * (1 - alpha)
        current[mask] = (np.floor(mixed[mask] + 0.5) if half_up else mixed[mask])

    for _ in range(iterations):
        for x in range(1, width - 1):
            prior, current = data[:, x - 1], data[:, x]
            diff = abs(current - prior)
            blend(current, prior, (prior >= 1) & (current >= 1) & (diff >= 1) & (diff <= delta))
        for x in range(width - 2, -1, -1):
            current, prior = data[:, x], data[:, x + 1]
            blend(current, prior, (prior >= 1) & (current > 1) & (abs(current - prior) <= delta))
        for y in range(1, height):
            prior, current = data[y - 1], data[y]
            blend(current, prior, abs(current - prior) < delta)
        for y in range(height - 2, -1, -1):
            current, prior = data[y], data[y + 1]
            blend(current, prior, (prior >= 1) & (current >= 1) & (abs(current - prior) < delta))
    data[raw == 0] = 0
    return data


def distribution(values):
    return {"mean_mm": float(values.mean()), "rmse_mm": rms(values), "p95_mm": float(np.percentile(values, 95))}


def plane_analysis(root, inventory):
    results, replay = [], []
    for path in sorted(root.glob("*-plane")):
        m = read_json(path / "metadata.json")
        raw = np.load(path / "aligned_depth_z16.npy")
        roi = m["roi"]
        area = np.s_[roi["y"]:roi["y"] + roi["height"], roi["x"]:roi["x"] + roi["width"]]
        mask = raw[area] > 0
        scale = m["depth_scale_m_per_unit"] * 1000
        observed = float(np.median(raw[area][mask]) * scale)
        raw_xyz = read_xyz(path / "raw.ply")
        source(inventory, path, "plane", 1, "shared snapshot", "no independent distance label",
               {"roi": roi, "threshold_mm": m["plane_threshold_mm"], "raw_roi_points": len(raw_xyz),
                "errors": m["errors"], "filters": m["comparison_filters"],
                "profile": m["camera_configuration"], "emitter": m["emitter_settings"]})
        for variant, fit in m["variants"].items():
            xyz = raw_xyz if variant == "raw" else read_xyz(path / f"{variant}.ply")
            normal, offset = np.asarray(fit["equation"])[:3], fit["equation"][3]
            residual = 1000 * abs(xyz @ normal + offset)
            inliers = residual <= m["plane_threshold_mm"]
            saved = read_csv(path / f"{variant}_residuals.csv")
            assert np.allclose(residual, [float(r["absolute_residual_mm"]) for r in saved], atol=1e-8)
            assert np.array_equal(inliers, [int(r["inlier"]) for r in saved])
            results.append({
                "session": path.name, "variant": variant, "raw_roi_median_depth_mm": observed,
                "point_count": len(xyz), "inliers": int(inliers.sum()), "inlier_pct": 100 * float(inliers.mean()),
                "threshold_mm": m["plane_threshold_mm"], "fitted_plane": fit["equation"],
                "normal_tilt_from_rgb_z_deg": float(np.rad2deg(np.arccos(min(1, abs(normal[-1]))))),
                "processing_ms": fit["processing_ms"],
                **{f"{group}_{key}": value for group, samples in
                   (("selected", residual), ("inlier", residual[inliers]),
                    ("raw_reference", 1000 * abs(raw_xyz @ normal + offset)))
                   for key, value in distribution(samples).items()},
            })
        cfg = m["comparison_filters"]["filters_on_aligned_z16"]["spatial"]
        parameters = (cfg["Filter Smooth Alpha"], cfg["Filter Smooth Delta"], int(cfg["Filter Magnitude"]))
        saved = np.load(path / "spatial_aligned_depth_z16.npy")
        integer = spatial_replay(raw, *parameters, half_up=True)
        floating = spatial_replay(raw, *parameters, half_up=False)
        replay.append({
            "session": path.name, "raw_roi_median_depth_mm": observed,
            "full_frame_pixels": raw.size, "full_frame_mismatch_pixels": int(np.count_nonzero(saved != integer)),
            "roi_mismatch_pixels": int(np.count_nonzero(saved[area] != integer[area])),
            "saved_shift_mm": float(np.mean(saved[area][mask].astype(float) - raw[area][mask]) * scale),
            "integer_replay_shift_mm": float(np.mean(integer[area][mask] - raw[area][mask]) * scale),
            "continuous_replay_shift_mm": float(np.mean(floating[area][mask] - raw[area][mask]) * scale),
        })
    return results, replay


def dimensions_and_snapshots(depth_root, data_root, inventory):
    dimensions, endpoints, snapshots = [], [], []
    for path in sorted(depth_root.glob("*-dimension")):
        m = read_json(path / "metadata.json")
        rows = read_csv(path / "endpoints.csv")
        indices = [int(r["index"]) for r in rows]
        xyz = np.asarray([[float(r[k]) for k in ("x_m", "y_m", "z_m")] for r in rows])
        assert np.allclose(xyz, read_xyz(path / "selected_cloud.ply")[indices])
        truth = m["measurement"]["ground_truth_mm"]
        measured = float(np.linalg.norm(xyz[0] - xyz[1]) * 1000)
        assert np.isclose(measured, m["measurement"]["distance_mm"])
        raw = np.load(path / "aligned_depth_z16.npy")
        scale = m["depth_scale_m_per_unit"] * 1000
        intr = m["intrinsics"]["rgb"]
        # The recorded RGB distortion coefficients are zero.
        assert not any(intr["coefficients"])
        for index, (x, y, z) in zip(indices, xyz):
            u = round(intr["fx"] * x / z + intr["ppx"])
            v = round(intr["fy"] * y / z + intr["ppy"])
            patch = raw[max(0, v-2):v+3, max(0, u-2):u+3]
            valid = patch[patch > 0] * scale
            endpoints.append({"session": path.name, "cloud_vertex": index, "u_px": u, "v_px": v,
                              "x_m": x, "y_m": y, "z_m": z, "patch_valid_pixels": len(valid),
                              "patch_pixels": patch.size, "patch_z_p95_minus_p05_mm":
                              float(np.diff(np.percentile(valid, [5, 95]))[0]) if len(valid) else None})
        status = "suspect_reference_or_feature_correspondence" if truth < 20 else "one manual pick"
        dimensions.append({"session": path.name, "frame": m["frame_numbers"]["Depth"],
                           "reference_mm": truth, "measured_mm": measured, "signed_error_mm": measured-truth,
                           "absolute_error_mm": abs(measured-truth), "relative_error_pct": 100*abs(measured-truth)/truth,
                           "delta_rgb_z_mm": 1000 * abs(float(xyz[0, 2] - xyz[1, 2])), "quality": status})
        source(inventory, path, "dimension", 1, "endpoint pair", status,
               {"reference_mm": truth, "capture_depth_id": m["frame_numbers"]["Depth"], "filters": m["filters"],
                "profile": m["camera_configuration"], "emitter": m["emitter_settings"]})
    sources = [data_root / name for name in ("rgbd_experiments", "cloud_experiments")]
    sources.extend(sorted((data_root / "docker-scratch").glob("remibot-*")))
    for folder in sources:
        subdir = folder.name
        for path in sorted(folder.iterdir()):
            if not path.is_dir():
                continue
            m = read_json(path / "metadata.json")
            data = {"session": path.name, "kind": subdir, "frame_ids": m["frame_numbers"]}
            for name in ("native", "aligned"):
                z = np.load(path / f"{name}_depth_z16.npy")
                positive = z[z > 0] * (1000 * m["depth_scale_m_per_unit"])
                data.update({f"{name}_fill_pct": 100 * len(positive) / z.size,
                             f"{name}_median_z_mm": float(np.median(positive))})
            if (path / "cloud.ply").exists():
                xyz = read_xyz(path / "cloud.ply")
                data["cloud_vertices"] = len(xyz)
                assert len(xyz) == m["point_count"]
            snapshots.append(data)
            source(inventory, path, subdir, 1, "snapshot", "no metric target or timing trace", m)
    return dimensions, endpoints, snapshots


def focus_analysis(root, inventory):
    rows, windows = [], []
    for path in sorted(root.glob("*-focus")):
        m = read_json(path / "metadata.json")
        f = m["focus"]
        times, scores = np.asarray(f["window"]).T
        assert np.isclose(np.median(scores), f["sharpness"]["median"])
        image = cv2.imread(str(path / "rgb.png"))
        x0, y0, x1, y1 = m["roi_bounds_px"]
        gray = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
        score = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        quality = m["image_quality"]
        b = quality["brightness"]
        rows.append({"session": path.name, "series": f["series"], "reference_mm": f["measured_distance_mm"],
                     "roi_px": m["roi_bounds_px"], "frames": len(scores), "median": float(np.median(scores)),
                     "mean": float(scores.mean()), "sd": float(scores.std()), "p05": float(np.percentile(scores, 5)),
                     "p95": float(np.percentile(scores, 95)), "snapshot_sharpness": score,
                     "snapshot_gray_mean": b["mean_gray_8bit"], "snapshot_dark_pct": b["underexposed_pct"],
                     "snapshot_bright_pct": b["overexposed_pct"], "timing": quality["timing"],
                     "camera": m["camera"], "notes": f["notes"]})
        windows.extend({"session": path.name, "elapsed_s": t, "laplacian_variance_gray2": s}
                       for t, s in zip(times.tolist(), scores.tolist()))
        source(inventory, path, "focus", len(scores), "frame scores in one window",
               "varying target appearance and distance; one saved image per window",
               {"series": f["series"], "reference_mm": f["measured_distance_mm"], "roi": m["roi_bounds_px"],
                "camera": m["camera"]})
    return rows, windows


def redetect(image, board, saved):
    corners = detect_corners(image, board)
    if corners is not None:
        return corners, "project detector"
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    for new_width in (800, 1024, 640, 1280, width):
        small = cv2.resize(gray, None, fx=new_width/width, fy=new_width/width, interpolation=cv2.INTER_AREA)
        found, grid = cv2.findChessboardCorners(small, board.shape, flags)
        if found:
            grid = (grid + 0.5) * np.array([width/small.shape[1], height/small.shape[0]], np.float32) - 0.5
            return cv2.cornerSubPix(gray, grid, (5, 5), (-1, -1), (3, 40, 0.001)).reshape(-1, 2), f"independent classic {new_width}px"
    refined = cv2.cornerSubPix(gray, saved.copy(), (5, 5), (-1, -1), (3, 40, 0.001))
    return refined, "local refinement seeded with saved coordinates"


def calibration_analysis(root, inventory):
    sessions = [CalibrationSession.open(p) for p in sorted(root.glob("*-calibration/session.json"))]
    main = next(s for s in sessions if s.path.name == PRIMARY)
    previous = [s for s in sessions if s is not main and s.path.name < SECONDARY_START]
    additional = [s for s in sessions if s.path.name >= SECONDARY_START]
    verified, view_rows = {}, []
    for s in sessions:
        assert s.board == main.board and s.profile == main.profile
        verified[s.path.name] = []
        for i, (v, saved) in enumerate(zip(s.views, s.points), 1):
            path = s.path / v["file"]
            image = cv2.imread(str(path))
            assert image is not None and image.shape[1::-1] == s.size
            corners, method = redetect(image, s.board, saved)
            if rms(np.linalg.norm(corners[::-1] - saved, axis=1)) < rms(np.linalg.norm(corners - saved, axis=1)):
                corners = corners[::-1].copy()
            verified[s.path.name].append((s.path.name, i, saved))
            view_rows.append({"session": s.path.name, "view": i, "file": v["file"],
                              "timestamp_utc": v["timestamp_utc"], "redetection_rms_px": rms(np.linalg.norm(corners-saved, axis=1)),
                              "redetection_method": method, "camera": v["camera"], "corners_px": saved.tolist()})
        source(inventory, s.path, "calibration", len(s.views), "board images",
               "additional sessions" if s in additional else "historical 41-image cohort",
               {"profile": s.profile, "board": vars(s.board), "has_saved_fit": bool(s.result),
                "camera": s.views[0]["camera"]})
    train = verified[PRIMARY]
    independent = [row for s in previous for row in verified[s.path.name]]
    extra = [row for s in additional for row in verified[s.path.name]]
    points = np.asarray([x[2] for x in train])
    changed = np.sqrt(np.mean(np.sum(np.diff(points, axis=0)**2, axis=-1), axis=1))
    groups = np.split(np.arange(len(train)), np.flatnonzero(changed > 20) + 1)
    representatives = [int(g[np.argmin(np.mean(np.sum((points[g]-np.median(points[g], axis=0))**2, axis=-1), axis=1))])
                       for g in groups]
    independent_reps = []
    for s in previous:
        views = verified[s.path.name]
        centers = np.asarray([x[2].mean(axis=0) for x in views])
        independent_reps.append(views[int(np.argmin(np.linalg.norm(centers-np.median(centers, axis=0), axis=1)))])
    fits, errors, per_image = {}, [], []
    for name, training, validation in (
        ("historical", train, independent), ("pose_reduced", [train[i] for i in representatives], independent_reps),
        ("additional_sessions", train, extra),
    ):
        views = training + validation
        fit = compare_models(main.board, main.size, [r[2] for r in views], marked=range(len(training), len(views)))
        fits[name] = fit
        for model, result in fit["models"].items():
            for split, regions in result["evaluation"]["summary"].items():
                for region, entry in (regions or {}).items():
                    errors.append({"comparison": name, "model": model, "split": split, "region": region, **entry})
            for (session, index, _), entry in zip(views, result["evaluation"]["per_image"]):
                per_image.append({"comparison": name, "model": model, "session": session, "view": index, **entry})
    coverage = {}
    for key, rows in (("primary", train), ("historical", train+independent), ("all", train+independent+extra)):
        coords = np.concatenate([r[2] for r in rows])
        grid = np.histogram2d(coords[:, 1], coords[:, 0], bins=4, range=[[0, main.size[1]], [0, main.size[0]]])[0].astype(int)
        coverage[key] = {"bins_4x4": grid.tolist(), "bounds_min_px": coords.min(axis=0).tolist(),
                         "bounds_max_px": coords.max(axis=0).tolist(), "corners": len(coords)}
    info = {"fits": fits, "coverage": coverage, "pose_groups_1_based": [(g+1).tolist() for g in groups],
            "representative_views_1_based": [i+1 for i in representatives],
            "held_out_representatives": [[r[0], r[1]] for r in independent_reps]}
    return info, view_rows, errors, per_image, main


def timing_analysis(evidence, inventory):
    rows = []
    for path in sorted(evidence.rglob("*")):
        if not path.is_file():
            continue
        category = path.parent.name
        m = read_json(path) if path.suffix == ".json" else None
        status = "original diagnostic output"
        counts = None
        if category == "benchmarks":
            if path.stem == "d435-solo":
                streams = {"D435i RGB": m["rgb"], "D435i depth": m["depth"]}
            elif path.stem == "dual-1080":
                streams = {"D435i RGB": m["d435i"]["rgb"], "D435i depth": m["d435i"]["depth"],
                           "Microdia RGB": m["gripper"]}
            elif "frames" in m:
                streams = {"Microdia RGB": m}
            else:
                streams = {}
            counts = {name: r["frames"] for name, r in streams.items()}
            for stream, r in streams.items():
                rows.append({"session": path.stem, "layer": "standalone capture", "stream": stream,
                             "frames": r["frames"], "fps": r.get("decoded_fps", r["fps"]),
                             "seconds": r.get("seconds", m.get("seconds", m.get("d435i", {}).get("seconds"))),
                             "sequence_gaps": r["sequence_gaps"], "duplicate_ids": r["sequence_duplicates"],
                             "interval_clock": "V4L2 buffer" if stream == "Microdia RGB" else "RealSense SDK",
                             **{f"interval_{k}_ms": v for k, v in r["interval_ms"].items()},
                             "usb_video_payload_mbps": r.get("video_payload_mbps"),
                             "luma": r.get("central_luma_8bit"), "failures": r.get("capture_failures"),
                             "requested": r.get("requested"), "negotiated": r.get("negotiated"),
                             "controls": r.get("control_readback"), "decode_ms": r.get("decode_ms"),
                             "cpu_pct_one_core": m.get("cpu_percent_one_core"), "peak_rss_mib": m.get("peak_rss_mib")})
            status = "aggregate bench counters; individual timestamps unavailable" if streams else "control log"
        if category == "ros2" and m and "received" in m:
            counts = {name: r["received"] for name, r in m["received"].items()}
            for stream, r in m["received"].items():
                diag = m.get("publisher_diagnostics", {}).get(stream, {})
                rows.append({"session": path.stem, "layer": "ROS 2 simulation" if path.stem == "sim" else "ROS 2 physical",
                             "stream": stream, "frames": r["received"], "fps": r["fps"],
                             "ros_payload_MB_s": r["payload_MB_s"],
                             "matching_camera_info": m["checks"].get(stream + "/matching_camera_info"),
                             "publisher_age_p95_ms": float(diag["capture_to_publish_p95_ms"]) if diag else None})
            status = "aggregate subscriber/publisher counters; individual timestamps unavailable"
        if category == "ros2" and path.stem == "comparison":
            counts = {key: len(rows) for key, rows in m["scores"].items()}
            status = "nominal mounting simulation scores"
        if category == "kernel":
            counts = len(path.read_text(encoding="utf-8").splitlines())
            status = "filtered original kernel journal lines in UTC"
        if category == "viewer":
            counts = len(m) if isinstance(m, list) else None
            status = "viewer validation; D435i hashes polled, not a sensor frame census"
        inventory.append({"session": path.name, "kind": category, "source": str(path.relative_to(evidence.parent)),
                          "samples": counts, "status": status, "bytes": path.stat().st_size, "sha256": sha(path)})
    return rows


def save_figure(fig, output, name):
    fig.savefig(output / f"{name}.png", dpi=210, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def depth_figures(output, depth, paired, plane, replay, dimensions):
    accepted = [r for r in depth if r["quality"] == "complete"]
    fig, grid = plt.subplots(2, 2, figsize=(10, 7), layout="constrained")
    for ax, (field, label) in zip(grid.flat, (("bias_mm", "Signed bias (mm)"), ("rmse_mm", "RMSE (mm)"),
                                             ("temporal_sd_mm", "Temporal SD (mm)"), ("valid_depth_pct", "Valid depth (%)"))):
        for variant in VARIANTS:
            rows = [r for r in accepted if r["variant"] == variant and r[field] is not None]
            if rows:
                ax.scatter([r["reference_mm"] for r in rows], [r[field] for r in rows],
                           s=27, facecolors="none", edgecolors=COLORS[variant], label=variant)
        ax.set(xlabel="Entered target distance (mm)", ylabel=label)
    grid[0, 0].axhline(0, color="grey", lw=1)
    grid[0, 1].legend(ncol=2, fontsize=8)
    fig.suptitle("D435i planar-target depth | 15 retained runs, 300 frames per run")
    save_figure(fig, output, "01_depth_accuracy")

    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    for variant in VARIANTS[1:]:
        rows = [r for r in paired if r["variant"] == variant]
        axes[0].scatter([r["reference_mm"] for r in rows], [r["shift_mean_mm"] for r in rows],
                        facecolors="none", edgecolors=COLORS[variant], label=variant)
    axes[0].set(xlabel="Entered reference (mm)", ylabel="Paired shift from raw (mm)",
                title="17 runs, 300 time-matched frames each")
    axes[0].legend(ncol=2, fontsize=8, loc="center right")
    for key, label, marker in (("saved_shift_mm", "Saved Z16", "o"), ("continuous_replay_shift_mm", "Fractional replay", "x")):
        axes[1].scatter([r["raw_roi_median_depth_mm"] for r in replay], [r[key] for r in replay],
                        marker=marker, label=label, s=24)
    axes[1].set(xlabel="Raw ROI snapshot median depth (mm)", ylabel="Spatial shift from raw (mm)",
                title="14 snapshots, quantization comparison")
    axes[1].legend()
    for ax in axes:
        ax.axhline(0, color="#8c98a4", lw=0.8)
    save_figure(fig, output, "02_filter_comparison")

    fig, axes = plt.subplots(1, 3, figsize=(12, 4), layout="constrained")
    for ax, (field, label) in zip(axes, (("selected_rmse_mm", "Selected-point RMSE (mm)"),
                                         ("raw_reference_rmse_mm", "Common raw-ROI RMSE (mm)"),
                                         ("inlier_pct", "Inliers within 2 mm (%)"))):
        for variant in VARIANTS:
            rows = [r for r in plane if r["variant"] == variant]
            ax.scatter([r["raw_roi_median_depth_mm"] for r in rows], [r[field] for r in rows],
                       facecolors="none", edgecolors=COLORS[variant], label=variant, s=25)
        ax.set(xlabel="Raw ROI snapshot median Z (mm)", ylabel=label)
    axes[1].legend(ncol=2, fontsize=8)
    fig.suptitle("D435i plane residuals | 14 single-frame fits per variant")
    save_figure(fig, output, "03_plane_fitting")

    fig, axes = plt.subplots(1, 2, figsize=(9.5, 3.8), layout="constrained", width_ratios=(2.3, 1))
    for ax, rows, title in ((axes[0], dimensions[:3], "Three suspect reference or feature pairs"),
                            (axes[1], dimensions[3:], "One 100 mm reference")):
        y = np.arange(len(rows))
        ax.barh(y, [r["signed_error_mm"] for r in rows], color="#5c7487")
        ax.set(yticks=y, yticklabels=[f'{r["reference_mm"]:g} mm, pair {dimensions.index(r)+1}' for r in rows],
               title=title, xlabel="Measured minus entered reference (mm)")
        ax.axvline(0, color="grey", lw=0.8)
    save_figure(fig, output, "04_dimension_errors")


def focus_figures(output, focus, root):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    distances = sorted({r["reference_mm"] for r in focus})
    for i, d in enumerate(distances):
        rows = [r for r in focus if r["reference_mm"] == d]
        label = "384 x 216 px ROI" if i == 0 else "192 x 108 px ROI" if i == len(distances)-1 else None
        color = "#374f76" if d < 500 else "#bb5729"
        axes[0].scatter([d]*len(rows), [r["median"] for r in rows], label=label, color=color)
        for j, r in enumerate(rows):
            x = i + (j-(len(rows)-1)/2)*0.20
            axes[1].vlines(x, r["p05"], r["p95"], color=color, lw=2)
            axes[1].scatter(x, r["median"], color=color, s=13)
    axes[0].set(xlabel="Entered working distance (mm)", title="14 capture-window medians")
    axes[0].legend()
    axes[1].set(xticks=range(len(distances)), xticklabels=[f"{d:g}" for d in distances],
                xlabel="Entered working distance (mm)", title="Within-window P05 to P95 | 30–35 scores each")
    for ax in axes:
        ax.set_ylabel("Laplacian variance (gray level²)")
    save_figure(fig, output, "05_microdia_focus")

    fig, axes = plt.subplots(2, 3, figsize=(10, 4.7), layout="constrained")
    for ax, d in zip(axes.flat, distances):
        r = next(r for r in focus if r["reference_mm"] == d)
        image = cv2.imread(str(root / r["session"] / "rgb.png"))
        x0, y0, x1, y1 = r["roi_px"]
        ax.imshow(cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2RGB))
        ax.set_title(f"{d:g} mm | {x1-x0} × {y1-y0} px")
        ax.axis("off")
    fig.suptitle("Focus target appearance | first saved ROI at each distance")
    save_figure(fig, output, "06_focus_roi_examples")


def calibration_figures(output, calibration, per_image, main):
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.4), layout="constrained")
    for ax, key in zip(axes, ("primary", "historical", "all")):
        spec = calibration["coverage"][key]
        grid = np.asarray(spec["bins_4x4"])
        hm = ax.imshow(grid, cmap="Blues", vmin=0, vmax=max(map(max, calibration["coverage"]["all"]["bins_4x4"])),
                       extent=(0, 1920, 1080, 0), aspect="auto")
        for (i, j), count in np.ndenumerate(grid):
            ax.text(j*480+240, i*270+135, str(count), ha="center", va="center",
                    color="white" if count > hm.norm.vmax*0.52 else "#182738", fontsize=9)
        ax.set(title=f"{key.title()} | {spec['corners']:,} corners", xlabel="u (px)", ylabel="v (px)")
        ax.grid(False)
    save_figure(fig, output, "07_checkerboard_coverage")

    fits = calibration["fits"]
    models = list(fits["historical"]["models"])
    fig, axes = plt.subplots(1, 3, figsize=(11, 4), layout="constrained")
    for ax, (key, fit) in zip(axes, fits.items()):
        for i, model in enumerate(models):
            summary = fit["models"][model]["evaluation"]["summary"]
            entries = [summary[split][region] for split, region in (
                ("training", "overall"), ("held_out", "overall"), ("held_out", "central"), ("held_out", "peripheral"))]
            heights = [e["rms_px"] or 0 for e in entries]
            bars = ax.bar(np.arange(4) + (i-0.5)*0.36, heights, width=0.34, label=model,
                          color=("#386283", "#be633d")[i])
            ax.bar_label(bars, [str(e["corners"]) if e["corners"] else "" for e in entries], fontsize=7, padding=2)
        ax.set(xticks=range(4), xticklabels=["Train", "Held\nall", "Held\ncentral", "Held\nperiph."],
               title=key.replace("_", " ").title(), ylabel="Reprojection RMS (px)")
        ax.margins(y=0.20)
    axes[0].legend(fontsize=8, loc="upper left")
    fig.suptitle("Microdia model comparison | numbers above bars are scored corners")
    save_figure(fig, output, "08_reprojection_models")

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), layout="constrained")
    for ax, cohort in zip(axes, ("historical", "additional_sessions")):
        for i, model in enumerate(models):
            rows = [r for r in per_image if r["comparison"] == cohort and r["model"] == model and r["split"] == "held_out"]
            ax.plot(range(1, len(rows)+1), [r["overall"]["rms_px"] for r in rows], linestyle="none", marker="o",
                    ms=4, color=("#386283", "#be633d")[i], label=model)
        ax.set(title=cohort.replace("_", " ").title(), xticks=range(1, len(rows)+1),
               xlabel="Held-out view index in session order (27 scored corners each)", ylabel="RMS (px)")
        ax.legend()
    save_figure(fig, output, "09_held_out_images")

    image = cv2.imread(str(main.path / main.views[0]["file"]))
    fig, axes = plt.subplots(1, 3, figsize=(11, 3), layout="constrained")
    examples = [("Raw", image)]
    for model, result in fits["historical"]["models"].items():
        x_map, y_map = undistortion_maps(result, main.size)
        examples.append((model.title() + " rectification", cv2.remap(image, x_map, y_map, cv2.INTER_LINEAR)))
    for ax, (label, frame) in zip(axes, examples):
        ax.imshow(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        ax.set_title(label)
        ax.axis("off")
    fig.suptitle("Same 1920 × 1080 training frame | output K held at each fitted K")
    save_figure(fig, output, "10_undistortion")


def timing_figures(output, rows):
    fig, axes = plt.subplots(1, 2, figsize=(12, 5), layout="constrained")
    benchmark = [r for r in rows if r["session"] in ("dual-1080", "d435-solo") or
                 (r["layer"] == "standalone capture" and r["stream"] == "Microdia RGB")]
    y = np.arange(len(benchmark))
    axes[0].errorbar([r["interval_mean_ms"] for r in benchmark], y, xerr=[r["interval_std_ms"] for r in benchmark],
                     fmt="o", color="#3a657e", capsize=2, label="Mean ± SD")
    axes[0].scatter([r["interval_p95_ms"] for r in benchmark], y, marker="|", color="#bb5729", label="P95")
    axes[0].set(yticks=y, yticklabels=[f'{r["session"]} / {r["stream"]} ({r["frames"]})' for r in benchmark],
                xlabel="Device timestamp interval (ms)", title="Capture benchmarks | frames in parentheses")
    axes[0].tick_params(axis="y", labelsize=7)
    axes[0].legend(fontsize=8)
    lookup = {
        ("dual-1080", "D435i RGB"): "D435i RGB",
        ("dual-1080", "D435i depth"): "D435i depth",
        ("dual-1080", "Microdia RGB"): "Microdia RGB",
    }
    names = {"external_camera/color": "D435i RGB", "external_camera/depth": "D435i depth",
             "external_camera/aligned_depth": "Aligned depth", "external_camera/left_ir": "Left IR",
             "external_camera/right_ir": "Right IR", "external_camera/points": "Cloud",
             "gripper_camera/color": "Microdia RGB"}
    groups = list(names.values())
    for i, (session, label) in enumerate((("dual-1080", "Dual capture"), ("physical-ir", "ROS 2 physical + IR"),
                                         ("gripper-final", "ROS 2 gripper only"), ("sim", "ROS 2 simulation"))):
        selected = [(lookup.get((session, r["stream"])) or names.get(r["stream"]), r["fps"]) for r in rows if r["session"] == session]
        axes[1].scatter([rate for _, rate in selected], [groups.index(name)+(i-1.5)*0.16 for name, _ in selected],
                        label=label, s=25)
    axes[1].set(yticks=range(len(groups)), yticklabels=groups, xlabel="Delivered frames/s (cloud in Hz)",
                title="Capture rates and ROS 2 subscriber rates", xlim=(0, 33))
    axes[1].legend(fontsize=8, loc="center right")
    save_figure(fig, output, "11_frame_timing")


def architecture_figures(output):
    fig, ax = plt.subplots(figsize=(11, 4.4), layout="constrained")
    ax.set(xlim=(0, 11), ylim=(0, 4.4))
    ax.axis("off")
    entries = [
        (1.4, 3.6, "D435i · fixed\nRGB, native depth, optional IR"),
        (1.4, 2.2, "Microdia · eye-in-hand\nV4L2 MJPEG"),
        (1.4, 0.8, "MuJoCo + joint state\nIdeal modeled cameras"),
        (5.0, 3.6, "SDK reader + registration\nRGB optical Z + cloud"),
        (5.0, 2.2, "V4L2 reader + JPEG decode\nOptional rectification"),
        (5.0, 0.8, "Simulation renderer\nShared /clock, nominal mounts"),
        (9.1, 3.1, "ROS 2 sensor messages\nCameraInfo, timing, diagnostics"),
        (9.1, 1.65, "TF and approximate RGB pairs\nMeasured physical mounts pending"),
    ]
    for x, y, label in entries:
        ax.text(x, y, label, ha="center", va="center", fontsize=10,
                bbox={"boxstyle": "round,pad=0.55", "facecolor": "#e9f1f5", "edgecolor": "#8faab9"}, zorder=3)
    for start, end in (((2.8, 3.6), (3.77, 3.6)), ((2.8, 2.2), (3.77, 2.2)), ((2.8, 0.8), (3.7, 0.8)),
                       ((6.25, 3.6), (7.72, 3.20)), ((6.25, 2.2), (7.72, 2.96)),
                       ((6.42, 0.8), (7.56, 1.54)), ((9.1, 2.63), (9.1, 2.06))):
        ax.annotate("", xy=end, xytext=start, arrowprops={"arrowstyle": "->", "color": "#526779", "lw": 1.35})
    fig.suptitle("Remibot6 dual-camera data paths")
    save_figure(fig, output, "12_dual_camera_architecture")

    fig, ax = plt.subplots(figsize=(11, 3), layout="constrained")
    ax.axis("off")
    content = [
        ["Depth", "Raw Z baseline, 0.3–0.8 m trial", "Fixture datum and repeat placements"],
        ["Eye-in-hand", "200 mm focus checkpoint", "Bracket, tip visibility, close-up task tests"],
        ["Optics", "Fisheye evaluation baseline", "Rigid board, perimeter, physical FOV"],
        ["ROS 2", "Independent streams and optical TF checked", "Optimized physical load, USB and synchronization"],
        ["Robot geometry", "Nominal mount simulation", "Hand-eye and task-space error validation"],
    ]
    table = ax.table(cellText=content, colLabels=["Area", "Evidence / preliminary choice", "Validation still needed"],
                     colWidths=[0.16, 0.38, 0.46], cellLoc="left", loc="center")
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1, 1.8)
    for (row, _), cell in table.get_celld().items():
        cell.set_edgecolor("white")
        cell.set_facecolor("#35556e" if row == 0 else "#edf3f7" if row % 2 else "#dce8ef")
        if row == 0:
            cell.set_text_props(color="white", weight="bold", ha="left")
    save_figure(fig, output, "13_validation_status")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-root", type=Path, default=ROOT / "data",
                        help="Folder containing depth_experiments, cloud_experiments and rgbd_experiments")
    parser.add_argument("--optics-root", type=Path, help="Readable gripper_optics folder; defaults to DATA_ROOT/gripper_optics")
    parser.add_argument("--output", type=Path, default=ROOT / "data/camera_evaluation_summary")
    parser.add_argument("--figures", type=Path, default=ROOT / "docs/assets/camera_evaluation")
    parser.add_argument("--evidence", type=Path, default=ROOT / "data/camera_evaluation_summary/evidence")
    args = parser.parse_args()
    optics = args.optics_root or args.data_root / "gripper_optics"
    depth_root = args.data_root / "depth_experiments"
    inputs = (depth_root, args.data_root / "cloud_experiments", args.data_root / "rgbd_experiments", optics, args.evidence)
    for path in inputs:
        if not path.is_dir():
            parser.error(f"Required input directory unavailable: {path}")
    for path in (args.output, args.figures):
        if any(path.resolve().is_relative_to(root.resolve()) for root in inputs):
            parser.error(f"Output cannot be inside original evidence: {path}")
        path.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    plt.rcParams.update(FIGURE_STYLE)
    inventory = []
    depth, paired = depth_analysis(depth_root, inventory)
    plane, replay = plane_analysis(depth_root, inventory)
    dimensions, endpoints, snapshots = dimensions_and_snapshots(depth_root, args.data_root, inventory)
    focus, focus_windows = focus_analysis(optics, inventory)
    calibration, views, errors, per_image, session = calibration_analysis(optics, inventory)
    timing = timing_analysis(args.evidence, inventory)
    tables = {"inventory": inventory, "depth": depth, "paired_filters": paired, "plane": plane, "spatial_replay": replay,
              "dimensions": dimensions, "dimension_endpoints": endpoints, "snapshots": snapshots, "focus": focus,
              "focus_windows": focus_windows, "calibration_views": views, "calibration_errors": errors,
              "calibration_per_image": per_image, "timing": timing}
    for name, rows in tables.items():
        write_results(args.output, name, rows)
    result = {"versions": {"python": sys.version.split()[0], "numpy": np.__version__, "opencv": cv2.__version__,
                           "matplotlib": matplotlib.__version__},
              "session_counts": dict(Counter(r["kind"] for r in inventory)), "calibration": calibration, **tables}
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    depth_figures(args.figures, depth, paired, plane, replay, dimensions)
    focus_figures(args.figures, focus, optics)
    calibration_figures(args.figures, calibration, per_image, session)
    timing_figures(args.figures, timing)
    architecture_figures(args.figures)
    print(f"Analyzed {len(inventory)} source records; wrote {len(tables)} CSV tables, results.json and 13 figures.")


if __name__ == "__main__":
    main()
