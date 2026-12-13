#!/usr/bin/env python3
"""Regenerate Phase 1.1–1.2 figures from published CSV and JSON evidence."""

import argparse
import csv
from collections import defaultdict
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


BLUE, GREEN, ORANGE, PURPLE = "#285782", "#26837a", "#b8642c", "#74529b"


def csv_rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def json_rows(path):
    return [json.loads(row) for row in path.read_text().splitlines() if row.strip()]


def save(figure, out, file):
    figure.savefig(out/file, dpi=210, bbox_inches="tight", facecolor="white")
    plt.close(figure)


def distribution(root, out):
    runs = {r["tag"]:r for r in csv_rows(root/"distribution/distribution.csv")}
    groups = [
        ("Phase 1 raw · Python", "phase1_python_"), ("Phase 1.2 raw · Python", "phase12_python_"),
        ("Phase 1.2 raw · C++", "phase12_cpp_"), ("640 × 360 · Python", "ai640_"),
        ("Native MJPEG · Python", "passthrough_"), ("Re-encoded JPEG · Python", "reencode_"),
    ]
    figure, axes = plt.subplots(1, 3, figsize=(12, 4), layout="constrained")
    for ax, field, label in zip(axes, ("fps","payload_MB_s","publisher_tree_cpu_pct"),
                                ("Subscriber frames/s", "Subscriber payload (MB/s)", "Publisher CPU (% of one core)")):
        for i, (name,prefix) in enumerate(groups):
            values = [float(runs[f"{prefix}{j}"][field]) for j in (1,2)]
            ax.plot(values, [i,i], color="#949ca3", lw=1.6)
            ax.scatter(values, [i-0.09,i+0.09], c=(BLUE,ORANGE), s=27, zorder=3)
        ax.set(xlabel=label, yticks=list(range(len(groups))))
        ax.set_yticklabels([name for name,_ in groups] if ax is axes[0] else [])
        ax.invert_yaxis()
    axes[0].axvline(28, ls="--", color=GREEN)
    axes[0].text(28.03, 0.53, "28 FPS target", fontsize=8, color=GREEN, va="center")
    figure.suptitle("Microdia synthetic distribution | two 5 s trials per group")
    save(figure, out, "01_distribution.png")

    modes = [
        ("Phase 1.2 raw 1920 × 1080", "phase12_python_1"),
        ("1280 × 720", "ai1280"), ("960 × 540", "ai960"),
        ("640 × 360", "ai640_1"), ("320 × 180", "ai320"),
        ("Native MJPEG 1920 × 1080", "passthrough_1"),
    ]
    figure, ax = plt.subplots(figsize=(8, 4), layout="constrained")
    for i, (label, tag) in enumerate(modes):
        data = runs[tag]
        mb_s, fps = float(data["payload_MB_s"]), float(data["fps"])
        ax.barh(i, mb_s, color=ORANGE if tag.startswith("pass") else BLUE)
        ax.text(mb_s+2, i, f"{mb_s:.2f} MB/s  ·  {fps:.1f} FPS", va="center", fontsize=9)
    ax.set(yticks=range(len(modes)), yticklabels=[name for name,_ in modes], xlabel="Delivered image payload (MB/s)",
           title="Resolution and compression | one Python trial per row", xlim=(0,245))
    ax.invert_yaxis()
    save(figure, out, "02_resolution_and_payload.png")


def recovery(root, out):
    figure, axes = plt.subplots(3, 1, figsize=(10, 5), sharex=True, layout="constrained")
    colors = {"STREAMING":GREEN, "INITIALIZING":"#9ea5af", "DEGRADED":ORANGE,
              "DISCONNECTED":"#a8413e", "RECOVERING":PURPLE, "ERROR":"#482424", "unobserved":"#f1f3f5"}
    for ax, layout in zip(axes, ("shared", "split", "hybrid")):
        rows = json_rows(root/f"reliability/fault_{layout}/health.jsonl")
        for r in rows:
            for index, camera in enumerate(("external_camera", "gripper_camera")):
                state = r["health"].get(camera, {}).get("state", "unobserved")
                ax.broken_barh([(r["elapsed_s"]-r["window_s"], r["window_s"])], (index,0.78),
                               color=colors.get(state, "#9ea5af"))
        ax.set(yticks=[0.39,1.39], yticklabels=["External", "Gripper"], title=layout.title(), ylim=(0,1.85))
        ax.invert_yaxis()
        ax.grid(False)
    axes[-1].set_xlabel("Observer elapsed time (s), 250 ms log windows")
    handles = [plt.Rectangle((0,0),1,1,color=c) for c in colors.values()]
    axes[0].legend(handles, list(colors), loc="upper right", ncol=4, fontsize=7)
    figure.suptitle("Source states during software-injected gripper faults")
    save(figure, out, "03_recovery.png")


def soak(root, out):
    rows = csv_rows(root/"soak/windows.csv")
    streams = defaultdict(list)
    for r in rows:
        streams[r["topic"]].append(r)
    figure, axes = plt.subplots(2, 2, figsize=(11,6), layout="constrained", sharex=True)
    labels = {"external_camera/color/image_raw":"External RGB", "external_camera/depth/image":"Native depth",
              "external_camera/aligned_depth/image":"Aligned depth", "external_camera/points":"Cloud",
              "gripper_camera/ai/image_raw":"Gripper AI RGB"}
    for color, (topic, measurements) in zip((BLUE,GREEN,PURPLE,"#737981",ORANGE), streams.items()):
        x = [float(r["elapsed_s"])/60 for r in measurements]
        axes[0,0].plot(x, [float(r["fps"]) for r in measurements], color=color, label=labels[topic])
        axes[0,1].plot(x, [float(r["age_p95_ms"]) if r["age_p95_ms"] else np.nan for r in measurements],
                       color=color)
    axes[0,0].axhline(28, ls="--", color="#6b7583", lw=1)
    axes[0,0].set_ylabel("Subscriber FPS / cloud Hz")
    axes[0,0].legend(fontsize=8, ncol=2)
    axes[0,1].set_ylabel("Subscriber source age P95 (ms)")
    series = next(iter(streams.values()))
    x = [float(r["elapsed_s"])/60 for r in series]
    axes[1,0].plot(x, [float(r["rss_mib"]) for r in series], color=BLUE)
    axes[1,0].set_ylabel("Camera process RSS (MiB)")
    axes[1,1].plot(x, [float(r["process_cpu_pct"]) if r["process_cpu_pct"] else np.nan for r in series], color=ORANGE)
    axes[1,1].set_ylabel("Camera CPU (% of one core)")
    for ax in axes.flat:
        ax.axvline(10, ls=":", color="#6b7583", lw=1)
    for ax in axes[1,:]:
        ax.set_xlabel("Elapsed time (min)")
    figure.suptitle(f"Synthetic dual-camera soak | {len(series)} windows, nominal 30 s each")
    save(figure, out, "04_soak.png")


def summarize(root):
    def describe(values):
        return {"min": float(min(values)), "median": float(np.median(values)), "max": float(max(values))}

    run = json.loads((root/"soak/run.json").read_text())
    rows = csv_rows(root/"soak/windows.csv")
    health = json_rows(root/"soak/health.jsonl")
    checkpoint = health[19]["elapsed_s"]
    summary = {"requested_seconds": run["requested_seconds"], "elapsed_seconds": run["elapsed_seconds"],
               "state_transitions_observed": run["state_transitions_observed"]}
    for kind, end in (("first_10_minutes", checkpoint), ("full_soak", health[-1]["elapsed_s"])):
        selection = [r for r in rows if float(r["elapsed_s"]) <= end]
        topics = {}
        for topic in dict.fromkeys(r["topic"] for r in selection):
            observations = [r for r in selection if r["topic"] == topic]
            topics[topic] = {
                "windows": len(observations), "frames": sum(int(r["frames"]) for r in observations),
                "reordered_total": max(int(r["reordered_total"]) for r in observations),
                **{name: describe(values) for name in ("fps", "age_p50_ms", "age_p95_ms", "age_max_ms")
                   if (values := [float(r[name]) for r in observations if r[name]])},
            }
            if not topic.endswith("/points"):
                topics[topic]["windows_below_28_fps"] = sum(float(r["fps"]) < 28 for r in observations)
        resources = [r for r in health if r["elapsed_s"] <= end]
        summary[kind] = {"elapsed_seconds": end, "topics": topics, "resources": {name: describe(values)
                         for name in ("rss_mib", "threads", "process_cpu_pct")
                         if (values := [r[name] for r in resources if r[name] is not None])},
                         "last_health": resources[-1]["health"]}
    companion = root/"soak_stages/health.jsonl"
    if companion.exists():
        windows = json_rows(companion)
        stages = defaultdict(list)
        for row in windows:
            for name, metrics in row["stages"].items():
                stages[name].append(metrics)
        keys = ("fps", "duration_p50_ms", "duration_p95_ms", "duration_max_ms",
                "capture_to_publish_p50_ms", "capture_to_publish_p95_ms", "capture_to_publish_max_ms")
        summary["companion"] = {
            "elapsed_seconds": windows[-1]["elapsed_s"],
            "windows": len(windows),
            "stages": {name: {key: describe(values) for key in keys
                              if (values := [float(row[key]) for row in samples if key in row])}
                       for name, samples in stages.items()},
        }
    (root/"soak_summary.json").write_text(json.dumps(summary, indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, default=Path("docs/assets/perception_phase12/benchmarks"))
    parser.add_argument("--figures", type=Path, default=Path("docs/assets/perception_phase12/figures"))
    args = parser.parse_args()
    args.figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"axes.grid": True, "grid.alpha": 0.22, "axes.spines.top": False,
                         "axes.spines.right": False, "font.size": 10})
    distribution(args.evidence, args.figures)
    recovery(args.evidence, args.figures)
    soak(args.evidence, args.figures)
    summarize(args.evidence)


if __name__ == "__main__":
    main()
