#!/usr/bin/env python3
"""Train and evaluate the behaviour cloning baseline over a grid: datasets x episodes x keep x seeds.

    uv run python scripts/sweep_bc.py --datasets remibot_task_a_1k remibot_task_a_fb_1k \
        --episodes 25 50 100 200 400 900 --keep last best

For every combination: train the MLP (joint angles only) on the first N training episodes of the
dataset, keep the last epoch or the one with the lowest validation loss, evaluate it on the 50
fixed starts (no video) and record success, Wilson interval, failure kinds, time ratio and
off-path distance. Results go to out/sweeps/<tag>/results.json, results.csv and results.html
(a chart of success against the number of demonstrations, one line per dataset and keep, with
the 95 % intervals, and the full table). --epochs takes several values too. The questions it answers:

- how does success grow with the number of demonstrations?
- does keeping the epoch with the lowest validation loss, or training fewer epochs, help?
- does an expert whose action depends only on the joint angles (feedback) help a policy that
  sees only the joint angles?

Several minutes on the GPU for the default grid. Needs the learn extra.
"""

from __future__ import annotations

import argparse
import csv
import html
import json
import sys
import time
from datetime import datetime
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))
sys.path.insert(0, str(SIM_DIR / "scripts"))

COLORS = ["#257de0", "#f47230", "#00b894", "#ee7fac", "#f2a600", "#008a17"]


def chart_svg(rows: list[dict]) -> str:
    """Success rate against episodes (log x), one line per (dataset, keep), Wilson bars."""
    import math

    w, h, left, right, top, bottom = 760, 420, 70, 220, 30, 60
    xs = sorted({r["episodes"] for r in rows})
    lo_x, hi_x = math.log(min(xs)), math.log(max(xs))
    span = hi_x - lo_x or 1.0

    def px(n):
        return left + (math.log(n) - lo_x) / span * (w - left - right)

    def py(p):
        return top + (1 - p) * (h - top - bottom)

    out = [f'<svg viewBox="0 0 {w} {h}" width="{w}" height="{h}" xmlns="http://www.w3.org/2000/svg" '
           'font-family="sans-serif" font-size="12">']
    for p in (0, 0.25, 0.5, 0.75, 1.0):
        out.append(f'<line x1="{left}" x2="{w - right}" y1="{py(p):.1f}" y2="{py(p):.1f}" stroke="#e4e4e4"/>')
        out.append(f'<text x="{left - 8}" y="{py(p) + 4:.1f}" text-anchor="end" fill="#555">{int(p * 100)} %</text>')
    for n in xs:
        out.append(f'<text x="{px(n):.1f}" y="{h - bottom + 18}" text-anchor="middle" fill="#555">{n}</text>')
    out.append(f'<text x="{(left + w - right) / 2}" y="{h - 18}" text-anchor="middle" fill="#333">'
               'training episodes (log scale)</text>')
    out.append(f'<text x="16" y="{top - 10}" fill="#333">success on the 50 evaluation starts</text>')
    groups: dict = {}
    for r in rows:
        groups.setdefault((r["dataset"], r["keep"], r["epochs"]), {}).setdefault(r["episodes"], []).append(r)
    for i, ((dataset, keep, epochs), by_n) in enumerate(sorted(groups.items())):
        color = COLORS[i % len(COLORS)]
        dash = ' stroke-dasharray="6 4"' if keep == "best" else ""
        points = []
        for n in sorted(by_n):
            runs = by_n[n]
            p = sum(r["success_rate"] for r in runs) / len(runs)
            lo = min(r["wilson_lo"] for r in runs)
            hi = max(r["wilson_hi"] for r in runs)
            x = px(n) + (i - len(groups) / 2) * 3
            out.append(f'<line x1="{x:.1f}" x2="{x:.1f}" y1="{py(lo):.1f}" y2="{py(hi):.1f}" stroke="{color}" '
                       'stroke-opacity="0.45" stroke-width="2"/>')
            out.append(f'<circle cx="{x:.1f}" cy="{py(p):.1f}" r="4" fill="{color}"/>')
            points.append(f"{x:.1f},{py(p):.1f}")
        out.append(f'<polyline points="{" ".join(points)}" fill="none" stroke="{color}" stroke-width="2"{dash}/>')
        ly = top + 10 + i * 22
        out.append(f'<line x1="{w - right + 16}" x2="{w - right + 40}" y1="{ly}" y2="{ly}" stroke="{color}" '
                   f'stroke-width="2"{dash}/>')
        out.append(f'<text x="{w - right + 46}" y="{ly + 4}" fill="#333">{html.escape(dataset.removeprefix("remibot_"))} · {keep} · {epochs} ep</text>')
    out.append("</svg>")
    return "\n".join(out)


def write_html(path: Path, rows: list[dict], title: str) -> None:
    head = ["dataset", "episodes", "keep", "epochs", "seed", "successes", "success_rate", "wilson_lo", "wilson_hi",
            "failures", "time_ratio", "off_path_median_deg", "best_epoch", "val_loss"]
    table = ["<table><tr>" + "".join(f"<th>{h}</th>" for h in head) + "</tr>"]
    for r in rows:
        cells = []
        for h in head:
            v = r[h]
            if isinstance(v, float):
                v = f"{v:.3f}"
            elif isinstance(v, dict):
                v = ", ".join(f"{k} {n}" for k, n in sorted(v.items())) or "–"
            cells.append(f"<td>{html.escape(str(v))}</td>")
        table.append("<tr>" + "".join(cells) + "</tr>")
    table.append("</table>")
    path.write_text(f"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>{html.escape(title)}</title>
<style>body{{font-family:sans-serif;margin:24px;color:#222}}table{{border-collapse:collapse;font-size:13px}}
td,th{{border-bottom:1px solid #ddd;padding:4px 8px;text-align:right}}th{{background:#f4f4f4}}</style></head>
<body><h2>{html.escape(title)}</h2>
<p>Each point: one policy (MLP on joint angles) trained on the first N training episodes and run from the
50 fixed evaluation starts; bars: 95 % Wilson interval; dashed: the epoch with the lowest validation loss.</p>
{chart_svg(rows)}
{"".join(table)}
</body></html>""")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--datasets", nargs="+", default=["remibot_task_a_1k"])
    parser.add_argument("--episodes", type=int, nargs="+", default=[25, 50, 100, 200, 400, 900])
    parser.add_argument("--keep", nargs="+", choices=("last", "best"), default=["last"])
    parser.add_argument("--seeds", type=int, nargs="+", default=[0])
    parser.add_argument("--epochs", type=int, nargs="+", default=[300])
    parser.add_argument("--tag", help="folder under out/sweeps (default: date and time)")
    args = parser.parse_args()

    from remibot_sim.bc import BCConfig, BCPolicy, fit
    from remibot_sim.evaluation import evaluate, wilson
    from train_bc import load_frames

    tag = args.tag or datetime.now().strftime("%Y%m%d-%H%M")
    out = SIM_DIR / "out" / "sweeps" / tag
    out.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    total = len(args.datasets) * len(args.episodes) * len(args.keep) * len(args.seeds) * len(args.epochs)
    started = time.monotonic()
    k = 0
    for dataset in args.datasets:
        root = SIM_DIR / "out" / "datasets" / dataset
        splits = json.loads((root / "splits.json").read_text())
        frames = load_frames(root)
        for n in args.episodes:
            if n > len(splits["train"]):
                print(f"{dataset}: only {len(splits['train'])} training episodes, skipping N={n}")
                continue
            for keep, epochs, seed in [(a, b, c) for a in args.keep for b in args.epochs for c in args.seeds]:
                    k += 1
                    config = BCConfig(epochs=epochs, seed=seed, keep=keep)
                    model, history = fit(frames, splits["train"][:n], splits["val"], config, log=None)
                    name = f"{dataset}_n{n}_{keep}_e{epochs}_s{seed}"
                    report = evaluate(BCPolicy(model, False, name))
                    lo, hi = wilson(report.successes, report.n)
                    ok = [e for e in report.episodes if e.success]
                    best = min(history, key=lambda r: r["val_loss"])
                    off = sorted(e.max_off_path_deg for e in report.episodes)
                    row = {"dataset": dataset, "episodes": n, "keep": keep, "epochs": epochs, "seed": seed,
                           "successes": report.successes, "n_eval": report.n,
                           "success_rate": report.successes / report.n, "wilson_lo": lo, "wilson_hi": hi,
                           "failures": report.failures(),
                           "time_ratio": (sorted(e.time_s / e.expert_time_s for e in ok)[len(ok) // 2]
                                          if ok else float("nan")),
                           "off_path_median_deg": off[len(off) // 2],
                           "best_epoch": best["epoch"], "val_loss": (best if keep == "best" else history[-1])["val_loss"]}
                    rows.append(row)
                    fails = ", ".join(f"{a} {b}" for a, b in sorted(row["failures"].items())) or "-"
                    print(f"[{k}/{total}] {dataset:22} N={n:4d} {keep:4} {epochs:4d} ep seed {seed}: "
                          f"{report.successes:2d}/50 ({100 * lo:.0f}-{100 * hi:.0f} %)  fail: {fails}  "
                          f"off-path {row['off_path_median_deg']:.1f} deg  "
                          f"({time.monotonic() - started:.0f} s)", flush=True)
                    (out / "results.json").write_text(json.dumps(rows, indent=1))
    with open(out / "results.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        for r in rows:
            writer.writerow({**r, "failures": json.dumps(r["failures"])})
    write_html(out / "results.html", rows, f"BC sweep {tag}")
    print(f"Results: {out.relative_to(SIM_DIR)}/results.html (open with xdg-open), results.json, results.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
