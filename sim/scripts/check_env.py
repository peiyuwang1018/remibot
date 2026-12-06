#!/usr/bin/env python3
"""Check that this machine is ready for the Remibot simulation work.

    uv run python scripts/check_env.py

Prints one line per check (OK / WARN / FAIL / SKIP) and a summary. Nothing is installed or changed.
Learning checks (torch, CUDA, LeRobot) are reported as SKIP when the "learn" extra is not installed:
    uv sync --extra learn
"""

from __future__ import annotations

import importlib
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_DIR.parent
results: list[tuple[str, str, str]] = []


def report(status: str, name: str, detail: str = "") -> None:
    results.append((status, name, detail))
    print(f"{status:5} {name:26} {detail}")


def version_of(module: str) -> str | None:
    try:
        mod = importlib.import_module(module)
    except Exception:
        return None
    return getattr(mod, "__version__", "installed")


def run(cmd: list[str]) -> str | None:
    if not shutil.which(cmd[0]):
        return None
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=20).stdout.strip()
    except Exception:
        return None


def main() -> int:
    print(f"Remibot sim environment check, {platform.platform()}\n")

    py = sys.version_info
    report("OK" if py >= (3, 12) else "FAIL", "python", f"{platform.python_version()} at {sys.executable}")

    uv = run(["uv", "--version"])
    report("OK" if uv else "WARN", "uv", uv or "not on PATH (install: https://docs.astral.sh/uv/)")

    branch = run(["git", "-C", str(REPO_ROOT), "branch", "--show-current"])
    report("OK" if branch else "WARN", "git branch", branch or "unknown")

    for module in ("numpy", "yaml", "gymnasium", "PIL"):
        v = version_of(module)
        report("OK" if v else "FAIL", module, v or "missing, run: uv sync")

    mj = version_of("mujoco")
    report("OK" if mj else "FAIL", "mujoco", mj or "missing, run: uv sync")
    if mj:
        import mujoco

        scene = SIM_DIR / "remibot_sim" / "model" / "scene.xml"
        try:
            model = mujoco.MjModel.from_xml_path(str(scene))
            data = mujoco.MjData(model)
            for _ in range(500):
                mujoco.mj_step(model, data)
            report("OK", "load and step scene", f"{model.njnt} joints, {model.nu} actuators, 1 s simulated")
        except Exception as exc:
            report("FAIL", "load and step scene", str(exc).splitlines()[0])
            model = None

        gl = os.environ.get("MUJOCO_GL", "default")
        if model is not None:
            try:
                with mujoco.Renderer(model, 240, 320) as renderer:
                    mujoco.mj_forward(model, data)
                    renderer.update_scene(data, camera="front")
                    img = renderer.render()
                report("OK", "offscreen render", f"MUJOCO_GL={gl}, image {img.shape[1]}x{img.shape[0]}, mean {img.mean():.0f}")
            except Exception as exc:
                hint = " (on a headless Linux machine try MUJOCO_GL=egl)" if sys.platform.startswith("linux") else ""
                report("FAIL", "offscreen render", f"MUJOCO_GL={gl}: {str(exc).splitlines()[0]}{hint}")

    if sys.platform == "darwin":
        report("OK" if shutil.which("mjpython") else "WARN", "mjpython (macOS viewer)",
               "found" if shutil.which("mjpython") else "not on PATH; needed for launch_passive")

    torch_v = version_of("torch")
    if torch_v is None:
        report("SKIP", "torch", "learn extra not installed")
    else:
        import torch

        report("OK", "torch", torch_v)
        if torch.cuda.is_available():
            report("OK", "CUDA", f"{torch.cuda.get_device_name(0)}, torch CUDA {torch.version.cuda}")
        elif getattr(torch.backends, "mps", None) and torch.backends.mps.is_available():
            report("OK", "Apple MPS", "available")
        else:
            report("WARN", "GPU", "none visible to torch; training runs on CPU")

    lr = version_of("lerobot")
    report("SKIP" if lr is None else "OK", "lerobot", lr or "learn extra not installed")

    smi = run(["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"])
    if smi is not None:
        report("OK" if smi else "WARN", "nvidia-smi", smi or "no GPU listed")
    elif sys.platform.startswith("linux"):
        report("WARN", "nvidia-smi", "not found")

    ff = run(["ffmpeg", "-version"])
    report("OK" if ff else "WARN", "ffmpeg", ff.splitlines()[0] if ff else "not found (LeRobot video datasets need it)")

    fails = [r for r in results if r[0] == "FAIL"]
    warns = [r for r in results if r[0] == "WARN"]
    print(f"\n{len(results)} checks: {len(fails)} FAIL, {len(warns)} WARN")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())
