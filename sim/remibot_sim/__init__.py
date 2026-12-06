"""Remibot simulation: MuJoCo model, tasks, demonstrations, conversion and evaluation."""

from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent
MODEL_DIR = PACKAGE_DIR / "model"
SCENE_XML = MODEL_DIR / "scene.xml"
ARM_XML = MODEL_DIR / "remibot.xml"
