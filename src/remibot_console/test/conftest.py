"""The existing tests describe the five-axis arm; pin it so a shell with REMIBOT_ARM=6dof
does not change them. Six-axis checks load their arm explicitly (test_arm_config.py)."""
import os

os.environ["REMIBOT_ARM"] = "5dof"
os.environ.pop("REMIBOT_MOTOR_CONFIG", None)
