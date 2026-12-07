"""Simulation tasks. Importing this package registers them with gymnasium.

    Remibot/ReachPose-v0   task A: random start pose back to prep, joint angles only
"""

import gymnasium as gym

from .reach_pose import EVAL_SEEDS, PREP, ReachPoseEnv, TaskAConfig

if "Remibot/ReachPose-v0" not in gym.registry:
    gym.register(id="Remibot/ReachPose-v0", entry_point="remibot_sim.tasks.reach_pose:ReachPoseEnv")

__all__ = ["EVAL_SEEDS", "PREP", "ReachPoseEnv", "TaskAConfig"]
