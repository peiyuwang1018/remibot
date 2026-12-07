"""Scripted experts that produce demonstrations.

JointSpaceExpert (task A): a straight line in joint space from where the arm is to the goal,
timed with a minimum-jerk profile s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5 so that no joint exceeds
its speed limit (peak speed of that profile is 1.875 * distance / duration). The action at step k
is the next point on the line, the same convention as the dataset (a_t = q_{t+1} target).

The start poses of task A are chosen so that this straight path is free of collisions, so the
expert succeeds from every start; that makes it the upper reference for the evaluation.
"""

from __future__ import annotations

import numpy as np

JOINT_SPEED = (0.5, 0.5, 0.5, 0.5, 1.0, 1.0)    # rad/s, as MoveIt at the console's 0.5 scaling


class JointSpaceExpert:
    def __init__(self, start, goal, dt: float, joint_speed=JOINT_SPEED) -> None:
        self.start = np.asarray(start, dtype=float)
        self.goal = np.asarray(goal, dtype=float)
        self.dt = float(dt)
        distance = np.abs(self.goal - self.start)
        self.duration = max(float(np.max(1.875 * distance / np.asarray(joint_speed))), self.dt)
        self.k = 0

    def target(self, t: float) -> np.ndarray:
        tau = min(max(t / self.duration, 0.0), 1.0)
        s = tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)
        return self.start + s * (self.goal - self.start)

    def act(self, obs=None) -> np.ndarray:
        """Next joint target; after the motion it keeps commanding the goal."""
        self.k += 1
        return self.target(self.k * self.dt)
