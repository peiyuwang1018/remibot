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

    def moving(self) -> bool:
        """True while the planned motion is still running (not in the final hold)."""
        return self.k * self.dt <= self.duration


class FeedbackExpert:
    """An expert whose action depends only on the measured joint angles (a Markovian expert).

    The minimum-jerk expert's speed at a pose depends on where the episode started (its phase),
    which the joint angles do not show; a policy that sees only the angles cannot know it. This
    expert moves along the same straight joint-space line to the goal, but each step is computed
    from the current error e = goal - q alone:

        delta = e * min(rate * dt, min_j(v_j * dt / |e_j|))

    far from the goal the step is limited by the joint speeds v_j (the slowest-bound joint at its
    limit, the others scaled so the path stays straight); near the goal it shrinks in proportion
    to the error, an exponential approach with time constant 1/rate. Starting from rest it asks
    for full speed at once; the position loop and the 0.15 rad lead clamp smooth that out.
    """

    def __init__(self, start, goal, dt: float, joint_speed=JOINT_SPEED, rate: float = 3.0,
                 tolerance: float = 0.02) -> None:
        self.goal = np.asarray(goal, dtype=float)
        self.dt = float(dt)
        self.speed = np.asarray(joint_speed, dtype=float)
        self.rate, self.tolerance = float(rate), float(tolerance)
        self.k = 0
        self._error = np.inf

    def act(self, obs) -> np.ndarray:
        self.k += 1
        q = np.asarray(obs, dtype=float)[:6]
        e = self.goal - q
        self._error = float(np.max(np.abs(e)))
        with np.errstate(divide="ignore"):
            limit = np.min(np.where(np.abs(e) > 1e-9, self.speed * self.dt / np.abs(e), np.inf))
        return q + e * min(self.rate * self.dt, limit)

    def moving(self) -> bool:
        return self._error > self.tolerance


EXPERTS = {"minjerk": JointSpaceExpert, "feedback": FeedbackExpert}
