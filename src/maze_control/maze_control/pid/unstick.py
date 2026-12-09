"""Unstick: roll a stalled ball back and let the PID send it at the spot again
(pure numpy, no ROS).

Stage 5, 2026-12-07, L2: the ball came to rest against the right outer wall
and stayed 65 s with both axes at their limits (x: kp * e plus the integral at
i_max, y: max_tilt). More push was not available; a ball that reached the same
place rolling got past. So a stall under a push is answered by moving the ball
instead of pushing longer:

* Stall: the ball stays within ``stall_radius`` of one point for
  ``stall_time`` while the command is at least ``push_min`` and the goal is
  more than ``goal_clear`` away. Standing still with a small command (the
  ball settled) or at the goal is not a stall. The test is on the push, not
  on the limits: every replan clears the PID's integral, and the stalled ball
  was replanned 19 to 41 times a run, so the command is often under the limit.
* Back-off: tilt ``back_tilt`` against the command the ball stalled under
  (or along ``back_dir`` when the caller gives one: the speed-mode PID gives
  back along the path, since its command then also pushes off a wall and
  backing against it pushed the ball into the wall, 2026-12-08),
  until the ball is ``back_dist`` from the stall point or ``back_time`` has
  passed. Then the PID takes over again; the ball is behind the look-ahead
  target and arrives at the spot with speed.

The state is the ball's, not the path's: a new path does not reset it.
"""

import numpy as np


class Unstick:
    def __init__(self, stall_time=0.0, stall_radius=0.005, push_min=0.035,
                 back_tilt=0.04, back_dist=0.015, back_time=1.0,
                 goal_clear=0.03):
        self.stall_time = float(stall_time)       # 0: off
        self.stall_radius = float(stall_radius)
        self.push_min = float(push_min)
        self.back_tilt = float(back_tilt)
        self.back_dist = float(back_dist)
        self.back_time = float(back_time)
        self.goal_clear = float(goal_clear)
        self.count = 0                # back-offs started
        self.reset()

    def reset(self):
        """Forget the stall and end a back-off (tracking lost, done, ...)."""
        self.active = False
        self._anchor = None           # where the ball has been standing
        self._t = 0.0                 # time stalled there, or in the back-off
        self._back = np.zeros(2)

    def update(self, pos, u, dist_goal, dt, back_dir=None):
        """``pos``: ball position, ``u``: the last tilt command, ``dist_goal``:
        ball to goal [m], ``back_dir``: unit direction of a back-off (None:
        against u). Returns the tilt to command instead of the PID's while
        backing off, None otherwise."""
        if self.stall_time <= 0.0:
            return None
        pos = np.asarray(pos, float)
        if self.active:
            self._t += dt
            if np.linalg.norm(pos - self._anchor) >= self.back_dist \
                    or self._t >= self.back_time:
                self.reset()
                return None
            return self._back.copy()

        if self._anchor is None \
                or np.linalg.norm(pos - self._anchor) > self.stall_radius:
            self._anchor = pos.copy()
            self._t = 0.0
        push = float(np.linalg.norm(u))
        if push < self.push_min or dist_goal <= self.goal_clear:
            self._t = 0.0
            return None
        self._t += dt
        if self._t < self.stall_time:
            return None
        self.active = True
        self.count += 1
        self._t = 0.0
        d = None if back_dir is None else np.asarray(back_dir, float)
        if d is None or not np.linalg.norm(d) > 0.0:
            d = -np.asarray(u, float) / push
        self._back = self.back_tilt * d / np.linalg.norm(d)
        return self._back.copy()
