"""Tracker + PID + state watchdog, independent of ROS.

The ROS node feeds it ``on_path`` / ``on_state`` from its subscriptions and
calls ``update`` from a 60 Hz timer. Tests drive it the same way with
simulated time.

Tracking loss (contract 2 in docs/interfaces.md): no good ball state for
``state_timeout`` levels the board (status ``timeout``); if good states come
back the run carries on. Lost for ``abort_timeout`` during a run stops the
run: it stays stopped, even if states come back, until a new path starts the
next run.

Done (status ``done``): once the ball centre is within ``tracker.done_radius``
of the goal it is in the goal pocket and cannot be steered out, so the board
ramps back to level (rate limited, as on a timeout) and stays there until a new
path starts the next run. Done takes precedence over the watchdog: a ball lost
from view in the pocket keeps the status ``done``.
"""

import numpy as np

from ..common.path_tracker import PathTracker
from .pid_law import PIDController


class PidPathController:
    def __init__(self, tracker, pid, rate_hz=60.0, state_timeout=0.2,
                 abort_timeout=2.0):
        if abort_timeout < state_timeout:
            raise ValueError(f'abort_timeout ({abort_timeout} s) must be at least '
                             f'state_timeout ({state_timeout} s)')
        self.tracker = tracker
        self.pid = pid
        self.rate_hz = float(rate_hz)
        # longest dt one update integrates, after a stall (the node raises it
        # when states, not the timer, set the update times)
        self.max_dt = 2.0 / self.rate_hz
        self.state_timeout = float(state_timeout)
        self.abort_timeout = float(abort_timeout)
        self.pos = None
        self.vel = None
        self.t_state = None
        self.t_last = None
        self.target = None
        self.status = 'no_state'
        self.stopped = False
        self._raw_path = None

    @classmethod
    def from_params(cls, p):
        """Build from the nested ``ros__parameters`` dict of config/pid.yaml."""
        lim, pid, trk = p['limits'], p['pid'], p['tracker']
        tracker = PathTracker.from_params(trk)
        ctrl = PIDController(kp=pid['kp'], ki=pid['ki'], kd=pid['kd'],
                             i_max=pid['i_max'],
                             v_stall=pid['v_stall'],
                             v_hold=pid['v_hold'],
                             i_decay=pid['i_decay'],
                             max_tilt=lim['max_tilt'],
                             max_rate=lim['max_rate'])
        return cls(tracker, ctrl, rate_hz=p['rate_hz'],
                   state_timeout=p['watchdog']['state_timeout'],
                   abort_timeout=p['watchdog']['abort_timeout'])

    def on_path(self, points):
        """Load a path. Returns False if it equals the current one (a
        republished path must not reset the progress along it, except after
        done)."""
        pts = np.asarray(points, float).reshape(-1, 2)
        old = self._raw_path
        # After done, the same path again is a replan (the ball put back at
        # the start): a new run. In the pocket, it only re-latches done.
        if old is not None and pts.shape == old.shape \
                and np.allclose(pts, old, atol=1e-6) and not self.tracker.done:
            return False
        self._raw_path = pts
        self.tracker.set_path(pts)
        self.pid.reset()
        self.stopped = False          # a new path starts a new run
        return True

    def on_state(self, t, pos, vel):
        self.pos = np.asarray(pos, float)
        self.vel = np.asarray(vel, float)
        self.t_state = float(t)

    def update(self, t):
        """Return np.array([tilt_x, tilt_y]) (rad, BoardTilt) for time t (s)."""
        nominal = 1.0 / self.rate_hz
        dt = nominal if self.t_last is None else t - self.t_last
        dt = min(max(dt, 0.0), self.max_dt)     # bound the step after a stall
        self.t_last = t

        if self.t_state is not None and t - self.t_state > self.abort_timeout \
                and self.tracker.has_path and not self.tracker.done:
            self.stopped = True       # tracking lost for good during a run: stop it

        if self.tracker.done:
            self.status = 'done'      # latched: level the board until a new path
        elif self.stopped:
            self.status = 'stopped'
        elif self.t_state is None:
            self.status = 'no_state'
        elif t - self.t_state > self.state_timeout:
            self.status = 'timeout'
        elif not self.tracker.has_path:
            self.status = 'no_path'
        else:
            self.target = self.tracker.update(self.pos)
            if self.tracker.done:
                self.status = 'done'  # just got into the pocket
            else:
                self.status = 'reached' if self.tracker.reached else 'tracking'
                return self._law_step(dt)
        return self.pid.step_zero(dt)

    def _law_step(self, dt):
        """One step of the control law while tracking (self.target is set).
        Controllers with another kind of reference override this."""
        return self.pid.step(self.target, self.pos, self.vel, dt)
