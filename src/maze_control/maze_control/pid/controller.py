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
from .unstick import Unstick


class PidPathController:
    def __init__(self, tracker, pid, rate_hz=60.0, state_timeout=0.2,
                 abort_timeout=2.0, max_age=0.0, unstick=None):
        """``unstick``: an Unstick for the PID law (see unstick.py); None =
        off. The LQR and the MPC have their own ``_law_step`` and do not use
        it.

        ``max_age`` (> 0, and a law with ``state_now``, i.e. the LQR and
        the MPC): an update runs on the latest ball state moved to the update
        time, its age (update time minus arrival time) capped at max_age.
        The timer and the camera are not synchronized, so without it an
        update that reuses a state sees the ball and its progress along the
        path up to a period behind the commands in flight, and the command
        jumps back and forth (#58). 0 = use the state as it is."""
        if abort_timeout < state_timeout:
            raise ValueError(f'abort_timeout ({abort_timeout} s) must be at least '
                             f'state_timeout ({state_timeout} s)')
        self.tracker = tracker
        self.pid = pid
        self.unstick = unstick if unstick is not None else Unstick()
        self.rate_hz = float(rate_hz)
        # longest dt one update integrates, after a stall (the node raises it
        # when states, not the timer, set the update times)
        self.max_dt = 2.0 / self.rate_hz
        self.state_timeout = float(state_timeout)
        self.abort_timeout = float(abort_timeout)
        self.max_age = float(max_age)
        self.age = 0.0                # age used by the last update [s]
        self.pos = None
        self.pos_now = None           # the state used by the last update, moved to its time
        self.vel_now = None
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
                   abort_timeout=p['watchdog']['abort_timeout'],
                   unstick=Unstick(**p.get('unstick', {})))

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
            self.pos_now, self.vel_now = self._state_now(t)
            self.target = self.tracker.update(self.pos_now)
            if self.tracker.done:
                self.status = 'done'  # just got into the pocket
            else:
                self.status = 'reached' if self.tracker.reached else 'tracking'
                return self._law_step(dt)
        self.unstick.reset()
        return self.pid.step_zero(dt)

    def _state_now(self, t):
        """The latest ball state moved to time t (see max_age)."""
        state_now = getattr(self.pid, 'state_now', None)
        self.age = min(max(t - self.t_state, 0.0), self.max_age)
        if state_now is None or self.age <= 0.0:
            self.age = 0.0
            return self.pos, self.vel
        return state_now(self.pos, self.vel, self.age)

    def _law_step(self, dt):
        """One step of the control law while tracking (self.target and
        self.pos_now / vel_now are set). Controllers with another kind of
        reference override this.

        A ball stalled under the PID's push is rolled back first (status
        ``unstick``, see unstick.py); at the goal (reached) the PID holds
        it."""
        if self.tracker.reached:
            self.unstick.reset()
        else:
            dist_goal = float(np.linalg.norm(self.pos_now - self.tracker.goal))
            back = self.unstick.update(self.pos_now, self.pid.u, dist_goal, dt)
            if back is not None:
                self.status = 'unstick'
                return self.pid.step_open(back, dt)
        return self.pid.step(self.target, self.pos_now, self.vel_now, dt)
