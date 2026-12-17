"""Tracker + PID + state watchdog, independent of ROS.

The ROS node feeds it ``on_path`` / ``on_state`` from its subscriptions and
calls ``update`` from a 60 Hz timer. Tests drive it the same way with
simulated time.

Tracking loss (contract 2 in docs/interfaces.md): no good ball state for
``state_timeout`` levels the board (status ``timeout``); if good states come
back the run carries on. Lost for ``abort_timeout`` during a run stops the
run: it stays stopped, even if states come back, until a new path starts the
next run.

Speed mode (config ``reference``, v_ref > 0): along the path the ball
follows the speed profile of common/speed_profile.py (the LQR's and the MPC's:
v_ref on straights, v_turn at a 90 deg turn, braking at a_ref before it) and
across it a PD plus an integral of the cross-track offset that learns the
floor's slope (pid_law.py). The planner's route gives the geometry; the
profile, built from it on every new path, gives the speed. Within slow_dist
of the goal the look-ahead law takes over. v_ref 0 = the look-ahead law all
the way (as before).

Done (status ``done``): once the ball centre is within ``tracker.done_radius``
of the goal it is in the goal pocket and cannot be steered out, so the board
ramps back to level (rate limited, as on a timeout) and stays there until a new
path starts the next run. Done takes precedence over the watchdog: a ball lost
from view in the pocket keeps the status ``done``.
"""

import numpy as np

from ..common.path_tracker import PathTracker
from ..common.speed_profile import PROFILE_DS, build_profile, check_positive
from .pid_law import PIDController


class PidPathController:
    def __init__(self, tracker, pid, rate_hz=60.0, state_timeout=0.2,
                 abort_timeout=2.0, max_age=0.0, reference=None,
                 stuck_window=0.0, stuck_radius=0.0, vel_tau=0.0):
        """``max_age`` (> 0, and a law with ``state_now``, i.e. the LQR and
        the MPC): an update runs on the latest ball state moved to the update
        time, its age (update time minus arrival time) capped at max_age.
        The timer and the camera are not synchronized, so without it an
        update that reuses a state sees the ball and its progress along the
        path up to a period behind the commands in flight, and the command
        jumps back and forth (#58). 0 = use the state as it is.

        ``reference`` (PID only): dict with v_ref, v_turn, a_ref,
        corner_window, slow_dist (as config/lqr.yaml's); None or v_ref <= 0
        = the look-ahead law. Named pid_* here: the LQR subclass has its own
        reference. Speed mode only: ``reference['along_lead']`` (default 0)
        sets the push direction, the path's direction that far past the
        ball's progress; ``stuck_window`` / ``stuck_radius`` (> 0): the ball
        counts as stuck once every state of the last stuck_window stayed
        within stuck_radius of their mean (rocking in place included), and
        the PID's stall integrator then builds up. In speed mode a replan
        keeps the stall integrator (L2 replanned every ~0.45 s while the
        ball was stuck, 2026-12-08, and each one cleared it).

        ``vel_tau`` (> 0, s): first-order low-pass on the ball velocity the
        law uses (every use: D term, kv, the push direction's lead), per state
        with alpha = 1 - exp(-dt / vel_tau). 2026-12-16: the board's 7.5-12 Hz
        shake comes back through the KF velocity into the command (6-12 Hz of
        tilt_cmd ~0.1 deg); 0 = off (as before). Reset at a new run."""
        if abort_timeout < state_timeout:
            raise ValueError(f'abort_timeout ({abort_timeout} s) must be at least '
                             f'state_timeout ({state_timeout} s)')
        self.tracker = tracker
        self.pid = pid
        ref = dict(reference or {})
        self.pid_reference = None
        if float(ref.get('v_ref', 0.0)) > 0.0:
            check_positive('reference', v_turn=ref['v_turn'], a_ref=ref['a_ref'],
                           corner_window=ref['corner_window'], slow_dist=ref['slow_dist'])
            ref['v_turn'] = min(float(ref['v_turn']), float(ref['v_ref']))
            self.pid_reference = {k: float(ref[k]) for k in
                                  ('v_ref', 'v_turn', 'a_ref', 'corner_window', 'slow_dist')}
        self.pid_profile = None       # (s, v) of the current path, speed mode
        if self.pid_reference is not None:
            self.pid_reference['along_lead'] = float(ref.get('along_lead', 0.0))
            self.pid_reference['lead_time'] = float(ref.get('lead_time', 0.0))
            self.pid_reference['i_n_zone'] = float(ref.get('i_n_zone', np.inf))
        self.stuck_window = float(stuck_window)
        self.stuck_radius = float(stuck_radius)
        self._hist = []               # (t, pos) of the last stuck_window, speed mode
        self._t_now = None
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
        self.vel_tau = float(vel_tau)
        if self.vel_tau < 0.0:
            raise ValueError(f'vel_tau ({vel_tau} s) must be >= 0')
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
                             max_rate=lim['max_rate'],
                             kv=pid.get('kv', 0.0), u_loss=pid.get('u_loss', 0.0),
                             ki_n=pid.get('ki_n', 0.0), i_n_max=pid.get('i_n_max', 0.0))
        ctrl_stuck = dict(stuck_window=pid.get('stuck_window', 0.0),
                          stuck_radius=pid.get('stuck_radius', 0.0),
                          vel_tau=pid.get('vel_tau', 0.0))
        return cls(tracker, ctrl, rate_hz=p['rate_hz'],
                   state_timeout=p['watchdog']['state_timeout'],
                   abort_timeout=p['watchdog']['abort_timeout'],
                   reference=p.get('reference'), **ctrl_stuck)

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
        new_run = self.tracker.done or self.stopped or not self.tracker.has_path
        self.tracker.set_path(pts)
        if self.pid_reference is None or new_run:
            self.pid.reset()
        if self.pid_reference is not None:
            r = self.pid_reference
            grid, v = build_profile(self.tracker, r['v_ref'], r['v_turn'],
                                    r['a_ref'], r['corner_window'], PROFILE_DS)
            # brake to 0 at the goal at a_ref too: the look-ahead law that takes
            # over within slow_dist cannot stop a ball arriving at v_ref (220 ms lag)
            v = np.minimum(v, np.sqrt(2.0 * r['a_ref'] * np.maximum(self.tracker.length - grid, 0.0)))
            self.pid_profile = (grid, v)
        if new_run:
            self.vel = None           # the velocity filter starts from the next state
        self.stopped = False          # a new path starts a new run
        return True

    def on_state(self, t, pos, vel):
        vel = np.asarray(vel, float)
        if self.vel_tau > 0.0 and self.vel is not None and self.t_state is not None:
            dt = float(t) - self.t_state
            if 0.0 < dt < self.abort_timeout:
                vel = self.vel + (1.0 - np.exp(-dt / self.vel_tau)) * (vel - self.vel)
        self.pos = np.asarray(pos, float)
        self.vel = vel
        self.t_state = float(t)

    def update(self, t):
        """Return np.array([tilt_x, tilt_y]) (rad, BoardTilt) for time t (s)."""
        nominal = 1.0 / self.rate_hz
        dt = nominal if self.t_last is None else t - self.t_last
        dt = min(max(dt, 0.0), self.max_dt)     # bound the step after a stall
        self.t_last = t
        self._t_now = t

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
        self._hist = []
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
        reference override this. At the goal (reached) the PID holds the
        ball with the look-ahead law."""
        if self.pid_reference is None or self.tracker.reached:
            self._hist = []
            return self.pid.step(self.target, self.pos_now, self.vel_now, dt)
        along, xt = self._speed_reference()
        stuck = self._stuck() and along[2] >= 1.0   # near the goal: the speed test as before
        return self.pid.step(self.target, self.pos_now, self.vel_now, dt,
                             along=along, xt=xt, stuck=stuck)

    def _stuck(self):
        """Every ball state of the last stuck_window within stuck_radius of
        their mean. Positions in board axes, so replans do not reset it."""
        if self.stuck_window <= 0.0 or self.stuck_radius <= 0.0:
            return False
        t = self._t_now
        self._hist.append((t, self.pos_now.copy()))
        while len(self._hist) > 1 and self._hist[1][0] <= t - self.stuck_window:
            self._hist.pop(0)
        if t - self._hist[0][0] < self.stuck_window - 1e-9:
            return False              # not a full window yet
        pts = np.array([p for _, p in self._hist])
        return bool(np.linalg.norm(pts - pts.mean(axis=0), axis=1).max() < self.stuck_radius)

    def _speed_reference(self):
        """Speed mode: ((t, v_ref, w), xt) for pid.step. t = the path's
        direction along_lead past the ball's progress: taken at the look-ahead
        target (3 cm), it turned at a corner while the ball was still beside
        the wall tip and pushed it into the tip's end (L2 lower-left wall
        tip, 2026-12-08). v_ref at the look-ahead target, so the speed
        brakes before a corner; w from the ball's distance to the end of the path; xt = the
        ball's cross-track offset (path point at its progress minus the
        ball), None within slow_dist of the goal."""
        trk, r = self.tracker, self.pid_reference
        s = trk.progress
        s_tgt = min(s + trk.lookahead, trk.length)
        grid, v = self.pid_profile
        v_ref = float(np.interp(s_tgt, grid, v))
        w = float(np.clip((trk.length - s) / r['slow_dist'], 0.0, 1.0))
        lead = r['along_lead'] + r['lead_time'] * abs(float(self.vel_now @ trk.tangent_at(s)))
        t_hat = trk.tangent_at(min(s + lead, trk.length))
        t_ball = trk.tangent_at(s)
        xt = trk.point_at(s) - self.pos_now
        xt = xt - (xt @ t_ball) * t_ball      # across only: past the end the gap is along
        if w < 1.0 or np.linalg.norm(xt) > r['i_n_zone']:
            xt = None                         # near the goal, or swung wide at a turn: no slope learning
        return (t_hat, v_ref, w), xt
