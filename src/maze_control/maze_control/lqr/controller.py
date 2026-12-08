"""Tracker + LQR + state watchdog, independent of ROS.

The run logic (look-ahead target on the path, tracking-loss watchdog, stop and
restart rules of contract 2) is the PID's: LqrPathController only swaps the
control law, which has the same step / step_zero / reset interface. A change
to that logic in pid/controller.py applies to both controllers.

Reference (config ``reference``, optional): without it the LQR regulates the
ball onto the tracker's look-ahead point at zero velocity. At a U-turn that
point lies past the wall tip, so the error pulls the ball straight into the
tip, where it stays (issue #58). With it, the reference moves along the path
as the MPC's does: the point ``lookahead`` past the ball's progress (taken
``delay`` ahead, where the predicted state is), the path's direction at the
speed profile of common/speed_profile.py, and the tilt that holds that speed.
The ball is then pushed along the path, not towards a point around the corner.
"""

import numpy as np

from ..common.path_tracker import PathTracker
from ..common.speed_profile import PROFILE_DS, build_profile, check_positive, speed_at
from ..pid.controller import PidPathController
from .lqr_law import LQRController


class LqrPathController(PidPathController):
    def __init__(self, tracker, law, reference=None, **kw):
        """``reference``: dict with v_ref, slow_dist and optional v_turn,
        a_ref, corner_window (as config/mpc.yaml's); None or v_ref <= 0
        keeps the fixed look-ahead target."""
        ref = dict(reference or {})
        self.v_ref = float(ref.get('v_ref', 0.0))
        if self.v_ref > 0.0:
            check_positive('reference', slow_dist=ref['slow_dist'],
                           v_turn=ref.get('v_turn'), a_ref=ref.get('a_ref'),
                           corner_window=ref.get('corner_window'))
            v_turn = ref.get('v_turn')
            self.v_turn = self.v_ref if v_turn is None else min(float(v_turn), self.v_ref)
            self.a_ref = float(ref.get('a_ref', np.inf))
            self.corner_window = float(ref.get('corner_window', 0.02))
            self.slow_dist = float(ref['slow_dist'])
        self.speed_profile = None
        super().__init__(tracker, law, **kw)

    @classmethod
    def from_params(cls, p):
        """Build from the nested ``ros__parameters`` dict of config/lqr.yaml."""
        trk = p['tracker']
        tracker = PathTracker(lookahead=trk['lookahead'],
                              goal_tol=trk['goal_tol'],
                              search_ahead=trk['search_ahead'],
                              search_back=trk['search_back'])
        law = LQRController.from_params(p['model'], p['lqr'], p['limits'],
                                        p['rate_hz'], g=p['model']['g'])
        return cls(tracker, law, reference=p.get('reference'), rate_hz=p['rate_hz'],
                   state_timeout=p['watchdog']['state_timeout'],
                   abort_timeout=p['watchdog']['abort_timeout'],
                   max_age=p['model'].get('max_age', 0.0))

    # the base class calls its control law "pid"; give it a neutral name too
    @property
    def law(self):
        return self.pid

    @property
    def moving_reference(self):
        return self.v_ref > 0.0

    def on_path(self, points):
        changed = super().on_path(points)
        if changed and self.moving_reference:
            self.speed_profile = build_profile(self.tracker, self.v_ref, self.v_turn,
                                               self.a_ref, self.corner_window, PROFILE_DS)
        return changed

    def _speed(self, s):
        return speed_at(self.speed_profile, s, self.tracker.length, self.v_ref,
                        self.slow_dist)

    def reference(self):
        """(target, v_ref) for the predicted state, ``delay`` ahead: the
        reference starts at the ball's progress, moves at the profile speed
        for the delay, and the target is ``lookahead`` further on."""
        trk, law = self.tracker, self.law
        if trk.reached:
            return trk.goal, np.zeros(2)
        s = trk.progress
        for _ in range(law.n_delay):
            s += law.dt * self._speed(s)
        s_tgt = min(s + trk.lookahead, trk.length)
        return trk.point_at(s_tgt), self._speed(s_tgt) * trk.tangent_at(s_tgt)

    def _law_step(self, dt):
        if not self.moving_reference:
            return self.law.step(self.target, self.pos_now, self.vel_now, dt)
        self.target, v_ref = self.reference()
        return self.law.step(self.target, self.pos_now, self.vel_now, dt, v_ref=v_ref)
