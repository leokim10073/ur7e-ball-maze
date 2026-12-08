"""Unstick: a ball that stays put while the PID pushes it is rolled back and
sent at the spot again with speed (stage 5 2026-12-07, L2: 65 s at one point
of the right outer wall with both axes at their limits)."""

import numpy as np
import pytest

from maze_control.common.ball_sim import BallSim, run_closed_loop
from maze_control.common.scenarios import SCENARIOS
from maze_control.pid.controller import PidPathController
from maze_control.pid.unstick import Unstick

DT = 1 / 60
PUSH = np.array([-0.06, -0.08])      # the command at the L2 stall, about (-3.7, -4.6) deg


def _unstick(**kw):
    p = dict(stall_time=2.0, stall_radius=0.005, push_min=0.035, back_tilt=0.04,
             back_dist=0.015, back_time=1.0, goal_clear=0.03)
    p.update(kw)
    return Unstick(**p)


def _feed(u, seconds, pos=(0.1286, -0.020), cmd=PUSH, dist_goal=0.2):
    """Feed a constant situation for ``seconds``; return the last answer."""
    out = None
    for _ in range(int(round(seconds / DT))):
        out = u.update(np.array(pos), np.array(cmd), dist_goal, DT)
    return out


# ------------------------------------------------------------------ trigger
def test_no_back_off_before_stall_time():
    assert _feed(_unstick(), 1.9) is None


def test_back_off_pushes_against_the_stalled_command():
    back = _feed(_unstick(), 2.1)
    assert back is not None
    np.testing.assert_allclose(back, -0.04 * PUSH / np.linalg.norm(PUSH))


def test_no_back_off_when_the_controller_is_not_pushing():
    """Standing still with a small command (settled, or the board levelled)
    is not a stall."""
    assert _feed(_unstick(), 10.0, cmd=(0.01, -0.02)) is None


def test_no_back_off_while_the_ball_moves():
    u = _unstick()
    for k in range(600):                      # 10 s at 10 mm/s
        pos = np.array([0.1286, 0.04 - 0.010 * k * DT])
        assert u.update(pos, PUSH, 0.2, DT) is None


def test_no_back_off_close_to_the_goal():
    """A ball held at the edge of the goal pocket must not be rolled away."""
    assert _feed(_unstick(), 10.0, dist_goal=0.025) is None


def test_stall_time_zero_turns_it_off():
    assert _feed(_unstick(stall_time=0.0), 10.0) is None


# ---------------------------------------------------------------- back-off
def test_back_off_ends_once_the_ball_has_rolled_back():
    u = _unstick()
    _feed(u, 2.1)
    assert u.update(np.array([0.1286, -0.010]), PUSH, 0.2, DT) is not None   # 10 mm back
    assert u.update(np.array([0.1286, -0.004]), PUSH, 0.2, DT) is None       # 16 mm back
    assert not u.active


def test_back_off_ends_after_back_time_if_the_ball_does_not_move():
    u = _unstick()
    _feed(u, 2.1)
    assert _feed(u, 0.8) is not None
    assert _feed(u, 0.3) is None


def test_a_second_stall_at_the_same_spot_backs_off_again():
    u = _unstick()
    _feed(u, 2.1)
    _feed(u, 1.05)                            # back-off timed out, ball still there
    assert _feed(u, 1.5) is None
    assert _feed(u, 0.6) is not None
    assert u.count == 2


# -------------------------------------------------------------- closed loop
class BumpSim(BallSim):
    """BallSim with a low step across the path at y = y_bump: over ``width``
    below it the ball is pushed back up with ``a_bump``. More than the tilt
    limit can give ((5/7) g sin(0.08) = 0.56 m/s^2), so the ball cannot start
    over it from rest; rolling at more than
    sqrt(2 (a_bump - 0.56) width) it gets across."""

    def __init__(self, *a, y_bump=0.0, width=0.002, a_bump=1.5, **kw):
        super().__init__(*a, **kw)
        self.y_bump, self.width, self.a_bump = y_bump, width, a_bump

    def _accel(self, vel, tilt):
        acc = super()._accel(vel, tilt)
        if self.y_bump - self.width < self.pos[1] < self.y_bump:
            acc[1] += self.a_bump
        return acc


PATH_DOWN = np.array([[0.12, 0.10], [0.12, -0.12]])


def _run_at_bump(pid_params, sim_params, stall_time):
    pid_params['unstick']['stall_time'] = stall_time
    ctrl = PidPathController.from_params(pid_params)
    sim = BumpSim.from_params(sim_params, pos0=(0.12, -0.0195), y_bump=-0.020)
    return run_closed_loop(ctrl, sim, PATH_DOWN, 20.0), ctrl


def test_ball_resting_at_a_bump_stays_there_without_unstick(pid_params, sim_params):
    log, _ = _run_at_bump(pid_params, sim_params, stall_time=0.0)
    assert log['pos'][:, 1].min() > -0.0225
    assert abs(log['cmd'][-1, 1]) == pytest.approx(pid_params['limits']['max_tilt'])


def test_unstick_gets_the_ball_over_the_bump(pid_params, sim_params):
    log, ctrl = _run_at_bump(pid_params, sim_params, stall_time=2.0)
    assert ctrl.unstick.count >= 1
    assert np.linalg.norm(log['pos'][-1] - PATH_DOWN[-1]) < 0.005
    assert 'unstick' in set(log['status'])


def test_back_off_command_keeps_the_tilt_and_rate_limits(pid_params, sim_params):
    log, _ = _run_at_bump(pid_params, sim_params, stall_time=2.0)
    lim = pid_params['limits']
    assert np.abs(log['cmd']).max() <= lim['max_tilt'] + 1e-12
    assert np.abs(np.diff(log['cmd'], axis=0)).max() <= lim['max_rate'] * DT + 1e-9


def test_back_off_goes_on_through_a_replan(pid_params):
    """The planner replans while the ball is stuck (19 to 41 times a run on
    L2); a new path must not cut the back-off short or restart the stall
    clock."""
    ctrl = PidPathController.from_params(pid_params)
    ctrl.on_path(PATH_DOWN)
    pos = (0.1286, -0.020)
    t = 0.0
    while t < 1.5:
        ctrl.on_state(t, pos, (0.0, 0.0))
        ctrl.update(t)
        t += DT
    ctrl.on_path([pos, (0.1225, -0.020), (0.1225, -0.12)])     # replan from the ball
    while t < 2.6:
        ctrl.on_state(t, pos, (0.0, 0.0))
        ctrl.update(t)
        t += DT
    assert ctrl.status == 'unstick'
    ctrl.on_path([pos, (0.1225, -0.021), (0.1225, -0.12)])
    ctrl.on_state(t, pos, (0.0, 0.0))
    ctrl.update(t)
    assert ctrl.status == 'unstick'


# ------------------------------------------------------- no effect elsewhere
@pytest.mark.parametrize('name', sorted(SCENARIOS))
def test_unstick_never_acts_on_the_free_rolling_scenarios(pid_params, sim_params, name):
    """With no obstacle the ball never stalls under a push, so pid.yaml with
    unstick on gives the same commands as with it off (L1: 0 stalls in 12
    runs)."""
    path, p0, T = SCENARIOS[name]
    on = PidPathController.from_params(pid_params)
    log_on = run_closed_loop(on, BallSim.from_params(sim_params, pos0=p0), path, T)
    pid_params['unstick']['stall_time'] = 0.0
    off = PidPathController.from_params(pid_params)
    log_off = run_closed_loop(off, BallSim.from_params(sim_params, pos0=p0), path, T)
    assert on.unstick.count == 0
    np.testing.assert_array_equal(log_on['cmd'], log_off['cmd'])
