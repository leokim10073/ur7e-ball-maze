"""Done at the goal (tracker.done_radius): the ball centre in the goal pocket
latches ``done``, the board ramps back to level within the rate limit and
stays there until a new path / route. Same semantics in PID, LQR and MPC."""

import numpy as np
import pytest

from maze_control.common.ball_sim import BallSim, run_closed_loop
from maze_control.common.config import load_params
from maze_control.common.path_tracker import PathTracker
from maze_control.common.scenarios import SCENARIOS, corridors_for
from maze_control.lqr.controller import LqrPathController
from maze_control.mpc.controller import MpcPathController
from maze_control.pid.controller import PidPathController

POCKET_R = 0.017        # goal pocket radius (maze_params.py goal_d 34 mm)
PATH = np.array([[-0.10, 0.0], [0.10, 0.0]])
GOAL = PATH[-1]

CONTROLLERS = {'PID': (PidPathController, 'pid.yaml'),
               'LQR': (LqrPathController, 'lqr.yaml'),
               'MPC': (MpcPathController, 'mpc.yaml')}


# ---------------------------------------------------------------- tracker
def test_yaml_done_radius_is_inside_the_pocket():
    """Done must mean "in the pocket": inside the pocket radius, and not at
    goal_tol (20 mm, outside the pocket), or the board would level before the
    ball drops in."""
    for _, cfg in CONTROLLERS.values():
        trk = load_params(cfg)['tracker']
        assert 0.0 < trk['done_radius'] < POCKET_R
        assert trk['done_radius'] < trk['goal_tol']


def test_tracker_latches_done_inside_done_radius_only():
    trk = PathTracker(lookahead=0.03, goal_tol=0.02, done_radius=0.012)
    trk.set_path(PATH)
    trk.update(GOAL - (0.015, 0.0))          # within goal_tol, not done_radius
    assert trk.reached and not trk.done
    assert np.allclose(trk.update(GOAL - (0.011, 0.0)), GOAL)
    assert trk.done and trk.reached


def test_tracker_stays_done_when_the_ball_wobbles_out():
    """Plain latch, no hysteresis band: in the pocket the ball cannot leave
    (~40 deg to climb out, max_tilt 4.6 deg), so a reading beyond done_radius
    is the ball rocking in the pocket or noise."""
    trk = PathTracker(lookahead=0.03, goal_tol=0.02, done_radius=0.012)
    trk.set_path(PATH)
    trk.update(GOAL)
    for d in (0.013, 0.016, 0.025, 0.05):
        assert np.allclose(trk.update(GOAL + (0.0, d)), GOAL)
        assert trk.done and trk.reached


def test_tracker_new_path_clears_done():
    trk = PathTracker(done_radius=0.012)
    trk.set_path(PATH)
    trk.update(GOAL)
    assert trk.done
    trk.set_path(PATH)
    assert not trk.done and not trk.reached and trk.progress == 0.0
    trk.update(GOAL)
    trk.set_path([])                          # cleared path: not done either
    assert not trk.done and not trk.has_path


def test_tracker_done_radius_zero_is_never_done():
    trk = PathTracker(done_radius=0.0)
    trk.set_path(PATH)
    trk.update(GOAL)
    assert trk.reached and not trk.done


# ------------------------------------------------------------ controllers
def make(name):
    cls, cfg = CONTROLLERS[name]
    p = load_params(cfg)
    return cls.from_params(p), p


def drive(ctrl, k0, k1, dt, pos, vel=(0.0, 0.0)):
    """update() for ticks k0..k1-1 with the ball at pos; returns the commands."""
    out = []
    for k in range(k0, k1):
        ctrl.on_state(k * dt, pos, vel)
        out.append(ctrl.update(k * dt))
    return np.array(out)


def start_and_finish(name):
    """Track with the ball short of the goal (the board tilts), then put it in
    the pocket. Returns (ctrl, params, dt, last command before done, commands
    from done on, next tick)."""
    ctrl, p = make(name)
    dt = 1.0 / p['rate_hz']
    ctrl.on_path(PATH)
    cmd = drive(ctrl, 0, 30, dt, (0.0, 0.03), (0.0, 0.05))   # off the path: tilts
    assert ctrl.status == 'tracking'
    assert np.abs(cmd[-1]).max() > np.radians(0.5)
    r = p['tracker']['done_radius']
    u0 = drive(ctrl, 30, 31, dt, GOAL - (0.5 * (r + p['tracker']['goal_tol']), 0.0))[-1]
    assert ctrl.status == 'reached'            # in goal_tol, outside done_radius
    assert np.abs(u0).max() > np.radians(0.5)
    after = drive(ctrl, 31, 31 + 60, dt, GOAL - (0.5 * r, 0.0))
    return ctrl, p, dt, u0, after, 31 + 60


@pytest.mark.parametrize('name', CONTROLLERS)
def test_done_latches_and_levels_within_the_rate_limit(name):
    ctrl, p, dt, u0, after, _ = start_and_finish(name)
    assert ctrl.status == 'done'
    step = p['limits']['max_rate'] * dt
    prev = u0
    for u in after:                            # rate limited towards 0, no jump
        assert np.all(np.abs(u - prev) <= step + 1e-12)
        assert np.all(np.abs(u) <= np.abs(prev) + 1e-12)
        prev = u
    n_ramp = int(np.ceil(np.abs(u0).max() / step)) + 2
    assert n_ramp < len(after)
    assert np.all(after[n_ramp:] == 0.0), 'board level'


@pytest.mark.parametrize('name', CONTROLLERS)
def test_done_stays_through_wobble_and_tracking_loss(name):
    ctrl, p, dt, _, _, k = start_and_finish(name)
    r = p['tracker']['done_radius']
    for d in (1.1 * r, 0.9 * POCKET_R, 0.03):  # rocking in the pocket, or noise
        assert np.all(drive(ctrl, k, k + 10, dt, GOAL + (0.0, d)) == 0.0)
        assert ctrl.status == 'done'
        k += 10
    # lost from view in the pocket: past abort_timeout it is still done, not stopped
    n = int(np.ceil(p['watchdog']['abort_timeout'] / dt)) + 10
    for j in range(k, k + n):
        assert np.all(ctrl.update(j * dt) == 0.0)
    assert ctrl.status == 'done' and not ctrl.stopped


@pytest.mark.parametrize('name', CONTROLLERS)
def test_new_path_unlatches_done(name):
    ctrl, p, dt, _, _, k = start_and_finish(name)
    # The ball put back at the start and a replan from there (same points
    # possible: the planner plans on a grid). After done that is a new run.
    assert ctrl.on_path(PATH)
    drive(ctrl, k, k + 1, dt, PATH[0] + (0.0, 0.01))
    assert ctrl.status == 'tracking' and not ctrl.tracker.done
    cmd = drive(ctrl, k + 1, k + 30, dt, PATH[0] + (0.0, 0.01))
    assert np.abs(cmd[-1]).max() > np.radians(0.5), 'controls again'
    # Not done: the same path republished still does not restart the run.
    progress = ctrl.tracker.progress
    assert not ctrl.on_path(PATH)
    assert ctrl.tracker.progress == progress


def test_mpc_new_route_unlatches_done():
    ctrl, p, dt, _, _, k = start_and_finish('MPC')
    arc, corr, pc = corridors_for(PATH, 0.005)
    assert ctrl.on_route(PATH, arc, corr, pc, plan_id=7)
    drive(ctrl, k, k + 1, dt, PATH[0])
    assert ctrl.status == 'tracking' and not ctrl.tracker.done


@pytest.mark.parametrize('name', CONTROLLERS)
def test_closed_loop_reached_then_done_then_level(name):
    """Offline sim with the yaml as is: the run reaches goal_tol first
    ('reached', which the offline comparison times), then done, and the board
    ends level. BallSim has no pocket, so where the ball rolls afterwards is
    not checked."""
    ctrl, _ = make(name)
    path, p0, T = SCENARIOS['line']
    sim = BallSim.from_params(load_params('ball_sim.yaml'), pos0=p0)
    log = run_closed_loop(ctrl, sim, path, T)
    status = list(log['status'])
    assert 'done' in status
    i_done = status.index('done')
    assert 'reached' in status[:i_done]
    assert all(s == 'done' for s in status[i_done:])
    assert np.all(log['cmd'][-1] == 0.0)
