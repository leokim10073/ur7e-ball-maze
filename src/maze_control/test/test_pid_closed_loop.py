"""Closed-loop tests 1-3: point, straight line, L and U paths (no ROS)."""

import numpy as np
import pytest


def dist_to_goal(log, path):
    return np.linalg.norm(log['pos'] - path[-1], axis=1)


# ---------------------------------------------------------------- 1. point
def test_single_point_settles_on_target(run):
    log, path = run('point')
    d = dist_to_goal(log, path)
    assert d[-1] < 0.002, f'final error {d[-1] * 1000:.2f} mm'
    assert np.linalg.norm(log['vel'][-1]) < 0.005
    # Monotone-ish approach in the first second: confirms the sign convention.
    assert d[30] < d[0], 'ball moved away from the target: sign error?'


@pytest.mark.parametrize('axis', ['tilt_x_to_ax', 'tilt_y_to_ay'])
def test_wrong_sign_is_detected(run, sim_params, axis):
    """A plant that reads one BoardTilt axis with the wrong sign (an arm that
    gets contract 4 backwards) must make the point test fail."""
    sign = dict(sim_params['sign'])
    sign[axis] *= -1
    key = {'tilt_x_to_ax': 'sign_x', 'tilt_y_to_ay': 'sign_y'}[axis]
    log, path = run('point', **{key: sign[axis]})
    assert dist_to_goal(log, path)[-1] > 0.05


def test_output_is_contract_4_tilt(pid_params):
    """Ball at the origin, target at +x: tilt_x > 0 and tilt_y == 0; target at
    +y: tilt_y > 0 and tilt_x == 0 (tilt_x > 0 sends the ball to +x)."""
    from maze_control.pid.controller import PidPathController
    for target, axis in (((0.1, 0.0), 0), ((0.0, 0.1), 1)):
        ctrl = PidPathController.from_params(pid_params)
        ctrl.on_path([target])
        ctrl.on_state(0.0, (0.0, 0.0), (0.0, 0.0))
        tilt = ctrl.update(0.0)
        assert tilt[axis] > 0.0 and tilt[1 - axis] == 0.0, tilt


# ----------------------------------------------------------- 2. straight line
def test_straight_line_reaches_end(run):
    log, path = run('line')
    d = dist_to_goal(log, path)
    assert (d < 0.02).any(), 'never got within goal_tol'
    assert d[-1] < 0.002
    assert log['cross_track'].max() < 0.015
    # On the way (before goal_tol) a diagonal line stays on the path: the
    # integrator must not wind up on the look-ahead lead of one axis (that
    # was 38 mm). 5 mm: from rest, kv 0.9 asks more than max_tilt along the
    # path and the per-axis clip turns the push off the 27 deg line (4 mm).
    k = int(np.argmax(d < 0.02))
    assert log['cross_track'][:k].max() < 0.005


def _pid(**kw):
    from maze_control.pid.pid_law import PIDController
    p = dict(kp=2.0, ki=1.0, kd=0.66, i_max=0.05, v_stall=0.01, v_hold=0.04,
             i_decay=1.0, max_tilt=0.2, max_rate=10.0)
    p.update(kw)
    return PIDController(**p)


def test_integrator_ignores_the_look_ahead_lead():
    """While the ball moves, the 3 cm look-ahead lead is not integrated:
    integrating it wound the integral up to its cap on every run, 38 mm off
    the path offline."""
    pid = _pid()
    for _ in range(120):
        pid.step((0.027, 0.013), (0.0, 0.0), (0.05, 0.024), 1 / 60)
    assert np.all(pid.integral == 0.0)


def test_stalled_ball_gets_more_tilt_over_time():
    """Stalled with the lead (a bump, a rough floor), P alone gives kp * L;
    the integral adds to it until the ball moves, up to i_max."""
    pid = _pid()
    e = (0.03, 0.0)
    u0 = pid.step(e, (0.0, 0.0), (0.0, 0.0), 1 / 60)[0]
    for _ in range(120):
        u = pid.step(e, (0.0, 0.0), (0.002, 0.0), 1 / 60)[0]
    assert u > u0 + 0.03                       # +1.7 deg in 2 s
    for _ in range(600):
        u = pid.step(e, (0.0, 0.0), (0.0, 0.0), 1 / 60)[0]
    assert u == pytest.approx(2.0 * 0.03 + 0.05)    # kp * L + i_max


def test_integral_fades_once_the_ball_moves():
    """After breaking free the integral decays with i_decay; dropping it at
    once would stall the ball again."""
    pid = _pid()
    for _ in range(120):
        pid.step((0.03, 0.0), (0.0, 0.0), (0.0, 0.0), 1 / 60)
    i0 = pid.integral[0]
    pid.step((0.03, 0.0), (0.0, 0.0), (0.05, 0.0), 1 / 60)
    assert pid.integral[0] == pytest.approx(i0 * np.exp(-1 / 60), rel=1e-6)
    for _ in range(60):
        pid.step((0.03, 0.0), (0.0, 0.0), (0.05, 0.0), 1 / 60)
    assert pid.integral[0] < 0.4 * i0          # ~e^-1 after 1 s


def test_climbs_a_slope_p_alone_cannot(run, pid_params):
    """A 4 deg uphill slope along a straight path: more than kp * L = 3.4 deg,
    less than max_tilt, 30 cm long. P alone stalls on it; the stall integrator
    builds up while stalled and holds while climbing (~1.5 cm/s, ~20 s)."""
    import copy

    from maze_control.common.ball_sim import BallSim

    slope = np.deg2rad(4.0)

    class SlopeSim(BallSim):
        def _accel(self, vel, tilt):
            return super()._accel(vel, tilt) - 5.0 / 7.0 * self.g * np.sin(slope) * np.array([1.0, 0.0])

    from maze_control.common.ball_sim import run_closed_loop
    from maze_control.pid.controller import PidPathController
    path = np.array([[-0.15, 0.0], [0.15, 0.0]])

    def end_dist(ki):
        p = copy.deepcopy(pid_params)
        p['pid']['ki'] = ki
        p['reference']['v_ref'] = 0.0          # the look-ahead law (speed mode: test_pid_speed.py)
        sim = SlopeSim(c=0.8, tau=0.01, delay=0.06, pos0=path[0])
        log = run_closed_loop(PidPathController.from_params(p), sim, path, 25.0)
        return np.linalg.norm(log['pos'][-1] - path[-1])

    assert end_dist(0.0) > 0.2                 # P alone: stalls near the start
    assert end_dist(pid_params['pid']['ki']) < 0.01


# ------------------------------------------------------------- 3. L and U
@pytest.mark.parametrize('name', ['L', 'U'])
def test_turns_reach_end(run, name, record_property):
    log, path = run(name)
    d = dist_to_goal(log, path)
    max_xt = log['cross_track'].max()
    t_reach = log['t'][np.argmax(d < 0.02)] if (d < 0.02).any() else None
    record_property('max_cross_track_m', max_xt)
    print(f'\n[{name}] max cross-track error = {max_xt * 1000:.1f} mm, '
          f'goal reached at t = {t_reach} s, final error = {d[-1] * 1000:.2f} mm')
    assert t_reach is not None
    assert d[-1] < 0.002
    assert max_xt < 0.015


@pytest.mark.parametrize('name', ['line', 'L', 'U'])
def test_tolerates_noise_and_extra_lag(run, name):
    """Robustness: KF-like noise plus a slower arm with more delay."""
    log, path = run(name, tau=0.12, delay=0.1, noise_pos=0.001,
                    noise_vel=0.01)
    assert dist_to_goal(log, path)[-1] < 0.01
    assert log['cross_track'].max() < 0.025

