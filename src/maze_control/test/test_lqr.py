"""LQR controller: design math, closed loop on the offline sim, limits, delay
predictor and watchdog (no ROS)."""

import copy

import numpy as np
import pytest

from maze_control.common.ball_sim import BallSim, run_closed_loop
from maze_control.common.scenarios import SCENARIOS
from maze_control.lqr.controller import LqrPathController
from maze_control.lqr.lqr_law import age_state, ball_model, c2d, design_gain, dlqr, expm
from maze_control.pid.controller import PidPathController

EPS = 1e-9


def dist_to_goal(log, path):
    return np.linalg.norm(log['pos'] - path[-1], axis=1)


def check_limits(cmd, dt, max_tilt, max_rate):
    cmd = np.asarray(cmd)
    assert np.abs(cmd).max() <= max_tilt + EPS
    rate = np.abs(np.diff(np.vstack([np.zeros(2), cmd]), axis=0)) / dt
    assert rate.max() <= max_rate + 1e-6


def gain(p):
    m, w = p['model'], p['lqr']
    return design_gain(m['c'], m['tau'], 1.0 / p['rate_hz'], w['q_pos'],
                       w['q_vel'], w['q_tilt'], w['r'], w['q_int'], g=m['g'])


# ------------------------------------------------------------ design math
def test_expm_matches_closed_forms():
    assert np.allclose(expm([[0.7]]), [[np.exp(0.7)]])
    w = 2.0
    R = expm([[0.0, -w], [w, 0.0]])
    assert np.allclose(R, [[np.cos(w), -np.sin(w)], [np.sin(w), np.cos(w)]])


def test_zoh_of_the_lag_is_exact():
    A, B = ball_model(c=0.3, tau=0.08)
    Ad, Bd = c2d(A, B, 1 / 60)
    a = np.exp(-(1 / 60) / 0.08)
    assert Ad[2, 2] == pytest.approx(a)
    assert Bd[2, 0] == pytest.approx(1 - a)


def test_riccati_solution_and_stable_closed_loop(lqr_params):
    m, w = lqr_params['model'], lqr_params['lqr']
    A, B = ball_model(m['c'], m['tau'], m['g'])
    Ad, Bd = c2d(A, B, 1 / lqr_params['rate_hz'])
    Q = np.diag([w['q_pos'], w['q_vel'], w['q_tilt']])
    R = np.array([[w['r']]])
    K, P = dlqr(Ad, Bd, Q, R)
    # P solves the discrete algebraic Riccati equation
    rhs = Q + Ad.T @ P @ Ad - Ad.T @ P @ Bd @ np.linalg.solve(
        R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    assert np.allclose(P, rhs, rtol=1e-8, atol=1e-6)
    assert np.all(np.abs(np.linalg.eigvals(Ad - Bd @ K)) < 1.0)


def test_gain_signs(lqr_params):
    """u = -K x: ball ahead of the target (e > 0) or moving +x tilts towards
    -x, so the position and velocity gains are positive."""
    K, _, _ = gain(lqr_params)
    assert K[0] > 0 and K[1] > 0


def test_integral_adds_a_fourth_gain(lqr_params):
    p = copy.deepcopy(lqr_params)
    p['lqr']['q_int'] = 2000.0
    K, _, _ = gain(p)
    assert len(K) == 4 and K[3] > 0


def test_riccati_cross_term_matches_the_shifted_cost():
    """x'Qx + u'Ru + 2x'Nu equals the cost of v = u + R^-1 N' x without a
    cross term, so its gain is that one shifted by R^-1 N'."""
    A, B = ball_model(c=0.3, tau=0.08)
    Ad, Bd = c2d(A, B, 1 / 60)
    Q, R = np.diag([2500.0, 100.0, 50.0]), np.array([[156.0]])
    N = np.array([[3.0], [1.0], [20.0]])
    K, _ = dlqr(Ad, Bd, Q, R, N)
    F = np.linalg.solve(R, N.T)
    K0, _ = dlqr(Ad - Bd @ F, Bd, Q - N @ F, R)
    assert np.allclose(K, K0 + F, rtol=1e-6)


def test_du_penalty_adds_a_last_command_gain(lqr_params):
    """r_du > 0 appends the gain on the last command; the augmented loop
    [x; u_prev] is stable and the gains shrink (smoother command)."""
    m, w = lqr_params['model'], lqr_params['lqr']
    dt = 1.0 / lqr_params['rate_hz']
    K0, Ad, Bd = design_gain(m['c'], m['tau'], dt, w['q_pos'], w['q_vel'],
                             w['q_tilt'], w['r'], g=m['g'])
    K, _, _ = design_gain(m['c'], m['tau'], dt, w['q_pos'], w['q_vel'],
                          w['q_tilt'], w['r'], g=m['g'], r_du=10000.0)
    assert len(K) == 4 and 0.0 < K[3] < 1.0
    Aa = np.block([[Ad, Bd], [np.zeros((1, 3)), np.ones((1, 1))]])
    Ba = np.vstack([Bd, [[1.0]]])
    assert np.all(np.abs(np.linalg.eigvals(Aa - Ba @ K.reshape(1, 4))) < 1.0)
    # per-step change for a unit position error: r_du makes it smaller
    assert K[0] < K0[0]
    K, _, _ = design_gain(m['c'], m['tau'], dt, w['q_pos'], w['q_vel'],
                          w['q_tilt'], w['r'], q_int=2000.0, g=m['g'], r_du=10000.0)
    assert len(K) == 5


def test_du_penalty_smooths_a_noisy_command(run_lqr, lqr_params):
    """Same noisy, slow-arm case as test_tolerates_noise_and_extra_lag: the
    command's step-to-step change is smaller with r_du than without (#58)."""
    def du_rms(cmd):
        return np.sqrt(np.mean(np.diff(cmd, axis=0) ** 2))
    kw = dict(tau=0.12, delay=0.1, noise_pos=0.001, noise_vel=0.01)
    off = copy.deepcopy(lqr_params)
    off['lqr']['r_du'] = 0.0
    on = copy.deepcopy(lqr_params)
    on['lqr']['r_du'] = max(on['lqr']['r_du'], 10000.0)
    log_off, _ = run_lqr('U', ctrl_params=off, **kw)
    log_on, path = run_lqr('U', ctrl_params=on, **kw)
    print(f"\n[LQR r_du] du rms {np.degrees(du_rms(log_off['cmd'])):.3f} -> "
          f"{np.degrees(du_rms(log_on['cmd'])):.3f} deg")
    assert du_rms(log_on['cmd']) < 0.7 * du_rms(log_off['cmd'])
    assert dist_to_goal(log_on, path)[-1] < 0.01


# ------------------------------------------------------------ moving reference
def test_reference_moves_along_the_path(lqr_params):
    """With a reference, the target is the point lookahead past the ball's
    progress (advanced by the delay) and v_ref follows the path at the
    profile speed; at the goal both stop."""
    p = copy.deepcopy(lqr_params)
    assert p['reference']['v_ref'] > 0.0, 'lqr.yaml should use the moving reference'
    ctrl = LqrPathController.from_params(p)
    ctrl.on_path([[0.0, 0.0], [0.3, 0.0]])
    ctrl.on_state(0.0, (0.05, 0.0), (0.0, 0.0))
    ctrl.update(0.0)
    target, v_ref = ctrl.reference()
    assert target[0] > 0.05 + p['tracker']['lookahead'] - 1e-9
    assert target[1] == pytest.approx(0.0)
    assert v_ref[0] == pytest.approx(p['reference']['v_ref'])
    assert v_ref[1] == pytest.approx(0.0)
    ctrl.on_state(0.1, (0.3, 0.0), (0.0, 0.0))
    ctrl.update(0.1)
    target, v_ref = ctrl.reference()
    assert np.allclose(target, (0.3, 0.0)) and np.all(v_ref == 0.0)


def test_reference_holds_speed_with_the_feedforward_tilt(lqr_params):
    """At the reference speed on a straight, the command settles at the tilt
    that balances the rolling loss (c v / k), not at zero."""
    p = copy.deepcopy(lqr_params)
    p['lqr']['r_du'] = 0.0
    law = LqrPathController.from_params(p).law
    v = np.array([0.1, 0.0])
    u = law.steady_tilt(v)
    assert u[0] == pytest.approx(p['model']['c'] * 0.1 / (5 / 7 * p['model']['g']))
    dt = 1.0 / p['rate_hz']
    law.u[:], law.theta[:] = u, u
    law._pending = type(law._pending)([u.copy()] * law.n_delay)
    # the reference is for the predicted state: the ball moves v * delay meanwhile
    target = v * law.n_delay * dt
    out = law.step(target, (0.0, 0.0), v, dt, v_ref=v)
    assert np.allclose(out, u, atol=1e-9)


def test_no_reference_keeps_the_fixed_target(run_lqr, lqr_params):
    """Without the reference section (or v_ref 0) the LQR regulates onto the
    tracker's look-ahead point as before (with the 5 cm look-ahead it had)."""
    p = copy.deepcopy(lqr_params)
    p.pop('reference')
    p['tracker']['lookahead'] = 0.05
    ctrl = LqrPathController.from_params(p)
    assert not ctrl.moving_reference
    log, path = run_lqr('L', ctrl_params=p)
    assert dist_to_goal(log, path)[-1] < 0.002


# ------------------------------------------------------------ closed loop
def test_single_point_settles_on_target(run_lqr):
    log, path = run_lqr('point')
    d = dist_to_goal(log, path)
    assert d[-1] < 0.002, f'final error {d[-1] * 1000:.2f} mm'
    assert np.linalg.norm(log['vel'][-1]) < 0.005
    assert d[30] < d[0], 'ball moved away from the target: sign error?'


@pytest.mark.parametrize('key', ['sign_x', 'sign_y'])
def test_wrong_plant_sign_is_detected(run_lqr, key):
    """An arm reading one BoardTilt axis backwards must make the point test fail."""
    log, path = run_lqr('point', **{key: -1.0})
    assert dist_to_goal(log, path)[-1] > 0.05


@pytest.mark.parametrize('name', ['line', 'L', 'U'])
def test_paths_reach_end(run_lqr, name):
    log, path = run_lqr(name)
    d = dist_to_goal(log, path)
    max_xt = log['cross_track'].max()
    t_reach = log['t'][np.argmax(d < 0.02)] if (d < 0.02).any() else None
    print(f'\n[LQR {name}] max cross-track error = {max_xt * 1000:.1f} mm, '
          f'goal reached at t = {t_reach} s, final error = {d[-1] * 1000:.2f} mm')
    assert t_reach is not None
    assert d[-1] < 0.002
    assert max_xt < 0.015


@pytest.mark.parametrize('name', ['line', 'L', 'U'])
def test_tolerates_noise_and_extra_lag(run_lqr, name):
    """Same robustness case as the PID: noise plus a slower arm with more
    delay than the model assumes."""
    log, path = run_lqr(name, tau=0.12, delay=0.1, noise_pos=0.001,
                        noise_vel=0.01)
    assert dist_to_goal(log, path)[-1] < 0.01
    assert log['cross_track'].max() < 0.015


def test_integral_variant_still_tracks(run_lqr, lqr_params):
    p = copy.deepcopy(lqr_params)
    p['lqr']['q_int'] = 2000.0
    log, path = run_lqr('L', ctrl_params=p)
    assert dist_to_goal(log, path)[-1] < 0.002


# ------------------------------------------------------------ stall integrator
class RoughPatchSim(BallSim):
    """BallSim with one rough patch (centre, radius [m], hold [deg]): inside
    it the ball needs ``hold`` degrees of tilt to move (Coulomb friction), as
    at a step in the board."""

    def __init__(self, *args, patch, **kw):
        super().__init__(*args, **kw)
        self.patch_centre = np.array(patch[0], float)
        self.patch_radius = float(patch[1])
        self.a_hold = 5.0 / 7.0 * self.g * np.sin(np.radians(patch[2]))

    def _accel(self, vel, tilt):
        a = super()._accel(vel, tilt)
        if np.linalg.norm(self.pos - self.patch_centre) >= self.patch_radius:
            return a
        speed = np.linalg.norm(vel)
        if speed >= 2e-3:
            return a - self.a_hold * vel / speed
        drive = np.linalg.norm(a)
        if drive <= self.a_hold:
            self.vel[:] = 0.0
            return np.zeros(2)
        return a - self.a_hold * a / drive


# On the first leg of the L path, 15 mm before its turn: there the reference
# is at the turn speed and the q_int = 0 push settles at about 2.3 deg.
STUCK_AT = (-0.18, -0.135)


def run_stuck(params, sim_params, hold_deg):
    """Ball at rest in the middle of a 50 mm rough patch before the turn of L.
    Returns (log, path, time it left the patch or None)."""
    path, _, T = SCENARIOS['L']
    ctrl = LqrPathController.from_params(params)
    sim = RoughPatchSim.from_params(sim_params, pos0=STUCK_AT,
                                    patch=(STUCK_AT, 0.025, hold_deg))
    log = run_closed_loop(ctrl, sim, path, T)
    out = np.linalg.norm(log['pos'] - np.array(STUCK_AT), axis=1) >= 0.025
    return log, path, (log['t'][np.argmax(out)] if out.any() else None)


@pytest.mark.parametrize('hold_deg', [3.5, 4.2])
def test_stall_integrator_frees_a_stuck_ball(lqr_params, sim_params, hold_deg):
    """Stage 5, 2026-12-08: with q_int 0 the push on a stuck ball is fixed and
    a step holds it for good. The stall integrator raises the push until the
    ball leaves, then fades, so the ball stays near the path after it."""
    off = copy.deepcopy(lqr_params)
    off['lqr']['q_int'] = 0.0
    log, _, t_out = run_stuck(off, sim_params, hold_deg)
    assert t_out is None, 'q_int 0 is expected to stay stuck'
    assert np.degrees(np.linalg.norm(log['cmd'][-1])) < hold_deg

    assert lqr_params['lqr']['q_int'] > 0.0 and lqr_params['lqr']['v_stall'] > 0.0
    log, path, t_out = run_stuck(lqr_params, sim_params, hold_deg)
    print(f'\n[LQR stuck {hold_deg} deg] left the patch at t = {t_out} s, '
          f"max cross-track after = {log['cross_track'][log['t'] >= (t_out or 0)].max() * 1000:.1f} mm")
    assert t_out is not None and t_out < 4.0
    assert log['cross_track'][log['t'] >= t_out].max() < 0.015
    assert dist_to_goal(log, path)[-1] < 0.002
    lim = lqr_params['limits']
    check_limits(log['cmd'], 1.0 / lqr_params['rate_hz'], lim['max_tilt'], lim['max_rate'])


def test_integral_stays_off_while_the_ball_moves(lqr_params, sim_params):
    """The moving reference keeps the target lookahead ahead of the ball; the
    stall integrator must not integrate that lead (a plain integral: 270 mm/s
    and 55 mm past the end of the line path). What builds up while the ball
    starts from rest (below v_stall) is small and fades once it is at speed."""
    path, p0, T = SCENARIOS['line']
    ctrl = LqrPathController.from_params(lqr_params)
    sim = BallSim.from_params(sim_params, pos0=p0)
    ctrl.on_path(path)
    dt = 1.0 / ctrl.rate_hz
    push = []
    for k in range(int(round(T / dt)) + 1):
        t = k * dt
        sim.advance(t)
        ctrl.on_state(t, *sim.measure())
        sim.command(ctrl.update(t))
        if np.linalg.norm(sim.vel) > lqr_params['lqr']['v_hold']:
            push.append(np.linalg.norm(ctrl.law.K[3] * ctrl.law.integral / ctrl.law.K[-1]))
    assert len(push) > 100
    assert np.degrees(max(push)) < 0.6
    assert np.degrees(push[-1]) < 0.05


def test_integral_cap_is_on_the_steady_push(lqr_params):
    """With r_du the steady push of the integral is K3 z / K_last; i_cap_steady
    caps that at i_max."""
    law = LqrPathController.from_params(lqr_params).law
    assert law.has_int and law.has_du
    dt = 1.0 / lqr_params['rate_hz']
    e = np.array([-0.025, 0.0])          # stalled 25 mm behind the target
    for _ in range(2000):
        law.step(-e, np.zeros(2), np.zeros(2), dt)
    push = abs(law.K[3] * law.integral[0] / law.K[-1])
    assert push == pytest.approx(lqr_params['lqr']['i_max'], rel=1e-6)


def test_decoupled_integral_keeps_the_gains_without_it(lqr_params):
    off = copy.deepcopy(lqr_params)
    off['lqr']['q_int'] = 0.0
    K = LqrPathController.from_params(lqr_params).law.K
    K0 = LqrPathController.from_params(off).law.K
    assert lqr_params['lqr']['int_decoupled']
    assert np.allclose(np.delete(K, 3), K0)


# ------------------------------------------------------------ limits
@pytest.mark.parametrize('name', ['point', 'line', 'L', 'U'])
def test_limits_in_closed_loop(run_lqr, lqr_params, name):
    log, _ = run_lqr(name)
    lim = lqr_params['limits']
    check_limits(log['cmd'], 1.0 / lqr_params['rate_hz'],
                 lim['max_tilt'], lim['max_rate'])


def test_limits_under_random_states(lqr_params):
    rng = np.random.default_rng(1)
    ctrl = LqrPathController.from_params(lqr_params)
    dt = 1.0 / lqr_params['rate_hz']
    lim = lqr_params['limits']
    cmds = []
    for k in range(6000):
        t = k * dt
        if k % 500 == 0:
            ctrl.on_path(rng.uniform(-0.25, 0.25, (rng.integers(1, 6), 2)))
        if rng.random() > 0.05:
            ctrl.on_state(t, rng.uniform(-0.3, 0.3, 2), rng.uniform(-2, 2, 2))
        cmds.append(ctrl.update(t))
    check_limits(cmds, dt, lim['max_tilt'], lim['max_rate'])


# ------------------------------------------------------------ delay predictor
def test_predictor_handles_a_long_delay(run_lqr, lqr_params):
    """150 ms dead time: with the model's delay matched, the L path is still
    tracked; with the predictor off (model delay 0) the loop goes unstable.
    Without r_du, which on its own damps the loop enough to hide this."""
    on = copy.deepcopy(lqr_params)
    on['lqr']['r_du'] = 0.0
    on['model']['delay'] = 0.15
    log, path = run_lqr('L', ctrl_params=on, delay=0.15)
    assert dist_to_goal(log, path)[-1] < 0.002
    assert log['cross_track'].max() < 0.015

    off = copy.deepcopy(on)
    off['model']['delay'] = 0.0
    log, path = run_lqr('L', ctrl_params=off, delay=0.15)
    assert dist_to_goal(log, path)[-1] > 0.05


def test_observer_follows_the_commands(lqr_params):
    """The estimated tilt is the sent command passed through delay + lag."""
    law = LqrPathController.from_params(lqr_params).law
    dt = 1.0 / lqr_params['rate_hz']
    for _ in range(600):                      # 10 s pushing towards +x, +y
        law.step((0.1, 0.1), (0.0, 0.0), (0.0, 0.0), dt)
    assert np.allclose(law.theta, law.u, atol=1e-6)
    assert np.all(law.u > 0)


# ------------------------------------------------------------ watchdog
def test_tracking_loss_levels_the_board(run_lqr, lqr_params):
    lost_at = 0.8
    log, _ = run_lqr('point', state_until=lost_at)
    t, cmd = log['t'], log['cmd']
    timeout = lqr_params['watchdog']['state_timeout']
    lim = lqr_params['limits']
    ramp = lim['max_tilt'] / lim['max_rate']
    assert all(s != 'timeout' and s != 'stopped'
               for s in log['status'][t <= lost_at + timeout])
    zero = t > lost_at + timeout + ramp + 2.0 / lqr_params['rate_hz']
    assert np.all(cmd[zero] == 0.0), 'tilt must be exactly 0 after the ramp'


def test_no_path_outputs_zero(lqr_params):
    ctrl = LqrPathController.from_params(lqr_params)
    ctrl.on_state(0.0, (0.1, 0.1), (0.0, 0.0))
    assert np.all(ctrl.update(0.0) == 0.0)
    assert ctrl.status == 'no_path'


# ------------------------------------------------------------ MuJoCo arm
def test_default_config_tracks_on_the_fast_sim_arm(run_lqr, lqr_params):
    """lqr.yaml also runs in MuJoCo, whose arm is faster than the model assumes:
    ~10 ms lag, ~30 ms dead time, rolling loss ~1/s."""
    log, path = run_lqr('L', ctrl_params=lqr_params, tau=0.01, delay=0.03, c=1.0,
                        noise_pos=3e-4, noise_vel=0.01)
    assert dist_to_goal(log, path)[-1] < 0.005
    assert log['cross_track'].max() < 0.015


# ------------------------------------------------------------ state age (#58)
def reversals_per_s(cmd, duration):
    """Sign changes of the command's step, both axes, per second."""
    n = 0
    for du in np.diff(np.asarray(cmd), axis=0).T:
        du = du[np.abs(du) > 1e-7]
        n += np.sum(np.diff(np.sign(du)) != 0)
    return n / duration


def camera_run(params, sim_params, name, state_hz, max_age):
    """Closed loop with ball states on their own clock (state_hz), as a camera
    not synchronized with the 60 Hz control timer."""
    p = copy.deepcopy(params)
    p['model']['max_age'] = max_age
    path, p0, T = SCENARIOS[name]
    ctrl = LqrPathController.from_params(p)
    sim = BallSim.from_params(sim_params, pos0=p0)
    log = run_closed_loop(ctrl, sim, path, T, state_period=1.0 / state_hz,
                          state_phase=0.003)
    return log, path, T


def test_age_state_is_the_model_with_the_tilt_held():
    pos, vel = np.array([0.01, -0.02]), np.array([0.1, -0.05])
    p, v = age_state(pos, vel, np.zeros(2), 0.0, 7.0, 0.3)
    assert np.allclose(p, pos) and np.allclose(v, vel)
    k, c, theta, age = 7.0, 0.3, np.array([0.02, -0.01]), 0.017
    acc = k * theta - c * vel
    p, v = age_state(pos, vel, theta, age, k, c)
    assert np.allclose(v, vel + acc * age)
    assert np.allclose(p, pos + vel * age + 0.5 * acc * age ** 2)


def test_state_age_is_capped_and_used_by_the_lqr_only(lqr_params, pid_params):
    path = np.array([[0.0, 0.0], [0.1, 0.0]])
    lqr = LqrPathController.from_params(lqr_params)
    max_age = lqr_params['model']['max_age']
    assert 0.0 < max_age <= 2.1 / lqr_params['rate_hz']   # about two periods
    lqr.on_path(path)
    lqr.on_state(0.0, (0.0, 0.0), (0.1, 0.0))
    lqr.update(0.1)                          # 100 ms later: below state_timeout
    assert lqr.age == pytest.approx(max_age)
    assert lqr.pos_now[0] == pytest.approx(0.1 * max_age, rel=0.05)
    pid = PidPathController.from_params(pid_params)
    pid.on_path(path)
    pid.on_state(0.0, (0.0, 0.0), (0.1, 0.0))
    pid.update(0.1)
    assert pid.age == 0.0 and np.allclose(pid.pos_now, pid.pos)


def test_state_age_removes_the_camera_beat(lqr_params, sim_params):
    """50 Hz states into the 60 Hz timer: every 6th update reuses a state.
    Without the age, that update sees the ball and its progress a period
    behind the commands in flight, and the command reverses ~10 times a
    second (#58). Model = plant and r_du 0, so nothing else hides it."""
    p = copy.deepcopy(lqr_params)
    p['lqr']['r_du'] = 0.0
    p['model']['c'], p['model']['tau'] = sim_params['c'], sim_params['tau']
    log_off, _, T = camera_run(p, sim_params, 'L', 50.0, 0.0)
    log_on, path, _ = camera_run(p, sim_params, 'L', 50.0, 0.034)
    off, on = reversals_per_s(log_off['cmd'], T), reversals_per_s(log_on['cmd'], T)
    print(f"\n[LQR state age] reversals {off:.1f} -> {on:.1f} /s")
    assert on < 3.0
    assert off > 3.0 * on
    assert dist_to_goal(log_on, path)[-1] < 0.01


@pytest.mark.parametrize('state_hz', [58.9, 50.0])
def test_default_config_with_an_unsynchronized_camera(lqr_params, sim_params, state_hz):
    """lqr.yaml as it is, the camera's 58.9 fps (stage 2) and a slower one."""
    log, path, _ = camera_run(lqr_params, sim_params, 'U', state_hz,
                              lqr_params['model']['max_age'])
    assert dist_to_goal(log, path)[-1] < 0.01
    lim = lqr_params['limits']
    check_limits(log['cmd'], 1.0 / lqr_params['rate_hz'], lim['max_tilt'],
                 lim['max_rate'])
