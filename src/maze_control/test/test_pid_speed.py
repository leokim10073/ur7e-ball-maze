"""PID speed mode (config reference, pid_law.py): the speed profile along the
path and the cross-track integral across it. Stage 5 2026-12-08, L2: the
look-ahead PID rode the outer right wall from y = +60 mm (the floor's slope
toward +x beat kp times the 6 mm of offset the camera sees there) and reached
a step on the wall line at 20-40 mm/s; the MPC got over it at ~120 mm/s."""

import copy

import numpy as np
import pytest

from maze_control.common.ball_sim import BallSim, run_closed_loop
from maze_control.pid.controller import PidPathController
from maze_control.pid.pid_law import PIDController

DT = 1 / 60
X_WALL = 0.1286                 # ball centre against the outer right wall (141.1 - 12.5 mm)
PATH_DOWN = np.array([[0.1225, 0.10], [0.1225, -0.12]])     # the L2 right corridor


class WallSim(BallSim):
    """BallSim with the lab floor's slope toward +x and its rolling loss
    (``coulomb``, stage 4), the outer right wall at x = X_WALL (the ball stops
    there, its x velocity lost; pressed against it, friction ``mu`` times the
    press slows it along the wall) and, optionally, a
    step across y = y_step: ``a_step`` (over the tilt limit's 0.56 m/s^2) over
    ``width`` before it, only where x > x_step (on the wall line) or
    everywhere (x_step None)."""

    def __init__(self, *a, slope_deg=1.5, y_step=None, x_step=None, width=0.004,
                 a_step=1.5, coulomb=0.085, mu=0.3, **kw):
        super().__init__(*a, **kw)
        self.coulomb, self.mu = coulomb, mu
        self.slope = np.deg2rad(slope_deg)
        self.y_step, self.x_step, self.width, self.a_step = y_step, x_step, width, a_step

    def _accel(self, vel, tilt):
        acc = super()._accel(vel, tilt)
        acc[0] += 5.0 / 7.0 * self.g * np.sin(self.slope)
        if self.y_step is not None and self.y_step - self.width < self.pos[1] < self.y_step \
                and (self.x_step is None or self.pos[0] > self.x_step) and vel[1] < 0.0:
            acc[1] += self.a_step
        speed = np.linalg.norm(vel)
        if speed > 1e-4:
            acc -= self.coulomb * vel / speed
        if self.pos[0] >= X_WALL - 1e-9 and acc[0] > 0.0 and abs(vel[1]) > 1e-4:
            acc[1] -= self.mu * acc[0] * np.sign(vel[1])
        return acc

    def advance(self, t_end):
        while self.t < t_end - 1e-12:
            super().advance(min(self.t + self.dt_phys, t_end))
            if self.pos[0] > X_WALL:
                self.pos[0] = X_WALL
                self.vel[0] = min(self.vel[0], 0.0)


def _run(pid_params, sim_params, speed_mode, duration=12.0, **sim_kw):
    p = copy.deepcopy(pid_params)
    if not speed_mode:
        p['reference']['v_ref'] = 0.0
    ctrl = PidPathController.from_params(p)
    sim = WallSim.from_params(sim_params, pos0=PATH_DOWN[0], **sim_kw)
    return run_closed_loop(ctrl, sim, PATH_DOWN, duration), ctrl


def _y_reached(log):
    return log['pos'][:, 1].min()


# ------------------------------------------------------------- the 12-08 trap
def _on_wall_at_the_trap(log):
    """Share of the time on the wall line over y = 0 .. -30 mm (the 12-08 trap)."""
    y = log['pos'][:, 1]
    m = (y < 0.0) & (y > -0.03)
    return float(np.mean(log['pos'][m, 0] > X_WALL - 1e-4))


def test_look_ahead_law_rides_the_wall(pid_params, sim_params):
    log, _ = _run(pid_params, sim_params, speed_mode=False)
    assert _on_wall_at_the_trap(log) > 0.9


def test_speed_mode_keeps_the_ball_off_the_wall(pid_params, sim_params):
    log, ctrl = _run(pid_params, sim_params, speed_mode=True)
    assert _on_wall_at_the_trap(log) == 0.0
    # the cross-track integral holds the slope (1.5 deg) against +x
    assert np.rad2deg(ctrl.pid.ki_n * ctrl.pid.integral_n[0]) < -1.0


def test_speed_mode_passes_a_step_on_the_wall_line(pid_params, sim_params):
    log, _ = _run(pid_params, sim_params, speed_mode=True, y_step=-0.020, x_step=0.124)
    assert np.linalg.norm(log['pos'][-1] - PATH_DOWN[-1]) < 0.005


def test_speed_mode_rolls_over_a_step_across_the_corridor(pid_params, sim_params):
    """A step across the whole corridor (off the wall too): from rest the
    tilt limit cannot climb it, rolling at ~0.09 m/s gets across. The
    look-ahead law arrives slower and stays."""
    kw = dict(slope_deg=0.0, y_step=-0.020, width=0.004)
    old, _ = _run(pid_params, sim_params, speed_mode=False, **kw)
    new, _ = _run(pid_params, sim_params, speed_mode=True, **kw)
    assert _y_reached(old) > -0.03
    assert np.linalg.norm(new['pos'][-1] - PATH_DOWN[-1]) < 0.005


def test_straight_runs_near_v_ref(pid_params, sim_params):
    log, _ = _run(pid_params, sim_params, speed_mode=True, slope_deg=0.0)
    vy = -log['vel'][:, 1]
    mid = (log['pos'][:, 1] < 0.0) & (log['pos'][:, 1] > -0.04)
    assert vy[mid].mean() > 0.8 * pid_params['reference']['v_ref']


# ------------------------------------------------------------------- the law
def _law(**kw):
    p = dict(kp=2.0, ki=1.0, kd=0.66, i_max=0.05, v_stall=0.01, v_hold=0.04,
             i_decay=1.0, max_tilt=0.2, max_rate=10.0, kv=0.6, u_loss=0.0,
             ki_n=3.0, i_n_max=0.035)
    p.update(kw)
    return PIDController(**p)


def test_cross_track_integral_builds_while_moving():
    pid = _law()
    for _ in range(60):     # 1 s at v_ref, 5 mm off the path toward +x
        pid.step((0.03, 0.0), (0.0, 0.0), (0.0, 0.15), DT,
                 along=((0.0, 1.0), 0.15, 1.0), xt=(-0.005, 0.0))
    assert pid.ki_n * pid.integral_n[0] == pytest.approx(-3.0 * 0.005 * 1.0, rel=0.02)
    assert pid.integral[0] == 0.0 and pid.integral[1] == 0.0   # moving: no stall integral


def test_stall_integrator_pushes_along_the_path_only():
    pid = _law(ki_n=0.0)
    for _ in range(60):     # stalled, target 3 cm ahead and 5 mm to the side
        pid.step((0.005, 0.03), (0.0, 0.0), (0.0, 0.0), DT,
                 along=((0.0, 1.0), 0.15, 1.0), xt=(0.005, 0.0))
    assert pid.integral[0] == 0.0 and pid.integral[1] > 0.0


def test_cross_track_integral_survives_a_replan(pid_params):
    ctrl = PidPathController.from_params(pid_params)
    ctrl.on_path(PATH_DOWN)
    ctrl.pid.integral_n[:] = (-0.005, 0.0)
    ctrl.on_path(PATH_DOWN + (0.0, -0.001))
    assert ctrl.pid.integral_n[0] == -0.005


def test_speed_profile_brakes_to_zero_at_the_goal(pid_params):
    ctrl = PidPathController.from_params(pid_params)
    ctrl.on_path(PATH_DOWN)
    grid, v = ctrl.pid_profile
    assert v[-1] == 0.0
    assert v.max() == pytest.approx(pid_params['reference']['v_ref'])


def test_v_ref_zero_is_the_look_ahead_law(pid_params, sim_params):
    """reference.v_ref 0 gives exactly the commands of a config without the
    speed-mode keys (pid.yaml before this change)."""
    a = copy.deepcopy(pid_params)
    a['reference']['v_ref'] = 0.0
    b = copy.deepcopy(pid_params)
    del b['reference']
    for k in ('kv', 'u_loss', 'ki_n', 'i_n_max'):
        del b['pid'][k]
    logs = [run_closed_loop(PidPathController.from_params(p),
                            BallSim.from_params(sim_params, pos0=PATH_DOWN[0]), PATH_DOWN, 4.0)
            for p in (a, b)]
    np.testing.assert_array_equal(logs[0]['cmd'], logs[1]['cmd'])


# ------------------------------------------------- 12-08: the lower-left wall tip
R_BALL = 0.0125
TIP_WALLS = [(-0.0647, 0.10, -0.065, -0.059),   # the lower wall, its tip at x = -64.7 mm
             (-0.20, -0.100, -0.20, 0.0),       # the left inner wall's face
             (-0.20, 0.10, -0.023, 0.0)]        # the wall above the next corridor
PATH_TIP = np.array([[-0.124, -0.124], [-0.082, -0.124], [-0.082, -0.041], [0.06, -0.041]])


class TipSim(BallSim):
    """L2's lower-left corner: up a 35 mm column, then +x round the tip of the
    lower wall. Walls (boxes) stop the ball centre a radius off, with friction
    ``mu`` on the press; a step up the column at the tip's height
    (``a_step`` over ``width``, ball moving +y); Coulomb rolling loss."""

    def __init__(self, *a, a_step=0.0, y_step=-0.062, width=0.004, mu=0.3,
                 coulomb=0.085, **kw):
        super().__init__(*a, **kw)
        self.a_step, self.y_step, self.width = a_step, y_step, width
        self.mu, self.coulomb = mu, coulomb
        self.n = np.zeros(2)          # normal of the wall in contact, if any

    def _accel(self, vel, tilt):
        acc = super()._accel(vel, tilt)
        speed = np.linalg.norm(vel)
        if speed > 1e-4:
            acc -= self.coulomb * vel / speed
        if self.y_step - self.width < self.pos[1] < self.y_step and vel[1] > 0.0 \
                and self.pos[0] < -0.06:
            acc[1] -= self.a_step
        press = -float(acc @ self.n)
        if press > 0.0:
            acc = acc + press * self.n
            tv = vel - (vel @ self.n) * self.n
            if np.linalg.norm(tv) > 1e-4:
                acc -= self.mu * press * tv / np.linalg.norm(tv)
        return acc

    def advance(self, t_end):
        while self.t < t_end - 1e-12:
            super().advance(min(self.t + self.dt_phys, t_end))
            self.n = np.zeros(2)
            for x0, x1, y0, y1 in TIP_WALLS:
                q = np.clip(self.pos, (x0, y0), (x1, y1))
                d = self.pos - q
                dn = np.linalg.norm(d)
                if dn < R_BALL:
                    n = d / dn if dn > 1e-9 else np.array([0.0, -1.0])
                    self.pos = q + n * R_BALL
                    vn = self.vel @ n
                    if vn < 0.0:
                        self.vel -= vn * n
                    self.n = n


# pid.yaml before 2026-12-08's L2 tuning: slow enough out of the corner that the
# push direction decides whether the ball gets past the tip
SLOW = dict(pid={'kv': 0.6}, limits={'max_rate': 0.3}, reference={'v_turn': 0.04, 'a_ref': 0.15})


def _run_tip(pid_params, sim_params, slow=False, **ref):
    p = copy.deepcopy(pid_params)
    for sec, kv in (SLOW.items() if slow else ()):
        p[sec].update(kv)
    p['reference'].update(ref)
    sim = TipSim.from_params(sim_params, pos0=(-0.110, -0.124), a_step=0.4)
    log = run_closed_loop(PidPathController.from_params(p), sim, PATH_TIP, 15.0)
    beside = (log['pos'][:, 0] < -0.06) & (log['pos'][:, 1] > -0.075) & (log['pos'][:, 1] < -0.045)
    return np.linalg.norm(log['pos'][-1] - PATH_TIP[-1]), beside.sum() * DT


def test_push_at_the_look_ahead_direction_holds_the_ball_at_the_wall_tip(pid_params, sim_params):
    """The push along the path's direction 3 cm ahead turns +x while the ball
    is still beside the tip: it presses into the tip's end, under the step.
    At the pre-tuning speeds (SLOW): faster out of the corner, the ball now
    gets past either way."""
    end, beside = _run_tip(pid_params, sim_params, slow=True, along_lead=0.03, lead_time=0.0)
    assert beside > 6.0


@pytest.mark.parametrize('slow', [True, False])
def test_push_along_the_balls_own_direction_climbs_past_the_tip(pid_params, sim_params, slow):
    end, beside = _run_tip(pid_params, sim_params, slow=slow)
    assert end < 0.01 and beside < 4.0


# ------------------------------------------------------------------- stuck
def _ctrl_on_path_down(pid_params):
    """v_ref 0.05 (as near a turn): a v_ref push at max_tilt would freeze the
    integral (anti-windup) and hide the test."""
    p = copy.deepcopy(pid_params)
    p['reference']['v_ref'] = 0.05
    ctrl = PidPathController.from_params(p)
    ctrl.on_path(PATH_DOWN)
    return ctrl


def _rock(ctrl, seconds, t0=0.0, amp=0.006, speed=0.03, centre=(0.1225, 0.05)):
    """Ball rocking along y around centre at |v| = speed (over v_stall)."""
    t = t0
    while t < t0 + seconds - 1e-9:
        phase = np.sin(2 * np.pi * 1.0 * t)
        ctrl.on_state(t, (centre[0], centre[1] + amp * phase), (0.0, speed * np.sign(np.cos(2 * np.pi * t))))
        ctrl.update(t)
        t += DT
    return t


def test_ball_rocking_in_place_builds_the_stall_integral(pid_params):
    ctrl = _ctrl_on_path_down(pid_params)
    _rock(ctrl, 3.0)
    assert np.linalg.norm(ctrl.pid.integral) > 0.0
    off = copy.deepcopy(pid_params)
    off['pid']['stuck_window'] = 0.0
    ctrl = _ctrl_on_path_down(off)
    _rock(ctrl, 3.0)
    assert np.linalg.norm(ctrl.pid.integral) == 0.0      # the speed test alone: never stalled


def test_a_replan_keeps_the_stall_integral_in_speed_mode(pid_params):
    ctrl = _ctrl_on_path_down(pid_params)
    t = _rock(ctrl, 3.0)
    i0 = ctrl.pid.integral.copy()
    ctrl.on_path(PATH_DOWN + (0.0, -0.001))              # the planner replans from the ball
    assert np.array_equal(ctrl.pid.integral, i0)
    _rock(ctrl, 1.0, t0=t)
    assert np.linalg.norm(ctrl.pid.integral) > np.linalg.norm(i0)
