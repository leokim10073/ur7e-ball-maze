import time

import numpy as np
import pytest
from maze_control.mpc.mpc_law import HorizonRef
from maze_control.study.mazes import MAZES
from maze_control.study.model import StudyParams, axis_model, lqr_gain
from maze_control.study.mpc import EXACT_SOLVER as EXACT, StudyMPC
from maze_control.study.plant import StudyPlant
from maze_control.study.runner import metrics, run_maze

P = StudyParams()
INF = np.inf


def ref_const(N, R=(0.0, 0.0), lo=(-INF, -INF), hi=(INF, INF)):
    col = lambda v: np.tile(np.asarray(v, float).reshape(2, 1), (1, N))  # noqa: E731
    return HorizonRef(R=col(R), V=np.zeros((2, N)), lo=col(lo), hi=col(hi))


def state(px=0.0, vx=0.0, thx=0.0):
    return np.array([px, vx, thx, 0.0, 0.0, 0.0])


def test_plan_obeys_dynamics_and_limits():
    mpc = StudyMPC(P)
    plan = mpc.solve(state(px=-0.10), ref_const(P.N))
    A, B = axis_model(P.dt)
    assert plan.ok and plan.U.shape == (2, P.N) and plan.X.shape == (6, P.N + 1)
    assert np.abs(plan.U).max() <= P.omega_max + 1e-6
    assert np.abs(plan.X[2]).max() <= P.theta_max + 1e-6
    assert plan.X[:3, 1] == pytest.approx(A @ plan.X[:3, 0] + B[:, 0] * plan.U[0, 0], abs=1e-6)
    assert plan.U[0, 0] == pytest.approx(P.omega_max, rel=1e-3)     # far away: full rate


def test_terminal_cost_makes_a_short_horizon_the_lqr():
    K, _ = lqr_gain(P)
    x = state(px=0.002, vx=0.01, thx=0.001)             # no constraint active
    short = StudyMPC(StudyParams(N=3), terminal='cost').solve(x, ref_const(3))
    assert short.U[0, 0] == pytest.approx(float(-K @ x[:3]), rel=1e-3)
    none = StudyMPC(StudyParams(N=3), terminal='none').solve(x, ref_const(3))
    assert abs(none.U[0, 0] - short.U[0, 0]) > 1e-3 * abs(short.U[0, 0])


def test_soft_corridor_takes_slack_where_hard_is_infeasible():
    ref = ref_const(P.N, lo=(-0.005, -0.005), hi=(0.005, 0.005))
    x = state(px=0.004, vx=0.30)                        # cannot stop within 1 mm
    soft = StudyMPC(P, corridor='soft').solve(x, ref)
    hard = StudyMPC(P, corridor='hard').solve(x, ref)
    assert soft.ok and soft.S.max() > 1e-4
    assert not hard.ok
    assert soft.status == 'solved' and 'infeasible' in hard.status


def test_hard_corridor_reports_multipliers_when_active():
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.005, -0.005), hi=(0.005, 0.005))
    plan = StudyMPC(P, corridor='hard').solve(state(), ref)
    assert plan.ok and plan.X[0].max() <= 0.005 + 1e-6
    assert plan.lam.shape == (2, P.N) and plan.lam.max() > 0.0
    # the multipliers are in the units of the cost as written (per metre of corridor), so
    # they are the exact-penalty threshold of the soft problem
    x, lam = state(), plan.lam.max()
    above = StudyMPC(StudyParams(rho_lin=1.1 * lam), corridor='soft').solve(x, ref)
    below = StudyMPC(StudyParams(rho_lin=0.5 * lam), corridor='soft').solve(x, ref)
    assert above.S.max() < 1e-5 and above.U[:, 0] == pytest.approx(plan.U[:, 0], abs=1e-4)
    assert below.S.max() > 1e-5


def test_disturbance_shifts_the_prediction():
    mpc = StudyMPC(P)
    a = mpc.solve(state(), ref_const(P.N))
    b = mpc.solve(state(), ref_const(P.N), d=(0.1, 0.0))
    assert np.abs(a.U).max() < 1e-5
    assert b.U[0, 0] < -1e-3 and abs(b.U[1, 0]) < 1e-5   # tilts back against the push


def test_tighten_and_init_box():
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.010, -0.010), hi=(0.010, 0.010))
    tight = StudyMPC(P, corridor='hard', tighten=(0.004, 0.01, 0.05)).solve(state(), ref)
    assert tight.ok and tight.X[0].max() <= 0.006 + 1e-6
    assert np.abs(tight.X[2]).max() <= 0.07 + 1e-6 and np.abs(tight.U).max() <= 0.25 + 1e-6
    free = StudyMPC(P, init_box=(0.002, 0.02, 0.005)).solve(state(px=-0.01), ref_const(P.N))
    assert free.ok and -0.01 < free.X[0, 0] <= -0.008 + 1e-6


# Review Focus 1
def test_infeasible_hard_step_falls_back_without_raising():
    mpc = StudyMPC(P, corridor='hard')
    ok_ref = ref_const(P.N, lo=(-0.01, -0.01), hi=(0.01, 0.01))
    bad_ref = ref_const(P.N, lo=(0.05, -0.01), hi=(0.06, 0.01))      # ball far outside
    first = mpc.step(ok_ref, np.zeros(2), np.array([0.05, 0.0]), np.zeros(2))
    planned = mpc._plan.U[:, 1].copy()
    second = mpc.step(bad_ref, np.zeros(2), np.zeros(2), np.zeros(2))
    assert mpc.last['ok'] is False and mpc.n_fail == 1
    assert 'infeasible' in mpc.last['status']
    assert np.all(np.isfinite(second)) and second == pytest.approx(planned)
    fresh = StudyMPC(P, corridor='hard')
    out = fresh.step(bad_ref, np.zeros(2), np.zeros(2), np.array([0.02, 0.0]))
    assert out[0] == pytest.approx(-P.omega_max) and out[1] == 0.0   # levels the board
    assert np.all(np.isfinite(first))


def test_soft_mpc_runs_m1():
    maze = MAZES['M1']
    m = metrics(run_maze(StudyMPC(P), StudyPlant(pos0=maze.start), maze, P), maze, P)
    assert m['success'] and m['n_infeasible'] == 0


def test_exact_solver_agrees_with_osqp_and_reports_infeasibility():
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.005, -0.005), hi=(0.005, 0.005))
    a = StudyMPC(P, corridor='hard').solve(state(), ref)
    b = StudyMPC(P, corridor='hard', solver=EXACT).solve(state(), ref)
    assert b.ok and b.U == pytest.approx(a.U, abs=1e-4)
    bad = ref_const(P.N, lo=(0.05, -0.01), hi=(0.06, 0.01))
    assert not StudyMPC(P, corridor='hard', solver=EXACT).solve(state(), bad).ok


def test_retry_exact_recovers_an_unconverged_solve(monkeypatch):
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.005, -0.005), hi=(0.005, 0.005))
    want = StudyMPC(P, corridor='hard').solve(state(), ref)
    mpc = StudyMPC(P, corridor='hard', retry_exact=True)
    real = mpc._solve_once

    def unconverged(*a, **k):
        plan = real(*a, **k)
        plan.ok, plan.status = False, 'maximum iterations reached'
        return plan
    monkeypatch.setattr(mpc, '_solve_once', unconverged)
    got = mpc.solve(state(), ref)
    assert got.ok and got.retried and got.U == pytest.approx(want.U, abs=1e-4)
    bad = ref_const(P.N, lo=(0.05, -0.01), hi=(0.06, 0.01))
    plain = StudyMPC(P, corridor='hard', retry_exact=True).solve(state(), bad)
    assert not plain.ok and not plain.retried and 'infeasible' in plain.status


# finding: with a reference the ball can keep, a hard corridor is feasible from rest
@pytest.mark.parametrize('name', ['M1', 'M2', 'M3'])
def test_hard_mpc_starts_from_rest(name):
    maze = MAZES[name]
    law = StudyMPC(P, corridor='hard', retry_exact=True)
    log = run_maze(law, StudyPlant(pos0=maze.start), maze, P, T=1.0)
    assert log['ok'].all()


def test_retry_uses_a_fresh_exact_solver_after_a_numerical_failure(monkeypatch):
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.005, -0.005), hi=(0.005, 0.005))
    mpc = StudyMPC(P, corridor='hard', retry_exact=True)
    real = mpc._solve_once

    def unconverged(*a, **k):
        plan = real(*a, **k)
        plan.ok, plan.status = False, 'maximum iterations reached'
        return plan
    monkeypatch.setattr(mpc, '_solve_once', unconverged)
    assert mpc.solve(state(), ref).ok                      # builds and uses the twin
    used = mpc._twin
    used_real = used._solve_once

    def broken(*a, **k):
        plan = used_real(*a, **k)
        plan.ok, plan.status = False, 'numerical failure'
        return plan
    monkeypatch.setattr(used, '_solve_once', broken)
    got = mpc.solve(state(), ref)
    assert got.ok and got.retried and mpc._twin is not used


def test_step_passes_the_disturbance_to_the_solve():
    mpc = StudyMPC(P)
    out = mpc.step(ref_const(P.N), np.zeros(2), np.zeros(2), np.zeros(2), d=(0.1, 0.0))
    assert out[0] < -1e-3 and abs(out[1]) < 1e-5


def test_inaccurate_infeasibility_is_retried(monkeypatch):
    mpc = StudyMPC(P, corridor='hard', retry_exact=True)
    real = mpc._solve_once

    def doubtful(*a, **k):
        plan = real(*a, **k)
        plan.ok, plan.status = False, 'primal infeasible inaccurate'
        return plan
    monkeypatch.setattr(mpc, '_solve_once', doubtful)
    got = mpc.solve(state(), ref_const(P.N))
    assert got.ok and got.retried


def test_hard_law_refuses_an_empty_tightened_corridor():
    mpc = StudyMPC(P, corridor='hard', tighten=(0.006, 0.0, 0.0))
    with pytest.raises(ValueError, match='tightened corridor is empty'):
        mpc.solve(state(), ref_const(P.N, lo=(-0.005, -0.005), hi=(0.005, 0.005)))


def test_terminal_cost_tracks_the_reference_velocity():
    v, t = 0.1, (np.arange(P.N) + 1) * P.dt
    z = np.zeros(P.N)
    ref = HorizonRef(R=np.vstack([v * t, z]), V=np.vstack([v + z, z]),
                     lo=np.full((2, P.N), -INF), hi=np.full((2, P.N), INF))
    plan = StudyMPC(P, terminal='cost').solve(state(vx=v), ref)
    assert plan.ok and np.abs(plan.U).max() < 1e-4       # already on the reference: nothing to do


def test_a_retried_solve_reports_the_time_of_both_attempts(monkeypatch):
    mpc = StudyMPC(P, corridor='hard', retry_exact=True)
    real = mpc._solve_once

    def slow_fail(*a, **k):
        plan = real(*a, **k)
        time.sleep(0.05)
        plan.ok, plan.status = False, 'maximum iterations reached'
        return plan
    monkeypatch.setattr(mpc, '_solve_once', slow_fail)
    got = mpc.solve(state(), ref_const(P.N))
    assert got.ok and got.retried and got.t_solve >= 0.05
