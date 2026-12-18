import numpy as np
import pytest
from maze_control.study.baselines import LqrLaw, PdLaw
from maze_control.study.mazes import MAZES, Maze
from maze_control.study.model import StudyParams
from maze_control.study.plant import StudyPlant
from maze_control.study.runner import Route, metrics, run_maze

P = StudyParams()
LINE = Maze('line', np.array([[-0.10, 0.0], [0.10, 0.0]]), 0.010, 10.0)


def test_mazes_get_harder():
    m1, m2, m3 = MAZES['M1'], MAZES['M2'], MAZES['M3']
    assert len(m1.path) == 18 and len(m2.path) == 31 and len(m3.path) == 14
    assert m1.half_width > m2.half_width > m3.half_width == 0.004
    length = lambda m: np.linalg.norm(np.diff(m.path, axis=0), axis=1).sum()  # noqa: E731
    assert length(m3) == pytest.approx(1.92) and length(m3) > length(m1)


def test_horizon_ref_advances_inside_its_boxes():
    route = Route(LINE, P)
    route.update(LINE.start)
    ref = route.horizon_ref(P.N, P.dt)
    assert ref.R.shape == ref.V.shape == ref.lo.shape == ref.hi.shape == (2, P.N)
    assert np.all(np.diff(ref.R[0]) > 0) and np.all(ref.V[0] <= P.v_ref + 1e-9)
    assert np.all(ref.lo <= ref.R) and np.all(ref.R <= ref.hi)
    assert ref.hi[1, 0] - ref.lo[1, 0] == pytest.approx(2 * LINE.half_width)


@pytest.mark.parametrize('law', [LqrLaw(P), PdLaw(P)])
def test_baselines_reach_the_goal_on_a_line(law):
    log = run_maze(law, StudyPlant(pos0=LINE.start), LINE, P)
    m = metrics(log, LINE, P)
    assert m['success'] and 0.5 < m['t_goal'] < LINE.T
    assert np.abs(log['theta']).max() <= P.theta_max + 1e-9
    assert np.abs(log['omega']).max() <= P.omega_max + 1e-9


def test_contacts_count_entries_not_samples():
    log = run_maze(LqrLaw(P), StudyPlant(pos0=LINE.start), LINE, P)
    log['pos'][10:20, 1] = 0.02          # one excursion of 10 samples
    log['pos'][40:45, 1] = -0.02         # and a second one
    m = metrics(log, LINE, P)
    assert m['contacts'] == 2 and m['max_out'] == pytest.approx(0.010)


# Review Focus 4
def test_ball_already_at_the_goal_is_a_success_at_time_zero():
    one = Maze('one', np.array([[0.05, 0.05]]), 0.010, 5.0)
    for maze, start in ((one, one.goal), (LINE, LINE.goal)):
        m = metrics(run_maze(LqrLaw(P), StudyPlant(pos0=start), maze, P), maze, P)
        assert m['success'] and m['t_goal'] == 0.0 and m['contacts'] == 0


# Review Focus 5
def test_slow_solves_are_reported_not_failed():
    class Slow(LqrLaw):
        def step(self, ref, pos, vel, theta):
            out = super().step(ref, pos, vel, theta)
            self.last['t_solve'] = 2 * P.dt
            return out
    m = metrics(run_maze(Slow(P), StudyPlant(pos0=LINE.start), LINE, P), LINE, P)
    assert m['success'] and m['over_budget'] == 1.0 and m['solve_p99_ms'] == pytest.approx(40.0)


def test_collinear_segments_share_one_box():
    three = Maze('three', np.array([[-0.10, 0.0], [0.0, 0.0], [0.10, 0.0]]), 0.010, 10.0)
    route = Route(three, P)
    route.update(three.start)
    ref = route.horizon_ref(P.N, P.dt)
    assert ref.lo[0, 0] == pytest.approx(-0.11) and ref.hi[0, 0] == pytest.approx(0.11)


def test_reference_ramps_from_the_ball_speed():
    route = Route(LINE, P)
    route.update(LINE.start)                                   # at rest
    ramped = route.horizon_ref(P.N, P.dt)
    assert np.linalg.norm(ramped.V[:, 0]) == pytest.approx(P.a_ref * P.dt)
    assert np.all(np.diff(np.linalg.norm(ramped.V, axis=0)) <= P.a_ref * P.dt + 1e-12)
    assert np.linalg.norm(route.horizon_ref(P.N, P.dt, ramp=False).V[:, 0]) == pytest.approx(P.v_ref)
    route.update(LINE.start, np.array([0.5, 0.0]))             # faster than the profile
    assert np.linalg.norm(route.horizon_ref(P.N, P.dt).V[:, 0]) == pytest.approx(P.v_ref)


def test_metrics_split_infeasible_from_solver_failures():
    log = run_maze(LqrLaw(P), StudyPlant(pos0=LINE.start), LINE, P)
    log['ok'][3:6] = False
    log['status'][3] = 'primal infeasible'
    log['status'][4] = 'Initial QP could not be solved due to infeasibility!'
    log['status'][5] = 'maximum iterations reached'
    log['ok'][6] = False
    log['status'][6] = 'primal infeasible inaccurate'
    m = metrics(log, LINE, P)
    assert m['n_infeasible'] == 2 and m['n_solver_fail'] == 2


def test_collinear_diagonal_segments_keep_their_own_boxes():
    diag = Maze('diag', np.array([[0.0, 0.0], [0.04, 0.04], [0.08, 0.08]]), 0.010, 10.0)
    route = Route(diag, P)
    route.update(diag.start)
    ref = route.horizon_ref(P.N, P.dt)
    assert ref.hi[0, 0] == pytest.approx(0.05) and ref.hi[1, 0] == pytest.approx(0.05)


def test_route_kept_is_false_for_a_run_through_the_walls():
    log = run_maze(LqrLaw(P), StudyPlant(pos0=LINE.start), LINE, P)
    assert metrics(log, LINE, P)['route_kept']
    log['pos'][5] = log['pos'][5] + np.array([0.0, 3 * LINE.half_width])
    assert not metrics(log, LINE, P)['route_kept']
