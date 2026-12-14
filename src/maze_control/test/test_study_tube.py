import numpy as np
import pytest
from maze_control.mpc.mpc_law import HorizonRef
from maze_control.study.mazes import MAZES, Maze
from maze_control.study.plant import StudyPlant
from maze_control.study.runner import Route
from maze_control.study.model import StudyParams, axis_model, lqr_gain
from maze_control.study.tube import TubeMPC, tube_margins

P = StudyParams()


def test_margins_scale_with_the_mismatch_and_bound_the_error():
    m1, m2 = tube_margins(P, 0.10), tube_margins(P, 0.20)
    assert set(m1) == {'p', 'v', 'theta', 'omega'}
    assert m2['p'] == pytest.approx(2 * m1['p']) and 0 < m1['p'] < 0.01
    A, B = axis_model(P.dt)
    K, _ = lqr_gain(P)
    w_bar = 0.10 * P.k * (P.theta_max * np.array([P.dt**2 / 2, P.dt, 0.0])
                          + P.omega_max * np.array([P.dt**3 / 6, P.dt**2 / 2, 0.0]))
    rng, e = np.random.default_rng(0), np.zeros(3)
    for _ in range(2000):                                  # worst-case-like vertices
        e = (A - B @ K) @ e + w_bar * rng.choice([-1.0, 1.0])
        assert abs(e[0]) <= m1['p'] + 1e-12 and abs(float(K @ e)) <= m1['omega'] + 1e-12


def test_tube_law_tightens_by_its_margins():
    law = TubeMPC(P, 0.10)
    assert law.mpc.tighten == pytest.approx((law.margins['p'], law.margins['theta'],
                                             law.margins['omega']))


# Review Focus 2
def test_corridor_narrower_than_the_tube_is_refused():
    law = TubeMPC(P, 0.20)
    thin = Maze('thin', np.array([[0.0, 0.0], [0.1, 0.0]]), law.margins['p'] * 0.9, 5.0)
    with pytest.raises(ValueError, match='thin: half-width'):
        law.check_maze(thin)
    law_small = TubeMPC(P, 0.01)
    law_small.check_maze(MAZES['M1'])                      # no error


@pytest.mark.parametrize('k_scale', [0.95, 1.05])
def test_error_stays_inside_the_tube_under_the_modeled_mismatch(k_scale):
    law, maze = TubeMPC(P, 0.05), MAZES['M1']
    plant, route, m = StudyPlant(k_scale=k_scale, pos0=maze.start), Route(maze, P), law.margins
    for _ in range(300):
        pos, vel, theta = plant.measure()
        route.update(pos, vel)
        u = law.step(route.horizon_ref(P.N, P.dt), pos, vel, theta)
        assert law.last['ok']
        dev = law.last['dev']                           # finding
        assert dev[0] <= m['p'] and dev[1] <= m['v'] and dev[2] <= m['theta']
        assert law.last['fb'] <= m['omega'] and np.all(np.abs(u) <= P.omega_max + 1e-9)
        plant.step(u, P.dt)


def test_tube_re_anchors_after_a_failed_nominal_solve(monkeypatch):
    law, maze = TubeMPC(P, 0.05), MAZES['M1']
    plant, route = StudyPlant(k_scale=1.05, pos0=maze.start), Route(maze, P)

    def one():
        pos, vel, theta = plant.measure()
        route.update(pos, vel)
        u = law.step(route.horizon_ref(P.N, P.dt), pos, vel, theta)
        plant.step(u, P.dt)
    for _ in range(60):
        one()
    assert law.last['dev'][0] > 1e-6                       # the plant has left the nominal state
    real = law.mpc.step

    def failing(*a, **k):
        out = real(*a, **k)
        law.mpc.last['ok'] = False
        return out
    monkeypatch.setattr(law.mpc, 'step', failing)
    one()
    monkeypatch.setattr(law.mpc, 'step', real)
    one()
    assert law.last['dev'][0] == pytest.approx(0.0, abs=1e-12)
    assert law.last['fb'] == pytest.approx(0.0, abs=1e-12)


def test_soft_tube_keeps_the_tightening():
    hard, soft = TubeMPC(P, 0.10), TubeMPC(P, 0.10, corridor='soft')
    assert soft.mpc.tighten == pytest.approx(hard.mpc.tighten)
    z = np.zeros((2, P.N))
    ref = HorizonRef(R=z, V=z, lo=z - 0.007, hi=z + 0.007)   # tightened box only +-1 mm
    out = np.array([0.02, 0.0])                                # far outside the tightened box
    hard.step(ref, out, np.zeros(2), np.zeros(2))
    soft.step(ref, out, np.zeros(2), np.zeros(2))
    assert not hard.last['ok'] and soft.last['ok']
