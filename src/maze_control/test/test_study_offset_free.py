import numpy as np
import pytest
from maze_control.mpc.mpc_law import HorizonRef
from maze_control.study.model import K_BALL, StudyParams
from maze_control.study.offset_free import DisturbanceObserver, OffsetFreeMPC
from maze_control.study.plant import StudyPlant

P = StudyParams()


def test_observer_finds_a_constant_bias():
    obs, plant = DisturbanceObserver(P), StudyPlant(bias=(0.01, 0.0))
    omega = np.zeros(2)
    for _ in range(150):                                   # 3 s
        plant.step(omega, P.dt)
        d = obs.update(*plant.measure(), omega)
    assert d[0] == pytest.approx(K_BALL * np.sin(0.01), rel=0.05) and abs(d[1]) < 1e-3


def test_observer_stays_at_zero_without_a_bias():
    obs, plant = DisturbanceObserver(P), StudyPlant()
    for i in range(100):
        omega = np.array([0.1 if i < 20 else -0.1 if i < 40 else 0.0, 0.0])
        plant.step(omega, P.dt)
        d = obs.update(*plant.measure(), omega)
    assert np.abs(d).max() < 5e-3                          # sin and Euler error only


def test_offset_free_law_reports_its_estimate():
    law = OffsetFreeMPC(P)
    assert law.N == P.N
    law.reset()
    assert np.array_equal(law.obs.d_hat, np.zeros(2))


def test_offset_free_law_feeds_the_observer_the_applied_rate(monkeypatch):
    law, plant = OffsetFreeMPC(P), StudyPlant(pos0=(-0.03, 0.0))
    z = np.zeros((2, P.N))
    ref = HorizonRef(R=z, V=z, lo=z - 0.05, hi=z + 0.05)
    seen, real = [], law.obs.update

    def spy(pos, vel, theta, omega_prev):
        seen.append(np.array(omega_prev, float))
        return real(pos, vel, theta, omega_prev)
    monkeypatch.setattr(law.obs, 'update', spy)
    cmds = []
    for _ in range(10):
        u = law.step(ref, *plant.measure())
        cmds.append(u.copy())
        plant.step(0.5 * u, P.dt)             # the loop applies half of what the law asks
    assert np.allclose(seen[0], 0.0)
    assert np.allclose(seen[1:], 0.5 * np.array(cmds[:-1]), atol=1e-9)
    assert law.last['d_hat'].shape == (2,) and 'ok' in law.last
