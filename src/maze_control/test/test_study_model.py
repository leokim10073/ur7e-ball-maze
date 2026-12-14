import numpy as np
import pytest
from maze_control.study.model import (K_BALL, StudyParams, axis_model, dist_matrix,
                                      lqr_gain, stack2)
from maze_control.study.plant import StudyPlant


def test_axis_model_is_the_exact_triple_integrator():
    dt = 0.02
    A, B = axis_model(dt)
    assert A == pytest.approx(np.array([[1, dt, K_BALL * dt**2 / 2],
                                        [0, 1, K_BALL * dt], [0, 0, 1]]))
    assert B.ravel() == pytest.approx([K_BALL * dt**3 / 6, K_BALL * dt**2 / 2, dt])
    assert dist_matrix(dt).ravel() == pytest.approx([dt**2 / 2, dt, 0.0])
    assert stack2(A).shape == (6, 6)


def test_lqr_gain_stabilizes():
    p = StudyParams()
    A, B = axis_model(p.dt)
    K, P = lqr_gain(p)
    assert K.shape == (1, 3) and P.shape == (3, 3)
    assert np.abs(np.linalg.eigvals(A - B @ K)).max() < 1.0
    assert np.all(np.linalg.eigvalsh(P) > 0)


def test_plant_matches_model_at_small_tilt():
    p = StudyParams()
    A, B = axis_model(p.dt)
    plant = StudyPlant()
    x = np.zeros(3)
    for _ in range(25):                       # 0.5 s at +0.1 rad/s on x
        plant.step(np.array([0.1, 0.0]), p.dt)
        x = A @ x + B[:, 0] * 0.1
    assert plant.theta[0] == pytest.approx(0.05)
    assert plant.pos[0] == pytest.approx(x[0], rel=2e-2)   # sin and Euler error
    assert plant.pos[1] == 0.0 and plant.vel[1] == 0.0


def test_plant_mismatch_and_bias():
    fast, slow = StudyPlant(k_scale=1.2), StudyPlant(k_scale=0.8)
    for pl in (fast, slow):
        pl.theta[:] = 0.02
        pl.step(np.zeros(2), 0.1)
    assert fast.vel[0] / slow.vel[0] == pytest.approx(1.5, rel=1e-3)
    tilted = StudyPlant(bias=(0.01, 0.0))
    tilted.step(np.zeros(2), 0.1)
    assert tilted.vel[0] == pytest.approx(K_BALL * np.sin(0.01) * 0.1, rel=1e-3)
    assert tilted.vel[1] == 0.0


def test_measure_noise_is_seeded_and_leaves_theta_exact():
    a, b = StudyPlant(noise_pos=1e-3, seed=3), StudyPlant(noise_pos=1e-3, seed=3)
    pa, va, ta = a.measure()
    pb, _, _ = b.measure()
    assert np.array_equal(pa, pb) and np.any(pa != 0.0)
    assert np.array_equal(va, np.zeros(2)) and np.array_equal(ta, np.zeros(2))
