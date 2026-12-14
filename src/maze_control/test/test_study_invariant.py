import numpy as np
import pytest
from maze_control.study.invariant import contains, max_invariant_set, terminal_set
from maze_control.study.model import StudyParams, axis_model, lqr_gain

P = StudyParams()


def test_scalar_contraction_keeps_the_whole_box():
    H, h = np.array([[1.0], [-1.0]]), np.array([1.0, 1.0])
    Hi, hi = max_invariant_set(np.array([[0.5]]), H, h)
    assert contains(Hi, hi, [0.999]) and not contains(Hi, hi, [1.001])


def test_rotation_shrinks_the_box_to_an_invariant_set():
    c, s = np.cos(0.5), np.sin(0.5)
    A = 0.98 * np.array([[c, -s], [s, c]])
    H = np.vstack([np.eye(2), -np.eye(2)])
    Hi, hi = max_invariant_set(A, H, np.ones(4))
    assert len(hi) > 4 and not contains(Hi, hi, [1.0, 1.0])
    x = np.array([0.7, 0.0])
    for _ in range(50):
        assert contains(Hi, hi, x)
        x = A @ x


def test_unstable_loop_raises():
    H = np.vstack([np.eye(1), -np.eye(1)])
    with pytest.raises(RuntimeError):
        max_invariant_set(np.array([[1.0]]) * 1.0001, H, np.ones(2), max_iter=20)


def test_terminal_set_is_invariant_and_admissible():
    A, B = axis_model(P.dt)
    K, _ = lqr_gain(P)
    Hf, hf = terminal_set(P, 0.010)
    rng = np.random.default_rng(0)
    inside = [x for x in rng.uniform([-0.01, -0.2, -0.08], [0.01, 0.2, 0.08], (4000, 3))
              if contains(Hf, hf, x)]
    assert len(inside) > 20
    for x in inside[:50]:
        for _ in range(100):
            assert abs(x[0]) <= 0.010 + 1e-9 and abs(x[2]) <= P.theta_max + 1e-9
            assert abs(float(K @ x)) <= P.omega_max + 1e-9
            x = (A - B @ K) @ x
