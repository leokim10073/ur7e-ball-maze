import numpy as np

from corner_series import progress_along, resample_on_progress

L_ROUTE = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])


def test_progress_on_l_shape():
    s, cross = progress_along(L_ROUTE, np.array([[0.5, 0.1], [1.1, 0.5]]))
    assert np.allclose(s, [0.5, 1.5])
    assert np.allclose(cross, [0.1, -0.1])


def test_progress_window_clamps():
    s = np.array([0.0, 0.3, 0.6, 0.9])
    v = np.array([1.0, 2.0, 3.0, 4.0])
    out = resample_on_progress(s, {"v": v}, np.array([0.0, 0.45, 0.9, 1.0]))
    assert np.allclose(out["v"], [1.0, 2.5, 4.0, 4.0])


def test_progress_keeps_first_pass():
    s = np.array([0.0, 0.5, 0.3, 0.6, 1.0])  # rolls back from 0.5 to 0.3
    v = np.array([0.0, 5.0, 99.0, 6.0, 10.0])
    out = resample_on_progress(s, {"v": v}, np.array([0.5, 0.55]))
    assert np.allclose(out["v"], [5.0, 5.5])
