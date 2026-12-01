import numpy as np
import pytest

from maze_bringup.probe_metrics import (ball_acceleration, first_order_delay_fit, lag, quat_to_matrix,
                                        rolling_ratio, step_response, tilt_from_rotation, tracking_error)


def _plant(t, u, tau, delay):
    """y' = (u(t - delay) - y) / tau, Euler at the sample rate."""
    dt = t[1] - t[0]
    k = int(round(delay / dt))
    y = np.zeros_like(u)
    for i in range(1, len(u)):
        ui = u[i - 1 - k] if i - 1 - k >= 0 else u[0]
        y[i] = y[i - 1] + dt / tau * (ui - y[i - 1])
    return y


T = np.arange(0.0, 4.0, 0.002)
STEP = np.where(T >= 1.0, np.radians(3.0), 0.0)


def test_step_response_of_a_lag_with_dead_time():
    y = _plant(T, STEP, tau=0.05, delay=0.04)
    s = step_response(T, y, 1.0, 0.0, np.radians(3.0))
    assert s["dead_time_s"] == pytest.approx(0.04 + 0.05 * -np.log(0.95), abs=0.005)
    assert s["rise_10_90_s"] == pytest.approx(0.05 * np.log(9), abs=0.005)
    assert s["overshoot_pct"] == pytest.approx(0.0, abs=1e-6)
    assert s["final_error_deg"] == pytest.approx(0.0, abs=1e-3)
    assert 0.1 < s["settling_s"] < 0.3


def test_fit_recovers_tau_and_delay():
    u = STEP - np.where(T >= 2.5, np.radians(5.0), 0.0)
    y = _plant(T, u, tau=0.08, delay=0.05)
    f = first_order_delay_fit(T, u, y)
    assert f["tau_s"] == pytest.approx(0.08, abs=0.006)
    assert f["delay_s"] == pytest.approx(0.05, abs=0.006)
    assert f["fit_rms_deg"] < 0.05


def test_lag_and_tracking_error():
    a = np.sin(2 * np.pi * 0.5 * T)
    b = np.sin(2 * np.pi * 0.5 * (T - 0.06))
    assert lag(T, a, b) == pytest.approx(0.06, abs=0.003)
    assert lag(T, b, a) == pytest.approx(-0.06, abs=0.003)
    e = tracking_error(T, np.zeros_like(T), np.radians(0.5) * a)
    assert e["error_max_deg"] == pytest.approx(0.5, abs=1e-3)


def test_ball_acceleration_and_rolling_ratio():
    tilt = np.radians(2.0)
    acc = 5 / 7 * 9.81 * np.sin(tilt)
    t = np.arange(0, 0.5, 1 / 60)
    assert ball_acceleration(t, 0.01 + 0.5 * acc * t ** 2) == pytest.approx(acc, rel=1e-6)
    assert rolling_ratio(acc, tilt) == pytest.approx(1.0)


def _rot(axis, ang):
    c, s = np.cos(ang), np.sin(ang)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def test_tilt_from_rotation_matches_contract4():
    R0 = _rot("x", 3.0) @ _rot("y", 0.3)            # any camera-to-board start pose
    a = np.radians(2.0)
    assert tilt_from_rotation(R0, R0 @ _rot("y", a)) == pytest.approx([a, 0.0], abs=1e-9)
    assert tilt_from_rotation(R0, R0 @ _rot("x", a)) == pytest.approx([0.0, -a], abs=1e-9)


def test_quat_to_matrix():
    h = np.sqrt(0.5)
    assert quat_to_matrix(0, 0, h, h) == pytest.approx(np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]), abs=1e-12)
