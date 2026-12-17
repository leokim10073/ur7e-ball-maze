"""The PID's optional velocity low-pass (pid.vel_tau, 2026-12-16)."""
import numpy as np
import pytest

from maze_control.common.path_tracker import PathTracker
from maze_control.pid.controller import PidPathController
from maze_control.pid.pid_law import PIDController


def _ctrl(vel_tau):
    tracker = PathTracker(lookahead=0.03, goal_tol=0.02)
    pid = PIDController(kp=2.0, ki=1.0, kd=0.66, i_max=0.05, v_stall=0.01, v_hold=0.04,
                        i_decay=1.0, max_tilt=0.08, max_rate=0.4)
    return PidPathController(tracker, pid, vel_tau=vel_tau)


def _gain(vel_tau, f, fs=60.0, seconds=6.0):
    c = _ctrl(vel_tau)
    t = np.arange(0.0, seconds, 1.0 / fs)
    out = []
    for ti in t:
        c.on_state(ti, (0.0, 0.0), (np.sin(2 * np.pi * f * ti), 0.0))
        out.append(c.vel[0])
    out = np.array(out)[t > 2.0]
    return np.sqrt(2.0) * out.std()


def test_off_passes_velocity_unchanged():
    c = _ctrl(0.0)
    for k, v in enumerate([0.1, -0.2, 0.3]):
        c.on_state(k / 60.0, (0.0, 0.0), (v, -v))
        assert np.allclose(c.vel, [v, -v])


def test_low_pass_cuts_board_band_keeps_ball_band():
    tau = 1.0 / (2 * np.pi * 5.0)   # 5 Hz corner
    assert _gain(tau, 1.0) > 0.95
    assert _gain(tau, 8.0) < 0.6
    assert _gain(tau, 12.0) < 0.45


def test_first_state_and_new_run_start_unfiltered():
    c = _ctrl(0.05)
    c.on_state(0.0, (0.0, 0.0), (0.2, 0.0))
    assert np.allclose(c.vel, [0.2, 0.0])
    c.on_path([[0.0, 0.0], [0.1, 0.0]])
    c.on_state(1.0 / 60.0, (0.0, 0.0), (-0.1, 0.0))
    assert np.allclose(c.vel, [-0.1, 0.0])


def test_negative_tau_refused():
    with pytest.raises(ValueError):
        _ctrl(-0.01)
