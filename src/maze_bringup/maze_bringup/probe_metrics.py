"""Numbers from a tilt probe run (tilt_probe.py; docs/real_robot_test_plan.md stages 1, 2, 4). No ROS.

All signals are 1-D numpy arrays on one time base (s, rad, m). The fits are simple on purpose:
they feed the controllers' `model.tau` / `model.delay` and the sim (#7), not a paper.
"""

from typing import Dict, Sequence

import numpy as np

G = 9.81


def resample(t: np.ndarray, y: np.ndarray, grid: np.ndarray) -> np.ndarray:
    order = np.argsort(t)
    return np.interp(grid, np.asarray(t, float)[order], np.asarray(y, float)[order])


def step_response(t: np.ndarray, y: np.ndarray, t_step: float, y0: float, y1: float,
                  band: float = np.radians(0.2)) -> Dict[str, float]:
    """One step of the command from y0 to y1 at t_step, measured y(t) after it (until the next step).
    dead time: until y has moved 5% of the step; rise: 10-90%; settling: last time outside +-band of y1;
    overshoot: % of the step; final error: mean over the last 20% of the window."""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    m = t >= t_step
    t, y = t[m] - t_step, y[m]
    span = y1 - y0
    if len(t) < 3 or abs(span) < 1e-9:
        return {}
    frac = (y - y0) / span

    def first(level):
        idx = np.nonzero(frac >= level)[0]
        return float(t[idx[0]]) if len(idx) else float("nan")

    outside = np.nonzero(np.abs(y - y1) > band)[0]
    settle = float(t[outside[-1] + 1]) if len(outside) and outside[-1] + 1 < len(t) else (
        0.0 if not len(outside) else float("nan"))
    tail = y[int(0.8 * len(y)):]
    return {
        "dead_time_s": first(0.05),
        "rise_10_90_s": first(0.9) - first(0.1),
        "overshoot_pct": float(max(0.0, (frac.max() - 1.0) * 100.0)),
        "settling_s": settle,
        "final_error_deg": float(np.degrees(np.mean(tail) - y1)),
    }


def first_order_delay_fit(t: np.ndarray, u: np.ndarray, y: np.ndarray,
                          taus: Sequence[float] = tuple(np.arange(0.005, 0.301, 0.005)),
                          delays: Sequence[float] = tuple(np.arange(0.0, 0.301, 0.005))) -> Dict[str, float]:
    """Fit y' = (u(t - delay) - y) / tau to a logged command u and response y (grid search, least squares).
    This is the model in lqr.yaml / mpc.yaml (`model.tau`, `model.delay`)."""
    from scipy.signal import lfilter

    t = np.asarray(t, float)
    dt = 0.005  # 200 Hz grid: fine for 5 ms steps of tau and delay
    grid = np.arange(t[0], t[-1], dt)
    u = resample(t, u, grid)
    y = resample(t, y, grid)
    best = (np.inf, float("nan"), float("nan"))
    for d in delays:
        k = int(round(d / dt))
        ud = np.concatenate([np.full(k, u[0]), u[:len(u) - k]]) if k else u
        for tau in taus:
            a = np.exp(-dt / tau)
            # sim[i] = a sim[i-1] + (1 - a) ud[i-1], sim[0] = y[0]
            rest, _ = lfilter([1 - a], [1, -a], ud[:-1], zi=[a * y[0]])
            sim = np.concatenate([[y[0]], rest])
            err = float(np.mean((sim - y) ** 2))
            if err < best[0]:
                best = (err, tau, k * dt)
    return {"tau_s": best[1], "delay_s": best[2], "fit_rms_deg": float(np.degrees(np.sqrt(best[0])))}


def lag(t: np.ndarray, a: np.ndarray, b: np.ndarray, max_lag: float = 0.3) -> float:
    """How far b lags a (s, > 0 = b later), from the peak of their cross-correlation."""
    t = np.asarray(t, float)
    dt = float(np.median(np.diff(t)))
    grid = np.arange(t[0], t[-1], dt)
    a = resample(t, a, grid)
    b = resample(t, b, grid)
    a = a - a.mean()
    b = b - b.mean()
    n = int(max_lag / dt)
    best, best_k = -np.inf, 0
    for k in range(-n, n + 1):
        if k >= 0:
            c = np.dot(a[:len(a) - k], b[k:])
        else:
            c = np.dot(a[-k:], b[:len(b) + k])
        if c > best:
            best, best_k = c, k
    return best_k * dt


def tracking_error(t: np.ndarray, cmd: np.ndarray, y: np.ndarray) -> Dict[str, float]:
    e = np.asarray(y, float) - np.asarray(cmd, float)
    return {"error_max_deg": float(np.degrees(np.abs(e).max())),
            "error_rms_deg": float(np.degrees(np.sqrt(np.mean(e ** 2))))}


def ball_acceleration(t: np.ndarray, p: np.ndarray) -> float:
    """Acceleration from a quadratic fit of position over time, m/s^2."""
    t = np.asarray(t, float)
    if len(t) < 5:
        return float("nan")
    return float(2.0 * np.polyfit(t - t[0], np.asarray(p, float), 2)[0])


def rolling_ratio(accel: float, tilt: float) -> float:
    """Measured acceleration over the rolling-ball model's 5/7 g sin(tilt) (1.0 = the model)."""
    return accel / (5.0 / 7.0 * G * np.sin(tilt))


def tilt_from_rotation(R0: np.ndarray, R: np.ndarray) -> np.ndarray:
    """(tilt_x, tilt_y) of board orientation R relative to R0, both board-to-X rotations, as contract 4
    defines them: tilt_x = +angle about board +y, tilt_y = -angle about board +x."""
    Rr = np.asarray(R0).T @ np.asarray(R)
    c = np.clip((np.trace(Rr) - 1.0) / 2.0, -1.0, 1.0)
    ang = np.arccos(c)
    if ang < 1e-9:
        w = np.zeros(3)
    else:
        w = ang / (2.0 * np.sin(ang)) * np.array([Rr[2, 1] - Rr[1, 2], Rr[0, 2] - Rr[2, 0], Rr[1, 0] - Rr[0, 1]])
    return np.array([w[1], -w[0]])


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
