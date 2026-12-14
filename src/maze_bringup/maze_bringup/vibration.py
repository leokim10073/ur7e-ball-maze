"""Per-signal metrics for the board-vibration analysis (docs/data/stage5_2026-12-09/VIBRATION.md).

Pure numpy/scipy: no ROS. Signals are 1-D arrays on a uniform grid (see resample).
Bands: L = ball-loop rocking, M = around the arm loop's bandwidth (~3.2 Hz), H = above anything the
ball loop should command (up to the 60 Hz data's Nyquist).
"""
import numpy as np
from scipy.signal import welch

BANDS = {"L": (0.3, 2.0), "M": (2.0, 8.0), "H": (8.0, 30.0)}
MIN_SAMPLES = 32


def resample(t, y, fs):
    """y(t) on a uniform grid at fs from t[0] to t[-1], non-finite samples dropped first.

    Returns (grid t, y on the grid, number of gaps longer than 1.5 / fs between kept samples)."""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    keep = np.isfinite(t) & np.isfinite(y)
    t, y = t[keep], y[keep]
    if len(t) < 2:
        return t, y, 0
    gaps = int(np.sum(np.diff(t) > 1.5 / fs))
    tg = t[0] + np.arange(int(np.floor((t[-1] - t[0]) * fs)) + 1) / fs
    return tg, np.interp(tg, t, y), gaps


def _psd(y, fs):
    y = np.asarray(y, float)
    if len(y) < MIN_SAMPLES:
        raise ValueError(f"{len(y)} samples: need at least {MIN_SAMPLES} for a spectrum")
    # about 4 s windows (256 samples at 60 Hz), so the L band keeps its bins at any rate
    return welch(y, fs=fs, window="hann", nperseg=min(max(256, int(round(4 * fs))), len(y) // 2), detrend="constant")


def band_power(y, fs, bands):
    """Power of y in each band (Welch PSD integrated over the band), in y's units squared."""
    f, p = _psd(y, fs)
    out = {}
    for name, (lo, hi) in bands.items():
        m = (f >= lo) & (f < hi)
        out[name] = float(np.trapz(p[m], f[m])) if m.sum() > 1 else float(np.sum(p[m]) * (f[1] - f[0]))
    return out


def peak_freq(y, fs, lo, hi):
    """Frequency of the largest PSD bin in [lo, hi)."""
    f, p = _psd(y, fs)
    m = (f >= lo) & (f < hi)
    return float(f[m][np.argmax(p[m])])


def step_rms(y):
    """RMS of the first difference (sample-to-sample jitter)."""
    d = np.diff(np.asarray(y, float))
    return float(np.sqrt(np.mean(d ** 2))) if len(d) else 0.0


def sign_flip_rate(y, fs):
    """Sign changes of the first difference per second; steps below 1e-6 don't count."""
    d = np.diff(np.asarray(y, float))
    s = np.sign(d[np.abs(d) >= 1e-6])
    if len(y) < 2:
        return 0.0
    return float(np.sum(s[1:] != s[:-1]) / (len(y) / fs))


def at_limit_fraction(y, limit, tol=1e-3):
    """Share of samples with |y| within tol of limit."""
    y = np.asarray(y, float)
    return float(np.mean(np.abs(y) >= limit - tol)) if len(y) else 0.0


def jumps_near(y, events, thresh, window):
    """(jumps within window samples of an event index, all jumps). A jump is a step |y[i+1]-y[i]| > thresh,
    at index i."""
    idx = np.flatnonzero(np.abs(np.diff(np.asarray(y, float))) > thresh)
    events = np.asarray(events, int)
    near = sum(1 for i in idx if len(events) and np.min(np.abs(events - i)) <= window)
    return int(near), int(len(idx))
