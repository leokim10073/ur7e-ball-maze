"""vibration.py: per-signal metrics for the board-vibration analysis."""
import numpy as np
import pytest

from maze_bringup.vibration import (BANDS, at_limit_fraction, band_power, jumps_near, peak_freq, resample,
                                    sign_flip_rate, step_rms)


def test_band_power_finds_the_band_of_a_sine():
    fs = 60.0
    t = np.arange(0, 20, 1 / fs)
    p = band_power(np.sin(2 * np.pi * 12 * t), fs, BANDS)
    assert p["H"] > 50 * (p["L"] + p["M"])


def test_peak_freq_of_a_1hz_sine():
    fs = 60.0
    t = np.arange(0, 20, 1 / fs)
    assert abs(peak_freq(np.sin(2 * np.pi * 1.0 * t), fs, 0.3, 8.0) - 1.0) < 0.15


def test_resample_drops_nan_and_counts_gaps():
    t = np.r_[np.arange(0, 1, 1 / 60), np.arange(1.2, 2, 1 / 60)]
    y = np.ones_like(t)
    y[0] = np.nan
    tg, yg, gaps = resample(t, y, 60.0)
    assert np.all(np.isfinite(yg))
    assert gaps == 1
    assert abs(tg[1] - tg[0] - 1 / 60) < 1e-9


def test_step_rms_of_a_ramp():
    assert step_rms(np.arange(10) * 0.5) == pytest.approx(0.5)


def test_sign_flip_rate_of_a_triangle():
    fs = 60.0
    t = np.arange(0, 10, 1 / fs)
    tri = np.abs(((t * 8) % 2) - 1)  # period 0.25 s: a 4 Hz triangle, 8 flips/s
    assert 7 <= sign_flip_rate(tri, fs) <= 9


def test_at_limit_fraction():
    assert at_limit_fraction(np.r_[np.full(30, 0.08), np.zeros(70)], 0.08) == pytest.approx(0.3)


def test_at_limit_fraction_counts_both_signs():
    assert at_limit_fraction(np.r_[np.full(10, -0.08), np.full(10, 0.08), np.zeros(80)], 0.08) == pytest.approx(0.2)


def test_jumps_near_events():
    y = np.zeros(100)
    y[50:] = 0.02
    y[80:] = 0.0
    assert jumps_near(y, np.array([49]), thresh=0.01, window=2) == (1, 2)


def test_band_power_too_short_raises():
    with pytest.raises(ValueError):
        band_power(np.zeros(20), 60.0, BANDS)


def test_band_power_at_500hz_resolves_the_low_band():
    # 17 s of 0.47 Hz + 3 Hz sines: at 500 Hz a 256-sample window (1.95 Hz bins) lost L and skewed M;
    # the bands must match the same signal sampled at 60 Hz
    def sig(fs):
        t = np.arange(0, 17, 1 / fs)
        return band_power(np.sin(2 * np.pi * 0.47 * t) + 0.3 * np.sin(2 * np.pi * 3 * t), fs, BANDS)
    hi, lo = sig(500.0), sig(60.0)
    assert hi["L"] == pytest.approx(lo["L"], rel=0.2)
    assert hi["M"] == pytest.approx(lo["M"], rel=0.2)
