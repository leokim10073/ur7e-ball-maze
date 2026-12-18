import numpy as np

from build_sim_clips import frame_at


def test_frame_at_takes_latest_frame_not_after_t():
    stamps = np.array([0.0, 0.02, 0.05, 0.07])
    assert frame_at(stamps, np.array([0.0, 0.019, 0.02, 0.06, 1.0])).tolist() == [0, 0, 1, 2, 3]


def test_frame_at_before_first_frame_holds_first():
    assert frame_at(np.array([1.0, 2.0]), np.array([0.5])).tolist() == [0]


def test_too_slow_run_is_rejected():
    from build_sim_clips import too_slow
    assert too_slow({"state_rate_hz": "27.3", "latency_median_ms": "82.0"})
    assert too_slow({"state_rate_hz": "62.4", "latency_median_ms": "40.0"})
    assert not too_slow({"state_rate_hz": "62.4", "latency_median_ms": "16.0"})
