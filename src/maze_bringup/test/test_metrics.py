import math

import numpy as np
import pytest

from maze_bringup.metrics import RunRecorder, polyline_distance, rect_distance, wall_clearance


def test_polyline_distance():
    pts = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])
    assert polyline_distance((0.5, 0.2), pts) == pytest.approx(0.2)
    assert polyline_distance((1.3, 0.5), pts) == pytest.approx(0.3)
    assert polyline_distance((-1.0, 0.0), pts) == pytest.approx(1.0)
    assert polyline_distance((2.0, 2.0), pts[:1]) == pytest.approx(math.hypot(2, 2))


def test_rect_and_wall_clearance():
    r = (0.0, 0.1, 0.0, 0.01)
    assert rect_distance((0.05, 0.005), r) == 0.0
    assert rect_distance((0.05, 0.03), r) == pytest.approx(0.02)
    assert rect_distance((0.13, 0.05), r) == pytest.approx(0.05)
    assert wall_clearance((0.05, 0.03), [r], 0.0125) == pytest.approx(0.0075)
    assert wall_clearance((0.0, 0.0), [], 0.0125) == math.inf


def _recorder():
    wall = (-0.2, 0.2, 0.05, 0.06)  # wall above the straight y = 0 path, bottom face at y = 0.05
    return RunRecorder(goal=(0.1, 0.0), goal_radius=0.017, ball_radius=0.0125, walls=[wall])


def test_nothing_counts_before_the_first_route():
    rec = _recorder()
    rec.on_state(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, True)
    rec.on_tilt_cmd(0.1, 0.1)
    assert rec.states == 0 and rec.max_cmd == [0.0, 0.0]


def test_a_run_to_the_goal():
    rec = _recorder()
    path = np.array([[-0.1, 0.0], [0.1, 0.0]])
    rec.on_route(1.0, path)
    t = 1.0
    for i, x in enumerate(np.linspace(-0.1, 0.1, 61)):
        t = 1.0 + (i + 1) / 60
        y = 0.004 if i % 2 else -0.002          # weaves 4 mm / 2 mm off the path
        if i == 20:
            y = 0.05 - 0.0125 - 0.0002           # 0.2 mm from the wall: touching (< 0.5 mm), once
        rec.on_state(t, t - 0.03, x, y, 0.2, 0.0, i != 10)
        rec.on_tilt_cmd(0.02, -0.03)
        rec.on_tilt_state(0.025, 0.01)
        if i == 30:
            rec.on_route(t, path)                # one replan
        if rec.done:
            break
    s = rec.summary()
    assert s["success"]
    assert s["time_to_goal_s"] == pytest.approx(t - 1.0)
    assert s["replans"] == 1
    assert s["wall_hits"] == 1
    assert s["min_wall_clearance_mm"] == pytest.approx(0.2)
    assert s["cross_track_max_mm"] == pytest.approx(37.3)
    assert s["max_tilt_cmd_deg"] == pytest.approx(math.degrees(0.03))
    assert s["max_tilt_state_deg"] == pytest.approx(math.degrees(0.025))
    assert s["latency_median_ms"] == pytest.approx(30.0)
    assert s["state_rate_hz"] == pytest.approx(60.0)
    assert s["state_gaps_over_0.2s"] == 0
    assert s["tracking_ok_pct"] < 100.0


def test_wall_contact_counts_once_per_touch():
    rec = _recorder()
    rec.on_route(0.0, np.array([[-0.1, 0.0], [0.1, 0.0]]))
    on_wall = 0.05 - 0.0125
    for i, y in enumerate([0.0, on_wall, on_wall, 0.0, on_wall]):
        rec.on_state(i / 60, i / 60, -0.05, y, 0.0, 0.0, True)
    assert rec.wall_hits == 2


def test_no_goal_is_a_failure_with_gaps():
    rec = _recorder()
    rec.on_route(0.0, np.array([[-0.1, 0.0], [0.1, 0.0]]))
    for t in (0.1, 0.2, 0.5, 0.6):
        rec.on_state(t, t, -0.1, 0.0, 0.0, 0.0, True)
    s = rec.summary()
    assert not s["success"] and math.isnan(s["time_to_goal_s"])
    assert s["state_gaps_over_0.2s"] == 1
    assert s["state_gap_max_s"] == pytest.approx(0.3)
