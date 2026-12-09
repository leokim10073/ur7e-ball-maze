import math

import numpy as np
import pytest

from maze_bringup.metrics import (STATE_COLUMNS, ContactCounter, RunRecorder, corridor_excursion,
                                  polyline_distance, rect_distance, stamp_rate, wall_clearance)


def test_stamp_rate():
    assert stamp_rate([k / 60.0 for k in range(60)]) == pytest.approx(60.0)
    assert stamp_rate([k / 30.0 for k in range(31)]) == pytest.approx(30.0)
    assert math.isnan(stamp_rate([0.0, 0.1, 0.2]))    # too few to tell
    assert math.isnan(stamp_rate([1.0] * 20))         # no time between them
    assert not math.nan < 55.0                        # so run_report's "rate < min" check stays quiet on nan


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


def test_corridor_excursion():
    corridors = [(0.0, 0.1, -0.01, 0.01), (0.09, 0.11, -0.01, 0.1)]
    assert corridor_excursion((0.05, 0.0), corridors) == 0.0
    assert corridor_excursion((0.05, 0.015), corridors) == pytest.approx(0.005)
    assert math.isnan(corridor_excursion((0.0, 0.0), []))


def test_contact_counter_hysteresis():
    wall = (-0.2, 0.2, 0.05, 0.06)
    c = ContactCounter([wall], radius=0.0125, tol=0.0005, release=0.0005)
    on = 0.05 - 0.0125
    # touch, jitter just past tol (still the same contact), leave, touch again
    for y in [0.0, on, on - 0.0006, on, on - 0.002, on]:
        c.update((0.0, y))
    assert c.count == 2
    assert c.min_clearance == pytest.approx(0.0)


def test_truth_counts_contacts_and_excursion_only_while_running():
    rec = _recorder()
    on_wall = 0.05 - 0.0125
    rec.on_truth(0.0, 0.0, on_wall)                     # before the first route: ignored
    rec.on_route(0.0, np.array([[-0.1, 0.0], [0.1, 0.0]]), [(-0.1, 0.1, -0.02, 0.02)])
    for i, y in enumerate([0.0, on_wall, 0.0, on_wall - 0.0001]):
        rec.on_truth(0.1 * i, 0.0, y)
    s = rec.summary()
    assert s["wall_hits_truth"] == 2
    assert s["wall_hits"] == 0                          # perception saw nothing
    assert s["corridor_excursion_max_mm"] == pytest.approx((on_wall - 0.02) * 1e3)
    assert s["min_wall_clearance_truth_mm"] == pytest.approx(0.0, abs=1e-9)
    assert len(rec.truth_samples) == 4


def test_robot_run_has_no_truth():
    rec = _recorder()
    rec.on_route(0.0, np.array([[-0.1, 0.0], [0.1, 0.0]]))
    rec.on_state(0.1, 0.1, -0.1, 0.0, 0.0, 0.0, True)
    s = rec.summary()
    assert s["wall_hits_truth"] is None
    assert math.isnan(s["corridor_excursion_max_mm"])


def test_state_rows_carry_the_last_tilts_and_the_plan_number():
    rec = _recorder()
    path = np.array([[-0.1, 0.0], [0.1, 0.0]])
    rec.on_tilt_cmd(0.01, 0.0)                   # before the run: still the last command at row 1
    rec.on_route(1.0, path)
    rec.on_state(1.1, 1.08, -0.1, 0.0, 0.0, 0.0, True)
    rec.on_tilt_cmd(0.02, -0.03)
    rec.on_tilt_state(0.025, 0.01)
    rec.on_state(1.2, 1.18, -0.09, 0.0, 0.1, 0.0, True)
    rec.on_route(1.25, path)                     # replan
    rec.on_state(1.3, 1.28, -0.08, 0.0, 0.1, 0.0, True)
    rows = [dict(zip(STATE_COLUMNS, r)) for r in rec.samples]
    assert all(len(r) == len(STATE_COLUMNS) for r in rec.samples)
    assert STATE_COLUMNS[:9] == ["t", "stamp", "x", "y", "vx", "vy", "tracking_ok", "cross_track",
                                 "wall_clearance"]  # the old columns, in place
    assert (rows[0]["tilt_cmd_x"], rows[0]["tilt_cmd_y"]) == (0.01, 0.0)
    assert np.isnan(rows[0]["tilt_state_x"]) and np.isnan(rows[0]["tilt_state_y"])
    assert (rows[1]["tilt_cmd_x"], rows[1]["tilt_cmd_y"]) == (0.02, -0.03)
    assert (rows[1]["tilt_state_x"], rows[1]["tilt_state_y"]) == (0.025, 0.01)
    assert [r["plan"] for r in rows] == [1, 1, 2]
    assert rec.summary()["max_tilt_cmd_deg"] == pytest.approx(np.degrees(0.03))  # pre-run cmd not counted


def test_mpc_solve_row_names_the_mode():
    from maze_bringup.metrics import MPC_SOLVE_COLUMNS, mpc_solve_row

    row = mpc_solve_row(12.5, [9.87654, 1.0, 2.0, 3.0, 1.23456, -0.1, 0.05, 1.23456, -3.0])
    assert dict(zip(MPC_SOLVE_COLUMNS, row)) == {
        "t": 12.5, "solve_ms": 9.877, "solver_ok": 1, "mode": "fallback", "n_fail": 3,
        "slack_max_mm": 1.235, "x": -0.1, "y": 0.05, "bias_x_deg": 1.235, "bias_y_deg": -3.0}
    assert mpc_solve_row(0.0, [1.0, 0.0, 9.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])[3] == "9"  # a mode this list does not know
