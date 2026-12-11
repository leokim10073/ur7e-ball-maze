import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts", "stage5_figs"))
import s5_compare as sc  # noqa: E402

U = sc.resample(np.array([[0, 0], [400, 0], [400, 40], [0, 40]], float))
STRAIGHT_1M = sc.resample(np.array([[0, 0], [1000, 0]], float))


def _data(n=401, dt=0.01, x=None, y=None):
    t = np.arange(n) * dt
    x = np.linspace(0, 100, n) if x is None else x
    y = np.zeros(n) if y is None else y
    d = dict(T=t + 1e9, t=t, x=x, y=y, vx=np.zeros(n), vy=np.zeros(n), ok=np.ones(n, bool),
             xt=np.zeros(n), clr=np.full(n, 5.0), speed=np.zeros(n), good=np.ones(n, bool))
    return d


def test_resample_spacing():
    r = sc.resample(np.array([[0, 0], [10, 0], [10, 5]], float), ds=1.0)
    assert np.allclose(np.hypot(*np.diff(r, axis=0).T), 1.0, atol=1e-6)
    assert np.allclose(r[-1], [10, 5])


def test_turn_positions_of_an_L():
    route = sc.resample(np.array([[0, 0], [100, 0], [100, 80]]))
    assert np.allclose(sc.turn_positions(route), [100.0], atol=2.0)


def test_project_does_not_jump_across_a_u_turn():
    # first leg walked at y = 25: the return leg (y = 40) is nearer than the leg walked, 15 against 25 mm
    s, lat = sc.project(U, x=np.linspace(0, 300, 151), y=np.full(151, 25.0))
    assert np.all(np.diff(s) < 10.0) and s[-1] < 400.0 and np.allclose(lat, 25.0, atol=1.0)


def test_project_skips_nan_samples():
    x = np.array([0.0, 10.0, np.nan, 30.0]); y = np.zeros(4)
    s, lat = sc.project(U, x, y)
    assert np.isnan(s[2]) and np.isnan(lat[2]) and s[3] == pytest.approx(30.0, abs=1.0)


def test_trim_at_goal():
    n = 401
    x = np.r_[np.linspace(0, 100, 301), np.full(100, 100.0)]
    d = sc.trim_at_goal(_data(n, x=x), (100.0, 0.0), radius=0.2)
    assert len(d["t"]) == 301 and len(d["good"]) == 301


def test_label_segments_held_wins_over_turn():
    route = sc.resample(np.array([[0, 0], [100, 0], [100, 80]]))
    turns = sc.turn_positions(route)
    x = np.r_[np.linspace(0, 100, 101), np.full(100, 100.0), np.full(101, 100.0)]
    y = np.r_[np.zeros(101), np.zeros(100), np.linspace(0, 80, 101)]
    d = _data(len(x), x=x, y=y)
    s, _ = sc.project(route, d["x"], d["y"])
    lab = sc.label_segments(d, s, turns)
    sitting = slice(101, 201)
    assert set(lab[sitting]) == {"held"}
    assert lab[0] == "straight" and lab[-1] == "straight" and "turn" in set(lab)


def test_limit_share_ignores_nan():
    u = np.array([np.nan, np.nan, 0.08, 0.0795, 0.01, -0.08])
    assert sc.limit_share(u, 0.08) == pytest.approx(3 / 4)
    assert np.isnan(sc.limit_share(np.array([np.nan]), 0.08))


def test_ideal_time_of_a_straight_line():
    assert 6.6 < sc.ideal_time("pid", STRAIGHT_1M) < 8.5


def test_ideal_time_is_cut_at_the_end_arc_length():
    full = sc.ideal_time("pid", STRAIGHT_1M)
    assert sc.ideal_time("pid", STRAIGHT_1M, s_end=STRAIGHT_1M[-1, 0]) == pytest.approx(full)
    # 500 mm at 150 mm/s after a 0.3 m/s^2 ramp-up: about 3.6 s, far less than the full metre with the goal ramp
    half = sc.ideal_time("pid", STRAIGHT_1M, s_end=500.0)
    assert 3.0 < half < 4.0
    # the last 16 mm are on the goal ramp, floored at 20 mm/s: cutting them saves more than 16 mm at 150 mm/s would
    assert full - sc.ideal_time("pid", STRAIGHT_1M, s_end=984.0) > 16.0 / 150.0


def test_ref_speed_is_floored():
    s, v = sc.ref_speed("pid", STRAIGHT_1M)
    assert v.min() >= 20.0 - 1e-9 and v[10] == pytest.approx(150.0)


def test_along_speed_follows_tangent():
    d = _data(11); d["vx"][:] = 80.0; d["vy"][:] = 30.0
    s, _ = sc.project(STRAIGHT_1M, d["x"], d["y"])
    assert np.allclose(sc.along_speed(d, STRAIGHT_1M, s), 80.0)


def test_settings_match_the_spec_table():
    assert [sc.SETTINGS[c]["v_ref"] for c in ("pid", "lqr", "mpc")] == [0.15, 0.10, 0.20]
    assert [sc.SETTINGS[c]["v_turn"] for c in ("pid", "lqr", "mpc")] == [0.06, 0.04, 0.08]
    assert [sc.SETTINGS[c]["a_ref"] for c in ("pid", "lqr", "mpc")] == [0.3, 0.15, 0.3]
    assert [sc.SETTINGS[c]["max_rate"] for c in ("pid", "lqr", "mpc")] == [0.4, 0.3, 0.3]
    for c in ("pid", "lqr", "mpc"):
        assert sc.SETTINGS[c]["max_tilt"] == 0.08
        assert sc.SETTINGS[c]["corner_window"] == 0.02 and sc.SETTINGS[c]["slow_dist"] == 0.05


def _write_run(folder, d, end, tilt=True):
    folder.mkdir(parents=True)
    cols = ["t", "stamp", "x", "y", "vx", "vy", "tracking_ok", "cross_track", "wall_clearance"]
    rows = [d["T"], d["T"], d["x"] / 1e3, d["y"] / 1e3, d["vx"] / 1e3, d["vy"] / 1e3, np.ones(len(d["T"])),
            d["xt"] / 1e3, d["clr"] / 1e3]
    if tilt:
        cols += ["tilt_cmd_x", "tilt_cmd_y", "tilt_state_x", "tilt_state_y"]
        cx, cy = tilt if isinstance(tilt, tuple) else (np.full(len(d["T"]), 0.08), np.zeros(len(d["T"])))
        rows += [cx, cy, np.zeros(len(d["T"])), np.zeros(len(d["T"]))]
    np.savetxt(folder / "states.csv", np.array(rows).T, delimiter=",", header=",".join(cols), comments="")
    (folder / "summary.yaml").write_text("end: %s\nreplans: 2\ntime_to_goal_s: null\n" % end)


def test_run_row_trims_goal_runs(tmp_path):
    n = 600
    x = np.r_[np.linspace(0, 100, 301), np.full(n - 301, 100.0)]
    d = _data(n, x=x); d["vx"][:301] = 33.0
    _write_run(tmp_path / "r", d, "goal")
    row = sc.run_row(str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M[:101], (100.0, 0.0))
    assert row["end"] == "goal" and row["duration"] == pytest.approx(2.65, abs=0.05)
    assert row["replans"] == 2 and row["tilt_limit_share"] == pytest.approx(1.0)


def test_run_row_ideal_time_of_a_run_that_stops_short(tmp_path):
    # the ball stops at 500 mm of a 1 m route: its ideal time is the time to 500 mm, not to the route's end
    n = 301
    d = _data(n, x=np.linspace(0, 500, n))
    _write_run(tmp_path / "r", d, "goal")
    row = sc.run_row(str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M, (1e6, 0.0))
    assert row["s_end"] == pytest.approx(500.0, abs=1.0)
    assert row["ideal_time"] == pytest.approx(sc.ideal_time("pid", STRAIGHT_1M, s_end=row["s_end"]))
    assert row["ideal_time"] < sc.ideal_time("pid", STRAIGHT_1M) - 2.0
    assert row["time_ratio"] == pytest.approx(row["time_to_goal"] / row["ideal_time"])


def test_segment_rows_count_wall_contacts_per_segment(tmp_path):
    # rolls 0 -> 100 mm in 3 s, then sits at 100 mm (held); one contact while rolling, one while held
    n = 601
    x = np.r_[np.linspace(0, 100, 301), np.full(n - 301, 100.0)]
    d = _data(n, x=x); d["clr"][50:55] = 0.0; d["clr"][400:410] = -0.2
    _write_run(tmp_path / "r", d, "timeout")
    args = (str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M, (1e6, 0.0))
    seg = {r["segment"]: r for r in sc.segment_rows(*args)}
    assert seg["straight"]["wall_contacts"] == 1 and seg["straight"]["contact_time"] == pytest.approx(0.04)
    assert seg["held"]["wall_contacts"] == 1 and seg["held"]["contact_time"] == pytest.approx(0.09)
    assert seg["turn"]["wall_contacts"] == 0 and seg["turn"]["contact_time"] == 0.0
    row = sc.run_row(*args)   # the segments add up to the run's own count (fs.wall_hits)
    assert sum(r["wall_contacts"] for r in seg.values()) == row["wall_contacts"] == 2
    assert sum(r["contact_time"] for r in seg.values()) == pytest.approx(row["contact_time"])


def test_segment_rows_split_a_contact_time_over_its_segments(tmp_path):
    # one contact from 2.0 s (rolling) to 4.0 s; the held spot starts at 2.7 s (x = 90 mm, within 10 mm of where the
    # ball stops): counted once, at its deepest sample (3.5 s, held), its time split 0.7 s straight / 1.3 s held
    n = 601
    x = np.r_[np.linspace(0, 100, 301), np.full(n - 301, 100.0)]
    d = _data(n, x=x); d["clr"][200:401] = 0.0; d["clr"][350] = -0.5
    _write_run(tmp_path / "r", d, "timeout")
    seg = {r["segment"]: r for r in sc.segment_rows(str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M, (1e6, 0.0))}
    assert seg["held"]["wall_contacts"] == 1 and seg["straight"]["wall_contacts"] == 0
    assert seg["straight"]["contact_time"] == pytest.approx(0.7, abs=0.02)
    assert seg["held"]["contact_time"] == pytest.approx(1.3, abs=0.02)
    assert seg["straight"]["contact_time"] + seg["held"]["contact_time"] == pytest.approx(2.0)


def test_run_row_tilt_share_counts_either_axis(tmp_path):
    n = 8
    d = _data(n, dt=0.1); cx = np.zeros(n); cy = np.zeros(n)
    cx[:2] = 0.08; cy[4:6] = -0.08
    _write_run(tmp_path / "r", d, "timeout", tilt=(cx, cy))
    row = sc.run_row(str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M[:101], (500.0, 0.0))
    assert row["tilt_limit_share"] == pytest.approx(0.5)   # 4 of 8 samples, x or y on the limit


def test_run_row_does_not_trim_a_timeout(tmp_path):
    n = 901
    x = np.r_[np.linspace(0, 100, 301), np.full(n - 301, 100.0)]
    d = _data(n, dt=0.1, x=x)
    _write_run(tmp_path / "r", d, "timeout", tilt=False)
    row = sc.run_row(str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M[:101], (100.0, 0.0))
    assert row["end"] == "timeout" and row["duration"] == pytest.approx(90.0)
    assert np.isnan(row["tilt_limit_share"]) and row["held_spots"] >= 1
    assert sum(r["time_s"] for r in sc.segment_rows(str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M[:101],
                                                    (100.0, 0.0))) == pytest.approx(90.0, abs=0.2)


def test_cross_track_is_the_controllers_own(tmp_path):
    d = _data(301, y=np.full(301, 10.0)); d["xt"][:] = 3.0   # 10 mm off the route, controller says 3 mm
    _write_run(tmp_path / "r", d, "timeout")
    args = (str(tmp_path / "r"), "pid", "L1", STRAIGHT_1M, (1e6, 0.0))
    row = sc.run_row(*args)
    assert row["xt_mean"] == pytest.approx(3.0) and row["xt_max"] == pytest.approx(3.0)
    assert all(r["xt_mean"] == pytest.approx(3.0) for r in sc.segment_rows(*args) if r["time_s"] > 0)
    _, lat = sc.project(STRAIGHT_1M, d["x"], d["y"])
    assert np.allclose(lat, 10.0, atol=0.5)


# ---- claim metrics T1-T7 and the constraint gate ----

def _cmd(u_x, u_y=None, rate=60.0, t0=1e9):
    t = t0 + np.arange(len(u_x)) / rate
    return dict(t=t, x=np.asarray(u_x, float), y=np.zeros(len(u_x)) if u_y is None else np.asarray(u_y, float))


def _sine_cmd(f, amp=0.05, secs=10.0):
    t = np.arange(0.0, secs, 1 / 60.0)
    return dict(t=1e9 + t, x=amp * np.sin(2 * np.pi * f * t), y=np.zeros(len(t)))


def test_load_cmd_and_load_solve(tmp_path):
    (tmp_path / "c.csv").write_text("t,tilt_x,tilt_y\n1.5,0.01,-0.02\n1.6,0.02,-0.03\n")
    c = sc.load_cmd(str(tmp_path / "c.csv"))
    assert np.allclose(c["t"], [1.5, 1.6]) and np.allclose(c["y"], [-0.02, -0.03])
    assert sc.load_solve(str(tmp_path)) is None
    (tmp_path / "mpc_solve.csv").write_text(",".join(sc.MPC_SOLVE_COLUMNS) + "\n"
                                           "1.5,9.7,1,ok,0,5.7,0.1,0.1,0.0,0.0\n"
                                           "1.6,13.0,1,late,1,0.0,0.1,0.1,0.0,0.0\n")
    s = sc.load_solve(str(tmp_path))
    assert list(s["mode"]) == ["ok", "late"] and np.allclose(s["solve_ms"], [9.7, 13.0])


def test_gate_rate_share_of_a_ramp_at_the_limit():
    # 60 Hz command rising at exactly 0.3 rad/s for 0.2 s, then flat for 0.8 s; the d run is longer than the command
    d = _data(121)
    u = 0.3 * np.minimum(np.arange(61) / 60.0, 0.2)
    g = sc.gate(d, _cmd(u), "lqr")
    assert g["rate_limit_share"] == pytest.approx(0.2, abs=0.03) and g["n_cmd"] == 61
    assert np.isnan(g["tilt_limit_share"])          # no tilt columns in this log


def test_gate_step_share_ignores_receive_time_jitter():
    d = _data(121)
    u = 0.005 * np.minimum(np.arange(61), 30)               # max_rate / 60 per message for 30 steps, then flat
    c = _cmd(u); c["t"] = c["t"] + 0.003 * (-1.0) ** np.arange(61)
    g = sc.gate(d, c, "lqr")
    assert g["rate_limit_share_step"] == pytest.approx(0.5)
    assert g["rate_limit_share"] == pytest.approx(0.25)     # only the short intervals look fast


def test_gate_counts_either_axis_and_cuts_to_the_run():
    d = _data(212)                                      # 2.11 s
    d["tcx"] = np.r_[np.full(30, 0.08), np.zeros(182)]; d["tcy"] = np.r_[np.zeros(60), np.full(30, -0.08), np.zeros(122)]
    d["tcx"][100] = np.nan; d["tcy"][100] = np.nan      # a dropped sample leaves the share
    # x climbs 0.3 rad/s for 2 s, then keeps climbing 0.3 rad/s outside the run: those samples must not count
    t = 1e9 + np.arange(181) / 60.0
    c = dict(t=t, x=0.3 * (t - 1e9), y=np.zeros(181))
    c["x"][121:] = c["x"][120]                          # flat after 2 s (inside the run until 2.11 s: 6 samples)
    g = sc.gate(d, c, "lqr")
    assert g["tilt_limit_share"] == pytest.approx(60 / 211)
    assert g["n_cmd"] == 127 and g["rate_limit_share"] == pytest.approx(120 / 126)


def _turn_fixture():
    # L route turning at s = 300; the ball cruises at 100 mm/s to s = 200, slows to 80 by s = 280 and holds 80 to the turn
    n = 700; x = np.zeros(n); v = np.zeros(n)
    for i in range(n):
        v[i] = 100.0 if x[i] <= 200 else max(80.0, 100.0 - 20.0 * (x[i] - 200) / 80.0)
        if i + 1 < n:
            x[i + 1] = x[i] + v[i] * 0.01
    d = _data(n, x=np.minimum(x, 300.0), y=np.maximum(x - 300.0, 0.0))
    d["speed"] = v; d["xt"][:] = 1.0
    after = (x > 300) & (x <= 400)
    d["xt"][after] = 4.0; d["xt"][np.flatnonzero(after)[20]] = 12.0
    d["xt"][x > 400] = 50.0                         # beyond 100 mm after the turn: not counted
    d["clr"][(x > 290) & (x < 295)] = 0.1           # a contact just before the turn
    d["clr"][(x > 100) & (x < 105)] = 0.1           # a contact far from it
    return d, x


def test_turn_stats_overshoot_and_speed_in():
    d, s = _turn_fixture()
    rows = sc.turn_stats(d, s, [300.0], "mpc")
    assert len(rows) == 1
    r = rows[0]
    assert r["v_in"] == pytest.approx(80, abs=3) and r["overshoot"] == pytest.approx(12, abs=1)
    assert r["v_in_over_v_turn"] == pytest.approx(1.0, abs=0.05)
    assert r["hits"] == 1
    assert r["brake_dist"] == pytest.approx(60, abs=3)   # speed first under 90 mm/s at s = 240


def test_turn_stats_without_braking_or_data_does_not_raise():
    d = _data(101); d["speed"][:] = 100.0
    s = np.linspace(0, 100, 101)
    assert sc.turn_stats(d, s, [], "mpc") == []
    r = sc.turn_stats(d, s, [100.0], "mpc")[0]
    assert r["brake_dist"] == 0.0                         # never slows
    r = sc.turn_stats(d, s, [100.0, 5000.0], "mpc")[1]    # a turn the ball never reached
    assert all(np.isnan(r[k]) for k in ("v_in", "v_in_over_v_turn", "brake_dist", "overshoot")) and r["hits"] == 0


def test_saturation_stats_off_path_share_and_after_held():
    n = 500
    x = np.r_[np.zeros(100), np.arange(1.0, 100.0), np.full(100, 100.0), 100.0 + np.arange(1.0, 202.0)][:n]
    d = _data(n, x=x); d["xt"][:] = 1.0
    d["tcx"] = np.zeros(n); d["tcy"] = np.zeros(n); d["tcx"][:10] = 0.08
    d["xt"][:5] = 20.0                                   # half of the on-limit samples are far off the path
    d["xt"][150] = 7.0; d["xt"][350] = 4.0; d["xt"][450] = 50.0
    r = sc.saturation_stats(d, "pid")
    assert r["off_path_given_on_limit"] == pytest.approx(0.5)       # 5 of the 10 on-limit samples
    assert r["off_path_on_limit_share"] == pytest.approx(5 / n)    # 5 of all samples
    assert r["held_spots"] == 2
    assert r["after_held_overshoot_median"] == pytest.approx(5.5) and r["after_held_overshoot_max"] == pytest.approx(7.0)


def test_saturation_stats_never_on_the_limit_is_zero_share_and_nan_given():
    d = _data(101); d["tcx"] = np.zeros(101); d["tcy"] = np.zeros(101); d["xt"][:] = 20.0
    r = sc.saturation_stats(d, "pid")
    assert r["off_path_on_limit_share"] == 0.0 and np.isnan(r["off_path_given_on_limit"])


def test_saturation_stats_without_tilt_or_holds_is_nan():
    r = sc.saturation_stats(_data(101), "pid")
    assert all(np.isnan(r[k]) for k in ("off_path_on_limit_share", "off_path_given_on_limit", "after_held_overshoot_median",
                                        "after_held_overshoot_max")) and r["held_spots"] == 0


def test_wall_stats_clearance_contacts_and_slack_split():
    n = 200
    d = _data(n); d["clr"][:] = 5.0; d["clr"][10:20] = 0.2; d["clr"][100:150] = 6.0; d["clr"][150:] = 2.0
    solve = dict(t=d["T"].copy(), slack_max_mm=np.r_[np.zeros(100), np.full(50, 3.0), np.full(50, 8.0)])
    r = sc.wall_stats(d, solve)
    assert r["clr_median"] == pytest.approx(np.median(d["clr"])) and r["clr_p5"] == pytest.approx(np.percentile(d["clr"], 5))
    assert r["contacts"] == 1 and r["contact_time"] == pytest.approx(0.09)
    assert r["slack_over_0_share"] == pytest.approx(0.5) and r["slack_over_5_share"] == pytest.approx(0.25)
    assert r["clr_median_slack_le_5"] == pytest.approx(np.median(d["clr"][:150]))
    assert r["clr_median_slack_gt_5"] == pytest.approx(2.0)


def test_wall_stats_without_solve_has_no_slack_keys():
    r = sc.wall_stats(_data(50))
    assert "slack_over_0_share" not in r and r["contacts"] == 0 and r["contact_time"] == 0.0


def test_command_stats_of_a_slow_and_a_fast_sine():
    slow = sc.command_stats(_sine_cmd(0.5)); fast = sc.command_stats(_sine_cmd(6.0))
    assert slow["power_above_2hz"] < 0.05 and fast["power_above_2hz"] > 0.95


def test_command_stats_step_rms_and_reversals():
    r = sc.command_stats(_sine_cmd(1.0))
    assert r["step_rms_x_deg"] == pytest.approx(np.degrees(0.05 * 2 * np.pi / 60 / np.sqrt(2)), rel=0.02)
    assert r["step_rms_y_deg"] == 0.0
    assert r["reversals_per_s_x"] == pytest.approx(2.0, abs=0.2) and r["reversals_per_s_y"] == 0.0


def test_command_stats_too_short_for_a_spectrum_is_nan():
    r = sc.command_stats(_cmd(np.array([0.0, 0.01, 0.02])))
    assert np.isnan(r["power_above_2hz"]) and r["step_rms_x_deg"] > 0
    assert np.isnan(sc.command_stats(_cmd(np.zeros(0)))["step_rms_x_deg"])


def test_lateral_stats_finds_a_1hz_weave():
    d = _data(401)
    r = sc.lateral_stats(d, 3.0 * np.sin(2 * np.pi * 1.0 * d["t"]), np.full(401, "straight"))
    assert r["freq"] == pytest.approx(1.0, abs=0.25) and r["rms"] == pytest.approx(2.12, abs=0.2)


def test_lateral_stats_uses_straights_only_and_removes_the_mean_per_straight():
    d = _data(401); lab = np.full(401, "straight", dtype="<U8"); lab[150:250] = "turn"
    lat = np.full(401, 10.0); lat[150:250] = 99.0; lat[250:] = -7.0   # offsets that are constant per straight
    r = sc.lateral_stats(d, lat, lab)
    assert r["rms"] == pytest.approx(0.0, abs=1e-9)
    assert np.isnan(sc.lateral_stats(d, lat, np.full(401, "turn"))["rms"])


def test_solve_stats_counts_late_solves():
    ms = np.full(100, 5.0); ms[:3] = 15.0
    mode = np.array(["ok"] * 90 + ["late"] * 3 + ["fallback"] * 5 + ["level"] * 2)
    nf = np.zeros(100, int); nf[7] = 4
    r = sc.solve_stats(dict(solve_ms=ms, mode=mode, n_fail=nf))
    assert r["over_budget_share"] == pytest.approx(0.03) and r["solve_ms_max"] == 15.0
    assert r["solve_ms_median"] == 5.0 and r["solve_ms_p95"] == pytest.approx(np.percentile(ms, 95))
    assert (r["n_level"], r["n_ok"], r["n_fallback"], r["n_late"]) == (2, 90, 5, 3) and r["max_n_fail"] == 4


def test_solve_stats_empty_is_nan():
    r = sc.solve_stats(dict(solve_ms=np.zeros(0), mode=np.zeros(0, "<U8"), n_fail=np.zeros(0, int)))
    assert np.isnan(r["solve_ms_median"]) and np.isnan(r["over_budget_share"]) and r["n_ok"] == 0
    assert np.isnan(r["max_n_fail"])
