"""vibration_report: per-run vibration metrics from a run_report folder's states.csv."""
import csv
import math

import numpy as np
import pytest

from maze_bringup.vibration_report import main, run_metrics

COLS = ["t", "stamp", "x", "y", "vx", "vy", "tracking_ok", "cross_track", "wall_clearance",
        "tilt_cmd_x", "tilt_cmd_y", "tilt_state_x", "tilt_state_y", "plan"]
FS = 60.0


def _write(path, n=900, cmd_x=None, plan=None, lead_nan=0, vx=None):
    t = 1000.0 + np.arange(n) / FS
    cmd_x = np.linspace(0, 0.02, n) if cmd_x is None else cmd_x
    plan = np.ones(n, int) if plan is None else plan
    vx = np.full(n, 0.05) if vx is None else vx
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        for i in range(n):
            cx = math.nan if i < lead_nan else cmd_x[i]
            w.writerow([t[i], t[i], 0, 0, vx[i], 0, 1, 0.001 * math.sin(i / 20), 0.004,
                        cx, 0.0, cx, 0.0, plan[i]])
    return path


def test_run_metrics_sees_12hz_jitter_on_cmd_x(tmp_path):
    i = np.arange(900)
    cmd = np.linspace(0, 0.02, 900) + math.radians(0.2) * np.sin(2 * np.pi * 12 * i / FS)
    m = run_metrics(_write(tmp_path / "r" / "states.csv", cmd_x=cmd))
    assert m["cmd_H_share_x"] > 0.5
    assert m["cmd_step_rms_deg_x"] > 0.05


def test_run_metrics_smooth_cmd_has_little_jitter(tmp_path):
    m = run_metrics(_write(tmp_path / "r" / "states.csv"))
    assert m["cmd_step_rms_deg_x"] < 0.01


def test_run_metrics_counts_replan_jumps(tmp_path):
    cmd = np.zeros(900)
    cmd[300:] = math.radians(1.0)
    plan = np.ones(900, int)
    plan[300:] = 2
    m = run_metrics(_write(tmp_path / "r" / "states.csv", cmd_x=cmd, plan=plan))
    assert m["jumps_at_replan_x"] == 1
    assert m["jumps_total_x"] == 1


def test_run_metrics_ignores_leading_nan(tmp_path):
    i = np.arange(900)
    cmd = math.radians(0.2) * np.sin(2 * np.pi * 3 * i / FS)
    a = run_metrics(_write(tmp_path / "a" / "states.csv", cmd_x=cmd, lead_nan=10))
    b = run_metrics(_write(tmp_path / "b" / "states.csv", n=890, cmd_x=cmd[10:]))
    assert a["cmd_step_rms_deg_x"] == pytest.approx(b["cmd_step_rms_deg_x"], abs=1e-9)


def test_run_metrics_still_jitter_only_while_still(tmp_path):
    i = np.arange(900)
    cmd = math.radians(0.3) * np.sin(2 * np.pi * 12 * i / FS) * (i < 450)  # jitter only in the first half
    vx = np.where(i < 450, 0.0, 0.1)                                       # still in the first half
    m = run_metrics(_write(tmp_path / "r" / "states.csv", cmd_x=cmd, vx=vx))
    assert m["cmd_step_rms_still_deg_x"] > 0.1


def test_main_writes_csv_and_png(tmp_path):
    for name, ctrl in (("20261209_170757_robot_pid_record_L2_1", "pid"), ("20261209_171105_robot_lqr_record_L2_1", "lqr")):
        _write(tmp_path / "data" / name / "states.csv")
        (tmp_path / "data" / name / "summary.yaml").write_text(f"controller: {ctrl}\nlevel: L2\nrun: 1\n")
    out = tmp_path / "out"
    main([str(tmp_path / "data"), "--out", str(out)])
    rows = list(csv.DictReader(open(out / "vibration.csv")))
    assert len(rows) == 2
    assert {r["controller"] for r in rows} == {"pid", "lqr"}
    assert len(list(out.glob("*_psd.png"))) == 2
