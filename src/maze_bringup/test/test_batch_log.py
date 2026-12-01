"""The shared run log (#8): sim summaries and a hand-filled robot sheet end up in one table."""

import csv
import math

import pytest
import yaml

from maze_bringup import batch_log
from maze_bringup.batch_log import RUN_COLUMNS, collect, row_from_summary, summarize, write_runs, write_summary


def _summary(controller, run, success, t, hits_truth, hits, platform="sim", cfg="/x/share/pid.yaml"):
    return {"success": success, "time_to_goal_s": t if success else None, "replans": 1,
            "wall_hits": hits, "wall_hits_truth": hits_truth, "corridor_excursion_max_mm": 2.0,
            "max_tilt_cmd_deg": 3.0, "end": "goal" if success else "timeout", "label": f"{controller}_L1_{run:03d}",
            "level": "L1", "platform": platform, "controller": controller, "controller_config": cfg,
            "run": run, "start_offset_mm": [1.0, -0.5]}


def _write(tmp_path, name, s):
    d = tmp_path / name
    d.mkdir(parents=True)
    (d / "summary.yaml").write_text(yaml.safe_dump(s))


def test_row_from_summary_fills_every_column():
    row = row_from_summary(_summary("pid", 3, True, 8.0, 2, 1), "runs/x")
    assert set(row) == set(RUN_COLUMNS)
    assert row["controller_config"] == "pid.yaml"           # basename only
    assert row["start_offset_x_mm"] == 1.0 and row["start_offset_y_mm"] == -0.5
    assert row["time_to_goal_s"] == 8.0 and row["source"] == "runs/x"


def test_old_summary_without_metadata_takes_the_controller_from_the_label():
    row = row_from_summary({"success": True, "label": "lqr_L1", "wall_hits": 3})
    assert row["controller"] == "lqr" and row["wall_hits_truth"] == ""


def test_summary_per_controller(tmp_path):
    _write(tmp_path, "pid/a", _summary("pid", 0, True, 8.0, 2, 1))
    _write(tmp_path, "pid/b", _summary("pid", 1, True, 10.0, 4, 3))
    _write(tmp_path, "pid/c", _summary("pid", 2, False, None, 6, 5))
    _write(tmp_path, "lqr/a", _summary("lqr", 0, True, 9.0, 0, 0, cfg="lqr_sim.yaml"))
    rows = collect([str(tmp_path)])
    assert len(rows) == 4
    s = {r["controller"]: r for r in summarize(rows)}
    assert [r["controller"] for r in summarize(rows)] == ["pid", "lqr"]   # pid, lqr, mpc order
    pid = s["pid"]
    assert pid["runs"] == 3 and pid["goals"] == 2
    assert pid["success_rate"] == pytest.approx(2 / 3)
    assert pid["time_mean_s"] == pytest.approx(9.0)          # successful runs only
    assert pid["time_std_s"] == pytest.approx(math.sqrt(2.0))
    assert pid["wall_hits_truth_mean"] == pytest.approx(4.0)  # every run
    assert pid["wall_hits_mean"] == pytest.approx(3.0)
    assert s["lqr"]["controller_config"] == "lqr_sim.yaml"
    assert s["lqr"]["time_std_s"] == 0.0


def test_robot_sheet_csv_joins_the_sim_runs(tmp_path):
    _write(tmp_path, "sim/pid/a", _summary("pid", 0, True, 8.0, 2, 1))
    sheet = tmp_path / "robot.csv"
    with open(sheet, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["platform", "level", "controller", "controller_config", "run",
                                          "success", "time_to_goal_s", "wall_hits", "notes"])
        w.writeheader()
        w.writerow({"platform": "robot", "level": "L1", "controller": "pid", "controller_config": "pid.yaml",
                    "run": 1, "success": "y", "time_to_goal_s": "11.5", "wall_hits": "4", "notes": ""})
        w.writerow({"platform": "robot", "level": "L1", "controller": "pid", "controller_config": "pid.yaml",
                    "run": 2, "success": "n", "time_to_goal_s": "", "wall_hits": "7", "notes": "stuck at corner 2"})
    rows = collect([str(tmp_path / "sim"), str(sheet)])
    summary = summarize(rows)
    assert [(s["platform"], s["runs"]) for s in summary] == [("sim", 1), ("robot", 2)]
    robot = summary[1]
    assert robot["goals"] == 1 and robot["time_mean_s"] == pytest.approx(11.5)
    assert math.isnan(robot["wall_hits_truth_mean"]) and robot["wall_hits_mean"] == pytest.approx(5.5)

    write_runs(rows, tmp_path / "out" / "runs.csv")
    again = collect([str(tmp_path / "out" / "runs.csv")])        # runs.csv reads back as the same rows
    assert [r["controller"] for r in again] == ["pid"] * 3
    md = write_summary(summary, tmp_path / "out" / "summary.csv", tmp_path / "out" / "summary.md")
    assert "| robot | L1 | pid | pid.yaml | 1 / 2 (50%) |" in md
    assert "| sim | L1 | pid | pid.yaml | 1 / 1 (100%) |" in md


def test_plot_writes_a_png(tmp_path):
    pytest.importorskip("matplotlib")
    for i, (ok, t) in enumerate([(True, 8.0), (True, 9.5), (False, None)]):
        _write(tmp_path, f"runs/pid/{i}", _summary("pid", i, ok, t, i, i))
        _write(tmp_path, f"runs/mpc/{i}", _summary("mpc", i, True, 7.0 + i, 0, 1, cfg="mpc.yaml"))
    rows = collect([str(tmp_path / "runs")])
    batch_log.plot(rows, summarize(rows), tmp_path / "c.png")
    assert (tmp_path / "c.png").stat().st_size > 1000


def test_cli(tmp_path, capsys):
    _write(tmp_path, "runs/pid/a", _summary("pid", 0, True, 8.0, 2, 1))
    batch_log.main([str(tmp_path / "runs"), "--out", str(tmp_path / "res"), "--no-plot"])
    assert (tmp_path / "res" / "runs.csv").exists() and (tmp_path / "res" / "summary.md").exists()
    assert "1 runs" in capsys.readouterr().out


def test_unknown_input_is_an_error(tmp_path):
    p = tmp_path / "x.txt"
    p.write_text("")
    with pytest.raises(ValueError):
        collect([str(p)])
