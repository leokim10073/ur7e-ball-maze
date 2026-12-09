"""The batch runner's plain parts (#8): start offsets, config choice, the row for a run that never started."""

import math

import pytest

from maze_bringup import batch_sim
from maze_bringup.batch_log import row_from_summary


def test_offsets_are_repeatable_inside_the_disc_and_start_nominal():
    a = batch_sim.start_offsets(50, 3.0, seed=7)
    assert a == batch_sim.start_offsets(50, 3.0, seed=7)
    assert a != batch_sim.start_offsets(50, 3.0, seed=8)
    assert len(a) == 50 and a[0] == (0.0, 0.0)
    assert all(math.hypot(*o) <= 3.0 + 1e-3 for o in a)
    assert max(math.hypot(*o) for o in a) > 2.0          # spread over the disc, not bunched at 0


def test_zero_jitter_is_the_nominal_start_every_run():
    assert batch_sim.start_offsets(4, 0.0, seed=0) == [(0.0, 0.0)] * 4


def test_sim_configs_as_full_chain_picks_them(monkeypatch):
    import ament_index_python.packages as aip
    monkeypatch.setattr(aip, "get_package_share_directory", lambda pkg: f"/share/{pkg}")
    assert batch_sim.controller_config("lqr", {}) == "/share/maze_control/config/lqr.yaml"
    assert batch_sim.controller_config("pid", {}) == "/share/maze_control/config/pid.yaml"
    assert batch_sim.controller_config("mpc", {}) == "/share/maze_control/config/mpc.yaml"
    assert batch_sim.controller_config("lqr", {"lqr": "/tmp/lqr.yaml"}) == "/tmp/lqr.yaml"


def test_level_config_as_full_chain_picks_it(monkeypatch, tmp_path):
    import ament_index_python.packages as aip
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "lqr.L2.yaml").write_text("")
    monkeypatch.setattr(aip, "get_package_share_directory", lambda pkg: str(tmp_path))
    assert batch_sim.level_config("lqr", "L2", {}) == str(tmp_path / "config" / "lqr.L2.yaml")
    assert batch_sim.level_config("lqr", "L1", {}) == ""            # the level has no file
    assert batch_sim.level_config("pid", "L2", {}) == ""
    assert batch_sim.level_config("lqr", "L2", {"lqr": "/tmp/lqr.yaml"}) == ""   # --config is used alone


def test_parse_overrides():
    assert batch_sim.parse_overrides(["lqr=a.yaml", "mpc=b=c.yaml"]) == {"lqr": "a.yaml", "mpc": "b=c.yaml"}
    assert batch_sim.parse_overrides(None) == {}
    with pytest.raises(SystemExit):
        batch_sim.parse_overrides(["lqr"])


def test_a_run_that_never_started_is_a_failed_row():
    s = batch_sim.no_run_summary("mpc", "/share/mpc.yaml", "L1", 4, (1.0, 2.0), "mpc_L1_004", "no_run")
    row = row_from_summary(s)
    assert row["success"] is False and row["end"] == "no_run"
    assert row["controller"] == "mpc" and row["controller_config"] == "mpc.yaml" and row["run"] == 4
    assert row["time_to_goal_s"] == ""
