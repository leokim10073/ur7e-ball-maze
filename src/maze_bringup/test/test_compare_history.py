import csv
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts", "stage5_figs"))
import compare_history as ch  # noqa: E402
import s5_compare as sc  # noqa: E402

YAML = {"pid": "maze_pid_controller:\n  ros__parameters:\n    rate_hz: 60.0\n    kv: 0.9\n"
               "    limits:\n      max_tilt: 0.08\n    on: true\n",
        "lqr": "maze_lqr_controller:\n  ros__parameters:\n    rate_hz: 60.0\n    limits:\n      max_tilt: 0.08\n",
        "mpc": "maze_mpc_controller:\n  ros__parameters:\n    rate_hz: 60.0\n    limits:\n      max_tilt: 0.08\n"}
PARAMS = {"pid": "    plumbing: [rate_hz]\n    cost: [kv]\n    limit: [limits.max_tilt]\n",
          "lqr": "    plumbing: [rate_hz]\n    limit: [limits.max_tilt]\n",
          "mpc": "    plumbing: [rate_hz]\n    limit: [limits.max_tilt]\n"}
ROUTE = sc.resample(np.array([[0.0, 0.0], [200.0, 0.0]]))
GOAL = (200.0, 0.0)


def git(repo, *args, date="2026-12-07T12:00:00"):
    env = dict(os.environ, GIT_AUTHOR_DATE=date, GIT_COMMITTER_DATE=date)
    out = subprocess.run(["git", "-C", repo, "-c", "user.name=t", "-c", "user.email=t@t"] + list(args),
                         check=True, capture_output=True, text=True, env=env)
    return out.stdout.strip()


def write(repo, rel, text):
    path = os.path.join(repo, rel)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


def commit(repo, rel, text, msg, date="2026-12-07T12:00:00"):
    write(repo, rel, text)
    git(repo, "add", "-A", date=date)
    git(repo, "commit", "-q", "-m", msg, date=date)
    return git(repo, "rev-parse", "--short=7", "HEAD")


@pytest.fixture
def tmp_repo(tmp_path):
    repo = str(tmp_path / "repo")
    os.makedirs(repo)
    git(repo, "init", "-q", "-b", "main")
    for c in ("pid", "lqr", "mpc"):
        write(repo, "src/maze_control/config/%s.yaml" % c, YAML[c])
    git(repo, "add", "-A", date="2026-12-01T12:00:00")
    git(repo, "commit", "-q", "-m", "base", date="2026-12-01T12:00:00")
    return repo


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=ch.COLUMNS, lineterminator="\n")
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in ch.COLUMNS})


def read_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def write_params(path, drop=None):
    text = ""
    for c in ("pid", "lqr", "mpc"):
        body = PARAMS[c] if drop is None or drop[0] != c else PARAMS[c].replace(drop[1], "")
        text += "%s:\n%s" % (c, body.replace("    ", "  "))
    with open(path, "w") as f:
        f.write(text.replace("[, ", "[").replace(", ]", "]"))


def two_commits(repo):
    abc = commit(repo, "src/maze_control/config/pid.yaml", YAML["pid"] + "    # a\n", "pid change")
    dfe = commit(repo, "src/maze_control/config/lqr.yaml", YAML["lqr"] + "    # b\n", "lqr change",
                 date="2026-12-08T12:00:00")
    return abc, dfe


def test_skeleton_keeps_filled_rows(tmp_repo, tmp_path):
    abc, dfe = two_commits(tmp_repo)
    path = str(tmp_path / "changes.csv")
    write_csv(path, [dict(date="2026-12-07", controller="pid", sha=abc, subject="pid change", **{"class": "case"},
                          kept="main", note="names a spot")])
    assert ch.skeleton(tmp_repo, path) == 1
    rows = {r["sha"]: r for r in read_rows(path)}
    assert rows[abc]["class"] == "case" and rows[abc]["note"] == "names a spot" and rows[dfe]["class"] == ""
    assert rows[dfe]["controller"] == "lqr" and rows[dfe]["date"] == "2026-12-08"
    assert ch.skeleton(tmp_repo, path) == 0


def test_check_fails_on_a_missing_commit_and_a_bad_class(tmp_repo, tmp_path):
    abc, dfe = two_commits(tmp_repo)
    path, params = str(tmp_path / "changes.csv"), str(tmp_path / "params.yaml")
    write_csv(path, [dict(date="2026-12-07", controller="pid", sha=abc, subject="pid change", **{"class": "tweak"},
                          kept="main")])
    write_params(params)
    assert ch.check(tmp_repo, path, params) == ["missing commit %s" % dfe,
                                                "%s: class 'tweak' is not model/general/case/shared" % abc]


def test_check_fails_on_a_bad_kept_and_passes_when_complete(tmp_repo, tmp_path):
    abc, dfe = two_commits(tmp_repo)
    path, params = str(tmp_path / "changes.csv"), str(tmp_path / "params.yaml")
    row = dict(date="2026-12-07", controller="pid", sha=abc, subject="x", **{"class": "general"}, kept="maybe")
    write_csv(path, [row, dict(row, controller="lqr", sha=dfe, kept="dropped")])
    write_params(params)
    assert ch.check(tmp_repo, path, params) == ["%s: kept 'maybe' is not main/dropped" % abc]
    write_csv(path, [dict(row, kept="main"), dict(row, controller="lqr", sha=dfe, kept="dropped"),
                     dict(row, sha="", controller="", subject="board fix", **{"class": "shared"}, kept="main")])
    assert ch.check(tmp_repo, path, params) == []


def test_check_fails_on_an_unclassified_parameter(tmp_repo, tmp_path):
    path, params = str(tmp_path / "changes.csv"), str(tmp_path / "params.yaml")
    write_csv(path, [])
    write_params(params, drop=("pid", "kv"))
    assert "pid: kv not in part3_params.yaml" in ch.check(tmp_repo, path, params)


def test_common_change_counts_for_all_three(tmp_repo):
    commit(tmp_repo, "src/maze_control/maze_control/common/tracker.py", "x = 1\n", "common change")
    c = ch.commits(tmp_repo)
    assert len(c) == 1 and c[0]["controllers"] == ["pid", "lqr", "mpc"] and c[0]["on_main"]


def test_commits_in_range_only_and_from_every_branch(tmp_repo):
    commit(tmp_repo, "src/maze_control/config/mpc.yaml", YAML["mpc"] + "    # early\n", "too early",
           date="2026-12-05T23:00:00")
    git(tmp_repo, "checkout", "-q", "-b", "side")
    side = commit(tmp_repo, "src/maze_control/maze_control/mpc/law.py", "y = 2\n", "mpc on a branch",
                  date="2026-12-06T00:30:00")
    git(tmp_repo, "checkout", "-q", "main")
    c = ch.commits(tmp_repo)
    assert [x["sha"][:7] for x in c] == [side]
    assert c[0]["controllers"] == ["mpc"] and not c[0]["on_main"] and c[0]["branches"] == ["side"]


# ---- before / after

def run_dir(repo, day, name, ctrl, level, end, x, y, tilt=True, notes=None, rate=60.0, run_set="set"):
    """A run folder; notes default: main@<HEAD of the throwaway repo>."""
    d = os.path.join(repo, "docs", "data", "stage5_2026-12-%s" % day, run_set, name)
    os.makedirs(d)
    notes = notes or "main@" + git(repo, "rev-parse", "--short=7", "HEAD")
    with open(os.path.join(d, "summary.yaml"), "w") as f:
        f.write("controller: %s\nlevel: %s\nend: %s\nnotes: %s\nstate_rate_hz: %s\n" % (ctrl, level, end, notes, rate))
    n = len(x); t = 1.8e9 + np.arange(n) * 0.1
    cols = ["t", "stamp", "x", "y", "vx", "vy", "tracking_ok", "cross_track", "wall_clearance"]
    data = [t, t, np.asarray(x) / 1e3, np.asarray(y) / 1e3, np.zeros(n), np.zeros(n), np.ones(n),
            np.full(n, 0.002), np.full(n, 0.005)]
    if tilt:
        cols += ["tilt_cmd_x", "tilt_cmd_y", "tilt_state_x", "tilt_state_y", "plan"]
        data += [np.r_[np.full(n // 2, 0.08), np.zeros(n - n // 2)], np.zeros(n), np.zeros(n), np.zeros(n), np.ones(n)]
    np.savetxt(os.path.join(d, "states.csv"), np.column_stack(data), delimiter=",", header=",".join(cols), comments="")
    return os.path.relpath(d, repo)


def held_run(held_s, total_s=90.0):
    """Moves 0 -> 100 mm in 5 s, held at (100, 0) for held_s, then on toward 150 mm."""
    a = np.linspace(0, 100, 50); b = np.full(int(held_s * 10), 100.0)
    c = np.linspace(100, 150, int(total_s * 10) - len(a) - len(b))
    return np.r_[a, b, c]


def goal_run(seconds):
    n = int(seconds * 10); return np.r_[np.linspace(0, 200, n), np.full(20, 200.0)]


def changes_for(repo, tmp_path, before, after, sha="abc1234", extra=()):
    path = str(tmp_path / "changes.csv")
    write_csv(path, [dict(date="2026-12-08", controller="pid", sha=sha, subject="a change",
                          **{"class": "general"}, kept="main", runs_before=";".join(before),
                          runs_after=";".join(after))] + list(extra))
    return path


def test_before_after_counts_outcomes(tmp_repo, tmp_path):
    before = [run_dir(tmp_repo, "08", "20261208_161000_robot_pid_L2_%d" % k, "pid", "L2", "timeout", held_run(h), 0 * held_run(h))
              for k, h in ((1, 77), (2, 54))]
    after = [run_dir(tmp_repo, "08", "20261208_162000_robot_pid_L2_%d" % k, "pid", "L2", "goal", goal_run(s), 0 * goal_run(s))
             for k, s in ((1, 12), (2, 14), (3, 16))]
    out = str(tmp_path / "ba.csv")
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after), out,
                           route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    b, a = rows
    assert b["side"] == "before" and b["outcomes"] == "timeout 2" and b["n_runs"] == 2
    assert b["held_max_s"] == pytest.approx(77, abs=1) and b["held_max_at"] == "(100, 0)"
    assert float(b["held_total_s"].split("-")[-1]) >= 77   # the slow tail after the spot is held too
    assert a["outcomes"] == "goal 3" and a["time_to_goal"] != "" and b["time_to_goal"] == ""
    assert b["day"] == "2026-12-08" and b["board"] == "12-08 before fix" and b["note"] == ""
    assert b["tilt_limit_share"] != ""
    assert read_rows(out)[0]["outcomes"] == "timeout 2"


def test_before_after_without_tilt_columns_leaves_the_share_empty(tmp_repo, tmp_path):
    before = [run_dir(tmp_repo, "07", "20261207_190000_robot_pid_L1_1", "pid", "L1", "goal", goal_run(12), 0 * goal_run(12), tilt=False)]
    after = [run_dir(tmp_repo, "07", "20261207_191000_robot_pid_L1_1", "pid", "L1", "goal", goal_run(10), 0 * goal_run(10), tilt=False)]
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after), str(tmp_path / "ba.csv"),
                           route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    assert rows[0]["tilt_limit_share"] == "" and rows[0]["board"] == "L1 board"


def test_before_after_marks_a_board_change_and_splits_levels(tmp_repo, tmp_path):
    before = [run_dir(tmp_repo, "08", "20261208_162000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(12), 0 * goal_run(12)),
              run_dir(tmp_repo, "07", "20261207_190000_robot_pid_L1_1", "pid", "L1", "goal", goal_run(12), 0 * goal_run(12))]
    after = [run_dir(tmp_repo, "08", "20261208_170000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(10), 0 * goal_run(10))]
    out = str(tmp_path / "ba.csv")
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after), out,
                           route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    assert [(r["level"], r["side"]) for r in rows] == [("L2", "before"), ("L2", "after")]
    assert rows[0]["board"] == "12-08 before fix" and rows[1]["board"] == "12-08 after fix"
    assert rows[0]["note"] == rows[1]["note"] == "board changed too"
    with open(out, "rb") as f:
        first = f.read()
    ch.before_after(tmp_repo, out.replace("ba.csv", "changes.csv"), out, route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    with open(out, "rb") as f:
        assert f.read() == first


def test_l1_row_across_days_is_not_a_board_change(tmp_repo, tmp_path):
    # the L2 board was adjusted on 12-08 and 12-09; the L1 board is the one of 12-07 (README 12-09)
    before = [run_dir(tmp_repo, "07", "20261207_193834_robot_pid_L1_1", "pid", "L1", "goal", goal_run(13), 0 * goal_run(13), tilt=False)]
    after = [run_dir(tmp_repo, "09", "20261209_082240_robot_pid_L1_1", "pid", "L1", "goal", goal_run(9), 0 * goal_run(9))]
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after), str(tmp_path / "ba.csv"),
                           route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    assert [r["board"] for r in rows] == ["L1 board", "L1 board"] and rows[0]["note"] == rows[1]["note"] == ""
    assert [r["day"] for r in rows] == ["2026-12-07", "2026-12-09"]


def test_board_labels():
    assert ch.board_of("20261207_000120_robot_pid_L1_s51", "L1") == ("2026-12-07", "L1 board")
    assert ch.board_of("20261209_082240_robot_pid_pr101_L1_1", "L1") == ("2026-12-09", "L1 board")
    assert ch.board_of("20261207_195839_robot_pid_L2_1") == ("2026-12-07", "12-07")
    assert ch.board_of("20261208_162820_robot_mpc_L2_1") == ("2026-12-08", "12-08 before fix")
    assert ch.board_of("20261208_163512_robot_mpc_corridor_L2_1") == ("2026-12-08", "12-08 after fix")
    assert ch.board_of("20261209_064026_robot_pid_pr101_L2_3") == ("2026-12-09", "12-09 first")
    assert ch.board_of("20261209_065251_robot_pid_pr101_fix2_L2_1") == ("2026-12-09", "12-09 second")
    assert ch.board_of("20261209_170757_robot_pid_record_L2_1") == ("2026-12-09", "12-09 record")
    assert ch.board_of("20261206_235932_robot_pid_L2_1") == ("2026-12-06", "2026-12-06")


def test_run_row_of_a_timeout_run_is_not_trimmed(tmp_repo):
    # passes within 12 mm of the goal at ~10 s, then wanders on until 90 s
    x = np.r_[np.linspace(0, 200, 100), np.linspace(200, 150, 800)]
    d = run_dir(tmp_repo, "08", "20261208_161000_robot_pid_L2_1", "pid", "L2", "timeout", x, 0 * x)
    row = sc.run_row(os.path.join(tmp_repo, d), "pid", "L2", ROUTE, GOAL)
    assert row["end"] == "timeout" and row["duration"] == pytest.approx(90, abs=1)


def test_counts_skip_shared_and_repeated_rows():
    rows = [dict(controller="pid", **{"class": "case"}, kept="dropped", sha="a", note=""),
            dict(controller="pid", **{"class": "case"}, kept="main", sha="b", note=""),
            dict(controller="mpc", **{"class": "general"}, kept="main", sha="", note="same change as b, run first"),
            dict(controller="", **{"class": "shared"}, kept="main", sha="", note="board")]
    n = ch.class_counts(rows)
    assert n["pid"]["case"] == {"main": 1, "dropped": 1} and n["mpc"]["general"] == {"main": 0, "dropped": 0}


def test_before_after_notes_a_camera_rate_change(tmp_repo, tmp_path):
    before = [run_dir(tmp_repo, "08", "20261208_165018_robot_lqr_L2_1", "pid", "L2", "goal", goal_run(12), 0 * goal_run(12), rate=30.7)]
    after = [run_dir(tmp_repo, "08", "20261208_172233_robot_lqr_L2_1", "pid", "L2", "goal", goal_run(10), 0 * goal_run(10), rate=59.1)]
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after), str(tmp_path / "ba.csv"),
                           route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    assert rows[0]["note"] == "camera rate changed too (31 -> 59 Hz)" and rows[1]["state_rate_hz"] == "59.1"


def test_before_after_notes_other_changes_from_the_run_commits(tmp_repo, tmp_path):
    base = git(tmp_repo, "rev-parse", "--short=7", "HEAD")
    own = commit(tmp_repo, "src/maze_control/config/pid.yaml", YAML["pid"] + "    # own\n", "the change")
    other = commit(tmp_repo, "src/maze_control/maze_control/pid/law.py", "z = 3\n", "another pid change")
    lqr = commit(tmp_repo, "src/maze_control/config/lqr.yaml", YAML["lqr"] + "    # l\n", "an lqr change")
    before = [run_dir(tmp_repo, "08", "20261208_170000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(12), 0 * goal_run(12),
                      notes="main@" + base)]
    after = [run_dir(tmp_repo, "08", "20261208_171000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(10), 0 * goal_run(10),
                     run_set="pid_slow")]
    extra = [dict(date="2026-12-08", controller=c, sha=sha, subject="x", **{"class": "general"}, kept="main")
             for c, sha in (("pid", other), ("lqr", lqr))]
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after, sha=own, extra=extra),
                           str(tmp_path / "ba.csv"), route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    # the own change and the other controller's change are not listed; pid_slow's working-tree edit is
    assert rows[0]["note"] == "other changes too: %s, max_rate 0.2 working-tree edit (by hand, 10fcf44 message)" % other
    assert rows[1]["commits"] == lqr


def test_before_after_with_an_unknown_run_commit_says_so(tmp_repo, tmp_path):
    before = [run_dir(tmp_repo, "08", "20261208_170000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(12), 0 * goal_run(12),
                      notes="main@0000000")]
    after = [run_dir(tmp_repo, "08", "20261208_171000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(10), 0 * goal_run(10))]
    rows = ch.before_after(tmp_repo, changes_for(tmp_repo, tmp_path, before, after), str(tmp_path / "ba.csv"),
                           route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    assert rows[0]["note"] == "other changes not known (no commit for 20261208_170000_robot_pid_L2_1)"


def test_max_tilt_of_reads_the_config_at_the_commit(tmp_repo):
    sha = commit(tmp_repo, "src/maze_control/config/mpc.yaml", YAML["mpc"].replace("0.08", "0.085"), "mpc 0.085")
    commit(tmp_repo, "src/maze_control/config/mpc.yaml", YAML["mpc"], "mpc back")
    assert sc.SETTINGS["mpc"]["max_tilt"] == pytest.approx(0.08)   # the fallback would give this
    assert ch.max_tilt_of(tmp_repo, os.path.join(tmp_repo, "x", "mpc_stall", "run"), "mpc", "feat/x@" + sha) == 0.085
    assert ch.max_tilt_of(tmp_repo, os.path.join(tmp_repo, "x", "mpc_stall_tilt08", "run"), "mpc", "feat/x@" + sha) == 0.08


def test_check_fails_on_a_case_row_without_a_note_and_a_short_sha(tmp_repo, tmp_path):
    abc, dfe = two_commits(tmp_repo)
    path, params = str(tmp_path / "changes.csv"), str(tmp_path / "params.yaml")
    row = dict(date="2026-12-07", controller="pid", sha=abc, subject="x", **{"class": "case"}, kept="main")
    write_csv(path, [row, dict(row, controller="lqr", sha=dfe[:6], **{"class": "general"})])
    write_params(params)
    assert ch.check(tmp_repo, path, params) == ["missing commit %s" % dfe, "%s: case row without a note (quote the reason)" % abc]


def test_before_after_notes_the_other_parts_of_a_split_commit(tmp_repo, tmp_path):
    before = [run_dir(tmp_repo, "08", "20261208_170000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(12), 0 * goal_run(12))]
    after = [run_dir(tmp_repo, "08", "20261208_171000_robot_pid_L2_1", "pid", "L2", "goal", goal_run(10), 0 * goal_run(10))]
    sha = git(tmp_repo, "rev-parse", "HEAD")
    path = str(tmp_path / "changes.csv")
    row = dict(date="2026-12-08", controller="pid", sha=sha, **{"class": "general"}, kept="main")
    write_csv(path, [dict(row, subject="x [part: mechanism]", runs_before=";".join(before), runs_after=";".join(after)),
                     dict(row, subject="x [part: v_stall 0.03]", **{"class": "case"}, note="'at the corner'")])
    rows = ch.before_after(tmp_repo, path, str(tmp_path / "ba.csv"), route_of=lambda lv: ROUTE, goal_of=lambda lv: GOAL)
    assert rows[0]["note"] == "other parts of the same commit too: v_stall 0.03"
