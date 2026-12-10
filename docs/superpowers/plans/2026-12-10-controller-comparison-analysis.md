# Controller Comparison Analysis Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** From the 2026-12-09 record runs and bags, say where MPC, LQR and PID are each better, whether MPC should be better in theory, why it is not where it is not, and what each controller cost to get working.

**Architecture:** One analysis module next to the stage 5 figure scripts, `s5_compare.py`, holds every metric as a pure function on arrays and is unit tested. A one-time extractor reads the bags inside `maze-sim` and commits two small things per run or level (the planned route, the full-rate tilt command), so everything else runs without bags. One script, `compare_1209.py`, rebuilds all tables and figures. The findings are written by hand from those tables into `COMPARISON.md`, under verdict rules fixed in this plan.

**Tech Stack:** Python 3.10, numpy, scipy.signal (welch), matplotlib, pyyaml, pytest; rosbag2_py (Humble, only inside the `maze-sim` distrobox, only Task 1).

**Spec:** `docs/superpowers/specs/2026-12-10-controller-comparison-analysis-design.md`. Read it first; this plan does not repeat its reasoning.

## Global Constraints

- Performance numbers come **only** from `docs/data/stage5_2026-12-09/{pid,lqr,mpc}_record/` (20 runs: PID 3 L1 + 3 L2, LQR 4 + 3, MPC 3 + 4) and `bag/20261209/`. No other 12-09 folder, no other day, in any performance table.
- 12-07 and 12-08 run folders and `git log --all` are used in Task 5 only. Task 5 computes the Part 1 metrics on them for the before/after table; they never enter a 12-09 comparison table or figure.
- No new robot or sim runs. No controller changes. No slides.
- No p-values, no "significant". Tables give every run or the min–max range.
- Every metric and every verdict rule is fixed here before the numbers are seen. Do not change a definition after looking at results; if one turns out to be wrong, say so in `COMPARISON.md` and report both.
- Controller settings are read from `src/maze_control/config/{pid,lqr,mpc}.yaml` at HEAD (unchanged since the runs' commit `a7ca002`): `v_ref` 0.15 / 0.10 / 0.20, `v_turn` 0.06 / 0.04 / 0.08, `a_ref` 0.3 / 0.15 / 0.3, `max_rate` 0.4 / 0.3 / 0.3, `max_tilt` 0.08 for all, `corner_window` 0.02, `slow_dist` 0.05.
- Definitions from `s5_figstyle.py` (`fs`): `fs.load`, `fs.wall_hits` (clearance < 0.5 mm), `fs.stalls(d, dmax=10.0, tmin=...)`, colours `fs.CTRL`. Units as `fs.load` gives them: s, mm, mm/s; tilt in rad.
- "Held spot": `fs.stalls(d, dmax=10.0, tmin=0.5)`. The repo's stall, `tmin=2.0`, is reported next to it.
- "On a limit": `|u| >= 0.99 * max_tilt`, or `|du/dt| >= 0.99 * max_rate`. The rate share comes from the bag's `/board/tilt_cmd`, never from differences of `states.csv`.
- The constraint-activity gate counts the tilt and rate limits only. Corridor slack is reported separately.
- `bag/` is not in git and must be added to `.gitignore` (Task 1). Bags are read only inside `distrobox enter maze-sim`.
- Work on branch `analysis/controller-comparison-2026-12-10`, not main.
- Code, docs and commit text in short, plain English. No Claude attribution in commits or PRs.
- After code changes run `graphify update .`.
- Tests run from the repo root with `PYTHONPATH=src/maze_bringup:src/maze_control python3 -m pytest <file> -v`.

## Review Focus

Things the spec implies that are most likely to give a wrong number without failing:

1. **Projection onto the route at U-turns.** Two channels 40 mm apart run side by side; a nearest-point projection jumps to the other channel and puts samples in the wrong segment. Expected: arc length never jumps forward by more than the ball could have moved. Test in Task 2 (`test_project_does_not_jump_across_a_u_turn`).
2. **NaN and lost samples.** `tilt_cmd_x` is NaN in the first rows of `states.csv` (before the controller publishes), and lost frames have NaN clearance. Expected: they are dropped from shares, not counted as "not on a limit". Test in Task 2 (`test_limit_share_ignores_nan`).
3. **After the goal.** Once the ball is in the pocket the board is levelled; those samples would count as a held spot and as calm command. Expected: every metric stops at the first sample within 12 mm (`done_radius`) of the goal. Test in Task 2 (`test_trim_at_goal`).
4. **Bag to run folder matching.** Bags are named by launch time, run folders by run start, and LQR L1 has 4 runs, MPC L2 has 4. Expected: a bag pairs with the run of the same controller, level and run number, and the extractor fails loudly if the times are more than 90 s apart or a pair is missing. Test in Task 1 (`test_match_refuses_far_times`).
5. **Uneven and damaged bags.** MPC L2 run 3 was reindexed and MPC L2 run 4 has no camera images. Expected: both still give `/board/tilt_cmd`; if one does not, that run's bag columns are empty and `COMPARISON.md` names it. Checked in Task 1 Step 6.

---

## File Structure

| File | Responsibility |
|---|---|
| `src/maze_bringup/scripts/stage5_figs/compare_extract.py` (create) | One-time: bags → `routes/<level>.csv` and `tilt_cmd/<ctrl>_<level>_<n>.csv` |
| `src/maze_bringup/scripts/stage5_figs/s5_compare.py` (create) | All metrics: route, projection, segments, limits, turns, command, lateral, solve |
| `src/maze_bringup/scripts/stage5_figs/compare_1209.py` (create) | Runs the metrics over the 20 runs; writes CSV tables and figures |
| `src/maze_bringup/scripts/stage5_figs/compare_history.py` (create) | Part 3: git history → change table skeleton, and its check |
| `src/maze_bringup/test/test_s5_compare.py`, `test_compare_extract.py`, `test_compare_history.py` (create) | Tests; each puts `scripts/stage5_figs` on `sys.path` |
| `docs/data/stage5_2026-12-09/compare/` (create) | `routes/`, `tilt_cmd/`, `part1_runs.csv`, `part1_segments.csv`, `part2_*.csv`, `part3_changes.csv`, `part3_before_after.csv`, `part3_params.yaml` |
| `docs/figures/stage5-compare/` (create) | PNGs for the slides |
| `docs/data/stage5_2026-12-09/COMPARISON.md` (create) | The findings |
| `src/maze_bringup/scripts/stage5_figs/README.md`, `.gitignore` (modify) | How to rebuild; ignore `bag/` |

---

### Task 1: Extract the route and the full-rate command from the bags

**Files:**
- Create: `src/maze_bringup/scripts/stage5_figs/compare_extract.py`
- Create: `docs/data/stage5_2026-12-09/compare/routes/{L1,L2}.csv`, `compare/tilt_cmd/<ctrl>_<level>_<n>.csv`
- Modify: `.gitignore` (add `bag/` under the `bags/` line)
- Test: `src/maze_bringup/test/test_compare_extract.py`

**Interfaces:**
- Produces:
  - `match_runs(bag_root: str, data_root: str) -> list[dict]`, one per run: `ctrl`, `level`, `n`, `bag` (dir), `run` (run_report dir). Bag `bag/20261209/<ctrl>_record/<level>_run<n>_<YYYYMMDD_HHMMSS>` pairs with `<data_root>/<ctrl>_record/*_robot_<ctrl>_record_<level>_<n>`. Raises `ValueError` if the run folder's time is not 0–90 s after the bag's, or if either side has no partner.
  - `routes/<level>.csv`: header `x,y`, metres, board frame; the first `/maze/path` message of that level's PID run 1 bag.
  - `tilt_cmd/<ctrl>_<level>_<n>.csv`: header `t,tilt_x,tilt_y`; `t` is the bag receive time in s (epoch), tilt in rad; every `/board/tilt_cmd` message.
  - CLI: `python3 compare_extract.py <bag_root> <data_root> <out_dir>`.

- [ ] **Step 1: Write the failing tests** (pure functions only; no rosbag2_py in tests)

```python
def test_match_pairs_by_controller_level_and_number(tmp_path):
    # bag L2_run1_20261209_170741 + run 20261209_170757_robot_pid_record_L2_1
    runs = ce.match_runs(str(bag_root), str(data_root))
    assert [(r["ctrl"], r["level"], r["n"]) for r in runs] == [("pid", "L2", 1)]

def test_match_refuses_far_times(tmp_path):
    # run folder 170957, bag 170741: 136 s apart
    with pytest.raises(ValueError, match="pid L2 1"):
        ce.match_runs(str(bag_root), str(data_root))

def test_match_refuses_a_bag_without_a_run(tmp_path):
    with pytest.raises(ValueError, match="no run folder"):
        ce.match_runs(str(bag_root), str(data_root))
```

- [ ] **Step 2: Run them, expect FAIL** (`ModuleNotFoundError: compare_extract`).
- [ ] **Step 3: Implement `match_runs` and the two writers.** Read bags with `rosbag2_py.SequentialReader` (storage `sqlite3`), imported inside the reading function so the tests import the module without ROS. `/board/tilt_cmd` is `maze_interfaces/BoardTilt` (`tilt_x`, `tilt_y`); `/maze/path` is `nav_msgs/Path`.
- [ ] **Step 4: Run the tests, expect PASS.**
- [ ] **Step 5: Run the extractor on the real bags.**

```bash
distrobox enter maze-sim -- bash -c 'source install/setup.bash && python3 src/maze_bringup/scripts/stage5_figs/compare_extract.py bag/20261209 docs/data/stage5_2026-12-09 docs/data/stage5_2026-12-09/compare'
```
Expected: 2 route files and 20 `tilt_cmd` files; the tool prints one line per run with the message count and mean rate (55–65 Hz).

- [ ] **Step 6: Check the route is a fair reference.** The extractor also prints, per run, the largest distance from that run's own first `/maze/path` to its level's route file. Expected: under 5 mm for every run. If a run is over, stop and report it: the single-route assumption of Task 2 does not hold for that run. Confirm MPC L2 runs 3 and 4 gave a `tilt_cmd` file.
- [ ] **Step 7: Commit** (`.gitignore`, the extractor, the test, `compare/routes`, `compare/tilt_cmd`).

---

### Task 2: Route, segments and the per-run numbers (Part 1 core)

**Files:**
- Create: `src/maze_bringup/scripts/stage5_figs/s5_compare.py`
- Test: `src/maze_bringup/test/test_s5_compare.py`

**Interfaces:**
- Consumes: `fs.load`, `fs.stalls`, `fs.wall_hits`; `maze_control.common.speed_profile.build_profile` / `speed_at` and `maze_control.common.path_tracker.PathTracker` (for the reference speed along the route); the route CSVs of Task 1.
- Produces (all lengths in mm and times in s unless named):
  - `SETTINGS: dict[str, dict]`, read from the three yaml files: `v_ref`, `v_turn`, `a_ref`, `corner_window`, `slow_dist`, `max_tilt`, `max_rate` per controller.
  - `resample(points, ds=1.0) -> np.ndarray` (N, 2): a polyline at `ds` mm spacing along its length.
  - `load_route(path) -> np.ndarray` (N, 2) mm: the CSV (metres) in mm, through `resample`.
  - `turn_positions(route, min_angle_deg=45.0, window=20.0) -> np.ndarray`: arc length of each turn, where the heading over `window` before and after differs by at least `min_angle_deg`.
  - `project(route, x, y, ahead=150.0, back=20.0) -> (s, lateral)`: arc length and signed lateral offset per sample. Each sample is searched only from `back` behind to `ahead` in front of the last one, as the controllers' tracker does.
  - `trim_at_goal(d, goal, radius=12.0) -> d`: every array cut at the first sample within `radius` of the goal.
  - `label_segments(d, s, turns, window=20.0, tmin=0.5) -> np.ndarray` of `"straight" | "turn" | "held"`: `held` inside any `fs.stalls(d, 10.0, tmin)` span, else `turn` within `window` of a turn, else `straight`.
  - `ref_speed(ctrl, route) -> (s, v)` mm/s: that controller's speed profile along the route, with the goal ramp, floored at 20 mm/s.
  - `ideal_time(ctrl, route) -> float`: integral of `ds / v` over `ref_speed`.
  - `along_speed(d, route, s) -> np.ndarray`: velocity along the route's tangent, mm/s.
  - `limit_share(u, limit, tol=0.01) -> float`: share of finite samples with `|u| >= (1 - tol) * limit`; NaN if none are finite.
  - `run_row(run_dir, ctrl, level, route, goal) -> dict` and `segment_rows(...) -> list[dict]`: the Part 1 numbers of the spec (time and share per segment type, median `along_speed / ref_speed`, cross-track mean / p95 / max, wall contacts and contact time, held spots and time held, 2 s stalls, time to goal, replans from `summary.yaml`, `ideal_time`, `time / ideal_time`).

- [ ] **Step 1: Write the failing tests**

```python
def test_turn_positions_of_an_L():
    route = sc.resample(np.array([[0, 0], [100, 0], [100, 80]]))
    assert np.allclose(sc.turn_positions(route), [100.0], atol=2.0)

def test_project_does_not_jump_across_a_u_turn():
    # out 200 mm along +x, 40 mm up, back 200 mm along -x; ball walks the first leg, 15 mm toward the second
    s, lat = sc.project(U, x=np.linspace(0, 190, 96), y=np.full(96, 15.0))
    assert np.all(np.diff(s) < 10.0) and s[-1] < 200.0 and np.allclose(lat, 15.0, atol=1.0)

def test_trim_at_goal():
    d = sc.trim_at_goal(run_reaching_goal_at_sample_300_then_resting_100_more, goal)
    assert len(d["t"]) == 301

def test_label_segments_held_wins_over_turn():
    # ball sits 1.0 s exactly at the turn
    assert set(lab[sitting]) == {"held"}

def test_limit_share_ignores_nan():
    u = np.array([np.nan, np.nan, 0.08, 0.0795, 0.01, -0.08])
    assert sc.limit_share(u, 0.08) == pytest.approx(3 / 4)

def test_ideal_time_of_a_straight_line():
    # 1 m straight, pid: v_ref 150 mm/s, ramp over the last 50 mm floored at 20 mm/s
    assert 6.6 < sc.ideal_time("pid", straight_1m) < 8.5

def test_settings_match_the_spec_table():
    assert [sc.SETTINGS[c]["v_ref"] for c in ("pid", "lqr", "mpc")] == [0.15, 0.10, 0.20]
    assert [sc.SETTINGS[c]["max_rate"] for c in ("pid", "lqr", "mpc")] == [0.4, 0.3, 0.3]
```

- [ ] **Step 2: Run them, expect FAIL.**
- [ ] **Step 3: Implement the functions above.**
- [ ] **Step 4: Run the tests, expect PASS.**
- [ ] **Step 5: Check against known numbers.** For `20261209_171305_robot_mpc_record_L2_1`, `run_row` must give time to goal 15.2 s, cross-track mean 5.0 mm and max 22.5 mm (from its `summary.yaml`), within 0.1 s and 0.2 mm. A larger gap means the trim or the "good" mask is wrong.
- [ ] **Step 6: Commit.**

---

### Task 3: The claim metrics T1–T7 and the constraint gate (Part 2 core)

**Files:**
- Modify: `src/maze_bringup/scripts/stage5_figs/s5_compare.py`
- Test: `src/maze_bringup/test/test_s5_compare.py`

**Interfaces:**
- Consumes: Task 2's `project`, `label_segments`, `along_speed`, `limit_share`, `SETTINGS`; the `tilt_cmd/*.csv` of Task 1; `mpc_solve.csv` in the MPC run folders (columns in `maze_bringup.metrics.MPC_SOLVE_COLUMNS`).
- Produces, each returning a dict or list of dicts ready for a CSV row:
  - `gate(d, cmd, ctrl)`: `tilt_limit_share` (either axis, from `states.csv`), `rate_limit_share` (either axis, from `cmd`; rate = difference between consecutive messages over their time difference), `n_cmd`.
  - `turn_stats(d, s, turns, ctrl)`, one row per turn — **T1**: `v_in` = along speed 20 mm before the turn, `v_in_over_v_turn`, `brake_dist` = how far before the turn the along speed first falls below 90 % of its median over the straight leading to it, `overshoot` = max cross-track in the 100 mm after the turn, `hits` = wall contacts within 20 mm before to 100 mm after.
  - `saturation_stats(d, ctrl)` — **T2**: `off_path_on_limit_share` = share of samples on the tilt limit with cross-track > 10 mm; `after_held_overshoot` = max cross-track in the 1 s after each held spot (median and max over spots).
  - `wall_stats(d, solve=None)` — **T3**: clearance median and 5th percentile, contacts, contact time; for MPC also share of solves with `slack_max_mm` > 0 and > 5, and median clearance when slack ≤ 5 against when > 5.
  - `command_stats(cmd)` — **T4**: step-to-step RMS in degrees per axis, share of power above 2 Hz (`scipy.signal.welch`, 2 s segments, after resampling to 60 Hz), reversals of `du/dt` per second.
  - `lateral_stats(d, lateral, labels)` — **T5**: on straights only, RMS of the lateral offset after removing its mean per straight, and its dominant frequency.
  - `solve_stats(solve)` — **T7**: `solve_ms` median / p95 / max, share over 12 ms, counts per mode (`maze_bringup.metrics.MPC_MODES`), max `n_fail`.
  - **T6** needs no new function: it is `time / ideal_time` and the straight-segment speed ratio and cross-track from Task 2.

- [ ] **Step 1: Write the failing tests**

```python
def test_gate_rate_share_of_a_ramp_at_the_limit():
    # 60 Hz command rising at exactly 0.3 rad/s for 0.2 s, then flat for 0.8 s
    g = sc.gate(d, cmd, "lqr"); assert g["rate_limit_share"] == pytest.approx(0.2, abs=0.03)

def test_turn_stats_overshoot_and_speed_in():
    # ball enters an L's turn at 80 mm/s and swings 12 mm wide
    r = sc.turn_stats(d, s, turns, "mpc")[0]
    assert r["v_in"] == pytest.approx(80, abs=3) and r["overshoot"] == pytest.approx(12, abs=1)
    assert r["v_in_over_v_turn"] == pytest.approx(1.0, abs=0.05)

def test_command_stats_of_a_slow_and_a_fast_sine():
    slow = sc.command_stats(sine(0.5)); fast = sc.command_stats(sine(6.0))
    assert slow["power_above_2hz"] < 0.05 and fast["power_above_2hz"] > 0.95

def test_lateral_stats_finds_a_1hz_weave():
    r = sc.lateral_stats(d, 3.0 * np.sin(2 * np.pi * 1.0 * d["t"]), all_straight)
    assert r["freq"] == pytest.approx(1.0, abs=0.25) and r["rms"] == pytest.approx(2.12, abs=0.2)

def test_solve_stats_counts_late_solves():
    r = sc.solve_stats(solve_with_3_of_100_over_12ms); assert r["over_budget_share"] == pytest.approx(0.03)

def test_wall_stats_without_solve_has_no_slack_keys():
    assert "slack_over_0_share" not in sc.wall_stats(d)
```

- [ ] **Step 2: Run them, expect FAIL.**
- [ ] **Step 3: Implement the functions.**
- [ ] **Step 4: Run the tests, expect PASS.**
- [ ] **Step 5: Commit.**

---

### Task 4: One script for the tables and figures

**Files:**
- Create: `src/maze_bringup/scripts/stage5_figs/compare_1209.py`
- Create: `docs/data/stage5_2026-12-09/compare/part1_runs.csv`, `part1_segments.csv`, `part2_gate.csv`, `part2_turns.csv`, `part2_runs.csv` (T2–T7, one row per run), `docs/figures/stage5-compare/*.png`
- Modify: `src/maze_bringup/scripts/stage5_figs/README.md` (a "Controller comparison, 2026-12-09" section with the commands)

**Interfaces:**
- Consumes: everything `s5_compare` produces; `fs.cad(repo, level)` for walls and goal; `fs.setup()`, `fs.CTRL`, `fs.board`.
- Produces: CLI `python3 compare_1209.py <repo> <data_root> <out_figs>`; tables go to `<data_root>/compare/`. Floats are written with 4 significant digits so a rerun gives the same bytes. With no `tilt_cmd/` folder it still writes Part 1 and leaves the bag columns empty.

Figures (existing style; colour = controller; one PNG each, 16:9, readable on a slide):
1. `settings.png`: the "settings were not equal" table as a figure.
2. `time_vs_ideal.png`: per level, time to goal and `time / ideal_time`, one dot per run.
3. `segments.png`: per level, time per segment type, stacked, one bar per controller (median run), runs as dots.
4. `speed_along_route.png`: per level, along speed over arc length against each controller's own reference speed, turns shaded.
5. `turns.png`: per level, `v_in_over_v_turn` against `overshoot`, one dot per turn and run.
6. `constraint_activity.png`: tilt-limit and rate-limit share per controller and level, one dot per run; MPC slack shares beside it, labelled "off the centre line, not a wall".
7. `command.png`: step RMS and power above 2 Hz per controller and level.

- [ ] **Step 1: Write the script.** No unit test: its logic is in `s5_compare`.
- [ ] **Step 2: Run it.**

```bash
mkdir -p docs/figures/stage5-compare
PYTHONPATH=src/maze_bringup:src/maze_control python3 src/maze_bringup/scripts/stage5_figs/compare_1209.py . docs/data/stage5_2026-12-09 docs/figures/stage5-compare
```
Expected: `part1_runs.csv` has 20 rows, all `end` = goal; 7 PNGs.

- [ ] **Step 3: Check it is reproducible.** Commit the tables, run the script again, then `git diff --exit-code docs/data/stage5_2026-12-09/compare`. Expected: no diff.
- [ ] **Step 4: Check the numbers against the first look in the spec.** Tilt-limit share should be near 6–14 % for MPC, 1–20 % for LQR, 10–26 % for PID; MPC slack > 0 in 72–98 % of solves. A large gap is a bug here or in the first look: find which before going on.
- [ ] **Step 5: Look at every figure.** Fix overlapping labels and anything unreadable at slide size.
- [ ] **Step 6: Commit.**

---

### Task 5: What it took to get there (Part 3)

**Files:**
- Create: `src/maze_bringup/scripts/stage5_figs/compare_history.py`
- Create: `docs/data/stage5_2026-12-09/compare/part3_changes.csv`, `part3_params.yaml`, `docs/figures/stage5-compare/changes.png`
- Test: `src/maze_bringup/test/test_compare_history.py`

**Interfaces:**
- Produces:
  - `commits(repo, since="2026-12-06", until="2026-12-10") -> list[dict]`: `git log --all --no-merges` over `src/maze_control/config/{pid,lqr,mpc}.yaml` and `src/maze_control/maze_control/{pid,lqr,mpc,common}`; fields `date`, `sha`, `subject`, `controllers` (from the paths touched; a `common` change counts for all three), `on_main` (bool), `branches`.
  - `python3 compare_history.py skeleton <repo> <csv>`: adds a row for every commit not yet in the CSV, with `class`, `kept`, `failed_without` and `note` empty. It never changes a filled row.
  - `python3 compare_history.py check <repo> <csv> <params.yaml>`: exit 1 with a list if a commit in range is missing, a `class` is not one of `model`, `general`, `case`, `shared`, a `kept` is not `main` or `dropped`, or a numeric parameter of the three yaml files is missing from `params.yaml`.
  - `part3_changes.csv` columns: `date, controller, sha, subject, class, kept, failed_without, note`. Rows without a commit are allowed (`sha` empty) for changes that exist only as a run folder or an uncommitted edit.
  - `part3_params.yaml`: per controller, every numeric parameter under one of `physical` (measured or model), `cost` (weights), `limit`, `threshold` (tuned on the robot or the sim to a situation), `plumbing` (rates, topics, timeouts).

Class rules (from the spec):
- `model`: a measured value corrected (delay, arm lag, friction).
- `general`: works anywhere on any maze (stall integrator, state-age predictor, done at goal).
- `case`: added for one place or one situation, with a threshold tuned to it. The config comment or commit text naming a place on the board is the evidence; quote it in `note`.
- `shared`: outside the controllers (planner corridors, exposure, board adjustment). Listed once, counted for no controller.

- [ ] **Step 1: Write the failing tests**

```python
def test_skeleton_keeps_filled_rows(tmp_repo):
    # CSV has sha abc with class "case"; skeleton adds sha def and leaves abc as it was
    assert rows["abc"]["class"] == "case" and rows["def"]["class"] == ""

def test_check_fails_on_a_missing_commit_and_a_bad_class(tmp_repo):
    assert ch.check(repo, csv, params) == ["missing commit def", "abc: class 'tweak' is not model/general/case/shared"]

def test_check_fails_on_an_unclassified_parameter(tmp_repo):
    assert "pid: kv not in part3_params.yaml" in ch.check(repo, csv, params)

def test_common_change_counts_for_all_three(tmp_repo):
    assert ch.commits(repo)[0]["controllers"] == ["pid", "lqr", "mpc"]
```

- [ ] **Step 2: Run them, expect FAIL.**
- [ ] **Step 3: Implement `commits`, `skeleton`, `check`.**
- [ ] **Step 4: Run the tests, expect PASS.**
- [ ] **Step 5: Build the skeleton and fill it in by reading.** For each row read the commit (`git show <sha>`), the config comments it adds, and the READMEs under `docs/data/stage5_2026-12-07`, `stage5_2026-12-08` and `stage5_2026-12-09`. Fill `class`, `kept` (`dropped` if it is not in main's HEAD config or code) and `failed_without` (the run folder that failed without it and where, or `none recorded`). Add the rows that have no commit: PID unstick (PR #93), `pid_smooth`, `pid_slow`, the uncommitted `max_tilt` edit behind `mpc_stall_tilt08`, and the `shared` rows (planner corridors, `exposure:=150`, the two board adjustments). Where the class is a judgement call, say why in `note`.
- [ ] **Step 6: Fill `part3_params.yaml`**, then run `check`. Expected: exit 0.
- [ ] **Step 7: Build the before/after table.** Add to `compare_history.py`:
  `python3 compare_history.py before_after <repo> <changes.csv> <out.csv>`. It reads two more columns of
  `part3_changes.csv`, `runs_before` and `runs_after` (run folder paths under `docs/data/stage5_2026-12-0[789]`,
  separated by `;`, filled by hand in Step 5 from the READMEs and the `notes:` commit in each `summary.yaml`),
  and writes `part3_before_after.csv`: per change and side, the number of runs, outcomes (`end` counts:
  goal / timeout / ctrl-c), time to goal of the goal runs, longest held spot with its position, cross-track
  mean and max, tilt-limit share (empty where `states.csv` has no tilt columns, as on 12-07), plus `day`
  and `board` (`12-07`, `12-08 before fix`, `12-08 after fix`, `12-09 first`, `12-09 second`, `12-09 record`,
  from the READMEs). Use `s5_compare.run_row`; a run that did not reach the goal is not trimmed at the goal.
  Tests in `test_compare_history.py`:

```python
def test_before_after_counts_outcomes(tmp_repo):
    # before: 2 timeout runs held 77 s and 54 s; after: 3 goal runs
    b, a = rows; assert b["outcomes"] == "timeout 2" and b["held_max_s"] == pytest.approx(77, abs=1)
    assert a["outcomes"] == "goal 3" and a["time_to_goal"] != ""

def test_before_after_without_tilt_columns_leaves_the_share_empty(tmp_repo):
    assert rows[0]["tilt_limit_share"] == ""

def test_run_row_of_a_timeout_run_is_not_trimmed(tmp_repo):
    assert row["end"] == "timeout" and row["duration"] == pytest.approx(90, abs=1)
```
  A row whose two sides have different `board` values gets `note` = "board changed too".
- [ ] **Step 7b: Draw `changes.png`** from the CSV: per controller, counts by class, split kept / dropped; next to it parameters by kind. Add the function to `compare_1209.py`.
- [ ] **Step 8: Commit.**

---

### Task 6: Write the findings

**Files:**
- Create: `docs/data/stage5_2026-12-09/COMPARISON.md`
- Modify: `docs/data/stage5_2026-12-09/README.md` (one line linking to it)

**Interfaces:**
- Consumes: every table and figure of Tasks 4 and 5. No number is typed from memory: each comes from a named CSV.

Verdict rules, fixed now. For a claim's metric, per level, take each controller's runs. "Better" is the direction the spec's "should show as" column gives.
- **holds**: on both levels MPC's worst run is better than the best run of LQR and of PID.
- **does not hold**: on at least one level another controller's worst run is better than MPC's best; **or** the ranges overlap and the medians are within 20 % of each other on both levels (no advantage of practical size).
- **cannot tell from this data**: anything else, and any claim whose metric needs data this set does not have.
- A claim with several metrics takes the weakest verdict among them, and the text says which metric decided.
- T7 is a claim against MPC: it "holds" if any run has more than 1 % of solves over 12 ms or any fallback.

Structure of `COMPARISON.md`:
1. **Summary for the talk** (half a page, written last): the answer to each of the three questions in two or three sentences, and the one table of verdicts.
2. **The runs and the settings**: the 20 runs, and the settings table with the sentence that time to goal partly measures the speed that was asked for.
3. **Part 1**: who is better where, by segment, raw and against `ideal_time`.
4. **Part 2**: first the gate (how often is a limit active), then T1–T7, each as: what theory says, the numbers, the verdict, and for "does not hold" which reason from the spec's last column the data supports, or that two reasons cannot be told apart. T3 must say the 0 mm corridors are a limit of the planner's corridors since 2026-11-19, not of MPC: the ball centre has 9 mm. T4 says it is scored from the command alone until `VIBRATION.md` exists.
5. **Part 3**: the change table, counts by class, the before/after table (with day and board state on every row, and "board changed too" where it applies), and whether "PID needed more case rules" is what the tables show.
6. **Limits of this analysis**: 3–4 runs per cell, unequal settings, no rate-limit data outside the bags, what a sim run with equal settings (spec, approach C) would settle.
7. **How to rebuild.**

- [ ] **Step 1: Write sections 2–7** from the tables, applying the verdict rules as written. Embed the figures with relative links.
- [ ] **Step 2: Write section 1.**
- [ ] **Step 3: Check every number.** For each number in the document, find it in its CSV. Check each verdict against the rule by hand for at least T1, T3 and T6.
- [ ] **Step 4: Check against the spec's anti-goals.** No p-value or "significant"; no number from another day in a performance table; no metric that differs from this plan without a note saying so.
- [ ] **Step 5: Run all the tests and `graphify update .`**

```bash
PYTHONPATH=src/maze_bringup:src/maze_control python3 -m pytest src/maze_bringup/test/test_s5_compare.py src/maze_bringup/test/test_compare_extract.py src/maze_bringup/test/test_compare_history.py -v
```
Expected: all pass.

- [ ] **Step 6: Commit.** Do not open a PR or merge unless Leo asks.
