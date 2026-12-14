# Board Vibration Analysis Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Find out where the visible board shake in the 2026-12-09 robot runs comes from. PID, LQR and MPC all reach the goal, but the board visibly shakes. For each hypothesis below, decide whether the data supports it, rules it out, or cannot tell.

**Architecture:** A pure-numpy module, `maze_bringup/vibration.py`, computes per-signal metrics. Two thin readers feed it:
- the `run_report` folders (`states.csv`, 60 Hz, in git);
- the 12-09 bags (`/joint_states` ~500 Hz, `/board/tilt_cmd`, `/board/tilt_state`, `/perception/board_pose`), in `bag/20261209/`.

The joint velocities tilt_control sent are not in the bags. They are rebuilt by replaying the bag's `/joint_states` and `/board/tilt_cmd` into the real `tilt_control` node (Task 4). The phone videos from the side give the board's motion independently (Task 5).

A console tool, `vibration_report`, writes one table per run plus spectra plots. The findings go in `docs/data/stage5_2026-12-09/VIBRATION.md`, scored against the hypothesis table.

**Tech Stack:** Python 3.10, numpy, scipy.signal (welch), matplotlib, rosbag2_py (Humble, inside `maze-sim`), pytest.

**Spec:** The user's request of 2026-12-10, in this session: analyse the shake from the latest record logs, the 12-09 bags and the videos, and first define the directions and what each should show. There is no separate spec file. The hypothesis table below is the spec.

## Global Constraints

- Data: `docs/data/stage5_2026-12-09/{pid,lqr,mpc}_record/` (20 runs, all goal). The `pid_pr101*`, `lqr_stall2` and `mpc_*` folders from the same day are a second set.
- Signal rates:
  - `states.csv` is one row per ball state, ~59.3 Hz, so its Nyquist frequency is ~30 Hz.
  - The arm loop runs per joint state, ~500 Hz.
  - The ball controllers publish one `tilt_cmd` per ball state (`publish_on_state`, `rate_hz` 60).
- Limits: `max_tilt` 0.08 rad for all three controllers. `max_rate` is 0.4 (PID), 0.3 (LQR) and the MPC hard constraint. tilt_control's hard limits are 0.087 rad and 0.5 rad/s.
- tilt_control (`tilt_control_real.yaml`):
  - gains: `k_pos` = `k_rot` = 20 /s, so the inner-loop bandwidth is ≈ 3.2 Hz;
  - reference: `smoothing_tau` 0.012 s, `feedforward_tau` 0.008 s, `max_accel` 8 rad/s²;
  - `feedback_position_tau` 0.02 s.
- Bags and videos are on this machine, **not in git** (7.8 GB). Add `bag/` to `.gitignore` in Task 1's commit: it is not ignored now, unlike `bags/`. The folder holds:
  - `bag/20261209/<ctrl>_record/<level>_run<n>_<time>/` (sqlite3 bags) and `<...>.mp4` overlay videos (1280×720, ~59 fps, from the camera above);
  - `bag/Test Video-20261210T073204Z-1-001/Test Video/{L1,L2}/{PID,LQR,MPC}_{1,2,3}.mov`: phone videos from the side, 1920×1080, ~60 fps. Their `creation_time` is UTC; for example `PID_1.mov` at 01:07:35Z is 17:07:35 local, 6 s before the PID L2 run 1 bag.
- Each bag has `/joint_states` (~500 Hz, with velocities), `/board/tilt_cmd`, `/board/tilt_state`, `/ball/state`, `/perception/board_pose`, `/maze/path` and the compressed camera images. Not recorded:
  - `/forward_velocity_controller/commands` (the joint velocities tilt_control sends): Task 4 rebuilds them;
  - `/speed_scaling_state_broadcaster/speed_scaling`: the run script set it to 100 %.
  - Known gaps: the MPC L2 run 3 bag was reindexed, and the MPC L2 run 4 bag has no camera images.
- `tilt_control` and `tilt_control_real.yaml` have not changed between the runs' commit (`a7ca002`) and main, so the current build replays the same node.
- No MuJoCo runs in parallel with anything else (they slow MPC ~3×). This plan needs no sim.
- Code, docs and commit text in short, plain English. No Claude attribution.

## Hypotheses: what each predicts

Bands used below:
- **L** 0.3–2 Hz: ball-loop rocking.
- **M** 2–8 Hz: around the arm loop's bandwidth.
- **H** 8–30 Hz: above anything the ball loop should command.

"Still" means `|v| < 0.01 m/s` for at least 0.5 s.

| # | Hypothesis | Where it starts | What the data should show if true | What rules it out |
|---|---|---|---|---|
| H1 | Measurement noise in the ball state goes through the controller into `tilt_cmd` | KF velocity → `kd`/`kv`/LQR K/MPC | Most of `tilt_cmd`'s non-L power is in H. `tilt_cmd` jitter stays while the ball is still. Its size follows the velocity gain: PID `kd`+`kv` > LQR > MPC (`r_du` 2e4). `vx,vy` H power correlates with `tilt_cmd` H power. | `tilt_cmd` H power small (step-to-step RMS < 0.05°) |
| H2 | Rate- or tilt-limit chatter | ball controller saturating | Long stretches at ±`max_tilt` or at `max_rate`, and sign flips of d`tilt_cmd`/dt at 2–8 Hz (a triangle wave). Mostly in corners and stall spots. Strongest in the MPC (53→33 % at the rate limit in sim). | < 5 % of samples at a limit, no triangle segments |
| H3 | Closed-loop limit cycle (latency 25–37 ms + `delay` 0.06 model) | ball loop as a whole | A peak in L (or low M) that shows in `tilt_cmd`, `tilt_state` **and** cross-track at the same frequency, with ball lagging tilt by ~90° or more. Present while tracking a straight segment. Frequency differs between controllers. | no shared peak between `tilt_cmd` and cross-track |
| H4 | 60 Hz staircase reference (zero-order hold) | `tilt_cmd` at 60 Hz into a 500 Hz arm loop | In the bag, joint velocities have a line at 60 Hz (and harmonics) that is the same for all controllers and present with a constant command. `tilt_state` (FK, 500 Hz) has a 60 Hz ripple. Not visible in `states.csv` (aliased). | no 60 Hz line in `/joint_states` velocity |
| H5 | Inner arm loop or mechanics: the board/gripper flexes, or the arm loop rings | tilt_control gains, DLS, grip compliance | `tilt_state` (FK) is smooth, but the camera's board pose (`/perception/board_pose`) oscillates relative to it in M or H. The ringing shows after `tilt_cmd` steps (as in the `tilt_probe` step response). It is the same for all three controllers. | camera minus FK tilt within 4× the camera's own still-board noise in M and H |
| H6 | Uneven `tilt_cmd` timing (gaps, bunching) | ball state timing, DDS | `tilt_cmd` inter-arrival times spread out (p99 > 25 ms or bursts < 5 ms), and rate spikes in `tilt_state` right after gaps. | inter-arrival 16.7 ± 3 ms with no outliers |
| H7 | Replans make the reference jump | planner (22 replans per run) | Steps in `tilt_cmd` (> 0.5° in one sample) line up with changes in `plan`, within 2 samples, more often than chance. | jumps not tied to `plan` changes |

What the videos add:
- Count how often the board shakes visibly (Hz, by eye or by frame differencing on the board edge).
- Mark the times: is it always, at the start, in corners, or while stalled?

Matching the visible frequency against the table:
- under 2 Hz → H3 or H2;
- 5–15 Hz → H1, H5 or H6;
- a fine buzz → H4.

## Review Focus

- `states.csv` rows with `nan` tilt (before the first command) must be dropped, not counted as zero; otherwise every run gets a fake step at the start.
- `states.csv` is sampled unevenly (one row per ball state). Welch on raw rows treats it as uniform. Resample onto a 60 Hz grid from `t` before any spectrum, and report how many gaps over 25 ms were filled.
- A run shorter than a Welch window (8–11 s runs, `nperseg` 256 at 60 Hz ≈ 4.3 s) must still give a result: at least 2 segments, else a warning and no PSD.
- Degrees vs radians: the CSV and the topics are in rad. The report prints degrees, and the band-power units must say which.
- Bag timestamps: use the message header stamp for `/joint_states`, but receive time for `/board/tilt_cmd` (BoardTilt's stamp may be the ball stamp). Mixing them shifts the H7 and H6 alignment.

---

### Task 1: Metrics on one signal (`vibration.py`)

**Files:**
- Create: `src/maze_bringup/maze_bringup/vibration.py`
- Test: `src/maze_bringup/test/test_vibration.py`

**Interfaces:**
- Produces:
  - `resample(t: np.ndarray, y: np.ndarray, fs: float) -> tuple[np.ndarray, np.ndarray, int]` returns (grid t, y on grid, number of gaps > 1.5/fs). It drops non-finite samples first.
  - `band_power(y: np.ndarray, fs: float, bands: dict[str, tuple[float, float]]) -> dict[str, float]` uses Welch, `nperseg = min(256, len(y)//2)`, mean removed. It raises `ValueError` if `len(y) < 2*16`.
  - `peak_freq(y, fs, lo: float, hi: float) -> float`
  - `step_rms(y) -> float`: RMS of the first difference.
  - `sign_flip_rate(y, fs) -> float`: sign changes of the first difference per second, ignoring |dy| below 1e-6.
  - `at_limit_fraction(y, limit: float, tol: float = 1e-3) -> float`
  - `jumps_near(y: np.ndarray, events: np.ndarray, thresh: float, window: int) -> tuple[int, int]` returns (jumps within `window` samples of an event, all jumps).
  - `BANDS = {"L": (0.3, 2.0), "M": (2.0, 8.0), "H": (8.0, 30.0)}`.

- [ ] **Step 1: Write the failing tests**

```python
def test_band_power_finds_the_band_of_a_sine():
    fs = 60.0; t = np.arange(0, 20, 1/fs)
    p = band_power(np.sin(2*np.pi*12*t), fs, BANDS)
    assert p["H"] > 50 * (p["L"] + p["M"])

def test_peak_freq_of_a_1hz_sine():
    fs = 60.0; t = np.arange(0, 20, 1/fs)
    assert abs(peak_freq(np.sin(2*np.pi*1.0*t), fs, 0.3, 8.0) - 1.0) < 0.15

def test_resample_drops_nan_and_counts_gaps():
    t = np.r_[np.arange(0, 1, 1/60), np.arange(1.2, 2, 1/60)]
    y = np.ones_like(t); y[0] = np.nan
    tg, yg, gaps = resample(t, y, 60.0)
    assert np.all(np.isfinite(yg)) and gaps == 1 and abs(tg[1]-tg[0] - 1/60) < 1e-9

def test_sign_flip_rate_of_a_triangle():
    fs = 60.0; t = np.arange(0, 10, 1/fs)
    tri = np.abs(((t*4) % 2) - 1)            # 4 Hz triangle: 8 flips/s
    assert 7 <= sign_flip_rate(tri, fs) <= 9

def test_at_limit_fraction():
    assert at_limit_fraction(np.r_[np.full(30, 0.08), np.zeros(70)], 0.08) == 0.3

def test_jumps_near_events():
    y = np.zeros(100); y[50:] = 0.02; y[80:] = 0.0
    assert jumps_near(y, np.array([49]), thresh=0.01, window=2) == (1, 2)

def test_band_power_too_short_raises():
    with pytest.raises(ValueError):
        band_power(np.zeros(20), 60.0, BANDS)
```

- [ ] **Step 2: Run them and watch them fail**

Run: `cd /tmp && PYTHONPATH=<repo>/src/maze_bringup python3 -m pytest <repo>/src/maze_bringup/test/test_vibration.py -q` (inside `maze-sim`)
Expected: FAIL, `ModuleNotFoundError: maze_bringup.vibration`.

- [ ] **Step 3: Implement the functions in `vibration.py`**

Use `scipy.signal.welch` (window `hann`, `detrend="constant"`) and integrate the PSD over each band with `np.trapz`. `resample` uses `np.interp` on a uniform grid from `t[0]` to `t[-1]`.

- [ ] **Step 4: Run the tests and watch them pass**

Same command. Expected: 7 passed.

- [ ] **Step 5: Commit**

`[analysis] vibration.py: band power, peak, step RMS, sign flips, limit share, event-aligned jumps`

### Task 2: Per-run report from `states.csv` (H1, H2, H3, H6 from the 60 Hz data, H7)

**Files:**
- Create: `src/maze_bringup/maze_bringup/vibration_report.py`
- Modify: `src/maze_bringup/setup.py` (add `vibration_report = maze_bringup.vibration_report:main`)
- Test: `src/maze_bringup/test/test_vibration_report.py`

**Interfaces:**
- Consumes: Task 1's functions and `BANDS`.
- Produces:
  - `run_metrics(states_csv: Path, max_tilt: float = 0.08) -> dict[str, float]`. Keys, per axis `x`/`y`:
    - `cmd_{L,M,H}_deg2`, `state_{L,M,H}_deg2`, `cmd_H_share`;
    - `cmd_step_rms_deg`, `cmd_step_rms_still_deg`;
    - `cmd_flip_hz`, `cmd_at_limit`, `ct_peak_hz`, `cmd_peak_hz`;
    - `jumps_at_replan`, `jumps_total`;
    - `dt_p50_ms`, `dt_p99_ms`, `gaps`.
  - `main()`: `vibration_report <dir>... [--out <dir>]` finds every `states.csv` below the given dirs and writes `vibration.csv` (one row per run, plus `controller` and `level` from `summary.yaml`) and one `<run>_psd.png` per run (`tilt_cmd`, `tilt_state` and cross-track PSDs on one plot, log-y, with the bands shaded).

- [ ] **Step 1: Write the failing tests** with a synthetic `states.csv` written to `tmp_path`:
  - `test_run_metrics_sees_12hz_jitter_on_cmd_x`: a 12 Hz, 0.2° sine on `tilt_cmd_x` over a slow ramp; assert `cmd_H_share_x > 0.5` and `cmd_step_rms_deg_x > 0.05`.
  - `test_run_metrics_counts_replan_jumps`: `plan` goes 1→2 at row 300, where `tilt_cmd_x` jumps 1°; assert `jumps_at_replan_x == 1`.
  - `test_run_metrics_ignores_leading_nan`: the first 10 rows have `nan` tilt; assert `cmd_step_rms_deg_x` is the same as without those rows (to 1e-9).
  - `test_main_writes_csv_and_png`: two run folders, each with `states.csv` and `summary.yaml`; assert `vibration.csv` has 2 rows and 2 PNGs exist.
- [ ] **Step 2: Run them and watch them fail.** Expected: `ModuleNotFoundError: maze_bringup.vibration_report`.
- [ ] **Step 3: Implement it.**
  - Still mask: `hypot(vx, vy) < 0.01` for ≥ 30 consecutive rows.
  - Jump threshold: 0.5° = 0.00873 rad, window 2 samples.
  - Resample every signal to 60 Hz before any spectrum.
- [ ] **Step 4: Run the tests and watch them pass.** Expected: 4 passed, plus Task 1's 7.
- [ ] **Step 5: Run it on the real data.**
  - Run: `vibration_report docs/data/stage5_2026-12-09/{pid,lqr,mpc}_record --out /tmp/vib_record`
  - Expected: 20 rows, 20 PNGs, no warnings except the known short-run ones.
- [ ] **Step 6: Commit**: `[analysis] vibration_report: per-run vibration table and spectra from states.csv`

### Task 3: Bag reader (H4, H5, H6 at full rate)

**Files:**
- Create: `src/maze_bringup/maze_bringup/bag_vibration.py`
- Modify: `src/maze_bringup/setup.py` (add `bag_vibration = maze_bringup.bag_vibration:main`)
- Test: `src/maze_bringup/test/test_bag_vibration.py`

**Interfaces:**
- Consumes: Task 1's functions.
- Produces:
  - `read_bag(path: Path, topics: list[str]) -> dict[str, dict[str, np.ndarray]]`. Per topic it gives `t` (header stamp; receive time for BoardTilt), plus:
    - `/joint_states`: `q` (N×6), `qd` (N×6);
    - BoardTilt: `x`, `y`;
    - `/perception/board_pose`: roll and pitch in rad (from its quaternion).
  - `bag_metrics(path: Path) -> dict[str, float]` gives:
    - `qd_line_60hz` (PSD at 60 ± 1 Hz over the median PSD from 40–90 Hz, max over joints);
    - `tilt_state_M_deg2`, `tilt_state_H_deg2` at the joint-state rate;
    - `cam_minus_fk_{M,H}_deg2` (camera board tilt minus FK tilt, resampled to 60 Hz);
    - `cmd_dt_p99_ms`, `cmd_bursts` (inter-arrival < 5 ms).
  - `main()`: `bag_vibration <bag dir>... --out <dir>` writes `bag_vibration.csv` plus a PSD plot of `qd` per bag.
- [ ] **Step 1: Write the failing tests.** Write a tiny bag in `tmp_path` with `rosbag2_py.SequentialWriter` (sqlite3):
  - 2 s of `/joint_states` at 500 Hz, where joint 0's velocity carries a 60 Hz sine;
  - `/board/tilt_cmd` at 60 Hz.

  Then:
  - `test_read_bag_shapes`: `qd.shape == (1000, 6)`.
  - `test_bag_metrics_sees_60hz_line`: `qd_line_60hz > 10`.
  - `test_bag_metrics_without_board_pose`: the bag has no `/perception/board_pose`; assert the `cam_minus_fk_*` keys are `nan` and no exception.
- [ ] **Step 2: Run them and watch them fail** (`ModuleNotFoundError`).
- [ ] **Step 3: Implement it** with `rosbag2_py.SequentialReader` and `rclpy.serialization.deserialize_message`. FK tilt comes from the recorded `/board/tilt_state`; don't recompute it.
  - `/perception/board_pose` is a `PoseStamped` in the camera frame, from both trackers, as a raw per-frame marker fit with no smoothing.
  - Its tilt has a fixed offset from FK, so subtract each signal's mean before differencing.
  - Report the camera tilt's own noise floor as `cam_noise_{M,H}_deg2`, taken from the still stretch before the first `tilt_cmd`. H5 only counts if `cam_minus_fk` is well above that floor (×4).
- [ ] **Step 4: Run the tests and watch them pass.** Expected: 3 passed.
- [ ] **Step 5: Run it on the bags.**
  - Run: `bag_vibration bag/20261209/*_record/*/ --out /tmp/vib_bag`
  - Expected: one row per bag. MPC L2 run 4 has `nan` for `cam_*` (it has no images).
- [ ] **Step 6: Commit**: `[analysis] bag_vibration: joint-rate spectra, camera vs FK tilt, command timing`

### Task 4: Rebuild the joint velocity commands by replaying tilt_control

The bag has tilt_control's inputs but not its output. tilt_control is deterministic given its inputs:
- `/joint_states`
- `/board/tilt_cmd`
- speed scaling at 100 %
- its params

Replaying the bag into the real node, at real speed, gives back the commands it sent. Check the result against the measured joint velocities: the UR follows its velocity command within a few ms.

**Files:**
- Create: `src/maze_arm_control/scripts/fake_controller_manager.py`
  - `/controller_manager/list_controllers` and `/controller_manager/switch_controller` services; the switch always succeeds;
  - `/speed_scaling_state_broadcaster/speed_scaling` at 100.0, 50 Hz.
- Create: `src/maze_arm_control/scripts/replay_tilt_control.sh`. It takes `<bag dir> <out dir>` and:
  1. runs everything with `ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1`;
  2. starts the fake controller manager;
  3. starts `tilt_control` with `params_file:=tilt_control_real.yaml`;
  4. records `/forward_velocity_controller/commands` and `/tilt_control/phase`;
  5. plays the bag with `--topics /joint_states /board/tilt_cmd`;
  6. stops everything when the play ends.
- Create: `src/maze_bringup/maze_bringup/replay_check.py` (`replay_check <original bag> <replay bag>`). It computes, per joint:
  - `corr` (replayed command vs measured `qd`, both resampled to 500 Hz);
  - `lag_ms` (from the peak of the cross-correlation);
  - `rms_err`.
- Modify: `src/maze_arm_control/CMakeLists.txt` (install both scripts), `src/maze_bringup/setup.py` (entry point).
- Modify: `src/maze_perception/scripts/record.sh:20`. Add `/forward_velocity_controller/commands` and `/speed_scaling_state_broadcaster/speed_scaling` to the optional topics, so future bags have them directly.
- Test: `src/maze_bringup/test/test_replay_check.py`, and `src/maze_perception/test/test_record_sh.py` (stubbed `ros2`).

- [ ] **Step 1: Write the failing tests.**
  - `test_replay_check_finds_a_5ms_lag`: two written bags (500 Hz, joint 0 = a 2 Hz sine, the second shifted 5 ms); assert `|lag_ms - 5| < 2.5` and `corr > 0.99`.
  - `test_record_includes_velocity_commands_when_present`: the stub `ros2 topic list` lists both new topics; assert both are in the `ros2 bag record` args. When they are absent, they are not in the args.
- [ ] **Step 2: Run them and watch them fail.**
- [ ] **Step 3: Implement the fake manager, the replay script, `replay_check`, and the `record.sh` change.**
  - The replayed tilt_control must pass its home check: the first joint states in each bag are at home, because the run started there.
  - Its log must show `running` before the first `tilt_cmd`. If the bag's first `tilt_cmd` comes sooner than ~1 s in, play `/joint_states` alone for 2 s first.
- [ ] **Step 4: Run the tests and watch them pass.**
- [ ] **Step 5: Replay PID L2 run 1, then check it.**
  - Run: `replay_tilt_control.sh bag/20261209/pid_record/L2_run1_20261209_170741 /tmp/replay_pid_L2_1 && replay_check bag/20261209/pid_record/L2_run1_20261209_170741 /tmp/replay_pid_L2_1`
  - Expected: `corr` > 0.9 on the joints that move (shoulder lift, elbow, wrists), and `lag_ms` within 0–20.
  - If this fails, the rebuilt commands are not trustworthy. Stop and report why (timing, watchdog stops, home check) before going on.
- [ ] **Step 6: Replay one L2 and one L1 run per controller** (6 replays, one at a time, ~20 s each). Run `bag_vibration` on the replays, which reports `cmd_qd_{M,H}` and the 60 Hz line of the commands.
  - **This answers the direct question: is there high-frequency content in the command tilt_control sends?**
- [ ] **Step 7: Commit**: `[analysis] replay tilt_control on a bag to rebuild its joint velocity commands; record.sh records them from now on`

### Task 5: Video check and findings

**Files:**
- Create: `docs/data/stage5_2026-12-09/VIBRATION.md`
- Create: `docs/data/stage5_2026-12-09/vibration/` (`vibration.csv`, `bag_vibration.csv`, 6 chosen PNGs: one L2 run per controller from each tool)

- [ ] **Step 1: Measure the side videos.**
  - Write `src/maze_bringup/maze_bringup/video_shake.py` (`video_shake <mov> --roi x,y,w,h`). It tracks the board's front edge in the ROI (its vertical position per frame, from the row of maximum gradient) and writes its PSD and band power.
  - Test it on a synthetic video of a bar moving at 6 Hz: `peak_freq` must be 6 ± 0.3.
  - Run it on all 18 `.mov` files, picking the ROI once per level.
  - Align each video to its bag with `creation_time` (UTC → local) and the run start.

  For each video, also write down by eye:
  - when the shake is visible (seconds from the start);
  - where on the route it happens;
  - its rough frequency (count the swings over 2 s);
  - whether the board flexes against the gripper or the whole arm moves.
- [ ] **Step 2: Score each of H1–H7** as *supported*, *ruled out* or *can't tell (needs X)*, quoting the metric and its value from the two CSVs. Keep two lists apart: what was measured, and what was inferred.
- [ ] **Step 3: Pick the next experiment** for the top one or two hypotheses. Examples:
  - H1: raise the KF `measurement` noise, or low-pass `tilt_cmd` at 5 Hz, then rerun one L2 run per controller;
  - H4: interpolate `tilt_cmd` in tilt_control (`filter_position: true`);
  - H5: a `tilt_probe` step with the camera recording.
- [ ] **Step 4: Commit** the doc and the CSVs: `[docs] stage 5 2026-12-09: board vibration analysis`

---

## Order and what can start now

All the data is here. Order: Task 1 → 2 → 3 → 4 → 5. Task 4 Step 5 is the gate for any claim about the commands tilt_control sent.

Run in `maze-sim` with `PYTHONPATH` including `/home/leo/.local/lib/python3.10/site-packages`. Run pytest from `/tmp` (the `launch/` folder shadows `launch`). Use a branch such as `analysis/board-vibration-2026-12-10`.
