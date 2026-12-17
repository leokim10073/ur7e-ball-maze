# Stage 5 robot tests, 2026-12-16: board vibration and the tilt_control filters

Level L1 on the board. `full_chain sim:=false controller:=none` ran in terminal A (camera, perception, tilt_control). Speed slider 100 %, checked before every run. No UR faults. Camera at about 60 fps (`/ball/state` 59.3 Hz, `/perception/board_pose` 62.5 Hz).

Bags (camera images, board_pose, tilt, joints, velocity commands) and overlay videos stay on the lab PC, under `bags/20261216/<folder>/`. The videos were made with `src/maze_bringup/scripts/bag_video.py`.

## Folders

| folder | what | code / settings |
|---|---|---|
| `vibration/` | Part 1: ball velocity noise at rest (60 s). Part 3: sine sweep, 19 runs, no ball. Its own README has the gain/phase, the free-ringing fits and the figures | main a672203; tilt_control without a notch |
| `vibration_rerun/` | x 8, 10, 12 Hz at 0.08 deg, notch off, with a bag (`bags/20261216/rerun_x_8_10_12_191029`): settles whether the 10-12 Hz ArUco tilt is real | `feat/tilt-notch-x-2026-12-16`@e938a11, notch off |
| `pid_notchoff/` | PID L1, runs 1-3, no filter | @e938a11, `notch_freq [0, 0]` |
| `pid_notchon/` | PID L1, run 1, one notch at 8 Hz | @e938a11, `notch_freq [8, 0]`, Q 2 |
| `pid_notch2/` | PID L1, run 1, two notches on x | @aed709b, `notch_x [7.5, 11.0]`, Q 1.5 |
| `pid_notch2_vel30/` | PID L1, runs 1-4: two notches plus a low-pass on the PID's ball velocity | @aed709b plus `pid.vel_tau 0.03` (uncommitted when run) |
| `pid_notch2_vel40/` | PID L1, run 1: as above with `pid.vel_tau 0.04` | as above |

Each PID run folder is a `run_report` folder (`summary.yaml`, `states.csv`); `logs/` holds the planner, PID, report and record logs. Started with `TAG=<tag> RECORD=1 ~/run_ctrl.sh pid L1 <n>` (`docker/lab_run_ctrl.sh`).

The tilt_control params were copies of `tilt_control_real.yaml` with only the notch keys changed.

## Measured

`ab_bands.txt` and `ab_bands_1hz.txt` (`scripts/notch_bands.py`, `scripts/notch_bands_fine.py`) give per-run RMS of tilt_x per band over the run window, in degrees.
- **ArUco** is the board tilt seen by the camera; **state** is the arm FK; **cmd** is the controller command.
- Also listed: the ArUco tilt_y RMS over 6-12 Hz.

| setting | runs | goal, time (s) | walls | ArUco x 6-12 Hz | ArUco y 6-12 Hz | FK x 6-12 Hz | cmd x 6-12 Hz |
|---|---|---|---|---|---|---|---|
| no filter | 3 | 3/3, 11.2-20.3 | 7-15 | 0.234-0.259 | 0.209-0.254 | 0.053-0.069 | 0.101-0.106 |
| notch 8 Hz, Q 2 | 1 | 1/1, 10.0 | 12 | 0.239 | 0.250 | 0.065 | 0.121 |
| notch 7.5 + 11 Hz, Q 1.5 | 1 | 1/1, 12.1 | 12 | 0.164 | 0.130 | 0.034 | 0.106 |
| **two notches + vel_tau 0.03** | 4 | 4/4, 12.3-17.7 | 10-22 | **0.115-0.170** | **0.105-0.140** | 0.029-0.037 | 0.086-0.100 |
| two notches + vel_tau 0.04 | 1 | 1/1, 18.3 | 22 | 0.132 | 0.096 | 0.026 | 0.076 |

**10-12 Hz rerun** (`scripts/rerun_pose.py` on the bag): board_pose rotation and translation in board axes at the drive frequency, plus the image motion of each ArUco marker.

| drive | rotation about board y / x / z (deg) | origin translation x / y / z (mm) |
|---|---|---|
| 8 Hz | 0.565 / 0.086 / 0.059 | 0.02 / 0.20 / 1.3 |
| 10 Hz | 0.42 / 0.46 / 0.28 | 0.20 / 0.98 / 0.72 |
| 12 Hz | 0.50 / 0.69 / 0.22 | 0.06 / 0.79 / 0.58 |

The marker motion:
- At 8 Hz, the two markers far from the gripper move 1.2-1.9 px and the two near it 0.2-0.3 px.
- At 10-12 Hz, all four move 0.6-2.6 px, with mixed phases.

Free ringing after the 8 Hz rerun gives f_n 7.54 Hz and zeta 0.041. That fit starts from a small amplitude (0.16 deg), so it is less reliable than the sweep's 8.1-8.2 Hz.

## Inferred

1. The board, not the arm joints, shakes. The x mode sits near 7.5-8.2 Hz with zeta about 0.03, and its frequency moves by about 0.5 Hz between sessions and with amplitude. Details are in `vibration/README.md`.
2. At 10-12 Hz the board really moves, but it twists about both in-plane axes rather than tilting cleanly about x. Translation misread as tilt is ruled out: the translation is under about 1 mm, and the marker motion is not uniform.
3. The single 8 Hz notch cut 7.5-10 Hz, but not the total: 10-12 Hz was untouched, and 6.5-7.5 Hz rose (waterbed effect).
4. Two notches plus vel_tau 0.03 halve the board's 6-12 Hz shake on both axes. Over 4 runs, mean ArUco x is 0.138 deg against 0.250, and y 0.119 against 0.237. FK and cmd drop too, and 1-5 Hz (ball control) stays normal. The user saw a clear improvement.
5. vel_tau 0.04 cut little more than 0.03. Its 22 walls are no worse than run 4 at 0.03 (also 22), so the wall count is mostly run-to-run variation.
6. What remains: with the command filtered, the board is still 4-7x the FK in 6.5-12 Hz, and the excess is largest in runs with more wall hits (run 4 at 0.03: 22 walls, ArUco x 7-8 Hz 0.122 deg against 0.07-0.09 in runs 1-3).
   - The likely cause: ball-wall impacts make the lightly damped board ring. Part of it may also be ArUco noise during motion.
   - A filter cannot remove this. Slower impacts (`v_ref`), or a stiffer or damped mount, would.

Not done: the notch filter check without a ball (skipped), LQR and MPC A/B, and the part 2 tap test.
