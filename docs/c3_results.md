# C3 controller comparison: MuJoCo, L1 and L2 (#8, #49)

50 runs per controller, 2026-11-30, `ROS_DOMAIN_ID` 71. PID, `lqr_sim.yaml` and MPC at commit `2d850a1` (main `2aeaed9` + the harness); `lqr.yaml` at `6275600` (same code, results doc only).

```bash
ros2 run maze_bringup batch_sim --controllers pid lqr mpc --runs 50 --seed 1 --jitter-mm 3 \
    --out runs/c3_L1_50 --mpc-pythonpath <casadi site-packages>
ros2 run maze_bringup batch_sim --controllers lqr --runs 50 --seed 1 --jitter-mm 3 \
    --config lqr=src/maze_control/config/lqr.yaml --out runs/c3_L1_50_lqr58
ros2 run maze_bringup batch_summary runs/c3_L1_50 runs/c3_L1_50_lqr58 --out runs/c3_L1_50_all
```

- Full chain in the sim: camera → perception → CAD map → planner → controller → `tilt_control`, ball state from perception (not ground truth).
- Ball start: `ball.start` (-120, 120) mm plus a random offset in a 3 mm disc (run 0: none); the same 50 offsets (seed 1) for every row.
- A run ends at the goal or after 60 s of sim time. Planner and controller restart for every run.
- Configs: `pid.yaml`; `lqr.yaml` (the #58 moving reference, the default on the robot); `lqr_sim.yaml` (the **old** sim-only tuning without #58 that `full_chain` picked in the sim then; since removed, last on main `2aeaed9`); `mpc.yaml` (`r_du` 2e4, #59).
- Wall hits: contacts within 0.5 mm of a CAD wall, from the sim's true ball pose ("sim truth") and from `/ball/state` ("perception", the only one the robot has).

| Platform | Level | Controller | Config | Goal / runs | Time mean ± std (s) | Time median (s) | Wall hits / run, sim truth | Wall hits / run, perception | Max corridor excursion (mm) | Max tilt cmd (°) | Replans / run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| sim | L1 | pid | pid.yaml | 29 / 50 (58%) | 8.21 ± 1.22 | 7.90 | 1.3 ± 0.7 | 1.3 ± 0.7 | 4.5 | 3.6 | 1.7 |
| sim | L1 | lqr | lqr.yaml (#58) | 50 / 50 (100%) | 8.27 ± 0.45 | 8.15 | 1.1 ± 0.9 | 1.0 ± 0.8 | 5.4 | 4.4 | 1.8 |
| sim | L1 | lqr | lqr_sim.yaml (old) | 50 / 50 (100%) | 10.78 ± 1.04 | 10.67 | 10.0 ± 3.5 | 8.4 ± 3.3 | 19.7 | 4.6 | 7.0 |
| sim | L1 | mpc | mpc.yaml | 50 / 50 (100%) | 8.55 ± 1.09 | 8.39 | 4.0 ± 3.2 | 3.2 ± 2.7 | 9.6 | 4.6 | 2.7 |

![comparison](figures/c3_L1_sim_comparison.png)

## Notes

- **LQR with `lqr.yaml` (#58)** is the most consistent: 50 / 50, 8.3 ± 0.45 s, 1.1 wall contacts per run, 5.4 mm max corridor excursion. The old `lqr_sim.yaml` is 2.5 s slower with 9× the wall contacts. `full_chain` and `batch_sim` now run `lqr.yaml` in the sim too.
- **MPC**: 50 / 50, 8.6 s, 4 wall contacts per run, the widest spread in time.
- **PID fails 21 / 50, all the same way**: at the U-turn around the tip of the wall at y = 48 mm (tip at (99, 51) mm), the ball comes in low (y ≈ 65 mm at x = 60–80 mm), the 5 cm look-ahead target is already past the turn, and the tilt points through the wall tip. The ball rests on the tip until the 60 s timeout. Runs that come in higher (y ≳ 68 mm) swing around it; past that turn PID is the fastest (median 7.9 s). Even from one fixed start PID passes only 4 / 10 (below), so it sits on the edge there. A shorter look-ahead or a target that doesn't cut through walls might fix it (untested, not in #8).
- **Level hold before a run.** From the reset until the controller publishes, the runner sends a level `/board/tilt_cmd` at 50 Hz. Without it the board sags ~0.5° in those few seconds (the sim's velocity controller doesn't hold the arm), and the ball rolls ~20 mm from its start to (-100, 128.5) mm against the top wall before control starts. The robot's arm holds its pose, so the hold is closer to the robot.
- **A/B, PID, nominal start, 10 runs each:** with the hold 4 / 10 (7.89 s); without it 10 / 10 (7.68 s). Without the hold every run starts from the wall at (-100, 128.5) mm and comes into the U-turn at y ≈ 70–72 mm, high enough to clear the tip. So the earlier single PID runs (7.7 s in #67) passed because of the pre-run roll, not because PID handles that turn; `real_robot_test_plan.md` already noted one PID run stuck for 60 s.
- Robot runs: same table, see the end of stage 5.2 in [real_robot_test_plan.md](real_robot_test_plan.md).

## PID look-ahead (2026-12-03)

Same 50 start offsets and level hold as above. The 5 cm look-ahead puts the target past the wall tip at the U-turn, so the first step is a shorter one; the last row also has the integrator fix (`i_zone` as a distance to the target, not per axis: with a 3 cm lead along a diagonal one axis fell inside the zone and integrated the lead, 11 mm off a straight line offline). Offline robustness is the `ball_sim` L and U paths with a 120 ms lag, 100 ms delay and noise.

| Look-ahead | kp / kd | `i_zone` | Goal / runs | Time mean ± std (s) | Wall hits / run, sim truth | Replans / run | Offline 120 + 100 ms |
|---|---|---|---|---|---|---|---|
| 5 cm (old `pid.yaml`) | 1.4 / 0.55 | per axis | 29 / 50 | 8.21 ± 1.22 | 1.3 | 1.7 | tracks |
| 4 cm | 1.4 / 0.55 | per axis | 43 / 50 | 13.99 ± 10.65 | 0.9 | 1.5 | tracks |
| 3 cm | 1.4 / 0.55 | per axis | 50 / 50 | 13.52 ± 0.34 | 1.3 | 1.8 | tracks |
| 2 cm | 1.4 / 0.55 | per axis | 50 / 50 | 17.12 ± 0.51 | 0.9 | 2.1 | not run |
| 3 cm | 2.3 / 0.70 | per axis | 50 / 50 | 9.68 ± 0.29 | 0.6 | 0.7 | diverges |
| **3 cm (new `pid.yaml`)** | **1.4 / 0.55** | **distance** | **50 / 50** | **13.74 ± 0.14** | **0.1** | **0.4** | **tracks** |

- `pid.yaml` now uses 3 cm, kp 1.4 and the distance `i_zone`: no stuck runs and the fewest wall contacts of any controller here, but ~5 s slower than LQR and MPC.
- kp 2.3 / kd 0.70 is fast on MuJoCo's ~10 ms arm but every kp above 1.4 tried (1.8, 2.0, 2.3) diverges offline at 120 + 100 ms. Revisit once the robot's latency is measured (test plan 1.6).
- At 4 cm some runs still sit on the tip for a while before they get free (the 10.6 s spread).

## L2 (2026-12-03)

50 runs per controller on the Level 2 maze (#68), same method as L1: full chain, seed 1, 3 mm start jitter, level hold, `ROS_DOMAIN_ID` 73. Code: #68 + #70 merged locally; the 3 cm PID row also has `feat/pid-lookahead` (a9674cd). Ball start (-123.4, 123.4) mm, goal hole (-41.1, 41.1) mm r 17 mm, CAD map `cad:L2` (13 walls), all checked in a 1-run smoke test per controller. The path is about 3× as long as L1's, so the timeout is **90 s** of sim time (60 s on L1).

```bash
ros2 run maze_bringup batch_sim --level L2 --controllers pid lqr mpc --runs 50 --seed 1 --jitter-mm 3 --timeout 90 \
    --config lqr=src/maze_control/config/lqr.yaml --mpc-pythonpath <casadi site-packages> --out runs/c3_L2_50
# after merging feat/pid-lookahead and rebuilding maze_control:
ros2 run maze_bringup batch_sim --level L2 --controllers pid --runs 50 --seed 1 --jitter-mm 3 --timeout 90 \
    --out runs/c3_L2_50_pid3cm
```

| Platform | Level | Controller | Config | Goal / runs | Time mean ± std (s) | Time median (s) | Wall hits / run, sim truth | Wall hits / run, perception | Max corridor excursion (mm) | Max tilt cmd (°) | Replans / run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| sim | L2 | pid | pid.yaml (5 cm, old) | 17 / 50 (34%) | 39.42 ± 26.92 | 29.73 | 4.7 ± 2.8 | 4.4 ± 2.4 | 5.6 | 3.8 | 3.9 |
| sim | L2 | pid | pid.yaml (3 cm, a9674cd) | 50 / 50 (100%) | 18.99 ± 0.26 | 18.94 | 0.3 ± 0.6 | 0.5 ± 0.7 | 3.7 | 2.4 | 0.5 |
| sim | L2 | lqr | lqr.yaml (#58) | 50 / 50 (100%) | 11.98 ± 0.29 | 11.92 | 1.3 ± 1.0 | 1.4 ± 1.0 | 4.3 | 4.3 | 2.2 |
| sim | L2 | mpc | mpc.yaml | 50 / 50 (100%) | 19.88 ± 7.62 | 18.27 | 37.5 ± 5.2 | 31.5 ± 4.5 | 11.5 | 4.6 | 20.3 |

![comparison](figures/c3_L2_sim_comparison.png)

![paths](figures/c3_L2_sim_paths.png)

- **LQR (`lqr.yaml`)** is again the best: 50 / 50, 12.0 ± 0.3 s, 1.3 wall contacts per run.
- **Old PID (5 cm) fails 33 / 50, all on the inside of a turn**, the same way as L1's U-turn: the look-ahead target is past the corner, the tilt points through it, and the ball rests on the wall tip until the timeout. Where they stop:
  - 19 at (118, -108) mm, the corner (105, -100) at the bottom-right turn;
  - 5 at (-17, 77) mm, the tip (-20, 65) of the goal pocket's right wall;
  - 4 at (-76, -55) mm, the left tip (-65, -60) of the wall at y = -60;
  - 2 at (113, 116) mm, the top-right corner (105, 105);
  - 2 at (75, -30) mm, the right tip (65, -20) of the wall at y = -20 (the U-turn);
  - 1 on the bottom straight at (-15, -122) mm.
  Even the runs that reach the goal sit on a tip for a while (8 of 17 take over 30 s, the slowest 84.7 s, close to the timeout).
- **PID with the 3 cm look-ahead and distance `i_zone`** fixes all of them: 50 / 50, the tightest time (19.0 ± 0.26 s) and the fewest wall contacts (0.3 per run), but 7 s slower than LQR. It is the same change that fixed L1.
- **MPC** reaches the goal 50 / 50 but bounces from wall to wall in the corridors: 37.5 contacts and 20 replans per run, 11.5 mm max corridor excursion. It swings wide after the U-turn around (65, -20) and circles at the mouth of the goal pocket before it drops in; 2 runs take over 30 s (the slowest 66.7 s). The L1 tuning (`r_du` 2e4) was not retuned for L2.
- Compared with L1: LQR goes from 8.3 to 12.0 s, the 3 cm PID from 13.7 to 19.0 s; MPC's wall contacts go from 4.0 to 37.5 per run.
