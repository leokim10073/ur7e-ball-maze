# C3 controller comparison: MuJoCo, L1 (#8, #49)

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
