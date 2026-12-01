# C3 controller comparison: MuJoCo, L1 (#8, #49)

50 runs per controller, 2026-11-30, commit `2d850a1` (main `2aeaed9` + the harness), `ROS_DOMAIN_ID` 71.

```bash
ros2 run maze_bringup batch_sim --controllers pid lqr mpc --runs 50 --seed 1 --jitter-mm 3 \
    --out runs/c3_L1_50 --mpc-pythonpath <casadi site-packages>
```

- Full chain in the sim: camera → perception → CAD map → planner → controller → `tilt_control`, ball state from perception (not ground truth).
- Ball start: `ball.start` (-120, 120) mm plus a random offset in a 3 mm disc (run 0: none); the same 50 offsets for every controller, runs interleaved pid → lqr → mpc.
- A run ends at the goal or after 60 s of sim time. Planner and controller restart for every run.
- Configs: `pid.yaml`; **`lqr_sim.yaml`** (what `full_chain` picks in the sim, without the #58 fix that is in `lqr.yaml`); `mpc.yaml` (`r_du` 2e4, #59).
- Wall hits: contacts within 0.5 mm of a CAD wall, from the sim's true ball pose ("sim truth") and from `/ball/state` ("perception", the only one the robot has).

| Platform | Level | Controller | Config | Goal / runs | Time mean ± std (s) | Time median (s) | Wall hits / run, sim truth | Wall hits / run, perception | Max corridor excursion (mm) | Max tilt cmd (°) | Replans / run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| sim | L1 | pid | pid.yaml | 29 / 50 (58%) | 8.21 ± 1.22 | 7.90 | 1.3 ± 0.7 | 1.3 ± 0.7 | 4.5 | 3.6 | 1.7 |
| sim | L1 | lqr | lqr_sim.yaml | 50 / 50 (100%) | 10.78 ± 1.04 | 10.67 | 10.0 ± 3.5 | 8.4 ± 3.3 | 19.7 | 4.6 | 7.0 |
| sim | L1 | mpc | mpc.yaml | 50 / 50 (100%) | 8.55 ± 1.09 | 8.39 | 4.0 ± 3.2 | 3.2 ± 2.7 | 9.6 | 4.6 | 2.7 |

![comparison](figures/c3_L1_sim_comparison.png)

## Notes

- **PID fails 21 / 50, all the same way**: the ball ends up against a wall at (100–110, 40–65) mm, the last turn before the goal, and stays there until the 60 s timeout. No goal and no progress, 1–2 wall contacts. When it gets past that turn it is the fastest (median 7.9 s).
- **LQR (`lqr_sim.yaml`)**: 50 / 50, but slowest (10.8 s) and 10 wall contacts per run, 7 replans per run, with a 20 mm max corridor excursion. Run `--config lqr=src/maze_control/config/lqr.yaml` for the #58 version.
- **MPC**: 50 / 50, 8.6 s, 4 wall contacts per run.
- Before a run starts, the runner holds `/board/tilt_cmd` at level. Without that, the board sags ~0.5° in the few seconds before the controller starts (the sim's velocity controller doesn't hold the arm), and the ball rolls ~20 mm from its start into a wall. Earlier single `full_chain` runs (PID 7.7 s in #67) started from there.
- Robot runs: same table, see the end of stage 5.2 in [real_robot_test_plan.md](real_robot_test_plan.md).
