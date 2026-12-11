# Sim runs on main ee70941, 2026-12-10: L1 and L2, PID / LQR / MPC, 5 runs each

For comparison with the robot record runs of 2026-12-09 (`docs/data/stage5_2026-12-09/*_record`).
Those ran on `fix/lab-build-without-sim-2026-12-09`@a7ca002. Between a7ca002 and ee70941 nothing
under `src/` changed (only docs, `RUN*.md` and `docker/lab_run_ctrl.sh`), so the sim and the robot
ran the same controller, planner, perception and tilt_control code.

Setup: `batch_sim --runs 5 --seed 1 --jitter-mm 3`, L2 with `--timeout 90`, MPC with casadi from
`~/.local/lib/python3.10/site-packages`, one sim at a time (`run_batches.sh`).

Folders:
- `L1/`, `L2/`: `batch_sim` output (per-run `run_report` folders with `summary.yaml`, `states.csv`,
  `truth.csv`; `runs.csv`, `summary.md`, `comparison.png`, `batch.yaml`, `logs/`, `batch_sim.log`).
- `vibration/`: `vibration_report` on the 30 runs (from `analysis/board-vibration-2026-12-10`).
- `vs_robot_2026-12-09.md`: the table below, from `compare_1209.py <worktree with the analysis branch>`
  (run from this folder; it needs the 12/09 `vibration/vibration.csv`, which is on the analysis branch).

## Results

| Level | Ctrl | Goal | Time mean ± std (s) | Wall hits / run (truth) | Replans / run |
|---|---|---|---|---|---|
| L1 | PID | 5/5 | 8.20 ± 0.08 | 3.6 | 5.6 |
| L1 | LQR | 5/5 | 8.02 ± 0.13 | 1.0 | 3.4 |
| L1 | MPC | 5/5 | 7.49 ± 0.38 | 0.0 | 0.0 |
| L2 | PID | 4/5 | 15.80 ± 2.46 | 14.6 | 13.0 |
| L2 | LQR | 5/5 | 12.82 ± 1.05 | 4.8 | 6.4 |
| L2 | MPC | 5/5 | 11.64 ± 0.33 | 0.6 | 2.2 |

L2 PID run 4 (offset -1.5, +0.8 mm) timed out at 90 s with 2 wall hits and 2 replans.

## Against the robot (2026-12-09), measured

- The sim has far fewer wall hits and less cross-track than the robot, most for LQR and MPC.
- Tilt command power: 2-8 Hz is 2-8x higher on the robot (PID L1 about the same), 8-30 Hz is 3-6x higher.
- PID has the most 8-30 Hz command on both.

Inferred, not proven: with the same code the command is quieter in the sim, so the robot's extra
2-8 and 8-30 Hz more likely comes from the robot's feedback (tracking noise, wall hits, board motion)
than from the control laws. The sim board is rigid, so these runs say nothing about the 7-9 Hz wobble.
