# Stage 5, L2: robot and sim figures (LQR and MPC with the integral on)

Same style and numbering as `docs/figures/stage5-L1/` (colour = controller: LQR orange, MPC green).
Stall = ball within 10 mm for at least 2 s. Wall hit = perceived clearance below 0.5 mm.
Replan = every new path after the first.

Only the configurations that reached the goal on the robot are drawn: LQR and MPC with the integral on.
Neither is on main: the LQR change is `feat/lqr-integral-L2-2026-12-08` (lqr.yaml only), the MPC one
`feat/mpc-integral-L2-2026-12-08`. PID has no goal run on L2 from 2026-12-08 and is not drawn.

## real/: robot runs, 2026-12-08

Data: `docs/data/stage5_2026-12-08/lqr_qint/` and `mpc_int2/` (3 runs each, board as after the fix).
Scripts: `stage5_figs/l2_lqr_int.py`, `l2_mpc_int.py`.

| Figure | What it shows |
|---|---|
| `s5-l2-<ctrl>-int-fig1-paths.png` | Ball path of every run, with stalls and wall hits |
| `s5-l2-<ctrl>-int-fig2-timeline.png` | Every run over time, with stalls, wall hits and replans |
| `s5-l2-<ctrl>-int-fig3-board.png` | All runs pooled: speed and path error over the board |
| `s5-l2-<ctrl>-int-fig4-events.png` | All runs pooled: where wall hits and replans happen |
| `s5-l2-<ctrl>-int-fig5-runs.png` | The three runs overlaid in time: speed, path error and wall clearance |
| `s5-l2-<ctrl>-int-fig6-walls.png` | Wall clearance over time; each dip below 0.5 mm is one wall hit |
| `s5-l2-<ctrl>-int-fig7-tilt.png` | Tilt command against the 4.58° cap, and path error (MPC: also the integral's tilt bias) |

| | Goal | Time, s | Wall hits | Replans | Stalled, s | Command at the cap, % of the run |
|---|---|---|---|---|---|---|
| LQR | 3/3 | 18.0, 17.4, 22.0 | 38, 28, 43 | 21, 26, 30 | 3, 0, 5 | 11, 16, 18 |
| MPC | 3/3 | 17.8, 26.7, 34.3 | 26, 36, 39 | 24, 33, 33 | 0, 2, 6 | 36, 40, 48 |

LQR run 3 was recorded 0.6 s late (`run_report` started after plan 1): 22.0 s from plan 1, 21.4 s in `summary.yaml`.

## sim/: MuJoCo, 2026-12-09

`batch_sim --controllers lqr mpc --runs 10 --level L2 --timeout 90 --sim-config sim_floor.yaml --config lqr=<lqr.yaml of feat/lqr-integral-L2-2026-12-08>`

- Code: main at 4f31346 merged locally with 94e54dd, the MPC integral as it ran on the robot (same tree as 5217ecc).
  The merge is not pushed.
- Ball state at 62.3 Hz. Floor field seed 0. Start jitter 3 mm, seed 0.
- The sim floor has no tile seams or steps: the seam model (commit 2411157) is not on main.

| | Goal | Time median (range), s | Wall hits / run (truth) | Replans / run |
|---|---|---|---|---|
| LQR | 9/10 | 13.9 (10.9-60.7) | 15.5 | 13.7 |
| MPC | 10/10 | 17.2 (15.1-18.6) | 33.0 | 24.1 |

The sim figures use sim_l1's numbering (fig1 paths, fig2 timeline, fig3 board, fig4 events, fig5 one run).
`sim-l2-fig6-sim-vs-robot.png` puts the sim runs next to the robot runs from 2026-12-08. Script: `stage5_figs/sim_l2.py`.

Notes (observations, not causes):
- LQR stalls at the lower-left wall tip, about (−77, −55) mm, in 6 of 10 sim runs: 2 to 3 s in runs 2, 8 and 10,
  39 s and 46 s in runs 5 and 9, and 18 s then 65 s, to the 90 s timeout, in run 4. The robot LQR stalled at the same tip for 3 s and 5 s.
- MPC has no stall in the sim; on the robot it stalled 2 s at that tip (run 2) and 6 s above the cup (run 3).
- The sim MPC times (15.1-18.6 s) are close to the fastest robot MPC run (17.8 s); robot runs 2 and 3 took 26.7 and 34.3 s.
- The sim LQR has fewer wall hits and replans than the robot LQR; for MPC the two are close.
- 10 sim runs and 3 robot runs per controller, one floor seed. No significance test was run.
