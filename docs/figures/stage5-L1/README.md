# Stage 5, L1: robot and sim figures (PID, LQR, MPC)

All figures use one style (colour = controller: PID blue, LQR orange, MPC green).
Stall = ball within 10 mm for at least 2 s. Wall hit = perceived clearance below 0.5 mm.
Replan = every new path after the first.

## real/: robot runs, 2026-12-07

Data: `docs/data/stage5_2026-12-07/` (main).
Void runs are left out.

| Figure | What it shows |
|---|---|
| `s5-l1-<ctrl>-fig1-paths.png` | Ball path of every run, with wall hits |
| `s5-l1-<ctrl>-fig2-timeline.png` | One run over time, with stalls, wall hits and replans |
| `s5-l1-<ctrl>-fig3-board.png` | All runs pooled: speed and path error over the board |
| `s5-l1-<ctrl>-fig4-events.png` | All runs pooled: where wall hits and replans happen |
| `s5-l1-<ctrl>-fig5-runs.png` | Three runs overlaid in time: speed, path error and wall clearance |
| `s5-l1-<ctrl>-fig6-walls.png` | Wall clearance over time; each dip below 0.5 mm is one wall hit |
| `s5-l1-pid-fig7-legs.png` | PID: time per leg |
| `s5-l1-lqr-fig7-goal-approach.png` | LQR: approach to the goal |
| `s5-l1-mpc-fig7-impact-speed.png` | MPC: speed at wall impact |

## sim/: MuJoCo, 2026-12-08

`batch_sim --controllers pid lqr mpc --runs 10 --level L1 --timeout 60 --sim-config sim_floor.yaml`

- The camera runs at 62.5 Hz, and ball state comes in at 62.4 Hz.
- The floor field uses seed 0.
- Base: main at bced689. The batch also used the floor field and the Fast DDS camera fix, which are
  uncommitted on `feat/sim-floor-field` and not part of this PR.

| | Goal | Time median (range), s | Wall hits / run (truth) | Replans / run |
|---|---|---|---|---|
| PID | 10/10 | 12.2 (12.1-12.3) | 0.6 | 4.0 |
| LQR | 10/10 | 8.7 (8.6-9.0) | 1.2 | 3.0 |
| MPC | 10/10 | 8.3 (7.8-10.8) | 1.6 | 3.2 |

The sim figures use the same numbering (fig1 paths, fig2 timeline, fig3 board, fig4 events, fig5 one run).
`sim-l1-fig6-sim-vs-robot.png` puts the sim runs next to the robot runs from 2026-12-07.

Notes:
- The sim has fewer wall hits and replans than the robot for all three controllers.
- MPC runs 3 and 7 sat 3.2 s at the start. This has not been looked into.
- The sim has 10 runs per controller and one floor seed. No significance test was run.
