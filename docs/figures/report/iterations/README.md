# Controller iterations on the robot (stage 5, 2026-12-07 to 12-09)

Each controller is compared only with its own earlier versions, not with the other two: the three ran at different `v_ref` (PID 0.15, LQR 0.1, MPC 0.2 m/s), with 1–4 runs per version, across sessions and board states.

- [`ladder_tables.md`](ladder_tables.md): one ladder per controller. For each version: change, level, L2 board state, n, goals, time to goal, still time, wall contacts, max cross-track.
- [`iter_pid.png`](iter_pid.png), [`iter_lqr.png`](iter_lqr.png), [`iter_mpc.png`](iter_mpc.png): median duration per version, split into moving (solid) and still (hatched), with each run as a dot.
- [`data/runs.csv`](data/runs.csv): the 99 runs behind them, one row each.
- [`scripts/iterations.py`](scripts/iterations.py): makes all of the above from `docs/data/stage5_*` (`python3 docs/figures/report/iterations/scripts/iterations.py`, numpy + matplotlib). The folder → version → board mapping is `LADDERS` at the top of the script.

![PID](iter_pid.png)
![LQR](iter_lqr.png)
![MPC](iter_mpc.png)

## What each ladder shows

**PID.**
- P0 → P1: kp 1.4 → 2.0 with the stall integrator takes L1 from 45.6 s (23.5 s of it still) to 12–14 s with no stall. The three stall-detection variants (P1a–c) are the same within 3 runs each.
- P1 and P2 on L2 (board B0/B1) fail at the outer right wall. The unstick (P2) backs off and runs up, but the ball stops at the same spot every time. That was a step in the board, not a control problem.
- P3 (speed mode, PR #101) is the first version that gets through L2 reliably: 3/3 on B2 in 12.9–15.9 s. It also takes L1 from ~13 s to ~9 s.
- P4 (smoother) is about the same as P3. P5 (`v_ref` 0.10) is slower (22 s) and has no fewer contacts, so P3 stays.

**LQR.**
- L0 (integral off) reaches the goal on L1, but 3 of 6 runs stall before the goal (median 2.3 s still). It does not get through L2.
- L1 (integral always on) gives the first L2 goals, 3/3 in 17–21 s. The cost is overshoot: max cross-track 48–55 mm.
- L2 (integral only below 10 mm/s) removes the overshoot, but the ball reaches the bottom-row step slowly and stays there.
- L3 (wider stall thresholds) keeps both gains: L2 3/3 in 17–19.5 s with a max cross-track of 17–29 mm, and L1 at 7–10 s.

**MPC.**
- M0 is the fastest on L1 already (7.7–9.4 s), but swings up to 66 mm off the path. On L2 it has 40–162 contacts per run.
- M1 (corridor +2 mm) is held at the bottom-row step.
- M2 (tilt-bias integral) gives the first L2 goals on B1, but the bias carried while the ball moves makes it wander (up to 92 mm off the path).
- M3 and M3b (stall rule) are 3/3 on B2 in 13–26 s.
- M4 (`rho_lin` 1e3) is 7.0–7.7 s on L1, the fastest L1 runs of any version, and 15–28 s on L2.

**Common thread.** On the real board, each controller needed a way to push the ball over the floor's steps and seams, and a way to stop that push from overshooting while the ball moves. PID got it from the stall integrator and speed mode, LQR from the stall integrator, and MPC from the tilt-bias integral with the stall rule.

## Read with care

- **The L2 board changed twice.** B0 is as built. B1 is after the re-seat at the right-wall trap (12-08 ~16:33). B2 is after the second adjustment (12-09 ~06:50). Every L2 row says which board it ran on. Compare versions only on the same board. P3 on B1 (1/3) vs B2 (3/3) is the same code: that difference is the board.
- **Some runs had the ball state at ~30 Hz instead of 60** ("30 Hz (k/n)" in the tables): all of 12-07 L2 and 12-08 `lqr_fixed`.
- **Phantom goals.** On 12-07 L2, five "goals" ended on the phantom ball at the goal cell. They count as goals, marked `?` in the tables and drawn as hollow dots. Their last real reading was 23–27 mm from the goal. LQR run 204354 was a false goal (the ball was at the right wall) and counts as a failure.
- **Same code, different session.** M4 vs M4* (MPC) and L3 vs L3* (LQR) on L1 ran the same code in the morning and in the afternoon (exposure 125 on L1 in the afternoon). MPC went from 7.5 s to 11.2 s. Treat ±2–3 s between sessions as noise, not as an effect of a change.
- **Starts left out.** Void starts are not in the tables or the figures: the board never moved, tilt_control was not running, and so on. The list is `VOID` in the script.
- **Definitions.** "Still" means any 1 s window in which the ball stays within 5 mm. Wall contacts come from perception (ball surface within 0.5 mm of a CAD wall), and the measured clearance has a −2 to −4 mm bias, so compare contact counts only within a ladder.
