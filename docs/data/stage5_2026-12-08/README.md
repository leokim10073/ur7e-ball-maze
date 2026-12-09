# Stage 5 robot runs, 2026-12-08: PID unstick, LQR and MPC on L2, before and after the board fix; LQR and MPC with the integral on

`run_report` folders (`summary.yaml` and `states.csv`; `states.csv` now also has the tilt command, the measured tilt and the plan number, #91). Per-run logs are in `<folder>/logs/` (`<time>_L2_run<n>.{pid|lqr|mpc,planner,report}.log` (a start that never left `no_state` has logs but no run folder)).

Setup:
- Level L2, ball at the L2 start.
- Camera at `exposure:=150 gain:=140`. At 125 / 140 the C922 ran at 30 fps on L2: the frame mean is 52.8 against 58.9 on L1, below the camera's 60 fps threshold. At 150 it ran at 59.4 fps, and `/ball/state` at 62–63 Hz in these runs.

| Run | Code (branch@commit) | Result | Notes |
|---|---|---|---|
| `161213` (run 1) | `feat/stage5-controller-tuning`@3db7ad9 (PID unstick, b55ec28) | stopped by hand after 60 s | 10 unsticks, all at the outer right wall (129, −18…−20) mm; still 36 s of 60; 71 replans |
| `161519` (run 2) | same | stopped by hand after 20 s | 3 unsticks, same spot |
| `161835` (run 3) | **main@69c341f, no unstick**: the checkout was switched to main at 16:16:02, before this run | timeout 90 s | still 85 s at (129, −21) mm: yesterday's trap, as before |

The run folders are all labelled `pid_unstick`, but run 3 ran main's PID (see `notes` in its `summary.yaml`).

## What the unstick did

[Run 1](../../figures/stage5_L2_2026-12-08_20261208_161213_robot_pid_unstick_L2_1.png), [paths](../../figures/stage5_L2_2026-12-08_pid_unstick_paths.png).

**It works as designed:**
- After about 2 s stalled it tilts the board back.
- The ball rolls back up the right corridor, to y ≈ +40 mm, about 60 mm.
- The PID then sends it down again at 100–130 mm/s.
- This repeats about every 6 s: `status: unstick`, 10 times in run 1.

**But the ball stops at the same point every time**, (129, −20) mm, against the outer right wall: wall clearance 0, and cross-track spikes to ~45 mm at each back-off. Even arriving at 100–130 mm/s it doesn't get over.

So this is a hard step at the wall, about 10 mm before the tile seam at y = −30 mm, not friction a run-up can beat. Yesterday's escapes (2026-12-07 runs 24 and 25) happened only after the ball moved 5–10 mm off the wall, to x ≈ 118–124 mm.

## Next
- **Board:** inspect and level the seam at the outer right wall, y ≈ −30 mm.
- **Code:** back off away from the wall as well as back along the path, so the second attempt passes the spot off the wall. Or push laterally off the wall while stalled there.

## LQR (main@69c341f)

`lqr/`: `q_int` 0 (integral off), `v_ref` 0.1, `v_turn` 0.04. [Run 1](../../figures/stage5_L2_2026-12-08_20261208_162347_robot_lqr_L2_1.png).

| Run | Result | Notes |
|---|---|---|
| `162347` (run 1) | stopped by hand after 63 s | still 59 s of 63, at (129, −26) mm against the outer right wall (42 s, then 17 s); 4 wall contacts, 5 replans; ball state 55 Hz; closest to the goal 79 mm; no phantom ball |

LQR stops at the same right-wall trap as the PID, which is more evidence for a step in the board there.

The LQR log shows `status: timeout` twice, 45.2 s and 45.5 s after tracking started, each cleared within 0.1 s. They were not ball-state gaps: `state_gaps_over_0.2s` is 0 and `tracking_ok` is 100 % in `states.csv`. Most likely a late message at the controller; the board was levelled for at most a step or two.

## MPC (main@69c341f)

`mpc/`: `v_ref` 0.2, `v_turn` 0.08, `solve_budget` 12 ms. [Run 1](../../figures/stage5_L2_2026-12-08_20261208_162820_robot_mpc_L2_1.png). The run folder also has `mpc_solve.csv` (#94), one row per solve.

| Run | Result | Notes |
|---|---|---|
| `162820` (run 1) | timeout 90 s | passed the right-wall trap at x ≈ 122 mm, off the wall; then still 77 s of 90, 162 wall contacts; ball state 62 Hz; no phantom ball |

The run was held in two places:
- 14 s at (11, −128) mm, the bottom-row x = 0 seam.
- 63 s at the lower-left wall tip, (−79, −61) mm: the gap between the left inner wall and the tip of the lower wall, where the route turns up. The ball rocks there with wall clearance 0.5–5 mm and cross-track about 4 mm, and doesn't climb through. It is the same spot where all three controllers stalled on 2026-12-07.

A start at 16:26:27 did not get past `no_state` (run_report was still waiting for /maze/map), so it made no run folder. Its logs are in `mpc/logs/`.

**Solver** (from `mpc_solve.csv`):
- 438 of 5361 solves (8.2 %) were not `ok`: 434 fallback and 4 late, never two in a row.
- 419 of those 438 were over the 12 ms budget; only 20 failed to converge.
- Solve time: median 10.7 ms, p95 12.6 ms.
- Over 14 ms: 76 solves. Over 16 ms: 1.
- So `solve_budget` 0.014 (of the 16.7 ms period) would turn most fallbacks into normal steps.
- Corridor slack: p95 16 mm.

## Today's L2 picture
- **The outer right wall at (129, −20…−26) mm holds the PID** (with or without unstick) **and the LQR every time.** Both ride the wall into a step about 10 mm before the y = −30 mm seam.
- **MPC passed it.** It was 7 mm off the wall there.
- **MPC was then held at the lower-left wall tip, (−79, −61)**, and so were all three controllers on 2026-12-07.
- Fix the board at these two spots first. They decide L2 more than any gain.

## After the board fix (about 16:33)

The board was re-seated at the right-wall trap, (129, −20) mm. After that, these sets ran:

| Folder | Code | Run | Result | Ball state | Where it was held (> 2 s) |
|---|---|---|---|---|---|
| `mpc_corridor/` | feat/stage5-controller-tuning@3db7ad9 (`corridor_grow` 2 mm) | 16:35 | stopped by hand, 65 s, 37 wall contacts | 62 Hz | **bottom row, (74, −129): 56 s in 6 stops** |
| `pid_fixed/` | main@69c341f (no unstick) | 16:39 | stopped by hand, 53 s | 60 Hz | right wall (129, 76 / 47 / 26): 3 s each; **(129, 9): 14 s; (129, −20): 23 s** |
| `lqr_fixed/` | main@69c341f | 16:50 (run 1) | stopped by hand, 40 s | **29 Hz** | **bottom row, x = 118 → 106 → 96: 27 s** |
| `lqr_fixed/` | main@69c341f | 16:54 (run 2) | stopped by hand, 18 s | **31 Hz** | **bottom row, (75, −129): 12 s** |

Figure: [paths before and after the fix](../../figures/stage5_L2_2026-12-08_before_after_board_fix_paths.png). The left panel is PID unstick, LQR and MPC before the fix; the right panel is the four runs above. The panel titles show only the first run's config; each panel mixes controllers.

**The trap moved from the right wall to the bottom row.**
- **Before the fix**: LQR and PID never got past (129, −20). MPC did get past, and in the bottom row it stopped only at x = 11 (14 s). It ran through x = 70–125 without stopping.
- **After the fix**: LQR (both runs) and MPC got past the right wall. All three then stopped in the bottom row at **x = 73–76** and **x = 95–120**:
  - Commands there: −2.9 to −3.4° along the route (−x) and +0.4 to +1.9° off the outer wall.
  - MPC was held 48 s with the same command that took it through the same stretch before the fix.
- This fits the board fix raising the bottom-right part of the board. That stretch now climbs toward −x, or a seam at x ≈ 75 has a step.
- **PID still stopped at the right wall** (23 s at (129, −20), 14 s at (129, 9)). It rides the wall 98 % of the time. LQR and MPC are off the wall there. So the right wall is better but not clean.

**The LQR runs were at 30 Hz.**
- LQR fixed runs 1 and 2 ran with the ball state at 29–31 Hz.
- The PID and MPC runs just before them were at 60 Hz.
- The camera fell back to its dark-frame rate between 16:40 and 16:50. The exposure was not reset, and the lighting or the board position probably changed.
- So the LQR rows have 17 ms more delay than the others. Re-run them at 60 Hz before reading much into them.

**Next**: check the bottom row by hand.
- Set the board at its home pose, put the ball at x = 120, 100, 80, 60 in the bottom row, and watch which way it rolls.
- Look for a step at the seam near x = 75.
- Level the board until the ball rests in both the right corridor and the bottom row.

## LQR with the integral on: 3/3 goal (main@39bce7e + lqr.yaml change, ~17:22)

`lqr_qint/`: lqr.yaml with `q_int` 0 → **10000**, `i_zone` 0.02 → **0.03**, `i_max` 1° → **3°**. The change is on branch `feat/lqr-integral-L2-2026-12-08` (55bc483). The notes say only `main@39bce7e`, because the yaml was edited in the working tree.

Camera fixed: main with #96, `exposure:=150`, `c922_setup` ran. Ball state at 60 Hz, tracking 100 %. Board as after the fix.

| Run | Result | Wall contacts | Replans | Cross-track mean / max (mm) | Still |
|---|---|---|---|---|---|
| 172233 (run 1) | **goal 18.0 s** | 38 | 21 | 4.4 / 48.9 | 4 s |
| 172311 (run 2) | **goal 17.4 s** | 28 | 26 | 5.3 / 48.0 | 2 s |
| 172349 (run 3) | **goal 21.4 s** | 43 | 30 | 5.7 / 54.5 | 3 s, 2 s at (−78, −60) |

[Paths](../../figures/stage5_L2_2026-12-08_lqr_qint_paths.png). All three paths are continuous into the cup: largest step 9–11 mm per frame at about 300 mm/s, and no phantom-ball jump.

- **First LQR goals on L2.** With `q_int` 0, LQR got stuck for 59 s at the right wall before the board fix, and in the bottom row after it.
- The integral builds up the push on a stuck ball, up to the 4.58° limit, and gets it over the steps. That includes the lower-left wall tip, which held every controller on 2026-12-07; here it held run 3 for only 2 s.
- **The cost is overshoot.** Max cross-track is 48–54 mm, against 9 mm with `q_int` 0, and there are 28–43 wall contacts.
  - With the moving reference, the along-track error sits near `lookahead` (2 cm), which is inside `i_zone`. So the integral also winds up on free straights and carries the ball fast into the turns.
  - The same shows in the offline tests: 9 test_lqr tests fail, with max cross-track 55 mm on the line path against a 15 mm limit.
- Not run on L1 yet.

## MPC with the integral on: 3/3 goal (feat/mpc-integral-L2-2026-12-08@5217ecc, ~18:08)

`mpc_int2/`: the MPC with an integral action. The integral is a tilt bias b in the model, v' = (5/7) g (θ − b) − c v.
- Settings: `k_int` 2.0, `i_zone` 0.03, `i_max` 3°.
- 5217ecc also keeps b across a replan while tracking.
- Unchanged: `v_ref` 0.2, `solve_budget` 12 ms.
- Ball state at 62 Hz, tracking 100 %. Board as after the fix.
- `mpc_solve.csv` now has `bias_x_deg` and `bias_y_deg`.

| Run | Result | Wall contacts | Replans | Cross-track mean / max (mm) | Still | Solves not ok |
|---|---|---|---|---|---|---|
| 180807 (run 1) | **goal 17.8 s** | 26 | 24 | 6.1 / 47.1 | 1 s | 4.0 % |
| 180851 (run 2) | **goal 26.7 s** | 36 | 33 | 9.1 / 41.6 | 4 s, 2 s at (−79, −57) | 7.6 % |
| 180939 (run 3) | **goal 34.3 s** | 39 | 33 | 10.5 / 92.4 | 7 s, at (28, 79) and (11, 63) | 7.1 % |

[Paths](../../figures/stage5_L2_2026-12-08_mpc_int2_paths.png).

- **First MPC goals on L2 today.**
  - Main MPC (16:28) was held 63 s at the lower-left wall tip.
  - The corridor_grow MPC (16:35) was held 56 s in the bottom row.
  - With the integral, the bottom row and the lower-left tip cost at most 2 s.
- **The slow part is now the open area above the cup**, x 0–60, y 40–90. Runs 2 and 3 wander there before turning down into the cup:
  - run 3 goes 92 mm off the path at (90, 74);
  - runs 2 and 3 stall 2–3 s at (28, 79) and (11, 63).
- **The bias stays on while the ball moves.** |b| has a median of 1.4–1.6° and a p95 of 2.6–2.8°.
  - It is built up on the climbs and then carried, since 5217ecc keeps it through replans, into the open area, where nothing holds the ball.
  - Like the LQR integral, it should probably build only while the ball is stalled and fade while it moves.
- Not in this commit: `mpc_int/` run 1 at 18:00 with 903a700, the version before 5217ecc. Timeout 90 s; 22 s held at (28, 64), in the same open area.

## LQR stall integrator: run 1 held in the bottom row (feat/lqr-stall-integrator-2026-12-08@104ff7e, 18:16)

`lqr_stall/`: the integral builds only while the ball is stalled.
- Thresholds: |v| < 10 mm/s integrates; up to 40 mm/s holds the integral; above that the integral fades with 0.3 s.
- The cap is a real 3°.
- A moving ball gets the q_int 0 gains.
- 62 Hz, board as after the fix.

| Run | Result | Wall contacts | Cross-track mean / max (mm) | Still | Ball speed (median) |
|---|---|---|---|---|---|
| 181658 (run 1) | stopped by hand, 26 s | 14 | 2.6 / 16.5 | 19 s: 4 s at (88, −128), **15 s at (74, −129)** | 8 mm/s |
| qint 1–3 (17:22, for comparison) | goal 17.4–21.4 s | 28–43 | 4.4–5.7 / 48–55 | 2–4 s | 61–80 mm/s |

[Run 1](../../figures/stage5_L2_2026-12-08_20261208_181658_robot_lqr_stall_L2_1.png).

**The overshoot is gone.** Max cross-track is 16.5 mm, against 48–55 mm with qint. **But it is held at the bottom-row step, x ≈ 74, the same spot as `mpc_corridor` and `lqr_fixed`.**

The data at that step (x 65–85 in the bottom row):

| | Arrival speed along the path | Push along the path | Time to cross |
|---|---|---|---|
| stall run 1 | **13 mm/s** (it had stopped 4 s at x = 88 just before) | median 4.33°, **max 4.58° = `max_tilt`** | 15.7 s, then stopped by hand |
| qint 1–3 | **72–92 mm/s** | median 3.1–4.1° | **0.2–0.3 s** |

- **The stall integrator did its job.** It pushed up to the tilt limit. Raising `i_max` cannot help: the 4.58° per-axis `max_tilt` is already the limit.
- **qint crossed this step on momentum, not on more push.** Its wind-up kept the ball at 60–90 mm/s along the bottom row.
- With the q_int 0 gains, the ball crawls along this uphill row: median speed 8 mm/s over the run. It reaches the step from rest.
- So on this board the bottom row needs speed.
- Candidates:
  - An integral on the **speed** error along the path, so the ball keeps v_ref uphill. This is what the PID speed mode (`feat/pid-speed-profile`) does with kv and u_loss.
  - Or an unstick-style back-off and run-up.
  - Or level the bottom row.
