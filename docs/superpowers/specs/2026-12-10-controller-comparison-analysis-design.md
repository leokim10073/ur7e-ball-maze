# Controller comparison analysis for the final presentation: design

Date: 2026-12-10. Owner: Leo. Status: draft for approval.

## Intent

The project assumed MPC > LQR > PID. On the robot on 2026-12-09 all three reach the goal on L1 and L2,
and the summary numbers do not show that order: PID is the fastest on both levels.

The final presentation needs an honest, complete answer to three questions:

1. Where is each controller better, and where is it not?
2. Where MPC is not better: should it be, in theory?
3. If it should be and is not: why not?

It also has to count what it took to get each controller to work. The PID was tuned for the robot, and
without that tuning it did not reach the goal. A controller that needs a rule per trouble spot is not
equal to one that does not, even with the same time to goal.

## Goals

- One written analysis, `docs/data/stage5_2026-12-09/COMPARISON.md`, that answers the three questions
  with a verdict per claim: **holds**, **does not hold**, or **cannot tell from this data**.
- Figures and tables that can go on slides as they are.
- Every number reproducible by one command from data in the repo (and the bags, where named).

## Non-goals

- No new robot runs and no new sim runs. A sim run with equal settings is a possible follow-up
  (see Approaches, C), not part of this.
- No controller changes.
- No slides. This produces the material; the deck is separate work.
- The board vibration analysis (`docs/superpowers/plans/2026-12-10-board-vibration-analysis.md`) stays
  its own piece of work. This analysis reads its result for the "smooth command" claim (T4 below) and
  does not redo it. It is not done yet (no `VIBRATION.md`); until it is, T4 is scored from `states.csv` alone and marked as such.

## Anti-goals

- A result that makes MPC look good, or bad, by choice of metric. Each metric is fixed here, before
  the numbers are seen.
- Statistical claims from 3 or 4 runs. Tables give every run or the range, never a p-value or "significant".
- Mixing test days in one performance table. The board was adjusted twice and the controllers changed
  between 12-07 and 12-09.

## Data

**Performance numbers come only from the 2026-12-09 record set:** 20 runs, all goal, one commit
(`a7ca002`), one board state.

| | L1 | L2 |
|---|---|---|
| PID | 3 | 3 |
| LQR | 4 | 3 |
| MPC | 3 | 4 |

- `docs/data/stage5_2026-12-09/{pid,lqr,mpc}_record/<run>/`: `summary.yaml`, `states.csv` (~59 Hz:
  ball position and velocity, cross-track, wall clearance, tilt command, measured tilt, plan number).
  MPC runs also have `mpc_solve.csv` (solve time, solver mode, corridor slack, integral bias).
  Per-run node logs are in `<ctrl>_record/logs/`.
- `bag/20261209/<ctrl>_record/<level>_run<n>_<time>/`: `/joint_states` (~500 Hz), `/board/tilt_cmd`,
  `/board/tilt_state`, `/ball/state`, `/perception/board_pose`, `/maze/path`, camera images.
  Not in git. Known gaps: MPC L2 run 3 was reindexed; MPC L2 run 4 has no camera images.
- The other 12-09 folders (`pid_pr101*`, `lqr_stall2`, `mpc_stall*`, `mpc_rho1e3`, `pid_slow`,
  `pid_smooth`) are **not** in the performance tables.

**History, for Part 3 only:** git log of `src/maze_control` from 2026-12-06 to 2026-12-09, the comments
in `config/{pid,lqr,mpc}.yaml`, and the READMEs and runs under `docs/data/stage5_2026-12-07` and
`stage5_2026-12-08` (about 70 run folders, each with `states.csv` and `summary.yaml`; many end in a
timeout or were stopped by hand). They are used with numbers, not only as text: the same metrics as
Part 1 are computed on them for the before/after table of Part 3. They never enter the 12-09
comparison tables. Limits: no bags before 12-09, so no rate-limit numbers; the 12-07 `states.csv`
have no tilt columns (ball metrics only); the 12-08 ones do. (Leo, 2026-12-10: the logs of every run
since 12-06/07 are there and should be used.)

## The settings were not equal

This must be stated on the first results slide and handled in every time-based metric.

| | PID | LQR | MPC |
|---|---|---|---|
| `v_ref` straights (m/s) | 0.15 | 0.10 | 0.20 |
| `v_turn` at a 90° turn (m/s) | 0.06 | 0.04 | 0.08 |
| `a_ref` (m/s²) | 0.3 | 0.15 | 0.3 |
| `max_rate` (rad/s) | 0.4 | 0.3 | 0.3 |
| `max_tilt` (rad) | 0.08 | 0.08 | 0.08 |

So time to goal partly measures the reference speed that was asked for. The analysis reports both the
raw time and how well each controller did what it was asked (below).

## The analysis: three parts

### Part 1. Outcome, by segment

Split each run along the path into **straights**, **turns** (within `corner_window` of a 90° turn) and
**held spots** (the ball stays within 10 mm of where the span began for ≥ 0.5 s; this also catches a
ball rocking in place at 18–30 mm/s, which a speed test misses).

*Claude's call:* the repo's stall (`fs.stalls`: within 10 mm for ≥ 2 s) would find almost nothing in
runs of 8–22 s that all reach the goal, so the segment uses the same position rule with 0.5 s. The
2 s stall count is still reported next to it, so the numbers line up with the earlier stage 5 docs.

Per controller and level, per segment type:

- time spent, and share of the run;
- speed reached against the reference speed there (median of `v_along / v_ref_profile`);
- cross-track error (mean, p95, max);
- wall contacts, and time spent in contact;
- number of stalls and time held.

Plus per run: time to goal, replans, and a "ideal time" = path length driven at that controller's own
speed profile, so `time / ideal time` compares controllers that were asked for different speeds.

### Part 2. Does each theoretical MPC advantage show?

For each claim: what theory says, what the 12-09 data should show if it holds, and what would stop it
from showing. The verdict column is filled by the analysis.

| # | Claim | Should show as | Could be absent because |
|---|---|---|---|
| T1 | **Preview**: MPC sees the turn 0.5 s ahead and brakes before it | Speed starts to drop earlier before a turn; less overshoot past the turn (max cross-track in the 0.1 m after it); fewer wall contacts at turns | PID and LQR get the same preview from the speed profile (`v_turn`, `a_ref`, `lead_time`), which is a hand-made version of it |
| T2 | **Limits are planned for**: tilt and rate limits are constraints, not clips | Less time with the command on a limit while the ball leaves the path; no windup after saturation | The limits are rarely active; or all three sit on `max_tilt` at stall spots, where planning does not help |
| T3 | **Walls are constraints** (corridors) | More wall clearance, fewer contacts, slack near 0 | Corridors are 0 mm wide in the 40 mm channels (`mpc.yaml`, `rho_lin` note), so the constraint is a centre-line penalty; check `slack_max_mm` in `mpc_solve.csv` |
| T4 | **Smooth command** (`r_du`, rate limit as a constraint) | Lower step-to-step change of `tilt_cmd`; less power above 2 Hz | LQR has `r_du` too; replans (20–30 per run) step the reference |
| T5 | **Delay handled in the model** | Less oscillation across the path on straights | LQR uses the same model and predictor; PID was tuned around the measured delay |
| T6 | **Optimal on the model** | Closer to its own reference speed and path than LQR and PID are to theirs | Without active constraints MPC with the LQR terminal cost is the LQR; the plant has stiction and tile seams that no model here has |
| T7 | **Real-time cost** (a claim against MPC) | Solve time vs the 12 ms budget, failed solves, fallbacks, from `mpc_solve.csv` | – |

Where the verdict is "does not hold", the text names which reason from the last column the data
supports, with the numbers. Where two reasons cannot be told apart with this data, it says so.

Open point the analysis must settle first, since T2, T3 and T6 depend on it: **how often is any MPC
constraint active?** (Share of samples on the tilt limit, on the rate limit, and with slack > 0.) If the
answer is "almost never", the short answer to question 2 is that this task does not ask for what MPC
is good at, and Part 2 says that plainly.

*Claude's calls for this gate:*
- The gate counts the **tilt limit and the rate limit only**. First look: the command is on the tilt
  limit in 6–14 % of samples for MPC, 1–20 % for LQR and 10–26 % for PID.
- The rate-limit share comes from `/board/tilt_cmd` in the bags. Differences of `states.csv` are too
  noisy for it (they put the LQR above its own 0.3 rad/s clip in 6–10 % of samples).
- **Corridor slack is reported separately, not as "active constraint".** With 0 mm corridors the slack
  is above 0 in 72–98 % of MPC solves and above 5 mm in 28–75 %, so "slack > 0" only says the ball is
  off the centre line. T3 reports the slack distribution and how it relates to wall clearance, and
  states that the wall constraint as built cannot act as a wall constraint.
- The 0 mm width was never a tuning choice. It follows from the corridor code as written on
  2026-11-19 (`grow_corridor`, commit 6f183ea, returns cell centres) and the numbers: a 40 mm channel
  minus 2 × (12.5 mm ball radius + 3 mm `wall_margin`) leaves 9 mm for the ball centre, which is one
  row of 5 mm cells, so centre to centre is 0. It was noticed on 2026-12-09 (commit 4ddf4d6). T3 must
  say this is a limit of the planner's corridors, not of MPC: the ball centre really has 9 mm.

### Part 3. What it took to get there

A table of every change to each controller from 2026-12-06 to 2026-12-09, from git and the config
comments, each put in one class:

- **Model or parameter fix**: a measured value corrected (delay, arm lag, friction). Shared by design.
- **General mechanism**: works anywhere on any maze (stall integrator, state-age predictor, done at goal).
- **Case rule**: added for one place or one situation, with a threshold tuned to it (for example
  `along_lead` for the L2 lower-left wall tip, `stuck_window` for a ball rocking in place).

*Claude's calls on what counts:*
- **Tried and dropped counts**, in its own column: PID unstick, `pid_smooth`, `pid_slow`, the MPC
  `max_tilt` 0.085 that was reverted, the uncommitted edit behind `mpc_stall_tilt08`. Sources are
  `git log --all` (branches, not only main) and the run folders of 12-07 to 12-09. Trial and error is
  the cost this part is about, and main alone hides most of the PID's.
- **Changes outside the controllers** (planner corridors, camera exposure, board adjustments) are listed
  once as shared context and are not counted for any controller.

For each change: the run on 12-07 or 12-08 that failed without it and where, if the READMEs record one.
Then per controller: counts by class, and the number of parameters that are physical or cost weights
versus thresholds tuned on the robot.

**Before and after each change.** For every change that has runs on both sides, one row: the runs
before it and the runs after it, with outcome (goal / timeout / stopped by hand), where and how long
the ball was held, cross-track, and share of samples on the tilt limit (12-08 on). Each row names the
day and the board state (the board was adjusted on 12-08 and twice on 12-09), and a row whose two
sides differ in board state says that the change and the board cannot be told apart.

First count of outcomes in the run folders, L2: on 12-08 PID 0 goal of 4, LQR 3 of 7, MPC 3 of 5; on
12-07 PID 2 of 4, LQR 2 of 5, MPC 4 of 9. These mix code versions and are only a starting point.

Early numbers (to be checked, not conclusions): since 12-06 there are 8 PID, 7 LQR and 11 MPC commits,
and all three needed a stall integrator to pass L2. So "PID needed more tuning" is not shown by counts.
The expected difference is the class of change, and Part 3 tests that.

## Approaches considered

- **A. Outcome only, corrected for settings.** Part 1 alone. Fast, says who wins where, cannot say why.
- **B. Claim by claim (chosen), plus the cost axis.** Parts 1–3. Answers all three questions and gives
  the talk a structure. Limit: with 3–4 runs some claims will end as "cannot tell".
- **C. B plus sim runs with equal settings.** The only way to separate tuning from structure by
  experiment. Rejected for now: outside the 12-09 data Leo asked for, the most work, and the sim has no
  stiction. Kept as the follow-up if B ends at "cannot tell, the settings differ" on the main question.

Leo picked B with the cost axis on 2026-12-10, and decided the data scope (12-09 record set and bags
for performance; earlier days only as history).

## Outputs

- `docs/data/stage5_2026-12-09/COMPARISON.md`: the three parts, verdict tables, and a half-page
  summary at the top written for the talk.
- Figures in `docs/figures/stage5-compare/`, in the existing stage 5 style (`s5_figstyle.py`: PID blue,
  LQR orange, MPC green). At least: per-segment comparison, speed against reference along the path,
  constraint activity, and the Part 3 change table as a figure.
- A script or console tool that rebuilds the tables and figures from the data.

## Constraints

- Reuse `maze_bringup/metrics.py` and `s5_figstyle.py` definitions (stall, wall hit, replan) so numbers
  match the earlier stage 5 docs.
- Bag reading needs `rosbag2_py` inside the `maze-sim` distrobox. Parts 1 and 3 must run without bags.
- Code, docs and commits in short, plain English. No Claude attribution.

## Left to the builder

- How segments are cut from the path. The planned path is not in the run folders (only in the bags,
  `/maze/path`, replanned about every 0.45 s), so the no-bag Part 1 has to use the level's CAD route.
- Which bag topics add anything over `states.csv` for T1–T6; use bags only where they do.
- Figure layout, file names, and whether the tool is one script or a module with tests.
- The exact threshold for "on a limit" (suggested: within 1 % of `max_tilt` / `max_rate`).
