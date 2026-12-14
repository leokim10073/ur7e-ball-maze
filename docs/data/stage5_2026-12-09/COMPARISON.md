# PID, LQR and MPC on the robot: what the 2026-12-09 record runs show

Date: 2026-12-10. Data: the 20 `*_record` runs of 2026-12-09 (one commit, `a7ca002`; one board state), the bags of those
runs, and, for Part 3 only, git and the run folders of 2026-12-07 to 2026-12-09. Design:
[`docs/superpowers/specs/2026-12-10-controller-comparison-analysis-design.md`](../../superpowers/specs/2026-12-10-controller-comparison-analysis-design.md).
Every number below comes from a CSV in [`compare/`](compare/) (named in each section) or from the controller configs in
`src/maze_control/config/`. Ranges are written min–max over the runs, with the median in brackets and the number of
runs as n. L1 and L2 are the two maze levels (boards) the runs were on; the L1 route has 2 turns, the L2 route 6.
There are 3 or 4 runs per controller and level, so no statistics are used: a controller is called better
on a measure only where its worst run beats the other's best run.

## 1. Summary for the talk

**Where is each controller better, and where not?** All three reached the goal in all 20 runs. By median the PID was
fastest on both levels (8.61 s on L1, 13.6 s on L2). Run for run, in the record runs, it beat every LQR run on L2 and
every MPC run on L1, and overlapped the LQR on L1 and the MPC on L2. It had the largest command steps in every run.
The LQR had the smallest command steps (x axis, every run) and the least time on the tilt limit on L1 (every run). It
had the slowest median time on L2 (20.1 s; its range overlaps the MPC's) and was held in place there longer than the
PID in every run. The MPC had the least command power above 2 Hz in every run on both levels. It was also the furthest
from its own reference speed in every run on both levels (1.45–2.20 times its ideal time, against 0.911–1.40 for the
others, ranges over both levels), and slower than the PID and the LQR in every L1 record run. The settings were not
equal: the MPC was asked for the highest speed (0.20 m/s against 0.15 and 0.10).

**The L1 order belongs to the record session.** Earlier on 2026-12-09, on the same L1 board, the MPC with the same
config and the same MPC code (Section 6 names the one difference, a default-off LQR change) took 7.01–7.67 s: faster than the PID of that session (8.5–10.8 s) in every run, and overlapping the LQR
(6.83–10.0 s). In the record runs the MPC took 11.0–11.9 s and was the slowest of the three in every run. Those
earlier runs are not in the performance tables (Section 6); every L1 ranking below is a ranking of the record runs.

**Where MPC is not better, should it be in theory?** Yes for limits planned for (T2) and for following its own
reference when limits are active (T6); for walls (T3) only if its corridors were real corridors, which they are not.
For preview at turns (T1), a smooth command (T4) and delay (T5), theory predicts little gain over *these* PID and LQR:
both slow down before turns by a hand-made speed profile, and the LQR has the same model, delay predictor and a
command-step cost.

**Why not?** T3: the planner's corridors have been 0 mm wide in the 40 mm channels since 2026-11-19, so the wall
constraint acts only as a pull to the centre line; that is a limit of the planner, not of MPC, and this data cannot
show what MPC with real corridors would do. T2 and T6: the limits were active (MPC on the tilt limit in 5.5–13.6 % of
samples over both levels, on the rate limit in at least 0.29 of command steps by either estimate), so "without active constraints MPC
is the LQR" is not the reason, and these tables cannot say what is; a sim run with equal settings could. **Cost to get
there:** the PID had the most changes tried and dropped (10 rows, against 1 and 2) and the most robot- or sim-tuned
thresholds (18 against 13 and 13); its lead in "case" rules kept in main is one row (2, 1, 1), which two single
reclassifications remove, and its L2 goals also came after two board adjustments.

| # | Claim (for MPC) | Deciding metric | Verdict |
|---|---|---|---|
| T1 | Preview: brakes before turns | braking distance before a turn, L2 (but the MPC entered L2 turns closest to its own turn speed: 1.24–1.44 times `v_turn`, against 1.50–2.04 PID and 2.40–3.03 LQR) | does not hold |
| T2 | Limits are planned for | cross-track after a held spot, L1 (rate-limit part: cannot tell) | does not hold |
| T3 | Walls are constraints | median wall clearance, L1, by a gap of 0.39 mm (but on L2 the MPC had more clearance than the LQR in every run) | does not hold |
| T4 | Smooth command | step size of the command (LQR smaller); power above 2 Hz holds | does not hold |
| T5 | Delay handled in the model | lateral weave on straights | cannot tell from this data |
| T6 | Optimal on the model | time / ideal time, and speed / reference speed on straights | does not hold |
| T7 | Real-time cost (a claim *against* MPC) | fallbacks and solves over 12 ms | holds |

A claim with several metrics takes its weakest verdict, read as holds > cannot tell > does not hold (4.2). Read the
other way, with "cannot tell" as the weakest, T1, T2, T3 and T6 would read "cannot tell from this data" instead of
"does not hold".

## 2. The runs and the settings

Source: `compare/part1_runs.csv`, `src/maze_control/config/{pid,lqr,mpc}.yaml` (unchanged since `a7ca002`).

| | L1 | L2 |
|---|---|---|
| PID | 3 runs, all goal | 3 runs, all goal |
| LQR | 4 runs, all goal | 3 runs, all goal |
| MPC | 3 runs, all goal | 4 runs, all goal |

The other folders of 2026-12-09 (`pid_pr101*`, `lqr_stall2`, `mpc_stall*`, `mpc_rho1e3`, `pid_slow`, `pid_smooth`) and
all runs of 2026-12-07 and 2026-12-08 are not in any performance table. They appear only in Part 3.

**The settings were not equal.**

| | PID | LQR | MPC |
|---|---|---|---|
| `v_ref`, reference speed on straights (m/s) | 0.15 | 0.10 | 0.20 |
| `v_turn`, reference speed at a 90° turn (m/s) | 0.06 | 0.04 | 0.08 |
| `a_ref`, reference acceleration (m/s²) | 0.3 | 0.15 | 0.3 |
| `max_rate`, tilt rate limit (rad/s) | 0.4 | 0.3 | 0.3 |
| `max_tilt`, tilt limit (rad) | 0.08 | 0.08 | 0.08 |
| ideal time, L1 (s; range over the runs) | 7.39–7.41 | 11.1–11.3 | 5.72–5.75 |
| ideal time, L2 (s; range over the runs) | 11.7 | 17.4 | 9.04–9.08 |

**Time to goal partly measures the speed that was asked for.** The MPC was asked to go twice as fast as the LQR on
straights. So every time result below is given twice: raw, and against the controller's own **ideal time**. A run's
ideal time is how long the level's route takes, from its start to the point where that run stopped, when driven
exactly at that controller's own reference speed profile (its `v_ref`, `v_turn` and `a_ref`; near the goal the
reference falls toward 0, so it is floored at 20 mm/s). The runs stop short of the route's end, where the
controller's own done check ends them: at 793–800 mm on L1 and 1121–1123 mm on L2 (`s_end` in `part1_runs.csv`), of
routes about 810 and 1138 mm long (`compare/routes/`). That last stretch is on the floored goal ramp, so counting it
would add ideal time that no run drives; it is left out. A ratio `time / ideal time` of 1 means the ball kept to the
speed that was asked for; above 1 it was slower.

![The settings were not equal](../../figures/stage5-compare/settings.png)

Terms used below, each defined once:

- **Cross-track**: the distance from the ball centre to the controller's own current planned path, in mm (the
  `cross_track` column of `states.csv`, as in `summary.yaml` and the earlier stage 5 docs). The path is replanned
  about every 0.45 s, so this is the error against the path the controller was following at that moment.
- **Route**: one fixed path per level (the first plan of PID run 1, from the bag). It is used only for arc length,
  for cutting runs into segments, for along-route speed and for the lateral offset in T5. Runs start up to about 9 mm
  from its first point.
- **Segments**: a sample is in a **turn** if it is within 20 mm (along the route) of one of the route's 90° turns; in a
  **held spot** if the ball stayed within 10 mm of where that span began for at least 0.5 s; otherwise on a
  **straight**. The repo's older "stall" uses the same test with 2 s; its count is given next to the held spots.
- **Speed ratio**: the median, over a segment, of the ball's speed along the route divided by the controller's own
  reference speed at that point. 1 means "as asked".
- **Wall contact**: wall clearance (gap between ball edge and nearest wall) below 0.5 mm.
- **On a limit**: the tilt command at 99 % or more of `max_tilt` on either axis; or a command step at 99 % or more of
  `max_rate` (two estimates, Section 4.1).
- **Slack** (MPC only): how far the MPC's plan leaves its corridor, at most, in mm (`slack_max_mm` in `mpc_solve.csv`).

Every metric covers the whole of each run's `states.csv`, which ends at the controller's own done check. The code
would cut a run at the first sample within 12 mm of the goal, but no run gets that close (closest 13.9 mm over the
record and Part 3 runs, from `states.csv` and the goal of the level's CAD), so it cuts nothing. A time to goal here can
still be shorter than in `summary.yaml`, because `states.csv` can start later than `summary.yaml`'s count: for PID L2
run 3, 12.0 s here (`part1_runs.csv`) against 12.6 s in `summary.yaml`, and the difference is at the start of the run.

## 3. Part 1: who is better where

**Answer.** By median the PID is fastest on both levels; run for run, in the record runs, it beats the LQR on L2 and
the MPC on L1 only. Against their own reference, the PID stays within 0.41 and the LQR within 0.27 of a time / ideal
time of 1 (over both levels). On L1 the PID's is 1.12–1.40 and the LQR's 0.911–0.954: the PID is above 1 and the LQR
below 1 in every run (the LQR ran faster than its own reference), so they do not overlap. On L2 the PID's is 1.02–1.18
and the LQR's 0.964–1.26, which overlap. The LQR is held longest on L2 by median; run for run only longer than the PID.
The MPC is slower than its own reference in every run: on straights, at turns and in total. Turn time and the number
of wall contacts per run overlap for all three; split by segment, some contact counts and times separate on L2 (3.2).

Every ranking in Parts 1 and 2 is a ranking of the 20 record runs. On L1 an earlier session the same day ranked the
MPC differently (Section 1, Section 6).

### 3.1 Per run

Source: `compare/part1_runs.csv` (`compare/part_summary.csv` holds the same ranges). Cells: min–max (median).

| L1 (n = 3 / 4 / 3) | PID | LQR | MPC |
|---|---|---|---|
| time to goal (s) | 8.26–10.4 (8.61) | 10.1–10.8 (10.4) | 11.0–11.9 (11.2) |
| time / ideal time | 1.12–1.40 (1.16) | 0.911–0.954 (0.932) | 1.91–2.06 (1.95) |
| replans | 3–8 (7) | 6–8 (7) | 7–11 (10) |
| wall contacts | 4–13 (9) | 7–10 (7.5) | 7–13 (12) |
| time in contact (s) | 0.181–0.779 (0.453) | 0.342–0.716 (0.556) | 0.514–0.918 (0.783) |
| held spots (≥ 0.5 s) | 1–3 (1) | 0–2 (1.5) | 3–5 (4) |
| stalls (≥ 2 s) | 0 | 0 | 0 |
| cross-track mean (mm) | 4.31–6.89 (5.84) | 5.81–8.42 (7.32) | 5.79–9.44 (7.36) |
| cross-track max (mm) | 21.9–57.9 (43.1) | 20.5–41.0 (36.3) | 24.7–50.0 (25.8) |

| L2 (n = 3 / 3 / 4) | PID | LQR | MPC |
|---|---|---|---|
| time to goal (s) | 12.0–13.8 (13.6) | 16.7–22.0 (20.1) | 13.1–20.0 (15.9) |
| time / ideal time | 1.02–1.18 (1.17) | 0.964–1.26 (1.16) | 1.45–2.20 (1.75) |
| replans | 19–23 (22) | 26–33 (28) | 20–32 (23.5) |
| wall contacts | 39–40 (39) | 34–47 (38) | 27–45 (34.5) |
| time in contact (s) | 4.10–4.27 (4.14) | 6.48–12.1 (7.73) | 3.91–5.99 (4.62) |
| held spots (≥ 0.5 s) | 1–3 (2) | 6–6 (6) | 2–8 (4.5) |
| stalls (≥ 2 s) | 0 | 0–2 (0) | 0 |
| cross-track mean (mm) | 4.29–5.00 (4.84) | 4.02–4.88 (4.32) | 5.04–7.96 (6.21) |
| cross-track max (mm) | 18.4–26.4 (23.3) | 19.5–43.8 (25.1) | 22.5–43.2 (36.6) |

What the per-run table shows, counting only cases where one controller's worst run beats the other's best:

- **Time to goal.** L1, in the record runs: PID (worst 10.4 s) and LQR (worst 10.8 s) were faster than the MPC (best
  11.0 s) in every run; PID and LQR overlap. (In an earlier session the same day the order on L1 was different; see
  Section 1 and Section 6.) L2: the PID (worst 13.8 s) was faster than the LQR (best 16.7 s) in every run; the MPC
  overlaps both.
- **Against the ideal time.** The MPC was furthest from its own reference in every run on both levels (L1: best 1.91
  against PID worst 1.40 and LQR worst 0.911; L2: best 1.45 against 1.18 and 1.26). The LQR on L1 was the only
  controller below 1 in every run (0.911–0.954): the ball ran faster than the LQR's own reference profile. This is
  as measured; the LQR's reference is the slowest of the three.
- **Contact time on L2.** PID (worst 4.27 s) and MPC (worst 5.99 s) spent less time in wall contact than the LQR
  (best 6.48 s) in every run. The number of contacts overlaps everywhere.
- **Cross-track on L2.** The MPC was furthest from its own path in every run (best 5.04 mm against PID worst 5.00 and
  LQR worst 4.88). This is close, and cross-track is to each controller's own path.

![Time to goal and time against ideal time](../../figures/stage5-compare/time_vs_ideal.png)

### 3.2 Per segment

Source: `compare/part1_segments.csv`. Cells: min–max (median). Time is the time spent in that segment type. A wall
contact (the same contacts as in 3.1) is counted once, in the segment of its deepest point; its time in contact is
split over the segments it passes through, so each run's three segments add up to its count and time in 3.1. Some
contacts pass through more than one segment type (on L2 some are long rides along a wall through a straight, a turn
and a held spot), so a segment can have time in contact with no contact counted in it (LQR L1 held spots: 0 contacts,
up to 0.0673 s).

| L1 | PID | LQR | MPC |
|---|---|---|---|
| straights: time (s) | 5.69–6.52 (6.08) | 7.51–8.54 (8.07) | 6.54–8.14 (7.48) |
| straights: speed ratio | 0.920–1.02 (0.997) | 1.12–1.23 (1.17) | 0.636–0.757 (0.691) |
| straights: cross-track mean (mm) | 4.51–9.40 (6.92) | 6.83–9.42 (8.28) | 7.04–10.9 (8.01) |
| straights: wall contacts | 2–12 (6) | 5–7 (6.5) | 5–12 (9) |
| straights: time in contact (s) | 0.132–0.766 (0.272) | 0.327–0.506 (0.379) | 0.359–0.565 (0.441) |
| turns: time (s) | 0.937–1.44 (1.25) | 1.40–1.57 (1.47) | 1.10–1.62 (1.26) |
| turns: speed ratio | 0.821–1.48 (1.46) | 1.23–1.75 (1.48) | 0.682–0.952 (0.711) |
| turns: cross-track mean (mm) | 2.70–7.83 (5.50) | 2.95–5.44 (3.99) | 3.79–6.36 (4.90) |
| turns: wall contacts | 1–3 (2) | 1–3 (1.5) | 1–2 (1) |
| turns: time in contact (s) | 0.0134–0.181 (0.0493) | 0.0151–0.210 (0.143) | 0.105–0.446 (0.218) |
| held: time (s) | 1.10–2.94 (1.34) | 0–1.61 (0.998) | 1.96–3.14 (2.86) |
| held: cross-track mean (mm) | 0.139–2.67 (0.312) | 1.88–4.68 (2.52), n = 3 | 3.17–7.90 (5.14) |
| held: wall contacts | 0 | 0 | 0–1 (1) |
| held: time in contact (s) | 0 | 0–0.0673 (0) | 0–0.0508 (0.0313) |

| L2 | PID | LQR | MPC |
|---|---|---|---|
| straights: time (s) | 7.81–7.97 (7.90) | 9.10–10.7 (9.11) | 6.99–14.1 (8.12) |
| straights: speed ratio | 0.8975–0.910 (0.899) | 0.8935–1.00 (0.947) | 0.544–0.698 (0.663) |
| straights: cross-track mean (mm) | 4.01–5.54 (4.15) | 5.57–6.40 (5.59) | 5.40–9.47 (6.99) |
| straights: wall contacts | 25–27 (25) | 16–31 (24) | 18–34 (20) |
| straights: time in contact (s) | 2.63–3.08 (2.95) | 3.43–4.91 (3.87) | 2.27–3.63 (3.45) |
| turns: time (s) | 2.55–4.97 (3.76) | 2.77–4.10 (3.11) | 3.01–3.58 (3.17) |
| turns: speed ratio | 1.01–1.51 (1.15) | 1.76–2.14 (1.81) | 0.723–0.977 (0.894) |
| turns: cross-track mean (mm) | 3.74–6.28 (6.09) | 3.28–5.46 (3.46) | 3.76–6.23 (4.14) |
| turns: wall contacts | 9–11 (10) | 4–7 (5) | 5–9 (7) |
| turns: time in contact (s) | 0.630–1.38 (0.964) | 0.582–1.19 (0.626) | 0.926–1.19 (0.981) |
| held: time (s) | 0.778–2.23 (1.51) | 4.89–9.68 (5.17) | 1.33–6.02 (3.71) |
| held: cross-track mean (mm) | 2.20–5.50 (3.01) | 2.01–2.93 (2.47) | 4.18–8.26 (4.75) |
| held: wall contacts | 2–5 (4) | 9–13 (10) | 0–13 (4) |
| held: time in contact (s) | 0.184–0.427 (0.259) | 2.47–6.60 (2.67) | 0–1.36 (0.450) |

LQR L1 run 3 had no held spot, so its held cross-track is empty.

- **Straights.** The MPC ran at 0.54–0.76 of its own reference speed on straights (over both levels), in every run below every PID and
  LQR run (their lowest: 0.8935). On L1 the PID was near its own (0.920–1.02) and the LQR above its own (1.12–1.23). The PID spent the least time on straights
  in every run on L1 (worst 6.52 s; LQR best 7.51 s, MPC best 6.54 s) and less than the LQR in every run on L2.
- **Turns.** The time in turns overlaps for all three on both levels. Near turns the PID and the LQR went faster than
  their own turn reference (speed ratio above 1 in every run but PID L1 run 1), the MPC slower than its own (below 1
  in every run).
- **Held spots.** On L1 the LQR was held less than the MPC in every run (worst 1.61 s; MPC best 1.96 s). On L2 the
  PID was held less than the LQR in every run (worst 2.23 s; LQR best 4.89 s). The MPC was held further from its
  own path: on L1 than the PID in every run (MPC best 3.17 mm, PID worst 2.67 mm), on L2 than the LQR in every run
  (MPC best 4.18 mm, LQR worst 2.93 mm); against the other controller on each level the ranges overlap.
- **Wall contacts by segment.** On L1 the contacts and the time in contact overlap for all three in every segment
  type. On L2 some separate. On straights the PID spent less time in contact than the LQR in every run (PID worst
  3.08 s, LQR best 3.43 s); the counts overlap. In turns the LQR had fewer contacts than the PID in every run (LQR
  worst 7, PID best 9); the time in contact overlaps. In held spots the PID had fewer contacts than the LQR in every run
  (PID worst 5, LQR best 9), and the PID (worst 0.427 s) and the MPC (worst 1.36 s) spent less time in contact than
  the LQR (best 2.47 s) in every run. The MPC overlaps the PID and the LQR everywhere else; by median it had the
  fewest contacts on L2 straights (20, against 25 and 24).

![Time per segment type](../../figures/stage5-compare/segments.png)

![Speed along the route against each controller's own reference](../../figures/stage5-compare/speed_along_route.png)

## 4. Part 2: does each theoretical MPC advantage show?

### 4.1 First: how often is a limit active?

**Answer: often.** The tilt limit is active in 1–26 % of samples (over all runs of both levels), depending on the controller and level, and the rate
limit in about 0.22 or more of command steps (lowest 0.2195) for every run of every controller by either estimate. So "this task never
asks for what MPC is good at" is not the answer here.

Source: `compare/part2_gate.csv` (tilt from `states.csv`; rate from `/board/tilt_cmd` in the bags,
`compare/tilt_cmd/`).

| share | | PID | LQR | MPC |
|---|---|---|---|---|
| tilt limit (samples) | L1 | 0.101–0.148 (0.124) | 0.0133–0.0608 (0.0342) | 0.0884–0.136 (0.131) |
| | L2 | 0.134–0.265 (0.179) | 0.0380–0.200 (0.0655) | 0.0553–0.109 (0.0709) |
| rate limit, per message | L1 | 0.600–0.648 (0.625) | 0.277–0.387 (0.344) | 0.291–0.438 (0.328) |
| | L2 | 0.662–0.777 (0.754) | 0.272–0.447 (0.381) | 0.390–0.475 (0.407) |
| rate limit, per step | L1 | 0.220–0.264 (0.250) | 0.335–0.456 (0.416) | 0.488–0.737 (0.578) |
| | L2 | 0.263–0.313 (0.292) | 0.319–0.527 (0.453) | 0.635–0.822 (0.695) |

**The rate-limit share is known only roughly.** The two estimates differ in method: "per message" divides each
command change by the time between received messages (which jitters); "per step" counts changes of at least 99 % of
`max_rate / 60`, the per-step limit of a 60 Hz controller. They differ by up to 0.46 in one run (PID L2 run 2: 0.777
against 0.313), and in opposite directions for the PID and the MPC: per message the PID is highest, per step the MPC
is highest and the PID lowest. So no verdict below rests on which controller is on the rate limit more. What both
estimates agree on is that no run is below about 0.22 (lowest 0.2195, PID L1 run 3, per step).

**Corridor slack is not counted as an active constraint.** It is reported under T3.

![Constraint activity](../../figures/stage5-compare/constraint_activity.png)

### 4.2 The verdict rules

Fixed before the numbers were seen (plan, Task 6). For each metric and level, take each controller's runs; "better"
is the direction the design's "should show as" column gives.

- **Holds**: on both levels MPC's worst run is better than the best run of the LQR and of the PID.
- **Does not hold**: on at least one level another controller's worst run is better than MPC's best; or the ranges
  overlap and the medians are within 20 % of each other on both levels (no advantage of practical size). "Within
  20 %" is read as: MPC's median and each other median differ by at most 20 % of the larger; reading it as 20 % of
  MPC's median gives the same verdicts here.
- **Cannot tell from this data**: anything else, and any claim whose metric needs data this set does not have.
- A claim with several metrics takes the weakest verdict among them, read as holds > cannot tell > does not hold
  (a metric that shows the claim failing outweighs one that cannot decide). Read the other way, with "cannot tell"
  as the weakest, T1, T2, T3 and T6 would be "cannot tell" instead of "does not hold"; each section shows the
  verdict of every metric so both readings can be seen.
- T7 is a claim against MPC: it holds if any run has more than 1 % of solves over 12 ms, or any fallback.

Per-run metric tables: `compare/part2_runs.csv` (one row per run), `compare/part2_turns.csv` (one row per turn and run).

### 4.3 T1. Preview: MPC sees the turn 0.5 s ahead and brakes before it

**Verdict: does not hold.** Decided by the braking distance on L2, where every PID and LQR run braked earlier than
the best MPC run.

*Theory.* The MPC's horizon is 30 steps at 60 Hz, 0.5 s (`mpc.yaml`), so it sees a turn before it reaches it and can
start slowing down early. A controller with no look-ahead cannot. But the PID and the LQR here are not such
controllers: they track a speed profile that already slows to `v_turn` before each turn at `a_ref` (the PID also has a
`lead_time`), which is a hand-made preview.

*Metrics* (per run; turn values are the median over the level's turns: 2 on L1, 6 on L2):

| | | PID | LQR | MPC |
|---|---|---|---|---|
| braking distance before a turn, mm (higher = earlier) | L1 | 44.2–104 (48.5) | 95.6–135 (113) | 105–161 (160) |
| | L2 | 73.5–149 (136) | 99.9–135 (104) | 30.4–65.3 (37.1) |
| overshoot after a turn, mm (median over turns; lower better) | L1 | 12.4–26.2 (12.6) | 7.71–11.5 (10.8) | 11.1–24.1 (14.5) |
| | L2 | 8.78–12.6 (11.2) | 7.20–11.5 (7.39) | 7.25–10.9 (7.87) |
| wall contacts at turns (lower better) | L1 | 2–3 (3) | 1–4 (2.5) | 2–4 (3) |
| | L2 | 31–34 (32) | 32–38 (37) | 18–35 (27) |

Braking distance is how far before the turn the along-route speed first drops below 90 % of its median on the
straight leading to the turn (0 = no braking before the turn). Every PID and LQR turn had a braking distance above 0;
one MPC turn (L2 run 1, first turn) had 0. Overshoot is the largest cross-track in the 100 mm after the turn. Turn
contacts count wall contacts from 20 mm before to 100 mm after each turn.

- Braking distance: L2, PID worst 73.5 mm and LQR worst 99.9 mm are both above MPC best 65.3 mm. **Does not hold.**
- Overshoot (median over turns): ranges overlap on both levels; medians on L1 differ by more than 20 % (MPC 14.5, LQR
  10.8). **Cannot tell.** The largest overshoot per run (`overshoot_max`) gives the same verdict.
- Turn contacts: ranges overlap; L2 medians differ by more than 20 % (MPC 27, LQR 37). **Cannot tell.**

The rule may mislead here: braking later is not worse if the ball arrives at its turn speed, and on L2 the MPC came
into turns at 1.24–1.44 times its own `v_turn` (median over turns), against 1.50–2.04 for the PID and 2.40–3.03 for
the LQR.

*Why not.* The design's reason is that the PID and the LQR get the same preview from their speed profile. The data
fit it: both braked before every turn of every run, at 44–149 mm (medians per run, over both levels). The data cannot show that the
profile is the cause; they show only that the PID and LQR did not lack braking before turns.

![Turns: entry speed against overshoot](../../figures/stage5-compare/turns.png)

### 4.4 T2. Limits are planned for: tilt and rate limits are constraints, not clips

**Verdict: does not hold.** Decided by the cross-track after a held spot on L1 (the LQR's worst run beat the MPC's
best). The rate-limit part cannot be told.

*Theory.* The MPC plans with the tilt and rate limits as constraints, so it should not push the ball off its path when
the command is at a limit, and it should not wind up (build a push that overshoots once the ball breaks free). The PID
and the LQR clip their command at the limits after computing it.

*Metrics:*

| | | PID | LQR | MPC |
|---|---|---|---|---|
| share of samples on the tilt limit with cross-track > 10 mm | L1 | 0.0256–0.0507 (0.0391) | 0–0.0185 (0.00643) | 0.0172–0.0403 (0.0342) |
| | L2 | 0.0420–0.0469 (0.0439) | 0–0.00674 (0.00463) | 0.00341–0.0584 (0.0157) |
| cross-track in the 1 s after a held spot, mm (median over spots) | L1 | 10.6–14.2 (12.6) | 8.83–11.0 (10.9), n = 3 | 12.8–17.2 (13.5) |
| | L2 | 6.55–7.21 (6.73) | 6.28–7.05 (6.74) | 6.74–12.1 (7.98) |

The second metric stands for windup: if a push built up while the ball was held, the ball swings wide when it breaks
free. LQR L1 run 3 had no held spot (n = 3).

- On the tilt limit and off the path: the MPC's range overlaps both others on both levels, and its median differs
  from the LQR's by more than 20 % (L1 0.0342 against 0.00643). **Cannot tell.**
  The same share taken only over the samples on the limit (`off_path_given_on_limit`) also gives cannot tell.
- After a held spot: L1, LQR worst 11.0 mm is below MPC best 12.8 mm. **Does not hold.** The largest value per run
  (`after_held_overshoot_max`) gives the same, on both levels (L2: PID worst 8.02 mm, MPC best 17.3 mm).
- Rate limit: no metric here compares how the controllers handle the rate limit, and the share itself is known only
  roughly (4.1). **Cannot tell.**

*Why not.* The design lists two reasons. "The limits are rarely active" does not fit: the gate (4.1) has the MPC on the
tilt limit in 5.5–13.6 % of samples (over both levels) and on the rate limit in at least 0.29 of steps by either estimate. "All three sit
on `max_tilt` at stall spots, where planning does not help" cannot be checked with these tables: none splits the time
on the limit by segment. A hypothesis, not tested here: the MPC's integral bias, which builds while the ball is slow
(`mpc.yaml`, stall rule), may still be in the plan when the ball breaks free.

### 4.5 T3. Walls are constraints (corridors)

**Verdict: does not hold.** Decided by the median wall clearance on L1 (PID's worst run had more clearance than MPC's
best).

*Theory.* The MPC is given a corridor per step of the plan (a box the ball centre must stay in, softened by slack), so
it should keep off the walls: more clearance, fewer contacts, slack near 0.

*What the corridors really are.* The planner's corridors are 0 mm wide in the 40 mm channels, and have been since the
corridor code was written on 2026-11-19 (`grow_corridor`, commit 6f183ea, returns cell centres). A 40 mm channel minus
2 × (12.5 mm ball radius + 3 mm wall margin) leaves 9 mm for the ball centre, which is one row of 5 mm cells, so the
corridor from cell centre to cell centre is 0 mm wide. This was noticed on 2026-12-09 (commit 4ddf4d6). **This is a
limit of the planner's corridors, not of MPC: the ball centre really has 9 mm.** With a 0 mm corridor the "wall
constraint" is a pull toward the centre line, and slack measures how far the plan is off that line, not how close it
is to a wall.

*Metrics:*

| | | PID | LQR | MPC |
|---|---|---|---|---|
| wall clearance, median (mm; higher better) | L1 | 10.2–11.9 (11.1) | 10.1–11.8 (11.0) | 9.03–9.76 (9.23) |
| | L2 | 1.25–1.69 (1.63) | 0.311–1.06 (0.872) | 1.43–2.66 (2.33) |
| wall clearance, 5th percentile (mm) | L1 | −0.658–1.58 (0.0591) | −0.201–0.667 (0.0216) | −0.369–−0.0727 (−0.251) |
| | L2 | −1.41–−1.30 (−1.41) | −0.960–−0.543 (−0.641) | −2.03–−0.870 (−1.17) |
| wall contacts | L1 | 4–13 (9) | 7–10 (7.5) | 7–13 (12) |
| | L2 | 39–40 (39) | 34–47 (38) | 27–45 (34.5) |
| time in contact (s) | L1 | 0.181–0.779 (0.453) | 0.342–0.716 (0.556) | 0.514–0.918 (0.783) |
| | L2 | 4.10–4.27 (4.14) | 6.48–12.1 (7.73) | 3.91–5.99 (4.62) |

A negative clearance means the measured ball position overlaps the wall (contact plus measurement error).

- Median clearance: L1, PID worst 10.2 mm (10.15) and LQR worst 10.1 mm (10.11) are above MPC best 9.76 mm.
  **Does not hold.**
- 5th percentile, contacts, contact time: ranges overlap on both levels and the medians differ by more than 20 % on
  at least one level. **Cannot tell.**

The rule may mislead here: it is decided on L1 by a gap of 0.39 mm (PID worst 10.15 against MPC best 9.76), while on
L2 the MPC had the highest median clearance of the three (its range overlaps the PID's) and more than the LQR in every run (MPC worst 1.43 mm, LQR
best 1.06 mm).

*Slack* (MPC only; source `compare/part2_runs.csv`):

| | L1 (n = 3) | L2 (n = 4) |
|---|---|---|
| share of solves with slack > 0 | 0.717–0.848 (0.763) | 0.960–0.978 (0.964) |
| share of solves with slack > 5 mm | 0.277–0.559 (0.356) | 0.525–0.750 (0.602) |
| median wall clearance while slack ≤ 5 mm | 10.2–11.5 (11.1) | 3.19–4.17 (4.01) |
| median wall clearance while slack > 5 mm | 5.58–8.10 (5.79) | 0.301–2.12 (0.602) |

The plan is off the centre line in 72–98 % of solves (over both levels). When it is more than 5 mm off, the ball is nearer a wall, as
expected when the only room is 9 mm around the centre line.

*Why not.* The design's reason is the 0 mm corridors. The data fit it: slack is above 0 in most solves, and large
slack comes with a ball near a wall. As built, the wall constraint cannot act as a wall constraint, so this data cannot
show what MPC with real corridors would do.

### 4.6 T4. Smooth command

**Verdict: does not hold.** Decided by the step size of the command: the LQR's worst run had smaller steps than the
MPC's best on both levels (x axis). The MPC had the least power above 2 Hz in every run, which on its own would hold.

This claim is scored from the tilt command alone. The separate board-vibration analysis (`VIBRATION.md`, planned in
`docs/superpowers/plans/2026-12-10-board-vibration-analysis.md`) does not exist yet; until it does, nothing here says
how much the board itself shook.

*Theory.* The MPC has a cost on command steps (`r_du` 20000) and the rate limit as a constraint, so its command should
change in small, smooth steps. But the LQR also has a cost on command steps (`r_du` 10000, `lqr.yaml`), so theory
predicts a smooth LQR command too. The PID has none.

*Metrics* (source: the full-rate command from the bags, `compare/tilt_cmd/`):

| | | PID | LQR | MPC |
|---|---|---|---|---|
| step RMS, x axis (deg) | L1 | 0.266–0.287 (0.271) | 0.145–0.166 (0.155) | 0.175–0.185 (0.177) |
| | L2 | 0.287–0.317 (0.305) | 0.150–0.181 (0.175) | 0.190–0.215 (0.197) |
| step RMS, y axis (deg) | L1 | 0.314–0.334 (0.324) | 0.192–0.212 (0.196) | 0.211–0.251 (0.223) |
| | L2 | 0.325–0.341 (0.326) | 0.172–0.207 (0.189) | 0.215–0.241 (0.220) |
| share of the command's power above 2 Hz | L1 | 0.0428–0.0480 (0.0477) | 0.0290–0.0402 (0.0320) | 0.0184–0.0219 (0.0188) |
| | L2 | 0.0738–0.0882 (0.0863) | 0.0634–0.0792 (0.0783) | 0.0430–0.0599 (0.0506) |

- Step RMS, x: LQR worst 0.166 (L1) and 0.181 (L2) are below MPC best 0.175 and 0.190. **Does not hold.** (y: L2
  LQR worst 0.207, MPC best 0.215, does not hold; on L1 they overlap by a hair, 0.212 against 0.211.)
- Power above 2 Hz: MPC worst 0.0219 (L1) and 0.0599 (L2) are below the best of the others (LQR 0.0290, 0.0634).
  **Holds.**
- Reversals of the command's direction per second (also in `part2_runs.csv`) are not one of the design's "should
  show as" measures; they overlap and would give cannot tell, which does not change the verdict.

The rule may mislead here: the two metrics measure different things (size of each step against how much of the
command is fast wiggle), and the MPC is ahead on the second. Against the PID alone the MPC is better on step size
(both axes) and power above 2 Hz in every run on both levels.
`command.png` plots the step RMS of both axes combined; the table above gives each axis.

*Why not.* The design gives two reasons: the LQR has `r_du` too, and replans (here 7–11 per run on L1 and 20–32 on L2
for the MPC; `part1_runs.csv`) step the reference. The data show that the LQR's steps were smaller; they cannot tell
whether that comes from its `r_du`, from its lower asked-for speed (`v_ref` 0.10 against 0.20), or from how replans
hit each controller. These reasons cannot be told apart with this data.

![Tilt command: step size and power above 2 Hz](../../figures/stage5-compare/command.png)

### 4.7 T5. Delay handled in the model

**Verdict: cannot tell from this data.**

*Theory.* The MPC predicts the ball through the measured delay (0.06 s), so it should weave less across the path on
straights. But the LQR uses the same model and the same delay predictor (`mpc_law.py`: the MPC "wraps the CFTOC with
the LQR's estimation"), so theory predicts no difference between the two. The PID was tuned on the robot around the
delay.

*Metric:* RMS of the lateral offset from the route on straights, after removing its mean on each straight (mm; lower
better). This is the offset from the fixed route, so it also contains the shifts of the replanned path.

| | PID | LQR | MPC |
|---|---|---|---|
| L1 | 5.48–16.0 (12.6) | 7.30–11.1 (10.8) | 6.90–18.7 (8.60) |
| L2 | 3.21–6.64 (4.00) | 3.92–5.34 (4.19) | 3.21–20.1 (4.26) |

The ranges overlap on both levels; on L1 the MPC median is more than 20 % below the PID's (8.60 against 12.6), so the
"no advantage" branch does not apply either. The dominant weave frequency (`lateral_freq`) spreads over 0.2–2.8 Hz
across the runs of both levels and is not used.

### 4.8 T6. Optimal on the model

**Verdict: does not hold.** Decided by time against ideal time and by speed against reference on straights: on both
levels, every PID and LQR run was closer to its own reference than the best MPC run.

*Theory.* The MPC solves for the best command over 0.5 s on its model, with the limits inside the problem. With its
terminal cost set to the LQR's (`terminal_cost: lqr`) and no constraint active, it is the LQR, but only with `r_du`
0 (`mpc.yaml`: "with r_du > 0 it is not the cost-to-go"); it runs with `r_du` 20000. So in theory it should follow its
own reference at least as well as the LQR, and better when limits are active.

*Metrics* ("closer to its own reference" read as distance from 1 for the two ratios):

| | | PID | LQR | MPC |
|---|---|---|---|---|
| time / ideal time | L1 | 1.12–1.40 (1.16) | 0.911–0.954 (0.932) | 1.91–2.06 (1.95) |
| | L2 | 1.02–1.18 (1.17) | 0.964–1.26 (1.16) | 1.45–2.20 (1.75) |
| speed ratio on straights | L1 | 0.920–1.02 (0.997) | 1.12–1.23 (1.17) | 0.636–0.757 (0.691) |
| | L2 | 0.8975–0.910 (0.899) | 0.8935–1.00 (0.947) | 0.544–0.698 (0.663) |
| cross-track mean on straights (mm) | L1 | 4.51–9.40 (6.92) | 6.83–9.42 (8.28) | 7.04–10.9 (8.01) |
| | L2 | 4.01–5.54 (4.15) | 5.57–6.40 (5.59) | 5.40–9.47 (6.99) |

- Time / ideal time: MPC best is 0.913 (L1) and 0.448 (L2) from 1; PID worst 0.404 and 0.180, LQR worst 0.0891 and
  0.264. **Does not hold.**
- Speed ratio on straights: MPC best is 0.243 (L1) and 0.302 (L2) from 1; PID worst 0.0803 and 0.103, LQR worst 0.230
  and 0.107. **Does not hold.**
- Cross-track on straights: ranges overlap; L2 medians differ by more than 20 %. **Cannot tell.**

*Why not.* The design gives two reasons. "Without active constraints MPC is the LQR" does not fit: limits were active
(4.1), and that reason would predict an MPC about as good as the LQR, not worse. "The plant has stiction and tile
seams that no model here has" would hit all three controllers, and the MPC was slow on straights too, outside held
spots and turns (0.54–0.76 of its reference, over both levels). Neither reason is supported by these tables, and they
cannot say what else it is. Candidates, all hypotheses not tested here: the MPC asks for the most speed and may ask for
more than this board gives at `max_tilt` 0.08; its cost trades speed against the pull to the 0 mm corridor; the rate
limit (known only roughly). The first fits L1 badly: earlier on 2026-12-09 the same MPC code and config on the same L1
board took 7.01–7.67 s (Section 6), against 11.0–11.9 s in the record runs, so on L1 the board did give the MPC more
speed than it took in the record runs. What changed between the two sessions is not known (Section 6). A sim run with
equal settings would separate the first candidate from the others.

### 4.9 T7. Real-time cost (a claim against MPC)

**Verdict: holds.** Every L2 run had fallbacks, and two L2 runs had more than 1 % of solves over the 12 ms budget.

*Theory.* The MPC solves a QP every period (60 Hz, 16.7 ms); the PID and the LQR evaluate a fixed formula. A solve that fails or
takes longer than 12 ms (`solve_budget`) is a fallback: the MPC plays the next step of its last good plan; after 5
failures in a row (`max_fallback`) it levels the board.

Source: `compare/part2_runs.csv`, from `mpc_solve.csv`.

| | L1 (n = 3) | L2 (n = 4) |
|---|---|---|
| solve time, median per run (ms) | 3.36–3.59 (3.53) | 4.70–5.73 (5.47) |
| solve time, 95th percentile (ms) | 7.17–7.89 (7.22) | 10.5–10.8 (10.7) |
| solve time, max (ms) | 11.8–15.5 (12.0) | 14.4–15.9 (15.3) |
| share of solves over 12 ms | 0–0.00306 (0.00154) | 0.00693–0.0115 (0.00918) |
| fallbacks per run | 0–2 (2) | 6–12 (10.5) |
| most failed solves in a row | 0–1 (1) | 1–3 (1.5) |
| board levelled by the MPC (mode "level") | 0 in every run | 0 in every run |

The runs over 1 %: L2 run 1 (0.0105) and L2 run 3 (0.0115). The column `n_level` in `part2_runs.csv` counts solves in
the solver mode named "level"; it is not a maze level. It was 0 in every run: the 5-in-a-row limit was never reached.

## 5. Part 3: what it took to get there

**Answer.** The PID took the most trial and error: 10 changes tried and dropped against 1 (LQR) and 2 (MPC), and 18
robot- or sim-tuned thresholds in its config against 13 and 13. In case rules kept in main it leads by one row (2, 1, 1), which
is within the reach of single reclassifications. All three were changed after L2 robot runs that missed the goal, and no
before/after row can credit one change alone with an L2 goal.

### 5.1 The change table and the classes

Source: `compare/part3_changes.csv` (48 rows, every commit to the three controllers from 2026-12-06 to 2026-12-09 on
any branch, plus uncommitted edits and changes outside the controllers), `compare/part3_params.yaml`. Each change is
in one class, by one rule for all three controllers:

- **model**: a measured value corrected (delay, arm lag).
- **general**: a mechanism that works on any stall or anywhere on any maze, even if one spot motivated it (stall
  integrator, state-age predictor, done at goal).
- **case**: a threshold or value whose recorded reason names a place or one observed situation (for example the PID's
  `along_lead` for the L2 lower-left wall tip, or tuning for the L2 bottom-row step).
- A commit that holds both is split into two rows. Changes outside the controllers (board adjustments, camera exposure,
  planner corridors) are listed as **shared** and counted for no controller, as are rows that do not change that
  controller's command (logging, the sim).

Two PID changes named below: the **speed mode** (`1e3758b`) makes the PID push the ball to a reference speed along
its path, on the same speed profile the LQR and MPC use; the **unstick** (`b55ec28`, dropped) rolls a stalled ball
back and sends it at the spot again.

Counts (rows in main + tried and dropped; recounted from the CSV with `compare_history.py counts`):

| | model | general | case | numeric parameters in main's config: thresholds / all |
|---|---|---|---|---|
| PID | 0 | 5 + 7 | 2 + 3 | 18 / 31 |
| LQR | 1 | 4 + 0 | 1 + 1 | 13 / 31 |
| MPC | 1 | 7 + 1 | 1 + 1 | 13 / 38 |

The case rows kept in main: PID `d39298f` (values: `along_lead`, `stuck_window`, `stuck_radius`, for the L2 lower-left
tip and the 12-08 rocking ball) and `d4508a5` (L2 bottom-row step); LQR `5093777` (stall thresholds for the bottom-row
step); MPC `7d63ef6` (`v_stall` 0.03 for a ball rocking at a sticking spot). Thresholds are values tuned on the robot
or in the sim to a situation (stall tests, reference speeds, tracker windows); the full list is in `part3_params.yaml`.

**The counts are small and some classes are close calls.** How the case counts move under each single close call
(recounted from `part3_changes.csv`):

| close call (class now) | other reading | case in main PID / LQR / MPC | case dropped PID / LQR / MPC |
|---|---|---|---|
| as classified | | 2 / 1 / 1 | 3 / 1 / 1 |
| `d39298f` values (case) | general | 1 / 1 / 1 | 3 / 1 / 1 |
| `5093777` LQR thresholds (case) | general | 2 / 0 / 1 | 3 / 1 / 1 |
| `7d63ef6` `v_stall` 0.03 (case) | general | 2 / 1 / 0 | 3 / 1 / 1 |
| `89f5c36` MPC `max_tilt` back to 0.08 (general) | case | 2 / 1 / 2 | 3 / 1 / 1 |
| `a43787a` PID `kp` 2.0 part (general) | case | 3 / 1 / 1 | 3 / 1 / 1 |
| `b55ec28` PID unstick (general) | case | 2 / 1 / 1 | 4 / 1 / 1 |
| PID `i_max` and `max_rate` 0.2 edits (general) | case | 2 / 1 / 1 | 4 or 5 / 1 / 1 |
| `0201727`, `435a9c6` PID L2 retunes (general) | case | 2 / 1 / 1 | 4 or 5 / 1 / 1 |
| `ceac542` + `2d0245a` values (case) | general | 2 / 1 / 1 | 1 / 1 / 1 |
| `10fcf44` PID `i_n_max` + `max_rate` part (case) | general | 2 / 1 / 1 | 2 / 1 / 1 |
| `1ed6de9` LQR integral for L2 only (case) | general | 2 / 1 / 1 | 3 / 0 / 1 |

Two single readings remove the PID's one-row lead in main (`d39298f`, `89f5c36`). Three widen it: `a43787a` over both
other controllers, `5093777` over the LQR, `7d63ef6` over the MPC. The dropped case count of the PID moves from 1 to 5
under single readings.

![Changes by class and parameters by kind](../../figures/stage5-compare/changes.png)

### 5.2 Before and after each change

**Answer.** No row shows one controller change fixing something on L2: every row that goes from no goal to goal also
has a board, camera-rate or other code change on one side, and the rows with no such change show no fix.

Source: `compare/part3_before_after.csv` (computed with the Part 1 code on the run folders of 2026-12-07 to
2026-12-09). Each side gives the day, the board state, the outcomes (goal / timeout / stopped by hand, "ctrl-c"), the
time to goal of the goal runs, and the longest held spot (s, at x, y in mm). Board states: "L1 board" (the same L1
board on every day); on L2 "12-08 before fix" and "12-08 after fix" (the right-wall trap re-seated about 16:33), and
"12-09 first" and "12-09 second" (second adjustment about 06:50). The note column is computed: a row with a note
cannot be read as "this change did it". It rests on two lookups entered by hand from the day READMEs
(`WORKTREE_EDITS`, controller edits a run set ran with in the working tree, and `RUN_COMMIT`, the commit of a run
whose `summary.yaml` names none, both in `compare_history.py`); an error there would change the notes.

| change | ctrl | class | level | day before → after | board before / after | outcomes (n, goal time s) before → after | longest held (s, at) before → after | note |
|---|---|---|---|---|---|---|---|---|
| a43787a | PID | general | L1 | 12-07 → 12-07 | L1 board | goal 1 (n=1, 45.5) → goal 6 (n=6, 12.2–13.9) | 11.9 (9, 17) → 1.1 (−120, 111) | other changes too: cf1b2e5 |
| ceac542 | PID | case | L1 | 12-07 → 12-07 | L1 board | goal 3 (n=3, 12.2–13.7) → goal 3 (n=3, 12–13.5) | 0.8 (7, 19) → 1.0 (7, 20) | – |
| 2d0245a | PID | general | L1 | 12-07 → 12-07 | L1 board | goal 3 (n=3, 12.2–13.7) → goal 3 (n=3, 11.5–12.8) | 0.8 (7, 19) → 1.1 (−118, 119) | other parts of the same commit too |
| 1e3758b | PID | general | L1 | 12-07 → 12-09 | L1 board | goal 6 (n=6, 12.2–13.9) → goal 3 (n=3, 8.5–10.8) | 1.1 (−120, 111) → 1.7 (94, −89) | other changes too: d39298f, d4508a5 |
| 1e3758b | PID | general | L2 | 12-08 → 12-09 | 12-08 after fix / 12-09 first | ctrl-c 1 (n=1) → goal 1, timeout 2 (n=3, 15) | 23.5 (129, −20) → 70.7 (6, 83) | board changed too; camera rate changed too (43 → 59 Hz); other changes too: d39298f, d4508a5 |
| b55ec28 | PID | general | L2 | 12-08 → 12-08 | 12-08 before fix | timeout 1 (n=1) → ctrl-c 2 (n=2) | 82.7 (129, −21) → 4.5 (129, −19) | – |
| 0201727 | PID | general | L2 | 12-09 → 12-09 | 12-09 second | goal 3 (n=3, 12.9–15) → goal 3 (n=3, 13.4–16.5) | 3.2 (−100, −120) → 1.6 (−80, −56) | – |
| 435a9c6 | PID | general | L2 | 12-09 → 12-09 | 12-09 second | goal 3 (n=3, 13.4–16.5) → goal 1 (n=1, 22) | 1.6 (−80, −56) → 1.6 (−79, 70) | other changes too: `max_rate` 0.2 working-tree edit |
| 71eecb8 | LQR | general | L1 | 12-07 → 12-09 | L1 board | goal 6 (n=6, 9.48–18.1) → goal 3 (n=3, 6.83–10) | 7.1 (−102, −34) → 1.7 (113, 47) | other changes too: 2f7c7c1, 5093777 |
| 71eecb8 | LQR | general | L2 | 12-08 → 12-08 | 12-08 after fix | ctrl-c 2 (n=2) → goal 3 (n=3, 17.4–21.4) | 12.6 (75, −129) → 3.1 (−78, −59) | camera rate changed too (30 → 46 Hz) |
| 2f7c7c1 | LQR | general | L2 | 12-08 → 12-08 | 12-08 after fix | goal 3 (n=3, 17.4–21.4) → ctrl-c 1 (n=1) | 3.1 (−78, −59) → 15.3 (73, −129) | – |
| 5093777 | LQR | case | L2 | 12-08 → 12-09 | 12-08 after fix / 12-09 second | ctrl-c 1 (n=1) → goal 3 (n=3, 16.8–19.4) | 15.3 (73, −129) → 2.5 (−79, −66) | board changed too |
| 37c03bb | MPC | general | L1 | 12-07 → 12-09 | L1 board | goal 3 (n=3, 7.71–9.39) → goal 3 (n=3, 7.01–7.67) | 1.1 (−119, 107) → 1.1 (−119, 111) | other changes too: 4ddf4d6, 7d63ef6, 89f5c36, abf24cc |
| 37c03bb | MPC | general | L2 | 12-08 → 12-08 | 12-08 before fix / 12-08 after fix | timeout 1 (n=1) → goal 3 (n=3, 17.8–34.3) | 26.5 (−79, −60) → 3.5 (28, 80) | board changed too; other changes too: abf24cc |
| 7d63ef6 | MPC | general | L2 | 12-08 → 12-09 | 12-08 after fix / 12-09 second | goal 3 (n=3, 17.8–34.3) → goal 3 (n=3, 13.7–17.3) | 3.5 (28, 80) → 1.0 (−80, −57) | board changed too; other parts of the same commit too (`v_stall` 0.03, `max_tilt` 0.085) |
| 3db7ad9 | MPC | general | L2 | 12-08 → 12-08 | 12-08 before fix / 12-08 after fix | timeout 1 (n=1) → ctrl-c 1 (n=1) | 26.5 (−79, −60) → 60.3 (73, −129) | board changed too |
| 89f5c36 | MPC | general | L2 | 12-09 → 12-09 | 12-09 second | goal 3 (n=3, 13.7–17.3) → goal 3 (n=3, 13.4–25.9) | 1.0 (−80, −57) → 1.3 (−123, 127) | – |
| 4ddf4d6 | MPC | general | L2 | 12-09 → 12-09 | 12-09 second | goal 3 (n=3, 13.4–25.9) → goal 3 (n=3, 14.7–28.1) | 1.3 (−123, 127) → 0.9 (11, 81) | – |
| board fix, right-wall trap | (PID code) | shared | L2 | 12-08 → 12-08 | 12-08 before fix / 12-08 after fix | timeout 1 (n=1) → ctrl-c 1 (n=1) | 82.7 (129, −21) → 23.5 (129, −20) | board changed too (this row is the board); camera rate changed too (55 → 43 Hz) |
| second board adjustment | (PID code) | shared | L2 | 12-09 → 12-09 | 12-09 first / 12-09 second | goal 1, timeout 2 (n=3, 15) → goal 3 (n=3, 12.9–15) | 70.7 (6, 83) → 3.2 (−100, −120) | board changed too (this row is the board); same PID code (d4508a5) on both sides |

What the rows show and what they cannot separate:

- **Rows with no note** (one change, same board, same camera rate, nothing else changed): `ceac542`, `b55ec28`,
  `0201727`, `89f5c36`, `4ddf4d6`, and `2f7c7c1`. None shows a change fixing something: the PID unstick went from 0
  of 1 to 0 of 2 goals and the ball was still held at (129, −19); the LQR's first stall integrator went from 3 of 3
  to 0 of 1; the rest are goal on both sides with small changes in time.
- **Every row that goes from no goal to goal has a note**, so none can be read as "this change fixed it": `71eecb8`
  (camera rate changed too), `37c03bb` L2 (board and `abf24cc` too), `5093777` (board changed too), and `1e3758b` L2
  (board, camera rate and two more PID commits; and it ends at 1 of 3 goals).
- **Across the second board adjustment, the same PID code went from 1 goal in 3 to 3 in 3 on L2** (code `d4508a5` on
  both sides; before: two timeouts, held 70.7 s at (6, 83); after: goal in 12.9–15 s). This row is the board change
  itself, with 3 runs on each side in one morning, so it cannot be read as an effect of any code change.
- The L1 rows across days (`1e3758b`, `71eecb8`, `37c03bb`) are on the same L1 board, but each after side carries two
  to four more changes of that controller, so they do not credit one change either.

### 5.3 Does "PID needed more case rules" hold?

**Partly, and less than it sounds.** What the tables show:

- **More tried and dropped**: PID 10 rows (7 general, 3 case), LQR 1, MPC 2. This is the clearest difference, and most
  of the PID's are general retunes and stall-handling variants, not case rules.
- **More thresholds in the config**: PID 18, LQR 13, MPC 13 (`part3_params.yaml`).
- **Case rows in main: PID 2, LQR 1, MPC 1.** A lead of one row, removed by either of two single reclassifications
  (5.1).

What they do not show:

- That a stall integrator was what got the PID to the L2 goal. The PID already had one on 12-07 (`a43787a`; the 12-08
  main build `69c341f` has it in `pid.yaml`), and it still missed the L2 goal in both 12-08 runs in the table (the
  `b55ec28` and `1e3758b` before sides). Its L2 goals came only after the speed mode (`1e3758b`, general), its two
  case rows kept in main (`d39298f`, `d4508a5`), and two board adjustments: 1 of 3 on the 12-09 first board, and 3
  of 3 after the second adjustment with the same code.
- That the LQR and MPC needed no robot tuning: each also carries one case value from L2 runs (`5093777`, `7d63ef6`),
  and their own L2 goals came with a board fix or a camera-rate change as well (5.2).

## 6. Limits of this analysis

- **3 or 4 runs per controller and level.** Ranges of three or four runs can move with one more run. That is why no
  statistics are used and why many verdicts are "cannot tell".
- **One session per controller.** Earlier on 2026-12-09, on the same L1 board and with the same controller configs,
  the runs took: PID 8.5–10.8 s (`d4508a5`), LQR 6.83–10.0 s (`5093777`), MPC 7.01–7.67 s (`4ddf4d6`), from the
  "after" sides of the L1 rows in `part3_before_after.csv`. In that session the MPC was faster than the PID in every
  run (MPC worst 7.67 s, PID best 8.5 s) and overlapped the LQR; in the record runs it was slower than both in every
  run. So the L1 order of the record runs is not a property of the controllers alone. In git, those commits differ from `a7ca002` in the
  controllers' config and code only in the sim model (`common/ball_sim.py`) and, for the MPC, in the LQR's
  stall-integrator code in `lqr/lqr_law.py`, whose class the MPC also uses for its state estimate. The record set's MPC L1 runs took 11.0–11.9 s. These runs are not
  in the performance tables (other session), and the cause of the difference is not known: the record runs also
  recorded bags, and the README does not give the camera exposure of the morning L1 runs.
- **Unequal settings.** The three were asked for different speeds and accelerations (Section 2). The ratios to each
  controller's own reference correct for part of that, but a controller asked for more may also run into the board's
  limits more.
- **The rate-limit share is known only roughly**: two estimates that disagree by up to 0.46 and rank the controllers
  differently. There are no rate-limit numbers outside the 12-09 bags, so none for 12-07 or 12-08.
- **The wall constraint was not tested as a wall constraint**: the corridors were 0 mm wide (T3).
- **T4 is scored from the command only**; the board-vibration analysis is not done.
- **Cross-track is to each controller's own current path**, which is replanned about every 0.45 s; the lateral offset
  in T5 is to one fixed route and includes path shifts.
- **Part 3 sources.** Eight of the dropped changes exist only as unreachable git commits in this clone (found with
  `git fsck`, on no branch or tag: `ceac542`, `2d0245a`, `b55ec28`, `3db7ad9`, `1ed6de9`, `0201727`, `435a9c6`,
  `10fcf44`). The change table keeps their sha and text, but the before/after table (its commits, tilt limits and
  notes) rebuilds only in this clone, and only until git prunes those objects (for example in a `git gc`). Giving
  them refs so that they are kept and pushed is the owner's decision; this analysis creates none. The classes are
  judgement calls, shown in 5.1.
- **What a sim run with equal settings would settle** (design, approach C): the same `v_ref`, `v_turn`, `a_ref` and
  `max_rate` for all three, with corridors that have width, would separate tuning from structure for T1, T4 and T6, and
  test T3 as a real wall constraint. It would not settle stiction or tile seams, which the sim does not have.

## 7. How to rebuild

From the repo root. Parts 1 and 2 need no bags once `compare/routes/` and `compare/tilt_cmd/` are in place.

1. Routes and full-rate tilt command from the bags (once; needs `bag/20261209/`, not in git, and `rosbag2_py` in the
   `maze-sim` distrobox):

       distrobox enter maze-sim -- bash -c 'source install/setup.bash && python3 src/maze_bringup/scripts/stage5_figs/compare_extract.py bag/20261209 docs/data/stage5_2026-12-09 docs/data/stage5_2026-12-09/compare'

2. Part 1 and 2 tables and figures (host python):

       mkdir -p docs/figures/stage5-compare
       PYTHONPATH=src/maze_bringup:src/maze_control python3 src/maze_bringup/scripts/stage5_figs/compare_1209.py \
           . docs/data/stage5_2026-12-09 docs/figures/stage5-compare

3. Part 3 (change table check, before/after table, counts, figure). `before_after` needs the eight unreachable
   commits listed in Section 6, so it rebuilds only in this clone and only until git prunes them; giving them refs is
   the owner's decision.

       S=src/maze_bringup/scripts/stage5_figs; C=docs/data/stage5_2026-12-09/compare
       export PYTHONPATH=src/maze_bringup:src/maze_control
       python3 $S/compare_history.py check . $C/part3_changes.csv $C/part3_params.yaml
       python3 $S/compare_history.py before_after . $C/part3_changes.csv $C/part3_before_after.csv
       python3 $S/compare_history.py counts $C/part3_changes.csv $C/part3_params.yaml
       python3 $S/compare_1209.py changes $C/part3_changes.csv $C/part3_params.yaml docs/figures/stage5-compare/changes.png

4. Tests:

       PYTHONPATH=src/maze_bringup:src/maze_control python3 -m pytest src/maze_bringup/test/test_s5_compare.py \
           src/maze_bringup/test/test_compare_extract.py src/maze_bringup/test/test_compare_history.py -v

The column meanings are in the docstrings of `s5_compare.py` and `compare_history.py` and in the "Controller
comparison" section of `src/maze_bringup/scripts/stage5_figs/README.md`.
