# C231A MPC design study: results

Offline study of the five MPC design questions of the project overview
(`docs/c231a_overview.tex`), plus a comparison with the PD and LQR baselines on the
three mazes. Code: `src/maze_control/maze_control/study/` (laws, plant, runner) and
`src/maze_control/scripts/study/exp1_terminal.py` ... `exp6_mazes.py` (one experiment
each; every script's docstring states its setup and its CSV columns). Every measured
number below is copied from the CSV named in its section, except where marked: the
parameters of a setup come from the code (`StudyParams`, the scripts), a few values are
arithmetic on CSV values (`lam_max = rho_lin / f`, numbers of grid states = share x 441,
differences of times, half-width minus margin), and a few statements come from check
runs (one-off runs of the experiments' own functions) or from checks during the review,
not from a CSV; those are marked as such. "Reproduce" below gives the commands.

Common setup unless a section says otherwise: per-axis triple integrator
`p'' = k theta`, `theta' = omega`, `k = (5/7) g`; `theta_max = 0.08` rad,
`omega_max = 0.3` rad/s; `dt = 0.02` s, `N = 20`; weights `q_pos = 2500`,
`q_vel = 100`, `r = 10`; soft corridor with `rho_lin = 1000`; OSQP through CasADi.

## Answers in one line each

1. **Terminal ingredients.** On the 441-state grid the terminal set kept every
   feasible start feasible to the end of its run and every one converged within 20 s
   (recursive feasibility held, 0 losses at every N). With N = 3 to 10, 33.3-37.0 % of
   the grid converged within 20 s with terminal ingredients against 0.2-2.5 % without
   (without them most feasible starts lose feasibility; at N = 10, 74 stay feasible but
   have not converged within 20 s); at N = 20 all three designs give 37.0 %.
2. **Soft vs. hard corridors.** On the 13 sampled active-constraint states of one
   nominal M3 run, the exact-penalty property holds once `rho_lin` exceeds the largest
   corridor multiplier of the hard QP there, about 1844 (exact at 1.1 times it, not at
   0.9 times it); the 13 states bound `lam_max` only for themselves. In this formulation (time-indexed boxes rebuilt from
   the ball each step, a 0.4 s horizon, no terminal constraint) the hard corridor lost
   feasibility (22 infeasible steps on M3 even on the nominal plant, 37.7 per run
   disturbed) and did not have fewer contacts than the exact-penalty soft corridor (1.5
   vs. 0.8 per run on M3). Adding the terminal cost (experiment 8) did not remove the
   hard corridor's infeasible steps: 54 instead of 22 on nominal M3, 5 instead of 0 on
   nominal M2.
3. **Offset-free MPC.** Yes: under a constant board bias of 0.005-0.02 rad the
   steady-state error of 3.84-15.35 mm of the nominal MPC drops to about 1e-6 mm, and the
   observer's disturbance estimate matches the true one to four digits (noise-free
   measurements). On the mazes with bias, rolling loss and noise (experiment 6) it is the
   fastest MPC law, but on M2 it has more contacts than the plain soft MPC (1.5 vs. 0.2
   per run).
4. **Tube MPC.** The margin is 3.0 mm per 5 % error in `(5/7) g` (linear in
   `delta_max`, for this ancillary gain K and a worst-case bound on the model error).
   The tube with a hard tightened corridor, which carries the guarantee, ran cleanly
   only on M1 at 5 %; on every other accepted design its nominal problem went infeasible
   in this formulation (time-indexed boxes rebuilt each step, a 0.4 s horizon, no
   terminal constraint; on M2 at 5 % the run still reached the goal, elsewhere it
   failed). The
   tube with a soft tightened corridor had 0 contacts in all 15 runs of the 5 accepted
   designs, at 0 to 0.84 s more time to goal, and was refused wherever the margin is
   not smaller than the half-width.
5. **Tuning.** Without a terminal cost N = 20 is needed (N = 5 and 10 fail on M2);
   with it N = 10 succeeds, at 11.08 s and 2.2 contacts per run (N = 5 with it reaches the
   goal in every run but keeps the route in 3 of 5). From N = 20 on, and in the dt and
   `q_pos` sweeps, time to goal stays at 10.7-10.9 s; the 99th-percentile solve time
   (whole `solve` call, OSQP, no retry) is at most 4.4 ms at the default weight (11.2 ms
   at `q_pos = 250`), well below dt.

Maze comparison: the PD and LQR baselines as configured here (fixed, untuned gains,
tracking only the first reference point, which moves at the profile speed with no ramp
from the ball's speed and lies at most `dt * v` ahead) reach the goal on every maze but
never keep the route (largest excursion 10.8-16.3 mm outside the corridor, mean over
runs; a lower bound on how far they left their own corridor).
Every MPC variant that ran keeps the route on every maze and plant, with 0 contacts on
the nominal plant but up to 1.5 contacts per run on disturbed M2 and 2.85-5.7 on
disturbed M3: the study does not show the MPC avoiding the walls on M3 under
disturbance. The offset-free MPC is the fastest on the disturbed plant.

---

## 1. Terminal ingredients

> *Does it preserve recursive feasibility? How much larger is the region of attraction
> than with V_f = 0, X_f = R^n for a given N?*

Setup: regulation to the origin inside a hard box `|p| <= 10` mm, one axis moving,
nominal plant, from a 21 x 21 grid of initial states (`p0` in +-10 mm, `v0` in
+-0.15 m/s, `theta0 = 0`), each run for 20 s. Terminal `none` (V_f = 0), `cost`
(V_f = x'Px, P from the DARE) and `set` (V_f plus X_f, the maximal positively invariant
set of A - BK inside `|p| <= 10` mm, `|v| <= 0.5` m/s, `|theta| <= theta_max`,
`|Kx| <= omega_max`). A run has `converged` when over the whole last second of the run
`|p| < 1` mm, `|v| < 5` mm/s and `|theta| < 2e-3` rad on the moving axis (every run
goes the full 20 s unless a solve fails, and convergence is judged over its last second
only). Per design and N: `feasible0` = share of the grid
feasible at t = 0; `converged` = share of the grid converged within 20 s;
`stays_feasible` = share of the grid whose every step was feasible to the end of its
run (the measure of recursive feasibility); `lost_feasibility` = starts feasible at
t = 0 whose QP later failed (every such failure was reported infeasible by the solver:
`unexplained` is 0 apart from the cell below); `slow` = starts feasible throughout that
had not converged after 20 s. A 20 s window is finite, so `converged` is not a region of
attraction: a `slow` start may still converge later.

![Starts converged within 20 s](exp1_terminal.png)

From `exp1_terminal.csv` (shares of the 441 grid states; `lost` and `slow` as numbers of
states):

| N | terminal | feasible0 | converged | stays_feasible | lost | slow |
|---|---|---|---|---|---|---|
| 3 | none | 75.5 % | 0.2 % | 0.2 % | 332 | 0 |
| 3 | cost | 75.5 % | 33.3 % | 33.3 % | 186 | 0 |
| 3 | set | 33.3 % | 33.3 % | 33.3 % | 0 | 0 |
| 5 | none | 61.5 % | 0.2 % | 0.2 % | 270 | 0 |
| 5 | cost | 61.5 % | 35.6 % | 35.6 % | 114 | 0 |
| 5 | set | 34.2 % | 34.2 % | 34.2 % | 0 | 0 |
| 10 | none | 39.2 % | 2.5 % | 19.3 % | 88 | 74 |
| 10 | cost | 39.2 % | 37.0 % | 37.0 % | 10 | 0 |
| 10 | set | 36.5 % | 36.5 % | 36.5 % | 0 | 0 |
| 20 | none / cost / set | 37.0 % | 37.0 % | 37.0 % | 0 | 0 |

- With the terminal set no start lost feasibility and `converged = stays_feasible =
  feasible0` at every N: recursive feasibility and convergence within 20 s held on every
  grid state that was feasible at t = 0. This is what the theory predicts; it was checked
  on this grid only.
- The terminal set shrinks the feasible set at short horizons (33.3 % vs. 75.5 % at
  N = 3), to about the size of the set of starts the terminal-cost design brings to the
  origin.
- The terminal cost alone converged on as many starts as the set (slightly more at N = 5
  and 10), but without the guarantee: 186, 114 and 10 starts lost feasibility at N = 3, 5,
  10.
- Without terminal ingredients at N <= 10 few starts converge. At N = 3 and 5 loss of
  feasibility dominates (332 of the 333 and 270 of the 271 feasible starts; 1 start
  converges at each N). At N = 10, 88 of the 173 feasible starts lose feasibility, 11
  converge and 74 are `slow`: they stay feasible for the whole 20 s but have not met the
  tolerances. (In a check during the review, not in a CSV, on a 9 x 9 grid such starts
  decayed slowly, by about 13 % per 5 s, so they look attracted, only slowly.) So at
  N = 10 recursive feasibility held on 19.3 % of the grid against 36.5 % with the set.
- At N = 20 the three designs coincide: the horizon is long enough that the terminal
  ingredients are inactive on this grid.
- One cell at (N = 20, `set`) is `unexplained`: the exact solver qpOASES fails
  numerically on it even on a fresh solver. It is counted as infeasible at t = 0;
  `feasible0` is equal across the three designs at N = 20.

Answer: yes, the terminal set preserved recursive feasibility on every tested start
(`stays_feasible = feasible0`, 0 losses at every N). For N = 3, 5 and 10, 33.3-37.0 % of
the grid converged within 20 s with terminal ingredients against 0.2-2.5 % without; the
starts that stay feasible without them are 0.2 %, 0.2 % and 19.3 % of the grid at N = 3,
5 and 10, against 33.3-36.5 % with the set. At N = 20 there is no difference (37.0 % for
all three).

## 2. Soft vs. hard corridor constraints

> *How large must rho be for the exact-penalty property to hold, and what is lost
> versus hard constraints (wall contacts, feasibility under disturbance)?*

Setup, part A: states from the hard MPC's closed loop where a corridor constraint is
active; the largest multiplier `lam_max` of the hard QP there is compared with an
l1-penalised soft QP (`rho_quad = 0`) re-solved with `rho_lin = f * lam_max`. Part B:
closed loops of the hard MPC and the soft MPC at `2 lam_max` (`soft_2`) and
`0.1 lam_max` (`soft_0.1`) on M1-M3, nominal plant and disturbed plant (10 seeds,
`k_scale` uniform in [0.9, 1.1], position noise 0.3 mm, velocity noise 3 mm/s).

![Exact penalty and disturbed closed loops](exp2_soft_hard.png)

Part A, `exp2_penalty.csv` (`lam_max = 1844`, from `rho_lin = f * lam_max`; `n_states`
= 13 states):

| f = rho_lin / lam_max | 0.1 | 0.3 | 0.6 | 0.9 | 1.1 | 2.0 | 10 |
|---|---|---|---|---|---|---|---|
| largest slack [mm] | 0.27 | 0.11 | 0.026 | 0.0030 | 3e-14 | 3e-14 | 1e-28 |
| largest change of the first input [rad/s] | 0.052 | 0.036 | 0.016 | 0.0039 | 1e-13 | 1e-13 | 3e-14 |

`lam_max` is the largest multiplier over 13 states, every fifth step of one nominal M3
run of the hard MPC at which a corridor constraint is active (`n_states`): on M1 and M2
the nominal hard closed loop never touches the corridor, so there are no
active-constraint states to collect there. The multiplier depends on the state and
typically grows as the state approaches the edge of the feasible set (not measured
here), so the threshold holds for these 13 states; it is not a bound for every state the
closed loop can reach. Part B does not test it: under disturbance the soft corridor at
`2 lam_max` still had contacts on M3 (0.8 per run, 0.10 mm out on average), but contacts
and `max_out` measure where the plant's ball went, not the QP's slack (no CSV records
slack), and they include states where the hard QP is infeasible (the hard MPC had 37.7
infeasible steps per run there), where slack is forced at any `rho`. So they say nothing
about the threshold.

Part B, `exp2_closed_loop.csv` (means per run; `success` was 1.0 in every row):

| maze | variant | t_goal nominal [s] | t_goal disturbed [s] | contacts disturbed | max_out disturbed [mm] | infeasible steps nominal | infeasible steps disturbed |
|---|---|---|---|---|---|---|---|
| M1 | hard | 7.44 | 7.52 | 0 | 0 | 0 | 0 |
| M1 | soft_2 | 7.44 | 7.52 | 0 | 0 | 0 | 0 |
| M1 | soft_0.1 | 7.44 | 7.52 | 0 | 0 | 0 | 0 |
| M2 | hard | 10.70 | 10.78 | 0.1 | 0.015 | 0 | 2.4 |
| M2 | soft_2 | 10.70 | 10.78 | 0 | 0.008 | 0 | 0 |
| M2 | soft_0.1 | 10.70 | 10.78 | 0.4 | 0.051 | 0 | 0 |
| M3 | hard | 16.24 | 16.47 | 1.5 | 0.28 | 22 | 37.7 |
| M3 | soft_2 | 16.26 | 16.50 | 0.8 | 0.10 | 0 | 0 |
| M3 | soft_0.1 | 16.14 | 16.25 | 2.7 | 0.30 | 0 | 0 |

No variant had a solver failure (`n_solver_fail` 0 everywhere), and no variant had a
contact on the nominal plant.

The maze MPC has no terminal constraint, so experiment 1's recursive-feasibility result
does not transfer to the mazes. The hard corridor's infeasible steps on the nominal plant
(22 on M3) cannot come from disturbance: they come from this formulation (time-indexed
boxes rebuilt from the ball each step, a 0.4 s horizon, no terminal constraint).
Checks during the review, not in a CSV: the first failures happen 6-16 mm before a
corner, with the ball faster than the speed profile and unable to brake inside the
(tightened) box; on the nominal plant the tube (experiment 4) and a plain hard MPC with the same
tightening fail at the identical step (M1 at `delta_max = 0.10`: step 34; M2 at 0.05:
step 92; M3 at 0.05: step 84); position tightening alone reproduces the failures, tilt
and rate tightening alone give none on M1 or M2; building the reference from the nominal
state instead of the measured ball does not help. No experiment varies the
time-indexing of the boxes, so which part of the formulation is responsible is not
isolated. Experiment 8 repeats Part B with the terminal cost `V_f = x'Px`: the hard
corridor's infeasible steps on the nominal plant do not go away, they increase (54
instead of 22 on M3, 5 instead of 0 on M2), so the missing terminal cost is not what
causes them. A terminal set on the mazes was not run.

Answer: on the 13 sampled states the soft QP reproduces the hard QP once `rho_lin`
exceeds `lam_max` (about 1844 in the units of the written cost): at 1.1 `lam_max` the
slack is zero to machine precision, at 0.9 `lam_max` it is 3 micrometres. The 13 states
bound `lam_max` only for themselves. Against the
textbook picture of hard constraints as the safe choice, the hard corridor gained
nothing over the exact-penalty soft corridor in this formulation: it went infeasible on
M3 even on the nominal plant (22 steps) and on M2 and M3 under disturbance, and it had
more contacts on M3 (1.5) than the soft corridor at `2 lam_max` (0.8). A penalty below
`lam_max` (`soft_0.1`) trades contacts (2.7 on M3) for slightly shorter times. Note: the soft MPC of experiments 3-6 uses the default
`rho_lin = 1000`, about 0.54 `lam_max`, so it is not an exact penalty on M3's states.

## 3. Offset-free MPC

> *Is the steady-state error removed under a modeled bias?*

Setup: hold the point (0, 0) for 8 s from (-30, 0) mm in a soft corridor of +-50 mm,
on plants with a board bias `b` on the x axis (and once a rolling loss `c = 0.8` 1/s),
for the nominal soft MPC and the offset-free MPC (constant acceleration disturbance
per axis, steady-state Kalman filter; the estimate enters the prediction model as a
constant acceleration; no terminal cost). Plus one run on M2 with `b = 0.01` rad, in which
both laws retry an unconverged OSQP solve on qpOASES (`retry_exact`). Measurements are
noise-free. The offset-free MPC plans from the raw measurement of position, velocity and
tilt; only the disturbance estimate comes from the observer, not its state estimate.

![Hold task under a bias](exp3_offset_free.png)

From `exp3_offset_free.csv` (steady-state error = mean `|p_x|` over the last second;
settling time = last time `|p_x| >= 1` mm):

| bias b [rad] | c [1/s] | error nominal [mm] | error offset-free [mm] | d_hat [m/s^2] | d_true = k sin b [m/s^2] | settling offset-free [s] |
|---|---|---|---|---|---|---|
| 0 | 0 | 8e-7 | 1e-6 | 1e-11 | 0 | 0.94 (nominal 0.94) |
| 0.005 | 0 | 3.84 | 1e-6 | 0.03504 | 0.03504 | 0.90 |
| 0.01 | 0 | 7.67 | 1e-6 | 0.07007 | 0.07007 | 0.86 |
| 0.02 | 0 | 15.35 | 1e-6 | 0.14014 | 0.14013 | 0.74 |
| 0.01 | 0.8 | 7.67 | 1e-7 | 0.07007 | 0.07007 | 1.28 |

The nominal MPC never settles to 1 mm under a bias. On M2 with `b = 0.01` rad the
nominal MPC reaches the goal in 11.00 s with 6 contacts and keeps the route (`max_out`
1.26 mm), the offset-free MPC in 10.64 s with 0 contacts (`max_out` 0); both have 0
infeasible steps and 0 solver failures with the retry. (A check run, not in a CSV: without
the retry, as in the previous version of this experiment, the nominal MPC has 3 OSQP steps
that did not converge, with the same time and contacts; with it, 4 steps are planned by
qpOASES.)

Answer: yes. The nominal error grows linearly with the bias (3.84 mm per 0.005 rad);
the offset-free MPC removes it to numerical zero (about 1e-6 mm), with the rolling
loss present too, and its disturbance estimate equals `k sin b` to four significant
digits. Caveat: the observer's covariances were not tuned against measurement noise,
and this hold task has none.

## 4. Robust MPC (tube)

> *How much conservatism buys guaranteed wall avoidance under +- mismatch in the
> (5/7) g coefficient?*

Setup: M1-M3 on plants with `k` scaled by `1 - delta`, 1, `1 + delta` (no noise, no
bias), for `delta_max = delta` in {0.05, 0.10, 0.20}. Laws: the nominal hard and soft
MPC, and the tube MPC with a hard (`tube`) or soft (`tube_soft`) tightened corridor.
The tube is rigid: the law carries a nominal state z propagated by the model,
`z+ = A z + B u_nom`, plans from z with the corridor, tilt and rate limits tightened by
their margins, and applies
`u = u_nom - K (x - z)` (LQR gain K). After a failed nominal solve z is re-anchored at
the measurement, and the guarantee is void across that step. The margin is the outer
box of the minimal robust invariant set of `e+ = (A - BK) e + w` for the one-step
model error w at the tilt and rate limits. A design whose margin is not smaller than
the half-width is refused by `check_maze` before any run.

![Tube MPC against mismatch](exp4_tube.png)

Margins (`margin_p_mm` of `exp4_tube.csv`) against the half-widths, and what is left
of the corridor after tightening:

| delta_max | margin [mm] | M1 (10 mm)[^m1] | M2 (6 mm) | M3 (4 mm) |
|---|---|---|---|---|
| 0.05 | 2.99 | 7.01 left | 3.01 left | 1.01 left |
| 0.10 | 5.98 | 4.02 left | 0.02 left | refused |
| 0.20 | 11.96 | refused | refused | refused |

The margin scales linearly with `delta_max`. `check_maze` accepts M2 at 0.10 although
only 0.02 mm of half-width remains: that design is near-empty.

Hard tightened corridor (`tube`), the variant that carries the guarantee:

| maze, delta_max | result on the three plants | infeasible steps | contacts |
|---|---|---|---|
| M1, 0.05 | success, same times as the nominal hard MPC (7.50 / 7.44 / 7.38 s) | 0 | 0 |
| M2, 0.05 | goal reached, route kept, 0.08-0.12 s slower than hard (10.86 / 10.80 / 10.74 s) | 24 / 13 / 14 | 0 |
| M1, 0.10 | fails (route lost, max_out 37.6 mm to 3.9 m) | 104 / 1209 / 1209 | 2 / 3 / 3 |
| M2, 0.10 | fails (max_out 0.71-0.98 m) | 1919 / 1921 / 1922 | 1 / 1 / 1 |
| M3, 0.05 | fails (max_out 3.4-4.0 m) | 2413 / 2269 / 2297 | 7 / 3 / 6 |

The tube guarantee presupposes a feasible nominal problem. With a hard tightened
corridor in this formulation (time-indexed boxes rebuilt from the ball each step, a
0.4 s horizon, no terminal constraint) it is not: the hard tube runs cleanly only on M1
at 0.05; M2 at 0.05 reaches the goal with 0 contacts but has infeasible steps, across
which the guarantee is void. The maze MPC has no terminal constraint, so experiment 1's
recursive-feasibility result does not transfer to the mazes. The evidence on the cause
is in section 2 (checks during the review, not in a CSV): the nominal tube and a plain
hard MPC with the same tightening fail at the identical step on the nominal plant (M1 at
0.10: step 34; M2 at 0.05: step 92; M3 at 0.05: step 84), so the failures come from the
tightened hard corridor in this formulation, not from the tube's nominal state or the
mismatch; position tightening alone reproduces them.

Soft tightened corridor (`tube_soft`), time to goal against the plain soft MPC on the
same plant (`k_scale` = 1 - delta / 1 / 1 + delta):

| maze, delta_max | tube_soft [s] | soft [s] | contacts tube_soft | contacts soft |
|---|---|---|---|---|
| M1, 0.05 | 7.50 / 7.44 / 7.38 | 7.50 / 7.44 / 7.38 | 0 | 0 |
| M1, 0.10 | 7.62 / 7.46 / 7.34 | 7.60 / 7.44 / 7.32 | 0 | 0 |
| M2, 0.05 | 10.84 / 10.78 / 10.72 | 10.78 / 10.70 / 10.62 | 0 | 0 |
| M2, 0.10 | 11.40 / 11.28 / 11.32 | 10.88 / 10.70 / 10.58 | 0 | 3 / 0 / 0 |
| M3, 0.05 | 17.10 / 17.02 / 16.96 | 16.26 / 16.24 / 16.22 | 0 | 0 |

`tube_soft` had 0 infeasible steps and 0 solver failures in every run. The untightened
hard and soft MPC kept the route in every run of this experiment, including
`delta = 0.20`, but had contacts there (up to 12 on M3 at `k_scale = 0.8`, 1.77 mm
outside at most), and the hard MPC had infeasible steps (up to 144).

Answer: the conservatism is a corridor narrower by 3.0 mm per 5 % of mismatch in
`(5/7) g`, for this ancillary gain K (the LQR gain of the MPC weights) and the worst-case
one-step model error at the tilt and rate limits. The design that carries the guarantee
(hard tightened corridor) delivered it only on M1 at 5 %. On M2 at 5 % it reached the goal with 0 contacts but with
infeasible nominal steps (guarantee void there); on M1 and M2 at 10 % and M3 at 5 % its
nominal problem went infeasible and the runs failed.
The soft tightened corridor gives no guarantee but had 0 contacts on all 15 runs of the
5 accepted designs, at a cost of 0 to 0.84 s in time to goal (largest on M3 and on M2
at 10 %). The only case where it removed contacts the untightened soft MPC had is M2 at
`delta = 0.10`, `k_scale = 0.9` (3 contacts, 0.19 mm out); the larger mismatches where
the untightened MPC has contacts are exactly the ones the tube refuses.

## 5. Tuning

> *Horizon N, weights Q/R and dt versus success rate, time to goal and QP solve time
> (which must stay below dt).*

Setup: one factor at a time around the defaults, soft MPC with a terminal cost (the
N sweep also without), on M2 with the disturbed plant of experiment 2 (5 seeds).
Solve times are the wall time of the whole `solve` call (bounds, parameter vector,
the OSQP call, the state roll-out; no retry in this experiment). A check run during the review measured
the part outside the solver at about 0.12 / 0.22 / 0.34 ms at N = 5 / 20 / 40. They are
taken in one process and pooled over the seeds of a setting; the first solve of a law
may carry one-time solver setup and is included in the pooled times.

![Tuning](exp5_tuning.png)

From `exp5_tuning.csv` (means over 5 seeds; `success` = share of runs that reach the goal
with the route kept; `reached` = share that reach the goal, route kept or not; `t_goal` =
mean over the successful runs):

| setting | terminal | success | reached | t_goal [s] | contacts | solver failures | solve median [ms] | solve p99 [ms] | over dt |
|---|---|---|---|---|---|---|---|---|---|
| N = 5 | cost | 0.6 | 1.0 | 12.52 | 7.0 | 0.2 | 0.26 | 0.38 | 0 |
| N = 5 | none | 0.0 | 0.0 | - | 6.8 | 0.2 | 1.22 | 1.59 | 0 |
| N = 10 | cost | 1.0 | 1.0 | 11.08 | 2.2 | 0.6 | 0.40 | 1.94 | 0 |
| N = 10 | none | 0.0 | 0.4 | - | 25.0 | 2.0 | 0.73 | 2.20 | 0 |
| N = 20 | cost | 1.0 | 1.0 | 10.81 | 0.0 | 0.0 | 0.82 | 1.14 | 0 |
| N = 20 | none | 1.0 | 1.0 | 10.74 | 0.2 | 0.0 | 0.78 | 1.81 | 0 |
| N = 30 | cost | 1.0 | 1.0 | 10.83 | 0.0 | 0.2 | 1.49 | 4.40 | 0.11 % |
| N = 30 | none | 1.0 | 1.0 | 10.86 | 0.0 | 0.0 | 1.44 | 2.16 | 0 |
| N = 40 | cost | 1.0 | 1.0 | 10.78 | 0.0 | 0.4 | 2.35 | 3.69 | 0.11 % |
| N = 40 | none | 1.0 | 1.0 | 10.79 | 0.0 | 0.0 | 2.28 | 2.95 | 0.04 % |
| dt = 33.3 ms, N = 12 | cost | 1.0 | 1.0 | 10.79 | 0.0 | 0.0 | 0.47 | 0.66 | 0 |
| dt = 20 ms, N = 20 | cost | 1.0 | 1.0 | 10.81 | 0.0 | 0.0 | 0.84 | 1.19 | 0 |
| dt = 16.7 ms, N = 24 | cost | 1.0 | 1.0 | 10.85 | 0.0 | 0.0 | 1.06 | 1.58 | 0 |
| q_pos = 250 | cost | 1.0 | 1.0 | 10.93 | 0.6 | 5.8 | 0.91 | 11.23 | 0 |
| q_pos = 2500 | cost | 1.0 | 1.0 | 10.81 | 0.0 | 0.0 | 0.82 | 1.14 | 0 |
| q_pos = 25000 | cost | 1.0 | 1.0 | 10.80 | 0.0 | 0.0 | 0.97 | 1.22 | 0 |

("over dt" = share of solves longer than dt.)

- N = 5 with the terminal cost: all five seeds reach the goal (`reached` 1.0), but two
  leave the route by more than a half-width, so `success` is 0.6 (12.52 s over the three
  successful runs). Without the terminal cost no N = 5 run reaches the goal; at N = 10
  without it two of five runs reach the goal, both after leaving the route.
- Without a terminal cost N = 5 and N = 10 never succeed (N = 10: 25 contacts per run);
  with it N = 10 succeeds but still has 2.2 contacts per run and is slower (11.08 s).
  The contacts at short horizons include fallback steps after unconverged solves
  (0.2-2.0 solver failures per run, no retry in this experiment).
  From N = 20 on both succeed in every run (N = 20 without terminal cost still has 0.2
  contacts per run).
- `q_pos = 250`: the solver failures are OSQP non-convergence (the steps were not
  certified infeasible; their statuses were not examined further), and its 0.6 contacts
  per run include fallback steps after them. Even its converged solves are slower: their
  99th percentile is 7.01 ms, against 1.14 ms at `q_pos = 2500`. OSQP failure and retry
  counts in this study depend on the internal scaling constants of
  `maze_control/study/mpc.py`, tuned at the default settings.
- From N = 20 on, and over the dt and `q_pos` sweeps, time to goal does not depend on
  N, dt or `q_pos` (10.74-10.93 s in every successful setting): the horizon reference
  sets the pace. The shorter N = 10 with terminal cost is 0.3 s slower.
- Solve time grows with N from N = 20 on (median 0.82 ms at N = 20, 1.49 ms at N = 30,
  2.35 ms at N = 40, with the terminal cost); below that it does not follow N: at N = 5
  without the terminal cost the median is 1.22 ms (0.26 ms with it). It stays far below
  dt in every setting (largest p99 11.23 ms, at `q_pos = 250`; at most 0.11 % of solves
  above dt).

Answer: on M2, without a terminal cost N = 20 (0.4 s at 20 ms) is the shortest tested
horizon that succeeds; the terminal cost lets N = 10 succeed, with contacts and 0.3 s
more time. Within N >= 20, dt from 16.7 to 33.3 ms and `q_pos` from 2500 to 25000
change neither success nor time to goal; a low `q_pos = 250` makes OSQP fail to
converge on 5.8 steps per run. The QP solve time is not the limit at any tested
setting.

## 6. Maze comparison with the baselines

Setup: PD (`pd`, tilt set-point from a PD law on the ball with fixed gains kp = 2,
kd = 0.8, tracked at rate 1/dt) and LQR (`lqr`, the LQR gain of the MPC's own weights)
track only the first point of the horizon reference: no preview of the corners the
MPC sees, no knowledge of the corridors, gains not tuned for the mazes. Their reference
is built without the MPC's ramp (`run_maze` calls `horizon_ref(law.N, dt, ramp=law.N >
1)`, and the baselines have N = 1): its velocity is the speed profile's at the ball's
progress along the path, not ramped from the ball's own speed, and its point lies at most
`dt * v` (4 mm at `v_ref = 0.2` m/s) ahead of the ball's projection on the path.
Against them: the soft MPC (`mpc_soft`), the soft MPC with terminal cost (`mpc_cost`), the offset-free MPC (`offset_free`, soft) and the
soft tube (`tube_soft`, `delta_max = 0.10`, refused on M3) on M1-M3. Every MPC law
retries an unconverged solve on qpOASES. Plants: nominal (one run), and disturbed: 20
seeds with `k_scale` in [0.9, 1.1], a board bias uniform in +-0.005 rad per axis, a
rolling loss `c` in [0, 0.8] 1/s, position noise 0.3 mm and velocity noise 3 mm/s.
Run time: about 75 s.

![Success, contacts and time to goal](exp6_mazes.png)

In the time panel a filled bar is `t_goal` (successful runs); a law with no successful
run is drawn as an outlined bar of its `t_reach` (time to reach the goal with the route
not kept), named in the legend; 'x' marks the refused tube on M3.

![Nominal trajectories on the maze maps](exp6_trajectories.png)

One row per maze, the baselines left and the MPC laws right, on the nominal plant, up to
the goal. M1 and M2 are drawn on the CAD walls of L1 and L2; M3 is synthetic and is not a
maze_CAD level (its 40 mm row pitch and 4 mm half-width do not fit the CAD grid), so its
walls are drawn from its own dimensions in the same style: channels of 2 x (4 + 12.5) =
33 mm, 7 mm dividers between the rows and a 6 mm outer frame. The blue tint is the corridor the MPC
is given. The lines are the ball's centre (the 25 mm ball is not drawn), and the study
plant has no walls: on M1 the baselines' centre line crosses a wall.

From `exp6_mazes.csv`. Baselines (nominal / disturbed; `success` 0 and `reached` 1.0
in every row; `max_out` is a mean over the runs):

| maze (half-width) | law | t_reach [s] | contacts | max_out [mm] |
|---|---|---|---|---|
| M1 (10 mm) | pd | 8.02 / 8.49 | 5 / 4.95 | 16.3 / 13.8 |
| M1 (10 mm) | lqr | 8.16 / 8.58 | 6 / 5.8 | 16.2 / 14.6 |
| M2 (6 mm) | pd | 11.30 / 12.05 | 7 / 7.0 | 11.0 / 10.8 |
| M2 (6 mm) | lqr | 11.02 / 11.84 | 7 / 7.0 | 13.2 / 11.4 |
| M3 (4 mm) | pd | 17.64 / 18.70 | 12 / 10.45 | 13.9 / 12.6 |
| M3 (4 mm) | lqr | 17.14 / 18.41 | 12 / 11.25 | 14.9 / 13.0 |

MPC laws (`success` and `reached` 1.0, so `t_reach = t_goal`; 0 infeasible steps and 0
solver failures in every row that ran; contacts and max_out are 0 on the nominal plant
except `mpc_cost` on M3, 0.001 mm out with no contact; `retried` = steps per run planned
by the exact-solver retry, nominal / disturbed):

| maze | law | t_goal nominal [s] | t_goal disturbed [s] | contacts disturbed | max_out disturbed [mm] | retried | solve median / p99 / max [ms] | solves over dt |
|---|---|---|---|---|---|---|---|---|
| M1 | mpc_soft | 7.44 | 8.17 | 0 | 0 | 0 / 0 | 0.78 / 0.92 / 1.29 | 0 |
| M1 | mpc_cost | 7.50 | 8.26 | 0 | 0 | 0 / 0.1 | 0.79 / 0.97 / 1.40 | 0 |
| M1 | offset_free | 7.44 | 7.61 | 0 | 0 | 0 / 0 | 0.78 / 0.96 / 1.81 | 0 |
| M1 | tube_soft | 7.46 | 8.25 | 0 | 0 | 7 / 4.9 | 0.83 / 12.17 / 35.92 | 0.25 % |
| M2 | mpc_soft | 10.70 | 11.85 | 0.2 | 0.07 | 0 / 0.05 | 0.79 / 1.16 / 1.30 | 0 |
| M2 | mpc_cost | 10.78 | 12.01 | 0.8 | 0.28 | 0 / 0.05 | 0.80 / 1.10 / 1.43 | 0 |
| M2 | offset_free | 10.70 | 10.89 | 1.5 | 0.23 | 0 / 1.85 | 0.78 / 1.11 / 1.28 | 0 |
| M2 | tube_soft | 11.28 | 13.22 | 0 | 0 | 248 / 283.95 | 9.86 / 15.14 / 35.74 | 0.17 % |
| M3 | mpc_soft | 16.24 | 18.07 | 4.6 | 0.53 | 0 / 1.6 | 0.79 / 4.39 / 6.03 | 0 |
| M3 | mpc_cost | 16.40 | 18.18 | 5.7 | 0.73 | 0 / 1.6 | 0.81 / 4.19 / 8.67 | 0 |
| M3 | offset_free | 16.24 | 16.53 | 2.85 | 0.37 | 0 / 3.35 | 0.80 / 3.31 / 4.47 | 0 |
| M3 | tube_soft | refused (half-width 4.0 mm <= margin 6.0 mm) | | | | | | |

Solve times are from the nominal run, in the main process, and are the wall time of
the law's whole solve, an exact-solver retry and its solver's construction included;
"solves over dt" is the share of the run's solves longer than dt = 20 ms.

- The baselines reach the goal in every run (on the nominal plant 0.3-1.4 s later than
  the soft MPC; on the disturbed plant from 0.01 s earlier to 0.6 s later) but leave the
  corridor by 10.8-16.3 mm (mean `max_out`, a lower bound on how far they left their own
  corridor; on M1 the wide diagonal boxes lower it further[^m1]), more than the
  half-width of every maze, so none of their runs counts as a success. This shows only
  that these two laws, with these gains and no preview, on this unramped one-point
  reference, do not keep the route; it is not a property of constraint-unaware control in general (a baseline tuned for the
  corridors or slowed down was not tested).
- The MPC variants keep the route (`max_out <= half-width`) on every maze and plant,
  but under disturbance they do touch the corridor boundary: up to 1.5 contacts per run
  on M2 and 2.85-5.7 on M3, at most 0.73 mm out on average. On a plant with walls these
  would be wall contacts; the study does not show the MPC avoiding the walls on M3
  under disturbance. On M1 every MPC law had 0 contacts on both plants[^m1]; on M2 only
  `tube_soft` had 0.
- On the disturbed plant (bias and rolling loss) the offset-free MPC loses only
  0.17 / 0.19 / 0.29 s against its nominal time on M1 / M2 / M3; the soft MPC loses
  0.73 / 1.15 / 1.83 s. It also has the fewest contacts on M3 (2.85 vs. 4.6), but more
  than the soft MPC on M2 (1.5 vs. 0.2).
- The terminal cost does not help on the mazes: `mpc_cost` is 0.06-0.16 s slower than
  `mpc_soft` and has more contacts on the disturbed plant on M2 and M3. On a moving
  reference the terminal cost is a tracking heuristic, not the textbook stability
  ingredient.
- `tube_soft` buys its 0 contacts with time (13.22 s vs. 11.85 s on disturbed M2) and
  cannot be used on M3. Its solves are the slowest (median 9.86 ms, p99 15.14 ms on
  M2), for two reasons. It needs the exact-solver retry far more than the other laws
  (248 steps of the nominal M2 run, 284 per disturbed run, against at most 3.35 per run
  for the others), and the retried steps are slow. But its OSQP solves are slow even
  when they converge: in a check run of nominal M2 (590 steps, 248 retried) the
  non-retried steps had a median of 4.79 ms and the retried steps 12.64 ms; on nominal
  M1 (7 of 399 steps retried) the non-retried median was 0.85 ms. The retries account
  for part of the tube's time, not all of it.
- Medians and 99th percentiles stay below dt = 20 ms for every law (the other MPC laws:
  median 0.78-0.81 ms, p99 at most 4.39 ms, maximum at most 8.67 ms). Single solves
  exceed dt only for `tube_soft`: 0.25 % of the nominal M1 run's solves and 0.17 % of
  M2's, with a maximum of 35.92 ms on M1 and 35.74 ms on M2. The check run found one
  such solve on M1 and two on M2; the count differs from run to run.

---

## 7. The project's original MPC on L1 and L2

Added after the six experiments, outside the proposal's questions: the MPC the project
already had (`maze_control/mpc/mpc_law.py` with `config/mpc.yaml`) on the same study plant
and the same corridor boxes as the study's laws. L1 and L2 are M1 and M2.

![original MPC against the study MPC variants](exp7_original.png)
![trajectories on the nominal plant, on the CAD walls](exp7_trajectories.png)

On the CAD maps, in the style of the stage 5 figures: the nominal run (black) and the 20
disturbed runs per law, with an `x` where the 25 mm ball would touch a wall (its centre
within 12.5 + 0.5 mm of one). The study plant has no walls, so the ball is not stopped
there, and these touches are a different count from the table's `contacts` (which are
exits from the corridor boxes).

![runs on the maze maps](exp7_maps.png)

Wall touches in 20 disturbed runs: none on L1 for any law; on L2 22 for the original MPC,
13 for `mpc_soft`, 1 for `mpc_cost` and 96 for `offset_free` (counted in the figure, not
in the CSV).

![speed along the route](exp7_speed.png)

The speed along the route against the profile speed (the three study laws' nominal runs
lie close together). The original MPC leaves the start faster, since its reference does
not ramp up from the ball's speed, and overshoots the profile speed on L2's first
straight (about 220 against 200 mm/s); after the first turn the four laws run at nearly
the same speed, and all of them slow to 20 to 40 mm/s inside a 90 degree turn, below the
profile's 80 mm/s.

| level | law | t_goal nominal [s] | t_goal disturbed [s] | contacts disturbed | max_out disturbed [mm] |
|---|---|---|---|---|---|
| L1 | original | 7.04 | 7.66 | 0.25 | 0.11 |
| L1 | mpc_soft | 7.44 | 8.17 | 0 | 0 |
| L1 | mpc_cost | 7.50 | 8.26 | 0 | 0 |
| L1 | offset_free | 7.44 | 7.61 | 0 | 0 |
| L2 | original | 10.08 | 11.11 | 0.55 | 0.20 |
| L2 | mpc_soft | 10.70 | 11.85 | 0.2 | 0.07 |
| L2 | mpc_cost | 10.78 | 12.01 | 0.8 | 0.28 |
| L2 | offset_free | 10.70 | 10.89 | 1.5 | 0.23 |

Every law reached the goal with the route kept in every run (nominal and 20 disturbed
seeds), with 0 contacts on the nominal plant and no infeasible or failed solve. Source:
`exp7_original.csv`.

- The original MPC is 0.4 s (L1) and 0.6 s (L2) faster than the study's soft MPC on the
  nominal plant and 0.5 to 0.7 s faster under disturbance. It is not a like-for-like
  design: its reference moves at the profile speed from the first step (the study laws'
  reference ramps up from the ball's speed), its horizon is 0.5 s against 0.4 s, and it
  has a rate-of-change weight, an LQR terminal cost, a quadratic slack term and integral
  action. Which of these gives the time was not separated.
- Under disturbance it has 0.25 contacts per run on L1, where the three study laws have
  none, and 0.55 on L2, between `mpc_soft` (0.2) and `offset_free` (1.5). All excursions
  are below 0.3 mm on average.
- With its integral action it loses 0.6 s (L1) and 1.0 s (L2) to the disturbance; the
  study's offset-free MPC loses 0.2 s on each and is the fastest law under disturbance
  on both levels (7.61 and 10.89 s), at the price of the most contacts on L2.
- Its solve time is of the same size as the study MPC's (median 0.8 to 0.9 ms, maximum
  3.3 ms, against 0.8 ms and 1.3 to 1.7 ms).

What had to change to run it here (`maze_control/study/original.py`): 50 Hz instead of
60 Hz with the horizon kept at 0.5 s (25 steps), the model's dead time set to 0 (the study
plant has none), the solve budget off, the measured tilt instead of its lag observer, and
its tilt command turned into the plant's tilt rate, `(u - theta) / dt`. Its results on the
robot and in MuJoCo are not comparable with these numbers.

## 8. Hard vs. soft corridor with the terminal cost

Added after the six experiments, to close a gap between experiments 1 and 2: experiment 1
studies the terminal ingredients on a regulation problem only, and experiment 2 compares
the corridors with `terminal='none'` only. Here experiment 2's closed loops are run with
`terminal='none'` and with `terminal='cost'` (`V_f = x'Px` on the last stage, P from the
DARE, as `mpc_cost` in experiment 6).

Setup, part A, per terminal setting: the nominal M3 closed loop of the hard MPC with that
terminal setting, every fifth step at which a corridor constraint is active; `lam_max` is
the largest corridor multiplier of the fresh hard solves there (as in experiment 2, M3
only). It is measured per terminal setting because the multiplier depends on the cost.
Part B: closed loops on M1-M3, nominal plant and experiment 2's disturbed plant (10
seeds, `k_scale` uniform in [0.9, 1.1], position noise 0.3 mm, velocity noise 3 mm/s), of
`hard`, `soft_2` (`rho_lin = 2 lam_max` of that terminal setting, `rho_quad = 0`) and
`soft_0.1` (`0.1 lam_max`).

![Infeasible steps and contacts with and without the terminal cost](exp8_corridor_terminal.png)

Part A, `exp8_lam_max.csv`:

| terminal | lam_max | n_states | largest slack at 2 lam_max [m] | largest change of the first input at 2 lam_max [rad/s] |
|---|---|---|---|---|
| none | 1844 | 13 | 2.6e-17 | 1.1e-13 |
| cost | 15711 | 22 | 1.0e-31 | 1.7e-13 |

Part B, `exp8_corridor_terminal.csv` (means per run; `success` was 1.0 and
`n_solver_fail` 0 in every row; no variant had a contact on the nominal plant). M1 has no
infeasible step, contact or excursion in any row (`t_goal` 7.44 s nominal and 7.52 s
disturbed without the terminal cost, 7.50 and 7.56 s with it, for all three variants).

| maze | variant | terminal | t_goal nominal [s] | t_goal disturbed [s] | contacts disturbed | max_out disturbed [mm] | infeasible steps nominal | infeasible steps disturbed |
|---|---|---|---|---|---|---|---|---|
| M2 | hard | none | 10.70 | 10.78 | 0.1 | 0.015 | 0 | 2.4 |
| M2 | hard | cost | 10.78 | 10.84 | 0 | 0 | 5 | 2.1 |
| M2 | soft_2 | none | 10.70 | 10.78 | 0 | 0.008 | 0 | 0 |
| M2 | soft_2 | cost | 10.82 | 10.86 | 0 | 0 | 0 | 0 |
| M2 | soft_0.1 | none | 10.70 | 10.78 | 0.4 | 0.051 | 0 | 0 |
| M2 | soft_0.1 | cost | 10.78 | 10.84 | 0 | 0 | 0 | 0 |
| M3 | hard | none | 16.24 | 16.47 | 1.5 | 0.28 | 22 | 37.7 |
| M3 | hard | cost | 16.52 | 16.60 | 0.1 | 0.023 | 54 | 36.0 |
| M3 | soft_2 | none | 16.26 | 16.50 | 0.8 | 0.10 | 0 | 0 |
| M3 | soft_2 | cost | 17.64 | 17.15 | 0 | 0 | 0 | 0 |
| M3 | soft_0.1 | none | 16.14 | 16.25 | 2.7 | 0.30 | 0 | 0 |
| M3 | soft_0.1 | cost | 16.44 | 16.53 | 0.2 | 0.020 | 0 | 0 |

- The `terminal='none'` rows are experiment 2's: all 18 rows of `exp2_closed_loop.csv`
  are reproduced digit for digit, and `lam_max` (1844 over 13 states) is the same.
- The terminal cost does not remove the hard corridor's infeasible steps. On the nominal
  plant there are more of them with it: 54 instead of 22 on M3, and 5 on M2, where the
  hard MPC without it has none. On the disturbed plant the numbers are about the same
  (36.0 against 37.7 per run on M3, 2.1 against 2.4 on M2).
- The soft corridor has no infeasible step in any row, with either terminal setting.
- With the terminal cost every variant has fewer contacts on the disturbed plant: on M3
  0.1 instead of 1.5 (`hard`), 0 instead of 0.8 (`soft_2`) and 0.2 instead of 2.7
  (`soft_0.1`); on M2 no variant has a contact. On nominal M3 the hard MPC with the
  terminal cost leaves the corridor by 0.005 mm (`max_out`), below the 0.1 mm that counts
  as a contact; every other nominal row has `max_out` 0.
- The terminal cost costs time: 0.06 to 0.12 s on M1 and M2 and 0.28 to 1.38 s on M3 on
  the nominal plant (the largest for `soft_2`, 17.64 against 16.26 s).
- `lam_max` is 8.5 times larger with the terminal cost (15711 against 1844), over 22 and
  13 sampled states of two different closed loops. At `2 lam_max` the soft QP reproduces
  the hard QP on those states in both settings (slack zero to machine precision).

What this experiment does not isolate:

- Why the hard corridor goes infeasible. It rules out the missing terminal cost as the
  cause; the time-indexed boxes, the 0.4 s horizon and the missing terminal set are still
  not separated, and `terminal='set'` was not run on the mazes.
- Why there are more infeasible steps on the nominal plant with the terminal cost. No run
  looks at where they happen.
- Why the contacts drop. The terminal cost changes the plan, the closed loop is slower
  with it, and the soft variants' penalties are 8.5 times larger with it (they are set
  relative to that setting's `lam_max`: `soft_0.1` with the terminal cost has
  `rho_lin = 1571`, close to the 1844 at which the penalty is exact without it). These
  effects are not separated. The hard variant has no penalty, so its drop from 1.5 to 0.1
  on M3 does not come from the penalty.
- Whether either `lam_max` bounds the multiplier on other states: as in experiment 2, it
  holds for the sampled states only, and with the terminal cost they come from a closed
  loop that has 54 infeasible steps.

Answer: no, the terminal cost does not make the hard corridor feasible on the mazes. On
the nominal plant it has more infeasible steps with it than without (54 against 22 on M3,
5 against 0 on M2) and about as many under disturbance (36.0 against 37.7 on M3), while
the soft corridor has none in either setting. So experiment 2's comparison holds with the
terminal cost: the hard corridor loses feasibility and the soft corridor at `2 lam_max`
does not, with no more contacts (0 against 0.1 per run on disturbed M3). What the
terminal cost changes is the contacts, which drop for every variant on the disturbed
plant, at 0.06 to 1.38 s more time to goal on the nominal plant.

## Reproduce

Requirements: Python 3 (the study ran on 3.10) with `casadi` including its `osqp` and
`qpoases` conic plugins (both are in the pip wheel; checked with `casadi.has_conic`),
`numpy`, `scipy` (`linprog`, for the terminal set), `matplotlib` and `pyyaml`; `pytest`
for the tests. The study ran with casadi 3.8.1, numpy 1.21.5, scipy 1.8.0, matplotlib
3.5.1 and PyYAML 5.4.1. ROS is not needed, but the repository is: the scripts import
`maze_control` (its `common/`, `lqr/` and `mpc/` modules) and read the M1 and M2 routes
from `src/maze_planning/test/data/`.

Run from `src/maze_control`. Each script writes its CSV and figure to
`docs/c231a/results/` unless `--out DIR` is given; `--quick` runs a coarse grid or a few
cases (what the tests use; its numbers are not the ones above).

| experiment | command | run time, full | run time, `--quick` |
|---|---|---|---|
| 1 | `python3 scripts/study/exp1_terminal.py [--quick] [--out DIR]` | 10 min (611 s) | 24 s |
| 2 | `python3 scripts/study/exp2_soft_hard.py [--quick] [--out DIR]` | 2 min (107 s) | 8 s |
| 3 | `python3 scripts/study/exp3_offset_free.py [--quick] [--out DIR]` | 8 s | 2 s |
| 4 | `python3 scripts/study/exp4_tube.py [--quick] [--out DIR]` | 2 min (125 s) | 8 s |
| 5 | `python3 scripts/study/exp5_tuning.py [--quick] [--out DIR]` | 2 min (103 s) | 5 s |
| 6 | `python3 scripts/study/exp6_mazes.py [--quick] [--out DIR]` | about 75 s (earlier run, not re-measured) | 3 s |
| 7 | `python3 scripts/study/exp7_original.py [--quick] [--out DIR]` | 26 s | 5 s |
| 8 | `python3 scripts/study/exp8_corridor_terminal.py [--quick] [--out DIR]` | 4 min (217 s) | 24 s |

Tests: `python3 -m pytest test/test_study_*.py -q`. Run times are wall times on the
machine of the study (experiments 2, 3 and 4 were run at the same time, experiment 5
alone, experiment 1 alone apart from a test run during its first minute, experiment 8 alone). Solve-time columns, the share of solves over dt and the retry and solver-failure
counts can differ between runs and machines; when experiments 2-5 were re-run for this
version, every other column came out identical (in experiment 3 the M2 laws now run with
the exact-solver retry; their `t_goal` and `contacts` came out identical). The statements marked as check runs come
from one-off runs of the experiments' own functions during the study and the review and are
not reproduced by a script.

## How to read the numbers

- **No walls.** The study plant has no walls: the ball can leave its corridor. The
  corridor is the region allowed to the ball's centre (the route's boxes grown by the
  half-width: 10, 6, 4 mm on M1, M2, M3). `contacts` counts entries of the ball's centre
  into the region outside every corridor box (more than 0.1 mm out), `max_out` is the
  largest distance outside. Both count samples up to the one where the goal is
  reached. Over several runs (disturbed plants) both are means over the runs.
  `max_out` is the distance to the nearest box of any part of the route, not to the box
  the ball should be in, so it saturates near half the gap between neighbouring corridor
  boxes (on M3 the rows are 40 mm apart and the boxes 8 mm tall, so the gap is 32 mm and
  half of it 16 mm); for a law that leaves its corridor by far (the
  baselines) it is a lower bound on how far it left its own corridor.
- **M1 is not a 10 mm corridor everywhere.** 6 of M1's 17 path segments are diagonal
  (48 x 48 mm steps; 0.41 m of its 0.94 m route), and the corridor box of a diagonal
  segment is the segment's bounding box grown by the half-width: 68 x 68 mm (visible in
  `exp6_trajectories.png`). M2 and M3 have only axis-aligned segments, so their
  boxes are true 12 mm and 8 mm wide channels. Statements about M1 that this weakens are
  marked [^m1].
- **success.** A run can pass the goal after leaving the route, so from experiment 4 on
  (and in experiment 6) `success` means the goal is reached within the time limit and
  the route is kept (`route_kept`: `max_out <= half-width`, a threshold chosen by us).
  `reached` (experiments 5 and 6) is the goal alone. In experiment 2 `success` is the
  goal alone; its largest `max_out` (largest mean over the seeds of a row) is 0.30 mm,
  far below every half-width. In experiment 3 the M2 rows have no `success` column:
  `t_goal` is the time the goal is reached, and `max_out_mm` (1.26 mm and 0) shows that
  both runs kept the route. `t_goal` is the mean over the successful runs.
- **n_infeasible, n_solver_fail, n_retried.** A failed step counts in `n_infeasible`
  when its solver status certifies infeasibility (contains 'infeasib' and not
  'inaccurate', the same rule `StudyMPC` uses to decide that a retry is pointless), and
  otherwise in `n_solver_fail` (no convergence, or an 'inaccurate' infeasibility that
  the retry could not resolve). `n_retried` (experiment 6) counts the steps whose plan
  came from the exact-solver retry, successful or not. On a failed step
  the law applies the shifted previous plan, else levels the board. The soft-corridor
  laws had no infeasible step in any experiment.
- **Solvers.** OSQP is the default. Experiments 1, 2, 4 and 6 and the M2 rows of
  experiment 3 repeat an unconverged solve on the exact active-set solver qpOASES
  (`retry_exact`), so their `n_solver_fail` counts steps where both failed. The hold task
  of experiment 3 and experiment 5 do not retry; experiment 5's solve times are the wall time of the whole `solve` call (bounds,
  parameter vector, the OSQP call, the state roll-out; no retry). A solve time is
  always the wall time of the law's whole `solve` call: on a retried step it includes
  the failed OSQP attempt, the construction of the exact solver (built on first use)
  and its solve. The first solve of a law may carry one-time solver setup and is
  included in the reported times. How often OSQP fails to converge (and so how often the
  retry runs) depends on the internal scaling constants of `maze_control/study/mpc.py`
  (the units of the decision variables), which were tuned at the default settings.
- **Reference and corridors.** For the MPC laws the horizon reference ramps its speed
  from the ball's own along-path speed at no more than `a_ref = 0.3` m/s^2; the PD and
  LQR baselines (N = 1) get it without the ramp, at the profile speed of the ball's
  progress (section 6); consecutive collinear axis-aligned path segments share one
  corridor box; corridor boxes are indexed by time
  along the horizon (a predicted state is constrained to the box of the reference
  point at the same step).
- **Terminal cost on a moving reference.** The terminal cost targets
  `[R_N, V_N, -d/k]` (reference position and velocity at the horizon end, the tilt that
  cancels the disturbance estimate). A moving point is not an equilibrium, so on the
  mazes it is a tracking heuristic; in experiment 1 (regulation to the origin) it is the
  textbook LQR terminal cost.
- **Disturbed plants.** Experiments 2 and 5: `k_scale` and noise only. Experiment 6
  adds the bias and the rolling loss. Seed s draws from `default_rng(1000 + s)`, so the
  `k_scale` of a seed is the same in all three (for the seeds they share).
- **Solve times** are measured in one process (never inside a multiprocessing pool),
  on the machine that ran the study; compare them with each other and with dt, not as
  hardware numbers.

## Differences from the proposal

- The evaluation plant is the offline study plant (`maze_control/study/plant.py`:
  acceleration `k_scale * k * sin(theta + bias) - c * v`, `theta' = omega`, Gaussian
  noise on the measured position and velocity, integrated at 1 ms), not MuJoCo.
  Robustness is studied against a relative error in `k = (5/7) g`, a board bias,
  rolling loss and measurement noise of this plant; no hardware or MuJoCo runs.
- `M1` and `M2` are the routes of the L1 and L2 mazes (route fixtures of
  `maze_planning`) with a set corridor half-width (10 mm and 6 mm); `M3` is synthetic
  (a seven-row serpentine with 4 mm half-width), standing in for "longer path with
  narrow channels". M1's corridor is not a 10 mm channel on 6 of its 17 segments: a
  diagonal segment's box is its bounding box grown by the half-width, 68 x 68 mm (see
  "How to read the numbers").
- The stage cost has a velocity term: `q_pos |p_k - R_k|^2 + q_vel |v_k - V_k|^2 +
  r |u_k|^2` with `q_vel = 100` (and a tilt weight `q_th = 0`), where the proposal's stage
  cost has only the position error and the input.
- Sign convention: a positive tilt accelerates the ball in +x and +y on both axes
  (contract 4 of `docs/interfaces.md`); the proposal's minus sign on the y axis is not
  used. The state is stacked per axis, `[p_x, v_x, theta_x, p_y, v_y, theta_y]`, and the
  tube's ancillary law is written `u = u_nom - K (x - z)` with the LQR convention
  `u = -K x`.
- The study plant has no servo lag, no actuation delay and no sensing latency: the
  commanded tilt rate acts at once, and the measurement is the current state plus
  noise. The robot MPC in `maze_control/mpc/` has to handle those; the study does not.
- The PID baseline is a PD law (no integral term).
- The explicit-MPC stretch goal, the report and the video are not part of this
  package.

[^m1]: M1's six diagonal segments have 68 x 68 mm corridor boxes, not 20 mm wide
    channels (see "How to read the numbers"). The 0 contacts of every MPC law on M1,
    the corridor left after tube tightening on M1 (7.01 / 4.02 mm of half-width) and the
    baselines' `max_out` on M1 hold for this corridor; on the diagonals it is far wider
    than a 20 mm channel, so these M1 numbers overstate how tight M1 is.
