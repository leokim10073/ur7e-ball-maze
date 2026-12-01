# Planning: no replan bursts (`replan.min_period`)

**Why.** In a closed loop (planner + `pid_node` + numpy ball on L1) the PID cuts ~9 mm inside the
top-right U-turn. Corridors there are one row, 0–5 mm tall, so the ball is outside every corridor
inflated by `outside_margin` (3 mm) for `outside_frames` (3) states and the planner replans. The new
route starts at the ball, but the ball keeps drifting and leaves it within a few frames: ~4 replans
in 0.3 s (plan_id 2→5). Each new `plan_id` resets the controller's progress.

**Goal.** At most one replan per `min_period` while the ball drifts outside narrow corridors.
**Non-goals.** Changing the inside test, corridor geometry, or the controllers.
**Anti-goal.** Delaying no-path retries or new-map replans.

**Approaches.**
- A. Minimum time between replans, `replan.min_period` — picked: bounds the burst directly, one
  parameter, no change to what counts as "outside". Cost: a real push right after a plan is
  noticed up to `min_period` later.
- B. Larger, ball-radius-based inside margin (~10 mm): just covers the 9 mm seen; more drift
  still bursts, and a large margin can miss a ball pushed into the passage across a thin wall.
- C. A + a slightly larger margin: two knobs for little gain.

**Design.** `ReplanParams::min_period` (s, finite ≥ 0, 0 = off). In `ReplanMonitor::should_replan`,
after the no-path branch: while `now − last plan < min_period`, return false and reset the outside
counter, so `outside_frames` consecutive states are needed after the pause. No-path retries keep
their own period; a new map always replans (the node calls `plan` directly). `planner.yaml`:
`replan.min_period: 0.4`, required. Contract 3 in `docs/interfaces.md` states the rule.

**Closed-loop check (L1, planner + `pid_node` + numpy `BallSim` with wall collisions, 60 Hz, 2 runs each).**
Replans after the first plan; every run reached the goal.

| Scenario | `min_period` 0 (before) | `min_period` 0.4 s (after) |
|---|---|---|
| plain run | 5, 4 (burst at t≈1.6–1.9 s, 3–4 in 0.3 s) | 1, 1 |
| push of 0.3 m/s toward −y at t = 3 s | 5, 7 | 2, 3 (push replanned at t≈3.03 s, not delayed) |
