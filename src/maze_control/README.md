# Ball control (`maze_control`)

Part of the [UR7e ball-in-maze](../../README.md) project. Commands run from the repo root unless they `cd`.

`maze_control` tilts the board so the ball follows the planned path. Three controllers share one interface: a PID path tracker (the baseline), an LQR with a delay predictor, and a constrained MPC. Run one at a time.

The gains, speeds and offline results quoted in the PID, LQR and MPC sections below were written while tuning in the sim (late November to 2026-12-08). The config files hold the current values, and the robot results are in [docs/data/stage5_2026-12-09/FINDINGS.md](../../docs/data/stage5_2026-12-09/FINDINGS.md).

The control code is plain Python (numpy, no ROS) and is tested against an offline ball simulator; `pid_node`, `lqr_node` and `mpc_node` are the ROS nodes around it. Pieces every controller shares live in `common/`, and each controller has its own subpackage:

```
src/maze_control/
  maze_control/common/   path_tracker.py (look-ahead target on the path), ball_sim.py (offline sim),
                         config.py (YAML loader), scenarios.py (test paths), speed_profile.py
                         (reference speed along the path)
  maze_control/pid/      pid_law.py (two-axis PID), controller.py (tracker + PID + watchdog), node.py
  maze_control/lqr/      lqr_law.py (Riccati gain, tilt observer, delay predictor), controller.py, node.py
  maze_control/mpc/      mpc_law.py (the CFTOC, CasADi + OSQP), controller.py, node.py
  config/                <controller>.yaml (pid, lqr, mpc: gains, limits, topics), ball_sim.yaml (offline
                         sim plant)
  launch/                pid.launch.py, lqr.launch.py, mpc.launch.py
  scripts/               plot_trajectories.py
  scripts/compare/       compare_controllers.py (PID vs LQR vs MPC plots), sweep_corner_speed.py
                         (the MPC reference-speed sweep); both write to results/ (git-ignored)
```

## Run (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_control pid.launch.py use_sim_time:=true   # false (default) on the robot
```

Each controller's config is `<controller>.yaml`, used on the robot and in the sim. A controller gets a `<controller>_sim.yaml` with the same keys only when the sim needs different values, so sim tuning never changes what runs on the robot; today there is none (`lqr_sim.yaml` was removed once `lqr.yaml` did better in the sim, see [docs/c3_results.md](../../docs/c3_results.md)).

| Topic | Type | Notes |
|---|---|---|
| `/ball/state` (in) | `maze_interfaces/BallState` | Position [m], velocity [m/s] and `tracking_ok` in the board frame, one per camera frame ([contract 2](../../docs/interfaces.md)) |
| `/maze/path` (in, PID and LQR) | `nav_msgs/Path` | Board frame, m; a new path restarts tracking, the same path republished does not |
| `/maze/route` (in, MPC) | `maze_interfaces/PlannedRoute` | The same path with its corridors ([contract 3](../../docs/interfaces.md)) |
| `/board/tilt_cmd` (out) | `maze_interfaces/BoardTilt` | `tilt_x` = θx, `tilt_y` = θy [rad], frame `maze_board`, 60 Hz ([contract 4](../../docs/interfaces.md)) |

Board frame as in [Perception](../../src/maze_perception/README.md): origin at the plate center, +x right, +y up seen from the camera. θy > 0 rolls the ball to +x and θx > 0 rolls it to −y; both signs are parameters (`sign.*`).

[`config/pid.yaml`](config/pid.yaml) holds every gain and limit: tilt 0.08 rad (4.6°) and 0.4 rad/s per axis, below arm control's hard limits of 0.087 rad and 0.5 rad/s ([contract 4](../../docs/interfaces.md)); look-ahead 3 cm; stop advancing within 2 cm of the goal.

Tracking loss ([contract 2](../../docs/interfaces.md)): states with `tracking_ok = false` are ignored. After 200 ms without a good state during a run, the board tilts back to 0 (rate limited) and the run stops (`status: stopped`). It stays stopped when the ball is found again; only a new path on `/maze/path` starts the next run.

## PID

Per axis, `u = kp·e − kd·v + ki·∫e`. `e` is the look-ahead target minus the ball position. The D term uses the Kalman-filter velocity rather than differentiating the position. The integrator runs only within 2 cm of the target (distance, not per axis), is capped, and freezes while the output is limited. The output is clipped to the tilt limit first, then to the rate limit.

![PID in the offline sim](../../docs/media/pid_trajectories.png)

Offline sim with a solid ball rolling without slipping (any size or mass), `a = (5/7)·g·sin θ − c·v`, an 80 ms tilt lag and 50 ms command delay: within 2 cm of the goal after 6.3 s (straight), 9.4 s (L) and 11.6 s (U), with at most 5.0 mm off the path. With a 120 ms lag, 100 ms delay and KF-like noise it still reaches the goal; at 150 ms + 150 ms it oscillates, so retune once the arm's latency is measured. The look-ahead is 3 cm: with 5 cm the target lies past the wall tip at L1's U-turn and the ball got pinned on the tip in 21 of 50 MuJoCo runs; with 3 cm it reached the goal in 50 / 50 ([docs/c3_results.md](../../docs/c3_results.md)). A higher `kp` would win back the speed on the fast MuJoCo arm (kp 2.3, kd 0.70: 9.7 s, 50 / 50) but diverges offline at 120 ms + 100 ms, so it waits for the robot's latency.

## LQR

```bash
ros2 launch maze_control lqr.launch.py use_sim_time:=false    # robot
ros2 launch maze_control lqr.launch.py use_sim_time:=true     # MuJoCo sim, same config
```

`lqr_node` is a drop-in for `pid_node`: same topics, QoS, path tracker and tracking-loss rules (it reuses `PidPathController` and only swaps the control law and the reference). Run one of the two, never both.

Per axis it uses the model `p' = v`, `v' = (5/7)·g·θ − c·v`, `θ' = (u(t − delay) − θ)/τ` with state `[p − p_target, v − v_ref, θ − u_ref]` and `u = u_ref − K·x`. `K` comes from the discrete Riccati equation at the 60 Hz control period (zero-order hold), with Bryson's-rule weights in [`config/lqr.yaml`](config/lqr.yaml) (`q_pos`, `q_vel`, `q_tilt`, `r`; optional integral `q_int`). The tilt `θ` is not measured: it is estimated by running the lag model on the commands sent. The commands still in flight are known, so the state is predicted `delay` ahead before `K` is applied. The output goes through the PID's tilt and rate limits.

The reference (`reference` in the config) moves along the path like the MPC's: the target is `lookahead` past the ball's progress, `v_ref` is the path's direction at the MPC's speed profile (`v_ref` on straights, `v_turn` at a 90° turn, at most `a_ref` of speed change, slowing to rest over the last `slow_dist`; `common/speed_profile.py`), and `u_ref = c·v_ref/((5/7)·g)` is the tilt that holds that speed. With `reference.v_ref` 0 the LQR instead regulates onto the fixed look-ahead point at zero velocity, as it did before issue #58: at the first U-turn of L1 that point lies past the wall tip, the error pulls the ball into the tip, and the ball stays pinned there. `r_du` adds the MPC's cost on the command step, `r_du·(u_k − u_{k−1})²`: the design augments the state with the last command and solves the Riccati equation with the cross term this gives.

Why `r_du`: pinned on the wall in MuJoCo, the ball stuck and slipped 0.1–0.2 mm every ~0.13 s. Each slip was a 5–10 mm/s velocity spike that the velocity gain turned into a ~0.5° dip of the command, and the arm's response unstuck the ball again: a ~8 Hz limit cycle (13–38 command reversals/s) that swung wrist_1 at up to 1.2 rad/s. The moving reference removes the wall contact; `r_du` 10000 halves the step-to-step change of a noisy command offline and brings the command's content above 4 Hz in MuJoCo to the MPC's level.

[`config/lqr.yaml`](config/lqr.yaml), for the robot and the sim: a slow-arm model (80 ms lag, 50 ms delay), moving reference (`v_ref` 0.1, `v_turn` 0.04 m/s, `a_ref` 0.15 m/s², look-ahead 2 cm), `r_du` 10000, no integral. Offline it reaches the goal in 3.5 s (straight), 5.5 s (L) and 6.9 s (U), at most 3.7 mm off the path, and stays inside 5 mm corridors in all 20 randomized runs per path (with the fixed 5 cm look-ahead target: 4.2 / 6.2 / 7.6 s, 8.9 mm, and 0 % of the L and U runs inside). With a 120 ms lag, 100 ms delay and noise it stays within 9 mm of the path (PID: 16 mm). In the MuJoCo full chain (L1, perception, 50 runs) it reaches the goal every time in 8.3 ± 0.45 s with 1.1 wall contacts per run, better than the old sim-only `lqr_sim.yaml` (fast-arm model, fixed 3 cm target, integral: 10.8 s, 10 contacts; removed, last on main `2aeaed9`) and than the MPC ([docs/c3_results.md](../../docs/c3_results.md)). Retune it once the robot's latency is measured.

State age (`model.max_age`, LQR and MPC): the controller runs on its 60 Hz timer, and the camera is not synchronized with it, so the latest ball state is 0 to one period old when an update runs, and now and then an update reuses the previous one. Each update first moves the state to its own time with the model (tilt held at its estimate: `p + v·age + ½·a·age²`, `v + a·age`, `a = (5/7)·g·θ̂ − c·v`), age capped at `max_age` (34 ms), before the tracker and the law use it. Without it a reused state is a period behind the commands in flight and the command jumps on the camera/timer beat: offline, 50 Hz states and `r_du` 0, 10.4 command reversals/s without and 1.2 with (1.2 with synchronized states). The PID publishes on each state instead (`publish_on_state`) and ignores the age. `max_age: 0.0` turns it off.

The predictor matters most with a long delay: at 150 ms of dead time `lqr.yaml` (without `r_du`) still tracks the L path when `model.delay` matches, and goes unstable with the predictor off. The LQR does not know the tilt limit, so heavier weights make it oscillate on large errors; that is what MPC adds.

## MPC

```bash
ros2 launch maze_control mpc.launch.py use_sim_time:=false   # true in the MuJoCo sim
```

`mpc_node` has the same state input, tilt output, watchdog and stop rules as `pid_node` and `lqr_node` (it reuses `PidPathController`), but reads the planner's full route on `/maze/route` (`PlannedRoute`, [contract 3](../../docs/interfaces.md)), because it needs the corridors. Run one ball controller at a time. Design: [`docs/superpowers/specs/2026-11-22-mpc-design.md`](../../docs/superpowers/specs/2026-11-22-mpc-design.md).

Every period it solves a constrained finite-time optimal control problem (CFTOC) over `horizon` steps (30, 0.5 s), on the LQR's model of both axes. The cost penalises the distance to a reference moving along the path, the velocity error, and the tilt beyond the one that holds the reference speed against rolling loss; the state at the end of the horizon is weighted by the LQR's Riccati matrix P (`terminal_cost: lqr`), so without active constraints and with `r_du: 0` the MPC is the LQR at any horizon (P has no Δu cost, so with `r_du` > 0 it is only an approximate cost-to-go). `r_du` (2e4) penalises changes in the command so it does not jump between the rate limits. The reference moves at `v_ref` on straights and slows to `v_turn` at a 90° turn (less for sharper turns, more for gentler ones: the turn's velocity change is held at that of `v_turn` through 90°). The turn is the angle between the path's chords from 2 to 1 `corner_window` before and from 1 to 2 after, so a 5 mm staircase is not a corner and a 90° bend straightened into two 45° bends still is. Between corners the reference changes speed at most at `a_ref`, so it brakes before a corner and speeds up after it; over the last `slow_dist` it slows linearly to rest (steeper than `a_ref`). Design: [`docs/superpowers/specs/2026-11-23-mpc-corner-speed-design.md`](../../docs/superpowers/specs/2026-11-23-mpc-corner-speed-design.md). The tilt and tilt-rate limits are hard constraints, and the predicted ball centre must stay in the corridor of its reference point: a soft constraint, with a slack that is heavily penalised so the problem stays solvable when noise puts the ball just outside. The problem is built once with CasADi (`Opti`, OSQP backend, `casadi==3.6.7` from the Containerfile) and warm-started from the previous plan. Like the LQR, it estimates the tilt from the commands sent and predicts the state past the dead time. When a solve fails (not converged: OSQP stops at `max_iter`, about 12 ms) or takes longer than `solve_budget` (12 ms), it plays the next step of the last good plan; after `max_fallback` (5) failures in a row, or with no plan yet, it levels the board, unless the late solve did converge: then it uses that plan, since it was computed for the current state. Integral action (`k_int` > 0): the model carries a tilt bias per axis, the tilt the board "eats" (stiction, a wall the ball rubs along, a board off level), which integrates the error of the ball to its first reference point with the LQR's rules (`i_zone`, `i_max`, held at the tilt limit); a ball that stays behind then gets more tilt, inside the QP's limits. All values are in [`config/mpc.yaml`](config/mpc.yaml).

Offline, with corridors 5 mm either side of the path and 20 runs per path with randomized friction, lag, dead time, noise and start, the MPC (`v_ref` 0.2, `v_turn` 0.08, `a_ref` 0.3 m/s²) never left them on the straight, L and U paths, an L with a 1 cm chamfer and a 45° bend, and reached the goal in a median 2.6 s, 4.3 s and 5.6 s on the first three. A constant reference speed is slower or unsafe: 0.1 m/s takes 4.7 s, 6.9 s and 8.4 s; 0.15 m/s takes 3.3 s, 4.8 s and 6.0 s but stays inside in only 15–40 % of the L and U runs. The LQR with a fixed look-ahead target left the corridors by 3.9 mm (L) and 3.7 mm (U) with nominal parameters; with its moving reference (issue #58) it stays inside. With `v_ref` 0.3 the MPC starts to leave the corridor (75–95 % of runs inside on the bends). Dead times above 70 ms were not tested with these speeds. A solve takes about 2 ms. With a 1-point route whose only corridor does not hold the ball, the MPC bangs around the corridor's edge. That does not happen with the planner, whose routes start at the ball and are replanned when it leaves its corridor.

## Tests (no ROS needed)

```bash
cd src/maze_control && python3 -m pytest test
python3 scripts/plot_trajectories.py   # rewrites docs/media/pid_trajectories.png
python3 scripts/compare/compare_controllers.py --runs 50 --jobs 4   # plots to results/compare/
python3 scripts/compare/sweep_corner_speed.py --runs 20 --jobs 4    # table behind mpc.yaml's speeds
```

`test_pid_closed_loop.py` covers a single target (and that a flipped sign fails), straight, L and U paths. `test_pid_limits_watchdog.py` covers the tilt and rate limits, the timeout and the stopped run. `test_path_tracker.py` covers the shared tracker. `test_lqr.py` covers the LQR: the matrix exponential, the Riccati solution (with a cross term) and a stable closed loop, the `r_du` gain and its smoothing, the moving reference and its holding tilt (and the fixed target without it), the same paths and limits as the PID, the delay predictor, the tilt observer, the watchdog, and `lqr.yaml` on the fast MuJoCo arm. `test_mpc.py` covers the MPC: the CFTOC (limits, corridors, agreement with the LQR without constraints, solve time), the delay predictor, the tilt observer, an unsynchronized camera, the solver fallback, the horizon reference and corridor lookup, the corner speed profile (straights, 90° and chamfered corners, U-turns, staircases, build time, invalid settings), and closed loops on all paths, with corridors, noise and a longer delay. It needs casadi (in the container).
