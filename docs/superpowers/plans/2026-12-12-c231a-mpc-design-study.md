# C231A MPC Design Study Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build an offline study package that answers the five MPC design questions of the C231A proposal (terminal ingredients, soft vs. hard corridors, offset-free MPC, tube MPC, tuning) with one experiment script, one CSV and one figure per question.

**Architecture:** A new pure-Python subpackage `maze_control/study/` holds a clean study MPC on the proposal's model (per-axis triple integrator, input = tilt rate), separate from the robot MPC in `maze_control/mpc/` so that each experiment changes exactly one design choice. A small plant and runner replace the robot run logic (no delay predictor, no stall rule, no watchdog). Experiment scripts in `scripts/study/` write to `docs/c231a/results/`.

**Tech Stack:** Python 3, numpy, CasADi 3.8 `qpsol` with OSQP, scipy `linprog`, matplotlib, pytest. No ROS, no new dependencies.

**Spec:** `docs/c231a_overview.tex` (the project overview handed in for ME C231A / EE C220B).

## Global Constraints

- Branch `c231a/mpc`; base tag `c231a-base`. Commit titles start with `[c231a]`. No attribution lines. Do not push.
- Nothing under `maze_control/mpc/`, `lqr/`, `pid/`, `common/` or any other package is modified. The study imports from them read-only: `lqr_law.dlqr`, `mpc_law.HorizonRef`, `common.path_tracker.PathTracker`, `common.speed_profile.build_profile / speed_at`, `common.scenarios.corridors_for`.
- State per axis `[p, v, theta]`, input `omega` (tilt rate). Stacked state `[px, vx, thx, py, vy, thy]`, input `[omega_x, omega_y]`. Sign convention of `docs/interfaces.md` contract 4: a positive tilt accelerates the ball in +x / +y on both axes (the proposal's minus sign on the y axis is not used).
- Model: `p'' = k theta`, `theta' = omega`, `k = (5/7) g`, `g = 9.81`. Small-angle, no rolling loss, no lag, no delay in the controller's model.
- Limits from the proposal's "tilt and tilt-rate limits", values of `config/mpc.yaml`: `theta_max = 0.08` rad, `omega_max = 0.3` rad/s.
- Default `dt = 0.02` s (proposal: 20-30 ms), horizon `N = 20`.
- SI units everywhere: m, m/s, rad, rad/s, s.
- Tests run on the host from `src/maze_control`: `python3 -m pytest test/test_study_*.py -q`. Solve-time numbers are taken in one process, never inside a multiprocessing pool.
- After each task's code change run `graphify update .` from the repo root (project CLAUDE.md).
- `.gitignore` ignores `results/`; it gains the line `!docs/c231a/results/` so the study's CSVs and figures are tracked without `git add -f`.
- Not in this plan: the explicit-MPC stretch goal, MuJoCo runs of the study variants, the report and the video. Each needs its own plan once Tasks 1-9 have results.
- An experiment test that fails on its scientific assertion (marked **finding**) is not to be "fixed" by loosening the assertion: stop and report the numbers.

## Review Focus

1. **Hard corridor, ball outside its box** (noise or mismatch puts the measured ball outside): the QP is infeasible. Expected: `Plan.ok` is False, the law returns a finite command (shifted last plan, else level the board), nothing raises. Test in Task 3.
2. **Tube margin wider than the corridor** (M3's 4 mm half-width, 20 % mismatch): the tightened set is empty. Expected: `TubeMPC.check_maze` raises `ValueError` naming the maze, the half-width and the margin, before any solve. Test in Task 7.
3. **Grid point outside the feasible set in the region-of-attraction scan**: expected to be recorded as "not in the region", not to abort the scan. Test in Task 4.
4. **Degenerate maze** (one path point, or the ball starts within `goal_tol` of the goal): expected `success` True and `t_goal == 0.0`, no division by zero in the speed profile or the metrics. Test in Task 2.
5. **Solve slower than `dt`**: offline the plant waits, so the run still completes. Expected: the run is not failed for it, and `metrics` reports `over_budget` (share of solves longer than `dt`) so the tuning study can show it. Test in Task 2.

---

## File Structure

All paths relative to `src/maze_control/`.

| File | Responsibility |
|---|---|
| `maze_control/study/__init__.py` | empty |
| `maze_control/study/model.py` | `StudyParams`, triple-integrator matrices, LQR gain |
| `maze_control/study/plant.py` | `StudyPlant`: the "true" ball with mismatch, bias, friction, noise |
| `maze_control/study/mazes.py` | `Maze`, the three study mazes M1-M3 |
| `maze_control/study/runner.py` | horizon reference, closed loop, `metrics` |
| `maze_control/study/baselines.py` | `LqrLaw`, `PdLaw` |
| `maze_control/study/mpc.py` | `StudyMPC`: soft / hard corridor, terminal none / cost / set, disturbance input, tightening |
| `maze_control/study/invariant.py` | maximal positively invariant set, terminal set |
| `maze_control/study/offset_free.py` | `DisturbanceObserver`, `OffsetFreeMPC` |
| `maze_control/study/tube.py` | `tube_margins`, `TubeMPC` |
| `scripts/study/study_io.py` | output folder, CSV writer, figure style |
| `scripts/study/exp1_terminal.py` ... `exp6_mazes.py` | one experiment each |
| `test/test_study_*.py` | one test file per module, one per experiment |
| `docs/c231a/results/` (repo root) | committed CSVs, figures and `README.md` with the findings |

Tasks 4-8 depend only on Tasks 1-3 and are independent of each other.

---

### Task 1: Model and plant

**Files:**
- Create: `maze_control/study/__init__.py`, `maze_control/study/model.py`, `maze_control/study/plant.py`
- Test: `test/test_study_model.py`

**Interfaces:**
- Consumes: `maze_control.lqr.lqr_law.dlqr(Ad, Bd, Q, R) -> (K, P)` (`u = -K x`).
- Produces:
  - `K_BALL = 5.0 / 7.0 * 9.81`
  - `@dataclass StudyParams`: `dt=0.02, N=20, q_pos=2500.0, q_vel=100.0, q_th=0.0, r=10.0, theta_max=0.08, omega_max=0.3, rho_lin=1000.0, rho_quad=0.0, v_ref=0.2, v_turn=0.08, a_ref=0.3, corner_window=0.02, slow_dist=0.05, goal_tol=0.01, k=K_BALL`
  - `axis_model(dt, k=K_BALL) -> (A (3,3), B (3,1))`: exact zero-order-hold discretization.
  - `dist_matrix(dt) -> Bd (3,1)`: effect of a constant acceleration `d` [m/s²] on `[p, v, theta]`: `[dt²/2, dt, 0]`.
  - `stack2(M) -> np.kron(np.eye(2), M)`
  - `lqr_gain(p: StudyParams) -> (K (1,3), P (3,3))` with `Q = diag(q_pos, q_vel, q_th)`, `R = [[r]]`.
  - `class StudyPlant(k_scale=1.0, c=0.0, bias=(0.0, 0.0), noise_pos=0.0, noise_vel=0.0, seed=0, pos0=(0, 0), vel0=(0, 0), dt_phys=0.001, k=K_BALL)` with attributes `pos, vel, theta` (each `(2,)`), `t`; `step(omega (2,), dt)` integrates `a = k_scale * k * sin(theta + bias) - c * vel`, `theta += omega * h` (semi-implicit Euler at `dt_phys`); `measure() -> (pos, vel, theta)` with Gaussian noise on pos and vel only.

- [ ] **Step 1: Write the failing tests**

```python
import numpy as np
import pytest
from maze_control.study.model import (K_BALL, StudyParams, axis_model, dist_matrix,
                                      lqr_gain, stack2)
from maze_control.study.plant import StudyPlant


def test_axis_model_is_the_exact_triple_integrator():
    dt = 0.02
    A, B = axis_model(dt)
    assert A == pytest.approx(np.array([[1, dt, K_BALL * dt**2 / 2],
                                        [0, 1, K_BALL * dt], [0, 0, 1]]))
    assert B.ravel() == pytest.approx([K_BALL * dt**3 / 6, K_BALL * dt**2 / 2, dt])
    assert dist_matrix(dt).ravel() == pytest.approx([dt**2 / 2, dt, 0.0])
    assert stack2(A).shape == (6, 6)


def test_lqr_gain_stabilizes():
    p = StudyParams()
    A, B = axis_model(p.dt)
    K, P = lqr_gain(p)
    assert K.shape == (1, 3) and P.shape == (3, 3)
    assert np.abs(np.linalg.eigvals(A - B @ K)).max() < 1.0
    assert np.all(np.linalg.eigvalsh(P) > 0)


def test_plant_matches_model_at_small_tilt():
    p = StudyParams()
    A, B = axis_model(p.dt)
    plant = StudyPlant()
    x = np.zeros(3)
    for _ in range(25):                       # 0.5 s at +0.1 rad/s on x
        plant.step(np.array([0.1, 0.0]), p.dt)
        x = A @ x + B[:, 0] * 0.1
    assert plant.theta[0] == pytest.approx(0.05)
    assert plant.pos[0] == pytest.approx(x[0], rel=2e-2)   # sin and Euler error
    assert plant.pos[1] == 0.0 and plant.vel[1] == 0.0


def test_plant_mismatch_and_bias():
    fast, slow = StudyPlant(k_scale=1.2), StudyPlant(k_scale=0.8)
    for pl in (fast, slow):
        pl.theta[:] = 0.02
        pl.step(np.zeros(2), 0.1)
    assert fast.vel[0] / slow.vel[0] == pytest.approx(1.5, rel=1e-3)
    tilted = StudyPlant(bias=(0.01, 0.0))
    tilted.step(np.zeros(2), 0.1)
    assert tilted.vel[0] == pytest.approx(K_BALL * np.sin(0.01) * 0.1, rel=1e-3)
    assert tilted.vel[1] == 0.0


def test_measure_noise_is_seeded_and_leaves_theta_exact():
    a, b = StudyPlant(noise_pos=1e-3, seed=3), StudyPlant(noise_pos=1e-3, seed=3)
    pa, va, ta = a.measure()
    pb, _, _ = b.measure()
    assert np.array_equal(pa, pb) and np.any(pa != 0.0)
    assert np.array_equal(va, np.zeros(2)) and np.array_equal(ta, np.zeros(2))
```

- [ ] **Step 2: Run to verify they fail**

Run: `cd src/maze_control && python3 -m pytest test/test_study_model.py -q`
Expected: collection error, `No module named 'maze_control.study'`.

- [ ] **Step 3: Implement `model.py` and `plant.py`** with the signatures above. `test/conftest.py` already puts the package on `sys.path`.

- [ ] **Step 4: Run to verify they pass**

Run: `python3 -m pytest test/test_study_model.py -q`
Expected: 5 passed.

- [ ] **Step 5: Commit**

```bash
git add src/maze_control/maze_control/study src/maze_control/test/test_study_model.py
git commit -m "[c231a] study: triple-integrator model and plant with mismatch, bias, noise"
```

---

### Task 2: Mazes, runner, metrics and baselines

**Files:**
- Create: `maze_control/study/mazes.py`, `maze_control/study/runner.py`, `maze_control/study/baselines.py`
- Test: `test/test_study_runner.py`

**Interfaces:**
- Consumes: Task 1; `corridors_for(path, half_width) -> (arc (n,), corridors (m,4) [x_min, x_max, y_min, y_max], pose_corridor (n,))`; `PathTracker(goal_tol=...)` with `set_path(points)`, `update(pos)`, `progress`, `length`, `goal`, `point_at(s)`, `tangent_at(s)`; `build_profile(tracker, v_ref, v_turn, a_ref, corner_window, ds)`; `speed_at(profile, s, length, v_ref, slow_dist)`; `HorizonRef(R, V, lo, hi)` (each `2 x N`).
- Produces:
  - `@dataclass Maze`: `name: str, path: np.ndarray (n,2), half_width: float, T: float`; property `start -> path[0]`, `goal -> path[-1]`.
  - `MAZES: dict[str, Maze]`:
    - `M1`: route of `src/maze_planning/test/data/L1.yaml` (key `route`, 18 points), `half_width=0.010`, `T=25.0`.
    - `M2`: route of `.../L2.yaml` (31 points), `half_width=0.006`, `T=40.0`.
    - `M3`: serpentine, rows `y = 0.12, 0.08, 0.04, 0.0, -0.04, -0.08, -0.12`, each row from `x = -0.12` to `0.12` and back alternately (14 points, 1.92 m), `half_width=0.004`, `T=50.0`.
  - `class Route(maze, p)`: holds the tracker, the speed profile and the corridors (consecutive collinear axis-aligned path segments in the same direction share one corridor box, so a straight run of cells is one box; diagonal segments are never merged); `update(pos, vel=None)`; `reached -> bool` (`|pos - goal| <= p.goal_tol`); `horizon_ref(N, dt, ramp=True) -> HorizonRef` as `MpcPathController.horizon_ref` without the delay shift: from the tracker's progress `s`, `s += dt * speed` per step, where with `ramp=True` the speed starts at the ball's own speed along the path (`vel` projected on the tangent at `s`, clipped to `[0, profile speed]`; 0 if `vel` is None) and rises by at most `a_ref * dt` per step up to the profile speed `speed(s)`, and with `ramp=False` it is the profile speed itself. The ramp keeps the reference, and with it the time-indexed corridor boxes, where a ball that starts slower than the profile can be: without it a hard corridor is infeasible from rest. `run_maze` passes `ramp=law.N > 1`, so one-step laws (the baselines) track the profile speed itself. `R = point_at(s)`, `V = speed(s) * tangent_at(s)`, `lo / hi` = the box of the last path pose at or before `s`; once reached, `R = goal`, `V = 0`, the last box.
  - Law protocol (every controller): attributes `N: int`, `last: dict` with keys `ok: bool, t_solve: float, slack: float`; `reset()`; `step(ref: HorizonRef, pos, vel, theta) -> omega (2,)`.
  - `run_maze(law, plant, maze, p, T=None) -> dict` of arrays `t, pos, vel, theta, omega, ok, t_solve, slack` plus `reached_at: float | nan`. Per step: `measure -> route.update -> law.step -> clip omega to ±omega_max and so that theta stays within ±theta_max -> plant.step`. Stops 0.5 s after the goal is reached or at `T`.
  - `metrics(log, maze, p) -> dict`, with `contacts`, `max_out` and `frac_out` taken over the samples up to and including the one where the goal is reached (the whole run if it never is; on the board the ball is in the goal pocket after that): `success` (reached within `T`), `t_goal`, `contacts` (number of times the true ball centre goes from inside to more than 0.1 mm outside every corridor box), `max_out` [m], `frac_out`, `route_kept` (`max_out <= maze.half_width`: the ball was never further outside its corridor than a half-width; the study plant has no walls, so a run can pass the goal after leaving the route), `n_retried` (steps whose solve was repeated on the exact solver; `run_maze` logs `retried` from `law.last.get('retried', False)`), `n_infeasible` (steps with `ok` False whose solver status contains `'infeasib'` and not `'inaccurate'`), `n_solver_fail` (the other steps with `ok` False: the solver did not converge; `run_maze` logs `status` from `law.last.get('status', '')`), `solve_med_ms`, `solve_p99_ms`, `over_budget` (share of solves longer than `p.dt`).
  - `class LqrLaw(p)`: `omega = -K (x - [R0, V0, 0])` per axis, `N = 1`.
  - `class PdLaw(p, kp=2.0, kd=0.8)`: `theta_des = clip(kp (R0 - pos) + kd (V0 - vel), ±theta_max)`, `omega = (theta_des - theta) / p.dt`, `N = 1`.

- [ ] **Step 1: Write the failing tests**

```python
import numpy as np
import pytest
from maze_control.study.baselines import LqrLaw, PdLaw
from maze_control.study.mazes import MAZES, Maze
from maze_control.study.model import StudyParams
from maze_control.study.plant import StudyPlant
from maze_control.study.runner import Route, metrics, run_maze

P = StudyParams()
LINE = Maze('line', np.array([[-0.10, 0.0], [0.10, 0.0]]), 0.010, 10.0)


def test_mazes_get_harder():
    m1, m2, m3 = MAZES['M1'], MAZES['M2'], MAZES['M3']
    assert len(m1.path) == 18 and len(m2.path) == 31 and len(m3.path) == 14
    assert m1.half_width > m2.half_width > m3.half_width == 0.004
    length = lambda m: np.linalg.norm(np.diff(m.path, axis=0), axis=1).sum()  # noqa: E731
    assert length(m3) == pytest.approx(1.92) and length(m3) > length(m1)


def test_horizon_ref_advances_inside_its_boxes():
    route = Route(LINE, P)
    route.update(LINE.start)
    ref = route.horizon_ref(P.N, P.dt)
    assert ref.R.shape == ref.V.shape == ref.lo.shape == ref.hi.shape == (2, P.N)
    assert np.all(np.diff(ref.R[0]) > 0) and np.all(ref.V[0] <= P.v_ref + 1e-9)
    assert np.all(ref.lo <= ref.R) and np.all(ref.R <= ref.hi)
    assert ref.hi[1, 0] - ref.lo[1, 0] == pytest.approx(2 * LINE.half_width)


@pytest.mark.parametrize('law', [LqrLaw(P), PdLaw(P)])
def test_baselines_reach_the_goal_on_a_line(law):
    log = run_maze(law, StudyPlant(pos0=LINE.start), LINE, P)
    m = metrics(log, LINE, P)
    assert m['success'] and 0.5 < m['t_goal'] < LINE.T
    assert np.abs(log['theta']).max() <= P.theta_max + 1e-9
    assert np.abs(log['omega']).max() <= P.omega_max + 1e-9


def test_contacts_count_entries_not_samples():
    log = run_maze(LqrLaw(P), StudyPlant(pos0=LINE.start), LINE, P)
    log['pos'][10:20, 1] = 0.02          # one excursion of 10 samples
    log['pos'][40:45, 1] = -0.02         # and a second one
    m = metrics(log, LINE, P)
    assert m['contacts'] == 2 and m['max_out'] == pytest.approx(0.010)


# Review Focus 4
def test_ball_already_at_the_goal_is_a_success_at_time_zero():
    one = Maze('one', np.array([[0.05, 0.05]]), 0.010, 5.0)
    for maze, start in ((one, one.goal), (LINE, LINE.goal)):
        m = metrics(run_maze(LqrLaw(P), StudyPlant(pos0=start), maze, P), maze, P)
        assert m['success'] and m['t_goal'] == 0.0 and m['contacts'] == 0


# Review Focus 5
def test_slow_solves_are_reported_not_failed():
    class Slow(LqrLaw):
        def step(self, ref, pos, vel, theta):
            out = super().step(ref, pos, vel, theta)
            self.last['t_solve'] = 2 * P.dt
            return out
    m = metrics(run_maze(Slow(P), StudyPlant(pos0=LINE.start), LINE, P), LINE, P)
    assert m['success'] and m['over_budget'] == 1.0 and m['solve_p99_ms'] == pytest.approx(40.0)
```

- [ ] **Step 2: Run to verify they fail**

Run: `python3 -m pytest test/test_study_runner.py -q`
Expected: `No module named 'maze_control.study.baselines'`.

- [ ] **Step 3: Implement `mazes.py`, `runner.py`, `baselines.py`.** The fixture YAMLs are found from `maze_control.common.config.PKG_DIR` (`<PKG_DIR>/../maze_planning/test/data`). `LqrLaw` and `PdLaw` set `last = {'ok': True, 't_solve': 0.0, 'slack': 0.0}` every step.

- [ ] **Step 4: Run to verify they pass**

Run: `python3 -m pytest test/test_study_runner.py -q`
Expected: 7 passed.

- [ ] **Step 5: Commit**

```bash
git add src/maze_control/maze_control/study src/maze_control/test/test_study_runner.py
git commit -m "[c231a] study: mazes M1-M3, closed-loop runner, metrics, LQR and PD baselines"
```

---

### Task 3: StudyMPC (nominal QP, soft and hard corridors, terminal cost)

**Files:**
- Create: `maze_control/study/mpc.py`
- Test: `test/test_study_mpc.py`

**Interfaces:**
- Consumes: Tasks 1-2.
- Produces:
  - `@dataclass Plan`: `U (2,N), X (6,N+1), S (2,N), ok: bool, t_solve: float, lam (2,N), status: str` (`status` = the solver's `return_status`, e.g. `'solved'`, `'primal infeasible'`, `'maximum iterations reached'`; `StudyMPC.last` carries it as `last['status']`, so an experiment can tell an infeasible QP from one that did not converge) (`lam` = larger of the two corridor multipliers per axis and step; zeros for `corridor='soft'`).
  - `class StudyMPC(p, corridor='soft', terminal='none', tighten=(0.0, 0.0, 0.0), terminal_set=None, init_box=None, solver='osqp')`:
    - `solver`: the CasADi conic plugin; `'osqp'` (default, with the options below) or an exact active-set one (`'qrqp'` or `'qpoases'`), used by experiments that must tell an infeasible QP from one OSQP did not converge on.
    - `corridor`: `'soft'` (`lo - S <= p_{k+1} <= hi + S`, `S >= 0`, cost `rho_lin sum(S) + rho_quad |S|²`) or `'hard'` (no slack variables).
    - `terminal`: `'none'`, `'cost'` (`(x_N - x_s)' P (x_N - x_s)` replaces the last stage's state cost, `P` from `lqr_gain`) or `'set'` (`'cost'` plus `Hf (x_N - x_s) <= hf` per axis, `terminal_set = (Hf, hf)` required). `x_s = [R_{N-1}, V_{N-1}, -d / k]` per axis (the reference's own velocity: a zero terminal velocity would brake a ball that follows a moving reference at the end of every horizon).
    - `tighten = (m_p, m_theta, m_omega)`: corridor boxes shrink by `m_p` each side, `|theta_k| <= theta_max - m_theta`, `|u_k| <= omega_max - m_omega`.
    - `init_box = (b_p, b_v, b_theta)` or `None`: `None` fixes `X_0 = x0`; otherwise `X_0` is free with `|X_0 - x0| <= box` per axis (used by the tube MPC).
    - `solve(x0 (6,), ref: HorizonRef, d=(0.0, 0.0)) -> Plan`; `d` [m/s²] enters as `X_{k+1} = A X_k + B U_k + Bd d`.
    - Law protocol: `N`, `last`, `reset()`, `step(ref, pos, vel, theta, d=(0.0, 0.0)) -> omega` (`d` is passed to `solve`). On a failed solve: the next input of the last good plan, at most `N - 1` times in a row; with no plan left, `omega = clip(-theta / dt, ±omega_max)` (level the board). `n_fail` counts consecutive failures; `_plan` is the last good `Plan` (None after `reset`).
  - QP stage cost for `k = 0..N-1`: `q_pos |p_{k+1} - R_k|² + q_vel |v_{k+1} - V_k|² + q_th |theta_{k+1}|² + r |u_k|²`. Constraints: `|theta_{k+1}| <= theta_max`, `|u_k| <= omega_max`.
  - Solver: built once with `casadi.qpsol(name, 'osqp', {'x', 'f', 'g', 'p'}, {'error_on_fail': False, 'osqp': {'verbose': False, 'polish': True, 'eps_abs': 1e-6, 'eps_rel': 1e-6, 'max_iter': 4000}})`; all per-step data (`x0`, `R`, `V`, `lo`, `hi`, `d`) are parameters or bounds. `ok = solver.stats()['success']` and all outputs finite. Warm start from the last plan shifted by one step.

- [ ] **Step 1: Write the failing tests**

```python
import numpy as np
import pytest
from maze_control.mpc.mpc_law import HorizonRef
from maze_control.study.mazes import MAZES, Maze
from maze_control.study.model import StudyParams, axis_model, lqr_gain
from maze_control.study.mpc import StudyMPC
from maze_control.study.plant import StudyPlant
from maze_control.study.runner import metrics, run_maze

P = StudyParams()
INF = np.inf


def ref_const(N, R=(0.0, 0.0), lo=(-INF, -INF), hi=(INF, INF)):
    col = lambda v: np.tile(np.asarray(v, float).reshape(2, 1), (1, N))  # noqa: E731
    return HorizonRef(R=col(R), V=np.zeros((2, N)), lo=col(lo), hi=col(hi))


def state(px=0.0, vx=0.0, thx=0.0):
    return np.array([px, vx, thx, 0.0, 0.0, 0.0])


def test_plan_obeys_dynamics_and_limits():
    mpc = StudyMPC(P)
    plan = mpc.solve(state(px=-0.10), ref_const(P.N))
    A, B = axis_model(P.dt)
    assert plan.ok and plan.U.shape == (2, P.N) and plan.X.shape == (6, P.N + 1)
    assert np.abs(plan.U).max() <= P.omega_max + 1e-6
    assert np.abs(plan.X[2]).max() <= P.theta_max + 1e-6
    assert plan.X[:3, 1] == pytest.approx(A @ plan.X[:3, 0] + B[:, 0] * plan.U[0, 0], abs=1e-6)
    assert plan.U[0, 0] == pytest.approx(P.omega_max, rel=1e-3)     # far away: full rate


def test_terminal_cost_makes_a_short_horizon_the_lqr():
    K, _ = lqr_gain(P)
    x = state(px=0.002, vx=0.01, thx=0.001)             # no constraint active
    short = StudyMPC(StudyParams(N=3), terminal='cost').solve(x, ref_const(3))
    assert short.U[0, 0] == pytest.approx(float(-K @ x[:3]), rel=1e-3)
    none = StudyMPC(StudyParams(N=3), terminal='none').solve(x, ref_const(3))
    assert abs(none.U[0, 0] - short.U[0, 0]) > 1e-3 * abs(short.U[0, 0])


def test_soft_corridor_takes_slack_where_hard_is_infeasible():
    ref = ref_const(P.N, lo=(-0.005, -0.005), hi=(0.005, 0.005))
    x = state(px=0.004, vx=0.30)                        # cannot stop within 1 mm
    soft = StudyMPC(P, corridor='soft').solve(x, ref)
    hard = StudyMPC(P, corridor='hard').solve(x, ref)
    assert soft.ok and soft.S.max() > 1e-4
    assert not hard.ok


def test_hard_corridor_reports_multipliers_when_active():
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.005, -0.005), hi=(0.005, 0.005))
    plan = StudyMPC(P, corridor='hard').solve(state(), ref)
    assert plan.ok and plan.X[0].max() <= 0.005 + 1e-6
    assert plan.lam.shape == (2, P.N) and plan.lam.max() > 0.0
    # the multipliers are in the units of the cost as written (per metre of corridor), so
    # they are the exact-penalty threshold of the soft problem
    x, lam = state(), plan.lam.max()
    above = StudyMPC(StudyParams(rho_lin=1.1 * lam), corridor='soft').solve(x, ref)
    below = StudyMPC(StudyParams(rho_lin=0.5 * lam), corridor='soft').solve(x, ref)
    assert above.S.max() < 1e-5 and above.U[:, 0] == pytest.approx(plan.U[:, 0], abs=1e-4)
    assert below.S.max() > 1e-5


def test_disturbance_shifts_the_prediction():
    mpc = StudyMPC(P)
    a = mpc.solve(state(), ref_const(P.N))
    b = mpc.solve(state(), ref_const(P.N), d=(0.1, 0.0))
    assert np.abs(a.U).max() < 1e-5
    assert b.U[0, 0] < -1e-3 and abs(b.U[1, 0]) < 1e-5   # tilts back against the push


def test_tighten_and_init_box():
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.010, -0.010), hi=(0.010, 0.010))
    tight = StudyMPC(P, corridor='hard', tighten=(0.004, 0.01, 0.05)).solve(state(), ref)
    assert tight.ok and tight.X[0].max() <= 0.006 + 1e-6
    assert np.abs(tight.X[2]).max() <= 0.07 + 1e-6 and np.abs(tight.U).max() <= 0.25 + 1e-6
    free = StudyMPC(P, init_box=(0.002, 0.02, 0.005)).solve(state(px=-0.01), ref_const(P.N))
    assert free.ok and -0.01 < free.X[0, 0] <= -0.008 + 1e-6


# Review Focus 1
def test_infeasible_hard_step_falls_back_without_raising():
    mpc = StudyMPC(P, corridor='hard')
    ok_ref = ref_const(P.N, lo=(-0.01, -0.01), hi=(0.01, 0.01))
    bad_ref = ref_const(P.N, lo=(0.05, -0.01), hi=(0.06, 0.01))      # ball far outside
    first = mpc.step(ok_ref, np.zeros(2), np.array([0.05, 0.0]), np.zeros(2))
    planned = mpc._plan.U[:, 1].copy()
    second = mpc.step(bad_ref, np.zeros(2), np.zeros(2), np.zeros(2))
    assert mpc.last['ok'] is False and mpc.n_fail == 1
    assert np.all(np.isfinite(second)) and second == pytest.approx(planned)
    fresh = StudyMPC(P, corridor='hard')
    out = fresh.step(bad_ref, np.zeros(2), np.zeros(2), np.array([0.02, 0.0]))
    assert out[0] == pytest.approx(-P.omega_max) and out[1] == 0.0   # levels the board
    assert np.all(np.isfinite(first))


def test_soft_mpc_runs_m1():
    maze = MAZES['M1']
    m = metrics(run_maze(StudyMPC(P), StudyPlant(pos0=maze.start), maze, P), maze, P)
    assert m['success'] and m['n_infeasible'] == 0
```

- [ ] **Step 2: Run to verify they fail**

Run: `python3 -m pytest test/test_study_mpc.py -q`
Expected: `No module named 'maze_control.study.mpc'`.

- [ ] **Step 3: Implement `StudyMPC`** with the interface above. `Plan.lam` comes from the solver's `lam_g` rows of the corridor constraints (absolute value).

- [ ] **Step 4: Run to verify they pass**

Run: `python3 -m pytest test/test_study_mpc.py -q`
Expected: 8 passed.

- [ ] **Step 5: Commit**

```bash
git add src/maze_control/maze_control/study/mpc.py src/maze_control/test/test_study_mpc.py
git commit -m "[c231a] study: StudyMPC with soft / hard corridors, terminal cost, disturbance and tightening"
```

---

### Task 4: Terminal set and region of attraction (design question 1)

**Files:**
- Create: `maze_control/study/invariant.py`, `scripts/study/study_io.py`, `scripts/study/exp1_terminal.py`
- Test: `test/test_study_invariant.py`, `test/test_study_exp1.py`

**Interfaces:**
- Consumes: Tasks 1-3.
- Produces:
  - `max_invariant_set(A_cl (n,n), H (m,n), h (m,), max_iter=200) -> (H_inf, h_inf)`: maximal positively invariant subset of `{x: H x <= h}` under `x+ = A_cl x`. Gilbert-Tan iteration: add the rows `H A_cl^t`, stop at the first `t` whose rows are all redundant (each checked with `scipy.optimize.linprog`: maximize the row over the current set, redundant if the optimum is `<= h + 1e-9`). Raises `RuntimeError` if `max_iter` is reached.
  - `contains(H, h, x, tol=1e-9) -> bool`
  - `terminal_set(p, half_width, v_max=0.5) -> (Hf, hf)`: one axis, error coordinates, under `A - B K`, inside `|p| <= half_width`, `|v| <= v_max`, `|theta| <= theta_max`, `|K x| <= omega_max`.
  - `study_io.py`: `out_dir(args) -> Path` (default `<repo>/docs/c231a/results`, created); `write_csv(path, rows: list[dict])`; `style()` (matplotlib rcParams as `compare_controllers.style`); `parser(doc) -> argparse.ArgumentParser` with `--quick` and `--out`.
  - `exp1_terminal.main(argv=None) -> list[dict]`. Regulation to the origin inside the box `|p| <= 0.010`, one axis moving (`y` at rest), hard corridor, nominal plant. Grid of initial states `p0` in `[-0.010, 0.010]` (21 points) x `v0` in `[-0.15, 0.15]` (21 points), `theta0 = 0`; horizons `N` in `(3, 5, 10, 20)`; variants `terminal` in `('none', 'cost', 'set')`. Per cell: `feasible0` (first solve ok), `converged` (closed loop for 3 s: never infeasible and `|p| < 1 mm`, `|v| < 5 mm/s` at the end), `lost_feasibility` (feasible at `t = 0`, infeasible later). A solve that fails with a status other than `'primal infeasible'` (OSQP did not converge) is repeated with a second `StudyMPC(..., solver=<exact>)` and that result is used, so every failure counted is a QP that is infeasible. Rows per `(N, terminal)`: `roa` (share of the grid converged), `feasible0`, `lost_feasibility` (count), `solver_retries` (count of repeated solves). `--quick`: 7 x 7 grid, `N` in `(3, 10)`. Writes `exp1_terminal.csv` and `exp1_terminal.png` (one panel per `N`, the region of each variant over the `(p0, v0)` grid).

- [ ] **Step 1: Write the failing tests**

`test/test_study_invariant.py`:

```python
import numpy as np
import pytest
from maze_control.study.invariant import contains, max_invariant_set, terminal_set
from maze_control.study.model import StudyParams, axis_model, lqr_gain

P = StudyParams()


def test_scalar_contraction_keeps_the_whole_box():
    H, h = np.array([[1.0], [-1.0]]), np.array([1.0, 1.0])
    Hi, hi = max_invariant_set(np.array([[0.5]]), H, h)
    assert contains(Hi, hi, [0.999]) and not contains(Hi, hi, [1.001])


def test_rotation_shrinks_the_box_to_an_invariant_set():
    c, s = np.cos(0.5), np.sin(0.5)
    A = 0.98 * np.array([[c, -s], [s, c]])
    H = np.vstack([np.eye(2), -np.eye(2)])
    Hi, hi = max_invariant_set(A, H, np.ones(4))
    assert len(hi) > 4 and not contains(Hi, hi, [1.0, 1.0])
    x = np.array([0.7, 0.0])
    for _ in range(50):
        assert contains(Hi, hi, x)
        x = A @ x


def test_unstable_loop_raises():
    H = np.vstack([np.eye(1), -np.eye(1)])
    with pytest.raises(RuntimeError):
        max_invariant_set(np.array([[1.0]]) * 1.0001, H, np.ones(2), max_iter=20)


def test_terminal_set_is_invariant_and_admissible():
    A, B = axis_model(P.dt)
    K, _ = lqr_gain(P)
    Hf, hf = terminal_set(P, 0.010)
    rng = np.random.default_rng(0)
    inside = [x for x in rng.uniform([-0.01, -0.2, -0.08], [0.01, 0.2, 0.08], (4000, 3))
              if contains(Hf, hf, x)]
    assert len(inside) > 20
    for x in inside[:50]:
        for _ in range(100):
            assert abs(x[0]) <= 0.010 + 1e-9 and abs(x[2]) <= P.theta_max + 1e-9
            assert abs(float(K @ x)) <= P.omega_max + 1e-9
            x = (A - B @ K) @ x
```

`test/test_study_exp1.py`:

```python
import importlib.util
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(HERE, '..', 'scripts', 'study', f'{name}.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_exp1_quick(tmp_path):
    rows = load('exp1_terminal').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp1_terminal.csv').exists() and (tmp_path / 'exp1_terminal.png').exists()
    by = {(r['N'], r['terminal']): r for r in rows}
    assert set(by) == {(n, t) for n in (3, 10) for t in ('none', 'cost', 'set')}
    for r in rows:                                  # Review Focus 3: every cell is scored
        assert 0.0 <= r['roa'] <= r['feasible0'] <= 1.0
    # finding: the terminal set gives recursive feasibility on the nominal plant
    assert by[(3, 'set')]['lost_feasibility'] == 0 and by[(10, 'set')]['lost_feasibility'] == 0
    # finding: with it, every initially feasible state converges
    assert by[(10, 'set')]['roa'] == by[(10, 'set')]['feasible0']
```

- [ ] **Step 2: Run to verify they fail**

Run: `python3 -m pytest test/test_study_invariant.py test/test_study_exp1.py -q`
Expected: `No module named 'maze_control.study.invariant'`; `exp1_terminal.py` not found.

- [ ] **Step 3: Implement `invariant.py`, `study_io.py`, `exp1_terminal.py`.** The scan catches a failed first solve as `feasible0 = False` and carries on.

- [ ] **Step 4: Run to verify they pass**

Run: `python3 -m pytest test/test_study_invariant.py test/test_study_exp1.py -q`
Expected: 5 passed.

- [ ] **Step 5: Run the full experiment and commit**

```bash
cd src/maze_control && python3 scripts/study/exp1_terminal.py
git add src/maze_control/maze_control/study/invariant.py src/maze_control/scripts/study src/maze_control/test/test_study_invariant.py src/maze_control/test/test_study_exp1.py docs/c231a/results/exp1_terminal.*
git commit -m "[c231a] exp1: terminal set, recursive feasibility and region of attraction over N"
```

---

### Task 5: Soft vs. hard corridors and the exact penalty (design question 2)

**Files:**
- Create: `scripts/study/exp2_soft_hard.py`, `test/study_helpers.py`
- Modify: `maze_control/study/mpc.py`, `scripts/study/exp1_terminal.py`, `test/test_study_mpc.py`, `test/test_study_exp1.py`
- Test: `test/test_study_exp2.py`

**Interfaces:**
- Consumes: Tasks 1-4, `study_io`, `mpc.EXACT_SOLVER`.
- Produces (first, a refactor of Task 4's retry so every experiment shares it): `StudyMPC(..., retry_exact=False)`. With `retry_exact=True`, a solve that fails with a status that does not contain `'infeasib'`, or that contains `'inaccurate'` (OSQP's `'primal infeasible inaccurate'` is not a certificate), is repeated inside `solve` by a twin `StudyMPC` of the same configuration with `solver=EXACT_SOLVER`, and that plan is returned. `Plan` gains a last field `retried: bool`; `last['retried']` carries it. After a retry whose result fails for a reason other than infeasibility the status is kept as returned, so a caller can count it. `exp1_terminal.py` drops its own retry code (and its write to `_warm`) for `retry_exact=True`; its `solver_retries` column is the count of plans with `retried` True, and it gains the column `unexplained` (failed solves whose final status does not contain `'infeasible'`; expected 0). The exp1 CSV and figure are regenerated; the figure's legend entry for the cells infeasible at the first solve names the variant it is drawn for. Experiments with a hard corridor (this one, exp4) use `retry_exact=True`; solve-time measurements (exp5, exp6) never do.
- Produces: `exp2_soft_hard.main(argv=None) -> dict` with keys `lam_max: float`, `penalty: list[dict]`, `closed_loop: list[dict]`. Writes `exp2_penalty.csv`, `exp2_closed_loop.csv`, `exp2_soft_hard.png`.
  - Part A, exact penalty. States: the hard MPC's own closed loops on `M1`, `M2` and `M3` pooled (nominal plant; `--quick`: `M3` only, the maze whose corridor the hard loop touches), every 5th step where the hard QP is feasible and a corridor constraint is active (`Plan.lam.max() > 1e-6`). `lam_max` = the largest multiplier over them. For `rho_lin = f * lam_max`, `f` in `(0.1, 0.3, 0.6, 0.9, 1.1, 2.0, 10.0)`, `rho_quad = 0`: re-solve the same states soft; row `f, rho_lin, max_slack, max_du` (`max_du` = largest `|U_soft - U_hard|` of the first input).
  - Part B, closed loop under disturbance. Mazes `M1, M2, M3`; variants (`variant` key) `'hard'`, `'soft_2'` (`rho_lin = 2 lam_max`), `'soft_0.1'` (`rho_lin = 0.1 lam_max`); plants (`plant` key) `'nominal'`, and `'disturbed'`: 10 seeds of `noise_pos = 3e-4`, `noise_vel = 3e-3`, `k_scale` uniform in `[0.9, 1.1]`. Every variant runs with `retry_exact=True`. Row per `(maze, variant, plant)`: the means of `success`, `t_goal`, `contacts`, `max_out`, `n_infeasible`, `n_solver_fail`. `--quick`: `M1` only, 2 seeds, `f` in `(0.3, 1.1, 10.0)`.

- [ ] **Step 0: Refactor the retry into `StudyMPC`.** Add to `test/test_study_mpc.py`:

```python
def test_retry_exact_recovers_an_unconverged_solve(monkeypatch):
    ref = ref_const(P.N, R=(0.05, 0.0), lo=(-0.005, -0.005), hi=(0.005, 0.005))
    want = StudyMPC(P, corridor='hard').solve(state(), ref)
    mpc = StudyMPC(P, corridor='hard', retry_exact=True)
    real = mpc._solve_once

    def unconverged(*a, **k):
        plan = real(*a, **k)
        plan.ok, plan.status = False, 'maximum iterations reached'
        return plan
    monkeypatch.setattr(mpc, '_solve_once', unconverged)
    got = mpc.solve(state(), ref)
    assert got.ok and got.retried and got.U == pytest.approx(want.U, abs=1e-4)
    bad = ref_const(P.N, lo=(0.05, -0.01), hi=(0.06, 0.01))
    plain = StudyMPC(P, corridor='hard', retry_exact=True).solve(state(), bad)
    assert not plain.ok and not plain.retried and 'infeasible' in plain.status
```

`_solve_once(x0, ref, d) -> Plan` is the single-solver solve that `solve` wraps. Run `python3 -m pytest test/test_study_*.py -q` (27 passed), then `python3 scripts/study/exp1_terminal.py` and check that `lost_feasibility` and `roa` per row are unchanged from the committed CSV and `unexplained` is 0 everywhere. Add `assert all(r['unexplained'] == 0 for r in rows)` to `test_exp1_quick`. Commit as `[c231a] study: exact-solver retry inside StudyMPC; exp1 uses it`.

- [ ] **Step 1: Write the failing test** (`load` as in `test_study_exp1.py`; move it to `test/study_helpers.py` and import it in both)

```python
from study_helpers import load


def test_exp2_quick(tmp_path):
    out = load('exp2_soft_hard').main(['--quick', '--out', str(tmp_path)])
    for f in ('exp2_penalty.csv', 'exp2_closed_loop.csv', 'exp2_soft_hard.png'):
        assert (tmp_path / f).exists()
    assert out['lam_max'] > 0.0
    pen = {r['f']: r for r in out['penalty']}
    # finding: exact penalty. Above the largest multiplier the soft QP is the hard QP.
    assert pen[1.1]['max_slack'] < 1e-5 and pen[10.0]['max_slack'] < 1e-5
    assert pen[1.1]['max_du'] < 1e-3
    assert pen[0.3]['max_slack'] > 1e-5            # below it the slack is used
    cl = {(r['maze'], r['variant'], r['plant']): r for r in out['closed_loop']}
    assert cl[('M1', 'soft_2', 'nominal')]['n_infeasible'] == 0
    assert set(r['variant'] for r in out['closed_loop']) == {'hard', 'soft_2', 'soft_0.1'}
```

- [ ] **Step 2: Run to verify it fails**

Run: `python3 -m pytest test/test_study_exp2.py -q`
Expected: `exp2_soft_hard.py` not found.

- [ ] **Step 3: Implement `exp2_soft_hard.py`.** The figure has two panels: `max_slack` against `rho_lin / lam_max` (log x, a vertical line at 1), and contacts and infeasible steps per maze and variant under the disturbed plant.

- [ ] **Step 4: Run to verify it passes**

Run: `python3 -m pytest test/test_study_exp1.py test/test_study_exp2.py -q`
Expected: 2 passed.

- [ ] **Step 5: Run the full experiment and commit**

```bash
python3 scripts/study/exp2_soft_hard.py
git add src/maze_control/scripts/study/exp2_soft_hard.py src/maze_control/test/study_helpers.py src/maze_control/test/test_study_exp1.py src/maze_control/test/test_study_exp2.py docs/c231a/results/exp2_*
git commit -m "[c231a] exp2: exact-penalty threshold and soft vs. hard corridors under disturbance"
```

---

### Task 6: Offset-free MPC (design question 3)

**Files:**
- Create: `maze_control/study/offset_free.py`, `scripts/study/exp3_offset_free.py`
- Test: `test/test_study_offset_free.py`, `test/test_study_exp3.py`

**Interfaces:**
- Consumes: Tasks 1-3, `study_io`.
- Produces:
  - `class DisturbanceObserver(p, q=(1e-10, 1e-8, 1e-10, 1e-3), r=(1e-6, 1e-4, 1e-8))`: per axis the augmented model `[p, v, theta, d]`, `d+ = d`, measurement `[p, v, theta]`; `L` (4,3) is the steady-state Kalman gain (from `dlqr` on the dual system with `Q = diag(q)`, `R = diag(r)`). `reset()`; `update(pos, vel, theta, omega_prev) -> d_hat (2,)` [m/s²] (predict with the last input, then correct). Attribute `d_hat`.
  - `class OffsetFreeMPC(p, **mpc_kwargs)`: law protocol; holds a `StudyMPC` (`.mpc`) and a `DisturbanceObserver` (`.obs`); `step` updates the observer and calls `self.mpc.step(..., d=d_hat)`, so the fallback rules are `StudyMPC`'s own. The rate the observer is given is the one applied since the last step, `(theta - theta_prev) / dt` from the measured tilt (0 at the first step), not the law's own last command, which the loop may have clipped. `last` is the inner law's `last` plus the key `d_hat` (`(2,)`, m/s²).
  - `exp3_offset_free.main(argv=None) -> list[dict]`. Task: hold the point `(0, 0)` for 8 s from `(-0.03, 0)`, corridor `±0.05`. Plants: board bias `(b, 0)` for `b` in `(0, 0.005, 0.01, 0.02)` rad, and viscous loss `c = 0.8` with `b = 0.01`. Laws: `StudyMPC(P)` (`law = 'nominal'`), `OffsetFreeMPC(P)` (`'offset_free'`). Row per `(plant, law)` with the keys `bias` (rad), `c`, `law`: `ss_err_mm` (mean `|p_x|` over the last 1 s), `d_hat` (final), `d_true = k sin(b)`, `settle_s` (first time `|p_x|` stays below 1 mm). Also `M2` with `b = 0.01`: `t_goal`, `contacts` per law. `--quick`: `b` in `(0, 0.01)`, no maze. Writes `exp3_offset_free.csv` and `.png` (`p_x(t)` per law, one panel per bias).

- [ ] **Step 1: Write the failing tests**

`test/test_study_offset_free.py`:

```python
import numpy as np
import pytest
from maze_control.study.model import K_BALL, StudyParams
from maze_control.study.offset_free import DisturbanceObserver, OffsetFreeMPC
from maze_control.study.plant import StudyPlant

P = StudyParams()


def test_observer_finds_a_constant_bias():
    obs, plant = DisturbanceObserver(P), StudyPlant(bias=(0.01, 0.0))
    omega = np.zeros(2)
    for _ in range(150):                                   # 3 s
        plant.step(omega, P.dt)
        d = obs.update(*plant.measure(), omega)
    assert d[0] == pytest.approx(K_BALL * np.sin(0.01), rel=0.05) and abs(d[1]) < 1e-3


def test_observer_stays_at_zero_without_a_bias():
    obs, plant = DisturbanceObserver(P), StudyPlant()
    for i in range(100):
        omega = np.array([0.1 if i < 20 else -0.1 if i < 40 else 0.0, 0.0])
        plant.step(omega, P.dt)
        d = obs.update(*plant.measure(), omega)
    assert np.abs(d).max() < 5e-3                          # sin and Euler error only


def test_offset_free_law_reports_its_estimate():
    law = OffsetFreeMPC(P)
    assert law.N == P.N
    law.reset()
    assert np.array_equal(law.obs.d_hat, np.zeros(2))
```

`test/test_study_exp3.py`:

```python
from study_helpers import load


def test_exp3_quick(tmp_path):
    rows = load('exp3_offset_free').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp3_offset_free.csv').exists()
    by = {(r['bias'], r['law']): r for r in rows}
    assert by[(0.0, 'nominal')]['ss_err_mm'] < 0.2 and by[(0.0, 'offset_free')]['ss_err_mm'] < 0.2
    # finding: a modeled bias leaves a steady-state error that the offset-free design removes
    assert by[(0.01, 'nominal')]['ss_err_mm'] > 1.0
    assert by[(0.01, 'offset_free')]['ss_err_mm'] < 0.2
    assert abs(by[(0.01, 'offset_free')]['d_hat'] / by[(0.01, 'offset_free')]['d_true'] - 1) < 0.05
```

- [ ] **Step 2: Run to verify they fail**

Run: `python3 -m pytest test/test_study_offset_free.py test/test_study_exp3.py -q`
Expected: `No module named 'maze_control.study.offset_free'`.

- [ ] **Step 3: Implement `offset_free.py` and `exp3_offset_free.py`.**

- [ ] **Step 4: Run to verify they pass**

Run: `python3 -m pytest test/test_study_offset_free.py test/test_study_exp3.py -q`
Expected: 4 passed.

- [ ] **Step 5: Run the full experiment and commit**

```bash
python3 scripts/study/exp3_offset_free.py
git add src/maze_control/maze_control/study/offset_free.py src/maze_control/scripts/study/exp3_offset_free.py src/maze_control/test/test_study_offset_free.py src/maze_control/test/test_study_exp3.py docs/c231a/results/exp3_*
git commit -m "[c231a] exp3: disturbance observer and offset-free MPC against a board bias"
```

---

### Task 7: Tube MPC (design question 4)

**Files:**
- Create: `maze_control/study/tube.py`, `scripts/study/exp4_tube.py`
- Test: `test/test_study_tube.py`, `test/test_study_exp4.py`

**Interfaces:**
- Consumes: Tasks 1-3, `study_io`.
- Produces:
  - `tube_margins(p, delta_max, n_terms=400) -> dict(p=, v=, theta=, omega=)`: outer box of the minimal robust invariant set of `e+ = (A - B K) e + w`. Disturbance box from a relative error `|delta| <= delta_max` in `k` at the largest tilt: `w_bar = delta_max * k * (theta_max * [dt²/2, dt, 0] + omega_max * [dt³/6, dt²/2, 0])` (the model error of one step, `delta * (A - A_int) x + delta * B_pv u`, at the limits). `margin_i = sum_{j=0}^{n_terms-1} |row_i (A - B K)^j| @ w_bar` for the three states, `omega = sum |K (A - B K)^j| @ w_bar`. Raises `RuntimeError` if the last term is not below `1e-9` (the sum has not converged).
  - `class TubeMPC(p, delta_max, corridor='hard')`: law protocol. Inner `StudyMPC` (`.mpc`) built as `StudyMPC(p, corridor=corridor, tighten=(m['p'], m['theta'], m['omega']), retry_exact=True)` (no `init_box`: an outer box of the invariant set is not invariant, and a free `X_0` moves to its edge). The law carries a nominal state `z` that never sees the plant: at the first step after `reset`, `z` = the measured state; each step the inner law is stepped from `z` (`u_nom = self.mpc.step(ref, z_pos, z_vel, z_theta)`), the applied rate is `omega = u_nom - K (x - z)` per axis, and then `z+ = A z + B u_nom`. When the inner solve fails (`last['ok']` False) the tube is re-anchored: the next step starts from `z` = the measured state (the guarantee is void across that step, and `metrics` counts it). `last` is the inner law's `last` plus `dev` (`(3,)`: the largest `|x - z|` over the two axes for `p`, `v`, `theta`) and `fb` (the largest `|K (x - z)|`). `margins` attribute. `check_maze(maze)` raises `ValueError(f'{maze.name}: half-width {w*1e3:.1f} mm <= tube margin {m*1e3:.1f} mm')` when `maze.half_width <= margins['p']`.
  - `exp4_tube.main(argv=None) -> list[dict]`. `delta_max` in `(0.05, 0.10, 0.20)`; plants `k_scale` in `(1 - delta_max, 1.0, 1 + delta_max)`, no noise; mazes `M1, M2, M3`; laws (`law` key): nominal hard `StudyMPC` (`'hard'`), soft `StudyMPC` (`'soft'`), `TubeMPC(delta_max)` (`'tube'`), `TubeMPC(delta_max, corridor='soft')` (`'tube_soft'`: the tightened corridor is a soft constraint, so the slack eats into the margin where the tightened nominal problem has no solution); every `StudyMPC` runs with `retry_exact=True`. Row per `(maze, delta_max, k_scale, law)`: `feasible_design` (False when `check_maze` raises; the run is then skipped and its other columns are NaN), `margin_p_mm`, `success` (the goal reached and `route_kept`), `max_out_mm`, `t_goal`, `contacts`, `n_infeasible`, `n_solver_fail`. `--quick`: `M1`, `delta_max = 0.05` (the design whose tightened nominal problem stays feasible through M1's corners; the tube guarantee presupposes that). Writes `exp4_tube.csv` and `.png` (contacts and time to goal per law against `delta_max`, one panel per maze).

- [ ] **Step 1: Write the failing tests**

`test/test_study_tube.py`:

```python
import numpy as np
import pytest
from maze_control.study.mazes import MAZES, Maze
from maze_control.study.model import StudyParams, axis_model, lqr_gain
from maze_control.study.tube import TubeMPC, tube_margins

P = StudyParams()


def test_margins_scale_with_the_mismatch_and_bound_the_error():
    m1, m2 = tube_margins(P, 0.10), tube_margins(P, 0.20)
    assert set(m1) == {'p', 'v', 'theta', 'omega'}
    assert m2['p'] == pytest.approx(2 * m1['p']) and 0 < m1['p'] < 0.01
    A, B = axis_model(P.dt)
    K, _ = lqr_gain(P)
    w_bar = 0.10 * P.k * (P.theta_max * np.array([P.dt**2 / 2, P.dt, 0.0])
                          + P.omega_max * np.array([P.dt**3 / 6, P.dt**2 / 2, 0.0]))
    rng, e = np.random.default_rng(0), np.zeros(3)
    for _ in range(2000):                                  # worst-case-like vertices
        e = (A - B @ K) @ e + w_bar * rng.choice([-1.0, 1.0])
        assert abs(e[0]) <= m1['p'] + 1e-12 and abs(float(K @ e)) <= m1['omega'] + 1e-12


def test_tube_law_tightens_by_its_margins():
    law = TubeMPC(P, 0.10)
    assert law.mpc.tighten == pytest.approx((law.margins['p'], law.margins['theta'],
                                             law.margins['omega']))


# Review Focus 2
def test_corridor_narrower_than_the_tube_is_refused():
    law = TubeMPC(P, 0.20)
    thin = Maze('thin', np.array([[0.0, 0.0], [0.1, 0.0]]), law.margins['p'] * 0.9, 5.0)
    with pytest.raises(ValueError, match='thin: half-width'):
        law.check_maze(thin)
    law_small = TubeMPC(P, 0.01)
    law_small.check_maze(MAZES['M1'])                      # no error
```

`test/test_study_exp4.py`:

```python
from study_helpers import load


def test_exp4_quick(tmp_path):
    rows = load('exp4_tube').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp4_tube.csv').exists()
    tube = [r for r in rows if r['law'] == 'tube']
    assert {r['k_scale'] for r in tube} == {0.95, 1.0, 1.05}
    # finding: inside the modeled mismatch, and while the tightened nominal problem is feasible,
    # the tube MPC never touches a wall or goes infeasible
    for r in tube:
        assert r['feasible_design'] and r['success']
        assert r['contacts'] == 0 and r['n_infeasible'] == 0
    nominal = {r['k_scale']: r for r in rows if r['law'] == 'hard'}
    # conservatism: the tube is not faster than the nominal design on the nominal plant
    assert [r for r in tube if r['k_scale'] == 1.0][0]['t_goal'] >= nominal[1.0]['t_goal'] - 0.1
```

- [ ] **Step 2: Run to verify they fail**

Run: `python3 -m pytest test/test_study_tube.py test/test_study_exp4.py -q`
Expected: `No module named 'maze_control.study.tube'`.

- [ ] **Step 3: Implement `tube.py` and `exp4_tube.py`.** `exp4` calls `check_maze` before each tube run and records the refusal as a row.

- [ ] **Step 4: Run to verify they pass**

Run: `python3 -m pytest test/test_study_tube.py test/test_study_exp4.py -q`
Expected: 4 passed.

- [ ] **Step 5: Run the full experiment and commit**

```bash
python3 scripts/study/exp4_tube.py
git add src/maze_control/maze_control/study/tube.py src/maze_control/scripts/study/exp4_tube.py src/maze_control/test/test_study_tube.py src/maze_control/test/test_study_exp4.py docs/c231a/results/exp4_*
git commit -m "[c231a] exp4: tube MPC margins and wall avoidance under mismatch in (5/7) g"
```

---

### Task 8: Tuning study (design question 5)

**Files:**
- Create: `scripts/study/exp5_tuning.py`
- Test: `test/test_study_exp5.py`

**Interfaces:**
- Consumes: Tasks 1-3, `study_io`.
- Produces: `exp5_tuning.main(argv=None) -> list[dict]`. Soft `StudyMPC` with `terminal='cost'`, one factor at a time around `StudyParams()`, on `M2` with 5 seeds of the disturbed plant of Task 5 (`noise_pos = 3e-4`, `noise_vel = 3e-3`, `k_scale` in `[0.9, 1.1]`):
  - `N` in `(5, 10, 20, 30, 40)`, each with `terminal` in `('cost', 'none')` (the other two factors use `'cost'`);
  - `dt` in `(1/30, 1/50, 1/60)` with `N` set so that `N * dt = 0.4` s;
  - `q_pos / r` in `(25, 250, 2500)` (`q_pos` in `(250, 2500, 25000)`, `r = 10`).
  Row per setting: `factor`, `value`, `terminal`, `N`, `dt`, `success` (share of runs that reach the goal with `route_kept`), `t_goal`, `contacts`, `n_solver_fail` (mean; `retry_exact` stays False here so the solve times are OSQP's own), `solve_med_ms`, `solve_p99_ms`, `over_budget`, `dt_ms` (over every solve), `solve_p99_ok_ms` (over the solves that converged, so a QP-size cost can be told from a convergence failure). Runs are sequential in one process (solve times). `--quick`: `M1`, 1 seed, `N` in `(5, 20)`, `dt` in `(1/50,)`, the middle `q_pos`. Writes `exp5_tuning.csv` and `.png` (three panels, one per factor: success and time to goal; the `N` and `dt` panels also show the p99 solve time against `dt`).

- [ ] **Step 1: Write the failing test**

```python
from study_helpers import load


def test_exp5_quick(tmp_path):
    rows = load('exp5_tuning').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp5_tuning.csv').exists() and (tmp_path / 'exp5_tuning.png').exists()
    by = {(r['factor'], r['value']): r for r in rows if r['terminal'] == 'cost'}
    assert {('N', 5), ('N', 20)} <= set(by)
    assert {r['terminal'] for r in rows if r['factor'] == 'N'} == {'cost', 'none'}
    for r in rows:
        assert 0.0 <= r['success'] <= 1.0 and 0.0 <= r['over_budget'] <= 1.0
        assert r['solve_p99_ms'] >= r['solve_med_ms'] > 0.0
    assert by[('N', 20)]['solve_med_ms'] > by[('N', 5)]['solve_med_ms']   # a larger QP costs more
```

- [ ] **Step 2: Run to verify it fails**

Run: `python3 -m pytest test/test_study_exp5.py -q`
Expected: `exp5_tuning.py` not found.

- [ ] **Step 3: Implement `exp5_tuning.py`.**

- [ ] **Step 4: Run to verify it passes**

Run: `python3 -m pytest test/test_study_exp5.py -q`
Expected: 1 passed.

- [ ] **Step 5: Run the full experiment and commit**

```bash
python3 scripts/study/exp5_tuning.py
git add src/maze_control/scripts/study/exp5_tuning.py src/maze_control/test/test_study_exp5.py docs/c231a/results/exp5_*
git commit -m "[c231a] exp5: horizon, sample time and weight sweep against success, time and solve time"
```

---

### Task 9: Maze comparison with the baselines, and the findings file

**Files:**
- Create: `scripts/study/exp6_mazes.py`, `docs/c231a/results/README.md`
- Test: `test/test_study_exp6.py`

**Interfaces:**
- Consumes: Tasks 1-8.
- Produces: `exp6_mazes.main(argv=None) -> list[dict]`. Laws (`law` key): `PdLaw` (`'pd'`), `LqrLaw` (`'lqr'`), `StudyMPC` soft (`'mpc_soft'`), `StudyMPC` soft with `terminal='cost'` (`'mpc_cost'`), `OffsetFreeMPC` (`'offset_free'`), `TubeMPC(0.10, corridor='soft')` (`'tube_soft'`; skipped with `feasible_design` False and NaN run columns where `check_maze` refuses). Every MPC law runs with `retry_exact=True`. Mazes `M1, M2, M3`. Plants (`plant` key): `'nominal'`, and `'disturbed'`: 20 seeds with `noise_pos = 3e-4`, `noise_vel = 3e-3`, `k_scale` in `[0.9, 1.1]`, `bias` uniform in `±0.005` rad per axis, `c` in `[0, 0.8]`. Row per `(maze, law, plant kind)`: `feasible_design`, `success` (share of runs that reach the goal with `route_kept`), `reached` (share that reach the goal at all), `t_goal` (mean over the successful runs), `t_reach` (mean time to the goal over the runs that reach it, route kept or not), `contacts`, `max_out_mm` (mean over the runs), `n_infeasible`, `n_solver_fail`, `n_retried`, `solve_med_ms`, `solve_p99_ms`. `--quick`: `M1`, 2 seeds, laws `LqrLaw` and soft `StudyMPC`. Writes `exp6_mazes.csv`, `exp6_mazes.png` (success, contacts and time to goal per maze and law) and `exp6_trajectories.png` (nominal trajectories over the corridors, one panel per maze).
- `docs/c231a/results/README.md`: one section per design question with the question as the proposal words it, the setup in two lines, the figure, the numbers read from the CSV, and the answer in one or two sentences; then the maze comparison; then "How to read the numbers" (what `success`, `contacts`, `n_infeasible` and `n_solver_fail` mean on a plant without walls, and the caveats recorded while the experiments were built); then "Differences from the proposal": the evaluation plant is the offline study plant, not MuJoCo; `M1` and `M2` are the routes of L1 and L2 with a set corridor half-width, `M3` is synthetic; the sign convention of the y axis.

- [ ] **Step 1: Write the failing test**

```python
from study_helpers import load


def test_exp6_quick(tmp_path):
    rows = load('exp6_mazes').main(['--quick', '--out', str(tmp_path)])
    for f in ('exp6_mazes.csv', 'exp6_mazes.png', 'exp6_trajectories.png'):
        assert (tmp_path / f).exists()
    by = {(r['maze'], r['law'], r['plant']): r for r in rows}
    assert by[('M1', 'mpc_soft', 'nominal')]['success'] == 1.0
    # the baselines do not see the corridors: they may not leave them less than the MPC
    assert by[('M1', 'lqr', 'nominal')]['max_out_mm'] >= by[('M1', 'mpc_soft', 'nominal')]['max_out_mm']
```

- [ ] **Step 2: Run to verify it fails**

Run: `python3 -m pytest test/test_study_exp6.py -q`
Expected: `exp6_mazes.py` not found.

- [ ] **Step 3: Implement `exp6_mazes.py`.** A multiprocessing pool (`spawn`) may run the disturbed seeds; the solve-time columns come from the nominal runs, done in the main process.

- [ ] **Step 4: Run to verify it passes, then the whole study suite**

Run: `python3 -m pytest test/test_study_*.py -q`
Expected: all pass (56 tests).

- [ ] **Step 5: Run the full experiment, write the findings file, commit**

```bash
python3 scripts/study/exp6_mazes.py
```

Write `docs/c231a/results/README.md` from the six CSVs as specified above; every number in it is copied from a CSV.

```bash
cd ../.. && graphify update .
git add src/maze_control/scripts/study/exp6_mazes.py src/maze_control/test/test_study_exp6.py docs/c231a/results
git commit -m "[c231a] exp6: PD / LQR / MPC variants on M1-M3; findings of the design study"
```
