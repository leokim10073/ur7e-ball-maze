"""Constrained tracking MPC for the ball (CasADi + OSQP, no ROS).

Design: docs/superpowers/specs/2026-11-22-mpc-design.md. Each axis is the
LQR's model (lqr_law.ball_model, discretized by lqr_law.c2d), state
[p, v, theta]; the two axes stack into x = [px, vx, thx, py, vy, thy],
u = [tilt_x, tilt_y].

CFTOC solved every control period (k = 0 .. N-1, p = (px, py), v = (vx, vy)):

    min  sum_k  q_pos |p_{k+1} - R_k|^2 + q_vel |v_{k+1} - V_k|^2
              + r |u_k - u_ss,k|^2 + r_du |u_k - u_{k-1}|^2
              + rho_lin sum(S_k) + rho_quad |S_k|^2

u_ss,k = 0 (input_ref 'zero') or the tilt that holds speed V_k against the
rolling loss (input_ref 'steady'). With terminal_cost 'lqr' the last state
term (k = N-1) is instead (x_N - x_ref)' P (x_N - x_ref): P is the LQR's
Riccati solution for Q = diag(q_pos, q_vel, 0) and r, x_ref = [R, V, u_ss]
per axis, so without active constraints and with r_du = 0 the CFTOC is the LQR
at any N (P has no r_du term, so with r_du > 0 it is not the cost-to-go).
    s.t. X_0 = x0,  X_{k+1} = Ad X_k + Bd U_k
         |U_k| <= max_tilt,  |U_k - U_{k-1}| <= max_rate dt   (U_{-1} = u_prev)
         lo_k - S_k <= p_{k+1} <= hi_k + S_k,  S_k >= 0

Integral action (``k_int > 0``): the model gets a tilt bias b per axis, the
tilt the board "eats" (stiction, a wall the ball rubs along, a board off
level): v' = (5/7) g (theta - b) - c v, so X_{k+1} = Ad X_k + Bd U_k + Ed b
and, with input_ref 'steady', u_ss,k is shifted by b. b integrates an error e
with the LQR's rules (lqr_law.py): b -= k_int e dt while |e| < i_zone (else
0), capped at i_max, held while the command is on the tilt limit. e is taken
at the first reference point R_0, which lies t_lead = (n_delay + 1) dt ahead:
e = p + v t_lead - R_0, the ball there at its present velocity. A ball on the
path at the reference speed has e = 0; one at rest has the reference's lead
(V t_lead) plus its cross-track error. Against p - R_0 alone, which the lead
keeps nonzero while the ball moves as it should, the bias does not wind up to
its cap on a free ball (offline that took the cross-track from 5 to 21 mm).
Stall rule (``v_stall > 0``, the PID's and the LQR's keys): the bias builds up
only while the ball is slower than v_stall, holds up to v_hold and fades with
time constant i_decay above it. It then frees a stuck ball and is gone a few
tenths of a second after the ball runs again. Without it (robot L2, mpc_int2)
the 2 deg built up at one sticking spot was still there two path segments
later and sent the ball 33-46 mm past the next turn.
The bias is a parameter of the QP, not an offset on its output, so the plan
keeps the tilt and rate limits with it; added to the output it would come
back in as u_prev and r_du would hold on to it. On the robot (L2, 2026-12-08)
a ball resting on a wall stayed put at the ~3 deg the CFTOC settles on for a
constant error; the LQR with its integral got it moving.

The corridor constraints are soft (slack S with an exact linear penalty), so
the QP stays feasible when a noisy state puts the ball outside a corridor.

MPCController wraps the CFTOC with the LQR's estimation (lqr_law.LQRController):
theta is not measured, so an open-loop observer runs the lag model on the
commands sent, and the state is predicted ``delay`` ahead through the commands
already in flight. When a solve fails or runs past ``solve_budget``, it plays
the next step of the last good plan; after ``max_fallback`` failures in a row
(or with no plan) it levels the board, except that a plan which was solved but
late is used rather than levelling (mode 'late'): it was computed for the
current state, and levelling under a slow but solvable problem never recovers.
"""

import collections
import dataclasses
import time

import casadi as ca
import numpy as np

from ..lqr.lqr_law import G, age_state, ball_model, c2d, dlqr

# Infinite corridor bounds are replaced by this (m): far outside any board.
BIG = 1.0e3

# A plan whose inputs break a limit by more than this (rad) is a failed solve;
# smaller breaks (OSQP's accuracy, ~1e-5 when a corridor slack is active) are
# projected back onto the limits.
LIMIT_TOL = 1.0e-4

# OSQP's status does not come out of opti.to_function (stats() is empty), so a
# plan whose dynamics residual |X_0 - x0|, |X_{k+1} - Ad X_k - Bd U_k| exceeds
# this is taken as unconverged (a max_iter exit). Converged plans: ~1e-5.
RESID_TOL = 5.0e-4

TERMINAL_COSTS = ('none', 'lqr')
INPUT_REFS = ('zero', 'steady')

# rows of p and v in the stacked state
P_ROWS, V_ROWS = [0, 3], [1, 4]


@dataclasses.dataclass
class HorizonRef:
    """References and corridor bounds over the horizon, each 2 x N
    (row 0: x, row 1: y). lo / hi may be +-inf (unconstrained)."""
    R: np.ndarray
    V: np.ndarray
    lo: np.ndarray
    hi: np.ndarray


@dataclasses.dataclass
class Plan:
    U: np.ndarray        # 2 x N inputs
    X: np.ndarray        # 6 x (N+1) predicted states
    S: np.ndarray        # 2 x N corridor slacks
    ok: bool
    t_solve: float       # wall time of the QP solve [s]


def bias_matrix(c, tau, dt, g=G):
    """Ed (3 x 1) of one axis: the discrete effect of a constant tilt bias b,
    x_{k+1} = Ad x_k + Bd u_k + Ed b for v' = k (theta - b) - c v."""
    A, _ = ball_model(c, tau, g)
    return c2d(A, np.array([[0.0], [-A[1, 2]], [0.0]]), dt)[1]


class CFTOC:
    """The finite-time optimal control problem, built once, solved per step."""

    def __init__(self, Ad, Bd, dt, horizon, q_pos, q_vel, r, r_du, rho_lin,
                 rho_quad, max_tilt, max_rate, osqp_opts=None, terminal_cost='none',
                 input_ref='zero', Ed=None):
        """``Ed``: bias_matrix of the model, for solve's ``bias``; None: the
        bias has no effect."""
        if terminal_cost not in TERMINAL_COSTS:
            raise ValueError(f'mpc.terminal_cost must be one of {TERMINAL_COSTS}, '
                             f'got {terminal_cost!r}')
        if input_ref not in INPUT_REFS:
            raise ValueError(f'mpc.input_ref must be one of {INPUT_REFS}, got {input_ref!r}')
        self.terminal_cost, self.input_ref = terminal_cost, input_ref
        self.dt = float(dt)
        self.N = N = int(horizon)
        self.max_tilt, self.max_rate = float(max_tilt), float(max_rate)
        self._Ad2 = Ad2 = np.kron(np.eye(2), np.asarray(Ad, float))
        self._Bd2 = Bd2 = np.kron(np.eye(2), np.asarray(Bd, float))
        Ed = np.zeros((3, 1)) if Ed is None else np.asarray(Ed, float).reshape(3, 1)
        self._Ed2 = Ed2 = np.kron(np.eye(2), Ed)

        opti = ca.Opti('conic')
        X, U, S = opti.variable(6, N + 1), opti.variable(2, N), opti.variable(2, N)
        x0, R, V = opti.parameter(6), opti.parameter(2, N), opti.parameter(2, N)
        lo, hi, u_prev = opti.parameter(2, N), opti.parameter(2, N), opti.parameter(2)
        bias = opti.parameter(2)

        # Terminal cost 'lqr': the state at N is weighted by the LQR's Riccati P
        # (same Q = diag(q_pos, q_vel, 0) and r) instead of the stage weights, so
        # the unconstrained problem is the infinite-horizon LQR at any N (only at
        # r_du = 0: P has no du cost).
        Ad1, Bd1 = np.asarray(Ad, float), np.asarray(Bd, float)
        # Tilt that holds a reference speed V against rolling loss (constant
        # theta = u): v = Ad[1,1] v + (Ad[1,2] + Bd[1]) theta, so theta = th_gain V.
        th_gain = (1.0 - Ad1[1, 1]) / (Ad1[1, 2] + Bd1[1, 0])
        self.P = None
        if terminal_cost == 'lqr':
            _, P = dlqr(Ad1, Bd1, np.diag([q_pos, q_vel, 0.0]), np.array([[r]]))
            self.P = np.kron(np.eye(2), P)

        du_max = self.max_rate * self.dt
        J = 0
        opti.subject_to(X[:, 0] == x0)
        for k in range(N):
            opti.subject_to(X[:, k + 1] == Ad2 @ X[:, k] + Bd2 @ U[:, k] + Ed2 @ bias)
            p, v = X[P_ROWS, k + 1], X[V_ROWS, k + 1]
            du = U[:, k] - (u_prev if k == 0 else U[:, k - 1])
            if self.P is not None and k == N - 1:
                th_ref = th_gain * V[:, k] + bias
                e = X[:, N] - ca.vertcat(R[0, k], V[0, k], th_ref[0],
                                         R[1, k], V[1, k], th_ref[1])
                J += ca.bilin(ca.DM(self.P), e, e)
            else:
                J += q_pos * ca.sumsqr(p - R[:, k]) + q_vel * ca.sumsqr(v - V[:, k])
            u_ref = th_gain * V[:, k] + bias if input_ref == 'steady' else 0.0
            J += (r * ca.sumsqr(U[:, k] - u_ref) + r_du * ca.sumsqr(du)
                  + rho_lin * ca.sum1(S[:, k]) + rho_quad * ca.sumsqr(S[:, k]))
            opti.subject_to(opti.bounded(-self.max_tilt, U[:, k], self.max_tilt))
            opti.subject_to(opti.bounded(-du_max, du, du_max))
            opti.subject_to(p >= lo[:, k] - S[:, k])
            opti.subject_to(p <= hi[:, k] + S[:, k])
            opti.subject_to(S[:, k] >= 0)
        opti.minimize(J)
        # OSQP's own warm_start is rejected by CasADi (impure); use its options.
        opti.solver('osqp', {'warm_start_primal': True, 'warm_start_dual': True,
                             'error_on_fail': False,
                             'osqp': {'verbose': False, **(osqp_opts or {})}})
        self._fn = opti.to_function('cftoc', [x0, R, V, lo, hi, u_prev, bias, X, U, S],
                                    [X, U, S])
        self._guess = None
        # The first call is several times slower than the rest; pay it here.
        z = np.zeros((2, N))
        self.solve(np.zeros(6), HorizonRef(z, z, z - 1.0, z + 1.0), np.zeros(2))
        self._guess = None

    def clear_guess(self):
        """Drop the warm start (a new run starts from zeros)."""
        self._guess = None

    # -------------------------------------------------------------- internals
    def _solve_qp(self, args):
        """Call the CasADi function. Returns ([X, U, S], ok)."""
        try:
            out = self._fn(*args)
        except RuntimeError:
            return None, False
        out = [np.array(o, float) for o in out]
        ok = all(np.all(np.isfinite(o)) for o in out)
        stats = self._fn.stats()
        if ok and 'success' in stats:
            ok = bool(stats['success'])
        return out, ok

    def _initial_guess(self):
        if self._guess is None:
            N = self.N
            return np.zeros((6, N + 1)), np.zeros((2, N)), np.zeros((2, N))
        X, U, S = self._guess
        shift = lambda M: np.hstack([M[:, 1:], M[:, -1:]])  # noqa: E731
        return shift(X), shift(U), shift(S)

    def _project_limits(self, U, u_prev):
        """Clip U onto the tilt and rate limits, step by step. Returns
        (U_projected, largest change made)."""
        du_max = self.max_rate * self.dt
        out, prev = np.empty_like(U), u_prev
        for k in range(U.shape[1]):
            u = np.clip(U[:, k], -self.max_tilt, self.max_tilt)
            prev = out[:, k] = prev + np.clip(u - prev, -du_max, du_max)
        return out, float(np.abs(out - U).max())

    # -------------------------------------------------------------- interface
    def solve(self, x0, ref, u_prev, bias=None):
        """Solve from state x0 (6,) with HorizonRef ref; u_prev (2,) is the
        command applied last period, bias (2,) the model's tilt bias [rad]
        (None: zero). Returns a Plan."""
        u_prev = np.asarray(u_prev, float).reshape(2)
        bias = np.zeros(2) if bias is None else np.asarray(bias, float).reshape(2)
        lo = np.where(np.isfinite(ref.lo), ref.lo, -BIG)
        hi = np.where(np.isfinite(ref.hi), ref.hi, BIG)
        args = [np.asarray(x0, float).reshape(6), ref.R, ref.V, lo, hi, u_prev, bias,
                *self._initial_guess()]
        t0 = time.perf_counter()
        out, ok = self._solve_qp(args)
        t_solve = time.perf_counter() - t0
        if out is None:
            N = self.N
            return Plan(np.zeros((2, N)), np.zeros((6, N + 1)), np.zeros((2, N)),
                        False, t_solve)
        X, U, S = out
        x0 = args[0]
        resid = max(np.abs(X[:, 0] - x0).max(),
                    np.abs(X[:, 1:] - self._Ad2 @ X[:, :-1] - self._Bd2 @ U
                           - (self._Ed2 @ bias).reshape(6, 1)).max())
        U, moved = self._project_limits(U, u_prev)
        ok = ok and resid <= RESID_TOL and moved <= LIMIT_TOL
        if ok:
            self._guess = (X, U, S)
        return Plan(U, X, S, ok, t_solve)


class MPCController:
    """Same interface as LQRController (step / step_zero / reset), except that
    step takes a HorizonRef instead of a single target point."""

    def __init__(self, cftoc, Ad, Bd, delay, solve_budget, max_fallback,
                 k_ball=5.0 / 7.0 * G, c=0.0, Ed=None, k_int=0.0, i_zone=0.03,
                 i_max=0.0, v_stall=0.0, v_hold=0.0, i_decay=0.0):
        """``k_ball``, ``c``: the model's (5/7) g and rolling loss, for
        state_now. ``Ed``: bias_matrix of the model (the CFTOC's).
        ``k_int`` [rad/(m s)], ``i_zone`` [m], ``i_max`` [rad]: the integral
        that sets the tilt bias; k_int 0 = off, i_max 0 = no cap.
        ``v_stall`` [m/s] > 0: the stall rule, with ``v_hold`` [m/s] and
        ``i_decay`` [s] (0 = no fading); 0 integrates at any speed."""
        self.cftoc = cftoc
        self.k_ball, self.c = float(k_ball), float(c)
        self.N, self.dt = cftoc.N, cftoc.dt
        self.max_tilt, self.max_rate = cftoc.max_tilt, cftoc.max_rate
        self.Ad, self.Bd = np.asarray(Ad, float), np.asarray(Bd, float)
        self.n_delay = int(round(float(delay) / self.dt))
        self.solve_budget = float(solve_budget)
        self.max_fallback = int(max_fallback)
        self.lag = float(self.Ad[2, 2])         # lag pole, for the observer
        self.u = np.zeros(2)                    # last output (tilt_x, tilt_y)
        self.theta = np.zeros(2)                # estimated actual tilt per axis
        self.Ed = np.zeros((3, 1)) if Ed is None else np.asarray(Ed, float).reshape(3, 1)
        self.k_int, self.i_zone, self.i_max = float(k_int), float(i_zone), float(i_max)
        self.v_stall = float(v_stall)
        self.v_hold = max(float(v_hold), self.v_stall)
        self.i_decay = float(i_decay)
        self.bias = np.zeros(2)                 # tilt the board eats, per axis [rad]
        # commands sent but not yet acting on the board, oldest first
        self._pending = collections.deque([np.zeros(2)] * self.n_delay)
        self.mode = 'level'
        self.n_fail = 0
        self.last_plan = None
        self.solve_times = collections.deque(maxlen=600)   # last 10 s at 60 Hz
        # The latest QP solve, for the node's solve log: its count since the
        # start, and (wall time [s], solver ok, largest corridor slack [m]).
        self.n_solves = 0
        self.last_solve = None

    @classmethod
    def from_params(cls, model, mpc, limits, rate_hz, g=G):
        dt = 1.0 / float(rate_hz)
        Ad, Bd = c2d(*ball_model(model['c'], model['tau'], g), dt)
        Ed = bias_matrix(model['c'], model['tau'], dt, g)
        cftoc = CFTOC(Ad, Bd, dt, mpc['horizon'], mpc['q_pos'], mpc['q_vel'],
                      mpc['r'], mpc['r_du'], mpc['rho_lin'], mpc['rho_quad'],
                      limits['max_tilt'], limits['max_rate'],
                      osqp_opts=dict(mpc.get('osqp', {})),
                      terminal_cost=mpc.get('terminal_cost', 'none'),
                      input_ref=mpc.get('input_ref', 'zero'), Ed=Ed)
        return cls(cftoc, Ad, Bd, model['delay'], mpc['solve_budget'],
                   mpc['max_fallback'], k_ball=5.0 / 7.0 * g, c=model['c'], Ed=Ed,
                   k_int=mpc.get('k_int', 0.0), i_zone=mpc.get('i_zone', 0.03),
                   i_max=mpc.get('i_max', 0.0), v_stall=mpc.get('v_stall', 0.0),
                   v_hold=mpc.get('v_hold', 0.0), i_decay=mpc.get('i_decay', 0.0))

    def state_now(self, pos, vel, age):
        """(pos, vel) of a ball state ``age`` seconds old, moved to now (as
        LQRController.state_now)."""
        return age_state(pos, vel, self.theta - self.bias, age, self.k_ball, self.c)

    def reset(self):
        """New run: forget the stored plan, the failures, the warm start and
        the tilt bias (the output and the observer keep going)."""
        self.bias[:] = 0.0
        self.last_plan = None
        self.n_fail = 0
        self.cftoc.clear_guess()

    # -------------------------------------------------------------- internals
    # _limit / _advance / _predict follow LQRController's (lqr_law.py).
    def _limit(self, u_des, dt):
        u_sat = np.clip(u_des, -self.max_tilt, self.max_tilt)
        step = self.max_rate * max(dt, 0.0)
        return self.u + np.clip(u_sat - self.u, -step, step)

    def _advance(self, u_out):
        if self.n_delay > 0:
            self._pending.append(u_out.copy())
            acting = self._pending.popleft()
        else:
            acting = u_out
        self.theta = self.lag * self.theta + (1.0 - self.lag) * acting
        self.u = u_out

    def _predict(self, pos, vel):
        """Stacked state [px, vx, thx, py, vy, thy] n_delay steps ahead."""
        x = np.vstack([pos, vel, self.theta])
        drift = self.Ed @ self.bias.reshape(1, 2)
        for u in self._pending:
            x = self.Ad @ x + self.Bd @ u.reshape(1, 2) + drift
        return np.concatenate([x[:, 0], x[:, 1]])

    def _integrate(self, e, speed, dt):
        """The tilt bias after one more period of error e (the LQR's integral
        rules): zero outside i_zone, capped at i_max, held on an axis whose
        command is on the tilt limit the bias pushes into. With the stall rule
        it builds up only below v_stall and fades above v_hold (``speed``:
        the ball's, m/s)."""
        if self.v_stall > 0.0 and speed >= self.v_stall:
            if speed < self.v_hold or self.i_decay <= 0.0:
                return self.bias.copy()
            return self.bias * np.exp(-max(dt, 0.0) / self.i_decay)
        new = np.where(np.abs(e) < self.i_zone, self.bias - self.k_int * e * dt, 0.0)
        if self.i_max > 0.0:
            new = np.clip(new, -self.i_max, self.i_max)
        at_limit = np.abs(self.u) >= self.max_tilt - 1e-9
        winding = at_limit & (np.sign(new - self.bias) == np.sign(self.u))
        return np.where(winding, self.bias, new)

    def _fallback(self):
        """Desired command after a failed solve."""
        self.n_fail += 1
        plan = self.last_plan
        if plan is None or self.n_fail > self.max_fallback \
                or self.n_fail >= plan.U.shape[1]:
            self.mode = 'level'
            return np.zeros(2)
        self.mode = 'fallback'
        return plan.U[:, self.n_fail]

    # -------------------------------------------------------------- interface
    def step(self, ref, pos, vel, dt):
        """One control step. Returns np.array([tilt_x, tilt_y]) in rad."""
        pos, vel = np.asarray(pos, float), np.asarray(vel, float)
        if not (np.all(np.isfinite(pos)) and np.all(np.isfinite(vel))):
            u_des = self._fallback()
        else:
            if self.k_int > 0.0:
                t_lead = (self.n_delay + 1) * self.dt
                self.bias = self._integrate(pos + vel * t_lead - ref.R[:, 0],
                                            float(np.linalg.norm(vel)), dt)
            plan = self.cftoc.solve(self._predict(pos, vel), ref, self.u, self.bias)
            self.solve_times.append(plan.t_solve)
            self.n_solves += 1
            self.last_solve = (plan.t_solve, plan.ok, float(np.max(plan.S)))
            if plan.ok and plan.t_solve <= self.solve_budget:
                self.last_plan, self.n_fail, self.mode = plan, 0, 'ok'
                u_des = plan.U[:, 0]
            else:
                u_des = self._fallback()
                if self.mode == 'level' and plan.ok:
                    self.last_plan, self.n_fail, self.mode = plan, 0, 'late'
                    u_des = plan.U[:, 0]
        u_out = self._limit(u_des, dt)
        self._advance(u_out)
        return u_out.copy()

    def step_zero(self, dt):
        """Ramp the tilt back to zero (rate limited) and start over."""
        self.reset()
        self.mode = 'level'
        u_out = self._limit(np.zeros(2), dt)
        self._advance(u_out)
        return u_out.copy()
