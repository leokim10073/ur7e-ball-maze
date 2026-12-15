"""Study MPC: per-axis triple-integrator CFTOC as one QP solved with OSQP.

Both axes share one QP (they only meet in the solver)."""
import time
from dataclasses import dataclass

import casadi as ca
import numpy as np

from maze_control.mpc.mpc_law import HorizonRef
from maze_control.study.model import (StudyParams, axis_model, dist_matrix,
                                      lqr_gain)

_BIG = 1e3            # stands in for an infinite corridor bound [m]
_F_SCALE = 1e-3       # the QP minimizes _F_SCALE * cost (OSQP's residual tolerances are absolute)
EXACT_SOLVER = 'qpoases'   # exact active-set plugin; reports infeasibility in return_status
_S_UNIT = 0.1         # QP variable S is slack / _S_UNIT: keeps OSQP's problem well scaled


@dataclass
class Plan:
    U: np.ndarray          # 2 x N inputs
    X: np.ndarray          # 6 x (N+1) predicted states [px vx thx py vy thy]
    S: np.ndarray          # 2 x N corridor slack (zeros for a hard corridor)
    ok: bool
    t_solve: float
    lam: np.ndarray        # 2 x N corridor multipliers (zeros for a soft corridor)
    status: str = ''       # solver return_status ('solved', 'primal infeasible', ...)
    retried: bool = False  # the exact-solver twin produced this plan (retry_exact)


def _certified_infeasible(status):
    """OSQP's 'primal infeasible inaccurate' is not a certificate."""
    return 'infeasib' in status and 'inaccurate' not in status


class StudyMPC:
    def __init__(self, p: StudyParams, corridor='soft', terminal='none',
                 tighten=(0.0, 0.0, 0.0), terminal_set=None, init_box=None,
                 solver='osqp', retry_exact=False):
        if corridor not in ('soft', 'hard'):
            raise ValueError(f"corridor must be 'soft' or 'hard', got {corridor!r}")
        if terminal not in ('none', 'cost', 'set'):
            raise ValueError(f"terminal must be 'none', 'cost' or 'set', got {terminal!r}")
        if terminal == 'set' and terminal_set is None:
            raise ValueError("terminal='set' needs terminal_set=(Hf, hf)")
        if solver not in ('osqp', EXACT_SOLVER):
            raise ValueError(f"solver must be 'osqp' or {EXACT_SOLVER!r}, got {solver!r}")
        self.p, self.corridor, self.terminal, self.solver = p, corridor, terminal, solver
        self.retry_exact = bool(retry_exact) and solver != EXACT_SOLVER
        self._twin_cfg = dict(corridor=corridor, terminal=terminal, tighten=tighten,
                              terminal_set=terminal_set, init_box=init_box)
        self._twin = None
        self.tighten = tuple(float(m) for m in tighten)
        self.init_box = None if init_box is None else np.asarray(init_box, float)
        self.N = p.N
        self.soft = corridor == 'soft'
        self.Hf, self.hf = (None, None)
        if terminal == 'set':
            self.Hf = np.atleast_2d(np.asarray(terminal_set[0], float))
            self.hf = np.atleast_1d(np.asarray(terminal_set[1], float))
        self._P = lqr_gain(p)[1] if terminal != 'none' else None
        self._u_unit = p.omega_max            # QP input variable is omega / omega_max
        self._build()
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0, 'status': '',
                     'retried': False}
        self.reset()

    # ------------------------------------------------------------------ build
    def _build(self):
        """Condensed QP: per axis the variables are X0 (3), U (N) and S (N, soft).
        The states are affine in them, so the dynamics are exact by construction
        (OSQP converges far better than with the states as extra variables)."""
        p, N = self.p, self.N
        A, B = axis_model(p.dt, p.k)
        Bd = dist_matrix(p.dt)
        nS = N if self.soft else 0
        self._nz = 3 + N + nS
        self._off = (0, 3, 3 + N)                    # X0, U, S offsets within an axis
        z = ca.SX.sym('z', 2 * self._nz)
        par = ca.SX.sym('par', 2 * N + 2 * N + 2)
        Rm, Vm, dm = par[0:2 * N], par[2 * N:4 * N], par[4 * N:]
        f, g = 0, []
        for a in range(2):
            base = a * self._nz
            x = z[base:base + 3]
            U = self._u_unit * z[base + 3:base + 3 + N]
            S = _S_UNIT * z[base + 3 + N:base + self._nz] if self.soft else None
            R, V, d = Rm[a * N:(a + 1) * N], Vm[a * N:(a + 1) * N], dm[a]
            Xs = [x]
            for k in range(N):
                Xs.append(ca.mtimes(ca.DM(A), Xs[-1]) + ca.DM(B) @ U[k] + ca.DM(Bd) * d)
            for k in range(N):
                xk = Xs[k + 1]
                if k == N - 1 and self.terminal != 'none':
                    e = xk - ca.vertcat(R[k], V[k], -d / p.k)
                    f += ca.mtimes([e.T, ca.DM(self._P), e])
                else:
                    # the stage cost pulls the tilt to 0: with q_th != 0 it works against
                    # the terminal target -d/k under a disturbance estimate (default
                    # q_th = 0, never swept in the study)
                    f += (p.q_pos * (xk[0] - R[k])**2 + p.q_vel * (xk[1] - V[k])**2
                          + p.q_th * xk[2]**2)
                f += p.r * U[k]**2
                if self.soft:
                    f += p.rho_lin * S[k] + p.rho_quad * S[k]**2
            for k in range(N):                        # tilt limit
                g.append(Xs[k + 1][2])
            for k in range(N):                        # corridor
                if self.soft:
                    g.append(Xs[k + 1][0] + S[k])
                    g.append(Xs[k + 1][0] - S[k])
                else:
                    g.append(Xs[k + 1][0])
            if self.terminal == 'set':
                xs = ca.vertcat(R[N - 1], V[N - 1], -d / p.k)
                g.append(ca.DM(self.Hf) @ (Xs[N] - xs))
        self._set_rows = self.Hf.shape[0] if self.terminal == 'set' else 0
        self._per_axis = N + (2 if self.soft else 1) * N + self._set_rows
        prob = {'x': z, 'f': _F_SCALE * f, 'g': ca.vertcat(*g), 'p': par}
        if self.solver == 'osqp':
            opts = {'error_on_fail': False,
                    'osqp': {'verbose': False, 'polish': True,
                             'eps_abs': 1e-6, 'eps_rel': 1e-6, 'max_iter': 4000}}
        else:
            opts = {'error_on_fail': False, 'printLevel': 'none'}
        self._solver = ca.qpsol('study_mpc', self.solver, prob, opts)

    # ------------------------------------------------------------------ solve
    def _bounds(self, x0, lo, hi):
        p, N = self.p, self.N
        m_p, m_th, m_om = self.tighten
        th = p.theta_max - m_th
        om = p.omega_max - m_om
        lbx = np.full(2 * self._nz, -np.inf)
        ubx = np.full(2 * self._nz, np.inf)
        lbg, ubg = [], []
        for a in range(2):
            b = a * self._nz
            xa = x0[3 * a:3 * a + 3]
            box = np.zeros(3) if self.init_box is None else self.init_box
            lbx[b:b + 3] = xa - box
            ubx[b:b + 3] = xa + box
            lbx[b + 3:b + 3 + N] = -om / self._u_unit
            ubx[b + 3:b + 3 + N] = om / self._u_unit
            if self.soft:
                lbx[b + 3 + N:b + self._nz] = 0.0
            lbg += [-th] * N
            ubg += [th] * N
            l_a = np.clip(lo[a], -_BIG, _BIG) + m_p
            h_a = np.clip(hi[a], -_BIG, _BIG) - m_p
            for k in range(N):
                if self.soft:
                    lbg += [l_a[k], -np.inf]
                    ubg += [np.inf, h_a[k]]
                else:
                    lbg.append(l_a[k])
                    ubg.append(h_a[k])
            if self.terminal == 'set':
                lbg += [-np.inf] * self._set_rows
                ubg += list(self.hf)
        return lbx, ubx, np.array(lbg), np.array(ubg)

    def _guess(self, x0):
        N = self.N
        z0 = np.zeros(2 * self._nz)
        pl = self._warm
        for a in range(2):
            b = a * self._nz
            z0[b:b + 3] = x0[3 * a:3 * a + 3]
            if pl is not None:
                z0[b + 3:b + 3 + N] = np.append(pl.U[a, 1:], pl.U[a, -1]) / self._u_unit
                if self.soft:
                    z0[b + 3 + N:b + self._nz] = np.append(pl.S[a, 1:], pl.S[a, -1]) / _S_UNIT
        return z0

    def solve(self, x0, ref: HorizonRef, d=(0.0, 0.0)) -> Plan:
        """Solve the QP from x0 (6,) for the horizon reference ref; d [m/s^2] per axis.

        With ``retry_exact`` a solve that fails for a reason other than
        infeasibility is repeated by a twin of this MPC on the exact solver and
        that plan (``retried`` True) is returned, whatever its outcome. An
        'inaccurate' infeasibility status of OSQP counts as a numerical failure.

        A hard corridor emptied by the tightening raises ValueError.

        ``ok`` is the solver's stats()['success'] and every output finite;
        ``status`` is its return_status. ``t_solve`` is the wall time of this
        whole call (a failed first attempt, the twin's construction and the
        retry included).
        ``lam`` is |multiplier| of the corridor rows in the units of the cost as
        written (the internal cost scale is divided out)."""
        t0 = time.perf_counter()
        plan = self._solve(x0, ref, d)
        plan.t_solve = time.perf_counter() - t0
        return plan

    def _solve(self, x0, ref, d):
        if not self.soft:
            m_p = self.tighten[0]
            lo, hi = np.clip(ref.lo, -_BIG, _BIG), np.clip(ref.hi, -_BIG, _BIG)
            if np.any(lo + m_p > hi - m_p):
                raise ValueError('tightened corridor is empty')
        plan = self._solve_once(x0, ref, d)
        if plan.ok or not self.retry_exact or _certified_infeasible(plan.status):
            return plan
        used = self._twin is not None
        plan = self._exact(x0, ref, d)
        if not plan.ok and used and not _certified_infeasible(plan.status):
            self._twin = None        # qpOASES hot-starts: repeat the numerical failure cold
            plan = self._exact(x0, ref, d)
        if not plan.ok:              # a failed solve poisons the next ones
            self._twin = None
        return plan

    def _exact(self, x0, ref, d):
        if self._twin is None:
            self._twin = StudyMPC(self.p, solver=EXACT_SOLVER, **self._twin_cfg)
        self._twin._warm = self._warm
        plan = self._twin._solve_once(x0, ref, d)
        plan.retried = True
        return plan

    def _solve_once(self, x0, ref: HorizonRef, d=(0.0, 0.0)) -> Plan:
        """The single-solver solve that ``solve`` wraps."""
        N = self.N
        x0 = np.asarray(x0, float)
        lbx, ubx, lbg, ubg = self._bounds(x0, ref.lo, ref.hi)
        d = np.asarray(d, float).reshape(2)
        par = np.concatenate([np.asarray(ref.R, float).ravel(),
                              np.asarray(ref.V, float).ravel(), d])
        t0 = time.perf_counter()
        sol = self._solver(x0=self._guess(x0), p=par, lbx=lbx, ubx=ubx,
                           lbg=lbg, ubg=ubg)
        t_solve = time.perf_counter() - t0
        z = np.array(sol['x']).ravel()
        lam_g = np.array(sol['lam_g']).ravel()
        stats = self._solver.stats()
        success = bool(stats.get('success', False))
        A, B = axis_model(self.p.dt, self.p.k)
        Bd = dist_matrix(self.p.dt)[:, 0]
        X, U = np.zeros((6, N + 1)), np.zeros((2, N))
        S, lam = np.zeros((2, N)), np.zeros((2, N))
        for a in range(2):
            b = a * self._nz
            U[a] = self._u_unit * z[b + 3:b + 3 + N]
            X[3 * a:3 * a + 3, 0] = z[b:b + 3]
            for k in range(N):
                X[3 * a:3 * a + 3, k + 1] = (A @ X[3 * a:3 * a + 3, k]
                                             + B[:, 0] * U[a, k] + Bd * d[a])
            if self.soft:
                S[a] = _S_UNIT * z[b + 3 + N:b + self._nz]
            else:
                g0 = a * self._per_axis + N
                lam[a] = np.abs(lam_g[g0:g0 + N]) / _F_SCALE
        ok = success and bool(np.all(np.isfinite(z)))
        return Plan(U, X, S, ok, t_solve, lam, str(stats.get('return_status', '')))

    # ----------------------------------------------------------- law protocol
    def reset(self):
        self._plan = None
        self._warm = None
        self._twin = None           # qpOASES hot-start state must not outlive a run
        self.n_fail = 0

    def step(self, ref: HorizonRef, pos, vel, theta, d=(0.0, 0.0)):
        x0 = np.array([pos[0], vel[0], theta[0], pos[1], vel[1], theta[1]], float)
        plan = self.solve(x0, ref, d)
        self.last = {'ok': plan.ok, 't_solve': plan.t_solve,
                     'slack': float(plan.S.max()) if plan.ok else 0.0,
                     'status': plan.status, 'retried': plan.retried}
        if plan.ok:
            self._plan = self._warm = plan
            self.n_fail = 0
            return plan.U[:, 0].copy()
        self.n_fail += 1
        if self._plan is not None and self.n_fail <= self.N - 1:
            return self._plan.U[:, self.n_fail].copy()
        return np.clip(-np.asarray(theta, float) / self.p.dt,
                       -self.p.omega_max, self.p.omega_max)
