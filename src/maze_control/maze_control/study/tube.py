"""Tube MPC: a tightened nominal MPC plus an ancillary LQR feedback on the error.

The true plant has k' = (1 + delta) k with |delta| <= delta_max. The one-step
model error of the nominal prediction is bounded by a box w_bar, the error
e = x - x_nominal obeys e+ = (A - B K) e + w, so it stays in the minimal robust
invariant set of that system, whose outer box gives the margins."""
import numpy as np

from maze_control.study.model import StudyParams, axis_model, lqr_gain
from maze_control.study.mpc import StudyMPC


def tube_margins(p: StudyParams, delta_max, n_terms=400):
    """Outer box of the minimal robust invariant set of e+ = (A - B K) e + w.

    ``w_bar`` is the model error of one step at the tilt and rate limits,
    ``delta * (A - A_int) x + delta * B_pv u``. The margin of a state is
    sum_j |row (A - B K)^j| w_bar over ``n_terms`` terms; for omega the row is K."""
    A, B = axis_model(p.dt, p.k)
    K, _ = lqr_gain(p)
    Acl = A - B @ K
    w_bar = delta_max * p.k * (p.theta_max * np.array([p.dt**2 / 2, p.dt, 0.0])
                               + p.omega_max * np.array([p.dt**3 / 6, p.dt**2 / 2, 0.0]))
    rows = np.vstack([np.eye(3), K])                      # p, v, theta, omega
    tot, M, term = np.zeros(4), np.eye(3), 0.0
    for _ in range(n_terms):
        term = np.abs(rows @ M) @ w_bar
        tot += term
        M = Acl @ M
    if np.max(term) >= 1e-9:
        raise RuntimeError(f'tube margin sum not converged after {n_terms} terms '
                           f'(last term {np.max(term):.2e})')
    return dict(p=float(tot[0]), v=float(tot[1]), theta=float(tot[2]), omega=float(tot[3]))


class TubeMPC:
    """Law protocol. The law carries a nominal state z that never sees the plant:
    z starts at the first measured state after ``reset`` (and after a failed
    nominal solve) and advances with the
    nominal model, z+ = A z + B u_nom. The tightened ``StudyMPC`` (hard or soft
    corridor, ``corridor``) plans from z, and the applied rate is ``u_nom - K (x - z)`` per axis."""

    def __init__(self, p: StudyParams, delta_max, corridor='hard'):
        self.p, self.delta_max = p, delta_max
        self.margins = m = tube_margins(p, delta_max)
        self.K = lqr_gain(p)[0]
        self.A, self.B = axis_model(p.dt, p.k)
        self.mpc = StudyMPC(p, corridor=corridor,
                            tighten=(m['p'], m['theta'], m['omega']), retry_exact=True)
        self.N = p.N
        self.last = dict(self.mpc.last, dev=np.zeros(3), fb=0.0)
        self.reset()

    def reset(self):
        self.mpc.reset()
        self._z = None

    def check_maze(self, maze):
        w, m = maze.half_width, self.margins['p']
        if w <= m:
            raise ValueError(f'{maze.name}: half-width {w * 1e3:.1f} mm <= '
                             f'tube margin {m * 1e3:.1f} mm')

    def step(self, ref, pos, vel, theta):
        x = np.array([[pos[0], vel[0], theta[0]], [pos[1], vel[1], theta[1]]], float)
        if self._z is None:
            self._z = x.copy()
        z = self._z
        u_nom = self.mpc.step(ref, z[:, 0], z[:, 1], z[:, 2])   # fallback included
        e = x - z
        fb = e @ self.K.ravel()
        # a failed nominal solve re-anchors the next step at the measured state
        self._z = (z @ self.A.T + u_nom[:, None] * self.B[:, 0]
                   if self.mpc.last['ok'] else None)
        self.last = dict(self.mpc.last, dev=np.abs(e).max(axis=0), fb=float(np.abs(fb).max()))
        return u_nom - fb
