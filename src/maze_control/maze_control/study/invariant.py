"""Maximal positively invariant sets (Gilbert-Tan) and the study's terminal set."""
import numpy as np
from scipy.optimize import linprog

from maze_control.study.model import StudyParams, axis_model, lqr_gain


def contains(H, h, x, tol=1e-9):
    """True if H x <= h + tol."""
    return bool(np.all(np.asarray(H) @ np.asarray(x, float) <= np.asarray(h) + tol))


def _redundant(row, rhs, H, h):
    """True if max row.x over {H x <= h} is <= rhs + 1e-9 (unbounded: not redundant)."""
    res = linprog(-row, A_ub=H, b_ub=h, bounds=[(None, None)] * len(row), method='highs')
    if res.status == 3:
        return False
    if res.status != 0:
        raise RuntimeError(f'linprog failed: {res.message}')
    return -res.fun <= rhs + 1e-9


def max_invariant_set(A_cl, H, h, max_iter=200):
    """Maximal positively invariant subset of {x: H x <= h} under x+ = A_cl x.

    Gilbert-Tan: add the rows H A_cl^t until the rows of one t are all
    redundant. Raises RuntimeError if that takes more than max_iter steps."""
    A_cl = np.asarray(A_cl, float)
    H0, h0 = np.asarray(H, float), np.asarray(h, float)
    Hc, hc = H0, h0
    Ht = H0
    for _ in range(max_iter):
        Ht = Ht @ A_cl                      # H A_cl^t
        new = [i for i in range(len(h0)) if not _redundant(Ht[i], h0[i], Hc, hc)]
        if not new:
            return Hc, hc
        Hc = np.vstack([Hc, Ht[new]])
        hc = np.concatenate([hc, h0[new]])
    raise RuntimeError(f'max_invariant_set: not finished after {max_iter} steps')


def terminal_set(p: StudyParams, half_width, v_max=0.5):
    """One axis, error coordinates [p, v, theta]: the maximal positively
    invariant set of A - B K inside |p| <= half_width, |v| <= v_max,
    |theta| <= theta_max, |K x| <= omega_max."""
    A, B = axis_model(p.dt, p.k)
    K, _ = lqr_gain(p)
    K = np.atleast_2d(K)
    rows = np.vstack([np.eye(3), -np.eye(3), K, -K])
    rhs = np.array([half_width, v_max, p.theta_max] * 2 + [p.omega_max] * 2)
    return max_invariant_set(A - B @ K, rows, rhs)
