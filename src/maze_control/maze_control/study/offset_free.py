"""Offset-free MPC: a constant-disturbance observer plus the study MPC.

Per axis the model is augmented with a constant acceleration disturbance
d [m/s^2]: x = [p, v, theta, d], d+ = d. The measurement is [p, v, theta]."""
import numpy as np

from maze_control.lqr.lqr_law import dlqr
from maze_control.study.model import StudyParams, axis_model, dist_matrix
from maze_control.study.mpc import StudyMPC


class DisturbanceObserver:
    """Steady-state Kalman filter of the augmented axis model (same gain per axis).

    ``L`` (4, 3) is the correction gain: the dual Riccati solution P (from
    ``dlqr`` on (A', C')) is the prior covariance, and the predictor gain
    K' = A P C'(R + C P C')^-1 is turned into the gain on the current
    measurement, L = A^-1 K'. ``update`` predicts with the last input, then
    corrects with the measurement."""

    def __init__(self, p: StudyParams, q=(1e-10, 1e-8, 1e-10, 1e-3),
                 r=(1e-6, 1e-4, 1e-8)):
        A, B = axis_model(p.dt, p.k)
        Aa = np.zeros((4, 4))
        Aa[:3, :3], Aa[:3, 3:] = A, dist_matrix(p.dt)
        Aa[3, 3] = 1.0
        self.A, self.B = Aa, np.vstack([B, [[0.0]]])
        self.C = np.hstack([np.eye(3), np.zeros((3, 1))])
        K, _ = dlqr(Aa.T, self.C.T, np.diag(q), np.diag(r))
        self.L = np.linalg.solve(Aa, K.T)
        self.reset()

    def reset(self):
        self.xh = None                     # (2, 4) estimate per axis
        self.d_hat = np.zeros(2)

    def update(self, pos, vel, theta, omega_prev):
        y = np.array([pos, vel, theta], float)             # (3, 2): rows p, v, theta
        if self.xh is None:
            self.xh = np.vstack([y, np.zeros((1, 2))]).T
        else:
            om = np.asarray(omega_prev, float)
            pred = self.xh @ self.A.T + om[:, None] * self.B[:, 0]
            self.xh = pred + (y.T - pred @ self.C.T) @ self.L.T
        self.d_hat = self.xh[:, 3].copy()
        return self.d_hat.copy()


class OffsetFreeMPC:
    """Law protocol: observer estimate d_hat enters ``StudyMPC.solve`` as ``d``."""

    def __init__(self, p: StudyParams, **mpc_kwargs):
        self.p = p
        self.mpc = StudyMPC(p, **mpc_kwargs)
        self.obs = DisturbanceObserver(p)
        self.N = p.N
        self.last = dict(self.mpc.last, d_hat=np.zeros(2))
        self.reset()

    def reset(self):
        self.mpc.reset()
        self.obs.reset()
        self._theta_prev = None

    def step(self, ref, pos, vel, theta):
        theta = np.asarray(theta, float)
        # the tilt rate actually applied since the last step (the loop may clip the command)
        omega = (np.zeros(2) if self._theta_prev is None
                 else (theta - self._theta_prev) / self.p.dt)
        self._theta_prev = theta.copy()
        d_hat = self.obs.update(pos, vel, theta, omega)
        u = self.mpc.step(ref, pos, vel, theta, d=d_hat)
        self.last = dict(self.mpc.last, d_hat=d_hat)
        return u
