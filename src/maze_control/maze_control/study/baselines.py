"""Baseline controllers on the study law protocol: LQR and PD."""
import numpy as np

from maze_control.study.model import StudyParams, lqr_gain


class _Law:
    N = 1

    def __init__(self):
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0}

    def reset(self):
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0}


class LqrLaw(_Law):
    """omega = -K (x - [R0, V0, 0]) per axis."""

    def __init__(self, p: StudyParams):
        super().__init__()
        self.p = p
        self.K = np.asarray(lqr_gain(p)[0], float).reshape(1, 3)

    def step(self, ref, pos, vel, theta):
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0}
        e = np.stack([np.asarray(pos) - ref.R[:, 0],
                      np.asarray(vel) - ref.V[:, 0],
                      np.asarray(theta, float)])        # 3 x 2
        return -(self.K @ e).ravel()


class PdLaw(_Law):
    """Tilt set-point from a PD law on the ball, tracked at rate 1/dt."""

    def __init__(self, p: StudyParams, kp=2.0, kd=0.8):
        super().__init__()
        self.p, self.kp, self.kd = p, kp, kd

    def step(self, ref, pos, vel, theta):
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0}
        p = self.p
        des = np.clip(self.kp * (ref.R[:, 0] - pos) + self.kd * (ref.V[:, 0] - vel),
                      -p.theta_max, p.theta_max)
        return (des - np.asarray(theta, float)) / p.dt
