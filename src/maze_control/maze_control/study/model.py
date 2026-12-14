"""Study model: per-axis triple integrator p'' = k theta, theta' = omega."""
from dataclasses import dataclass

import numpy as np

from maze_control.lqr.lqr_law import dlqr

K_BALL = 5.0 / 7.0 * 9.81


@dataclass
class StudyParams:
    dt: float = 0.02
    N: int = 20
    q_pos: float = 2500.0
    q_vel: float = 100.0
    q_th: float = 0.0
    r: float = 10.0
    theta_max: float = 0.08
    omega_max: float = 0.3
    rho_lin: float = 1000.0
    rho_quad: float = 0.0
    v_ref: float = 0.2
    v_turn: float = 0.08
    a_ref: float = 0.3
    corner_window: float = 0.02
    slow_dist: float = 0.05
    goal_tol: float = 0.01
    k: float = K_BALL


def axis_model(dt, k=K_BALL):
    """Exact zero-order-hold discretization of one axis, state [p, v, theta]."""
    A = np.array([[1.0, dt, k * dt**2 / 2],
                  [0.0, 1.0, k * dt],
                  [0.0, 0.0, 1.0]])
    B = np.array([[k * dt**3 / 6], [k * dt**2 / 2], [dt]])
    return A, B


def dist_matrix(dt):
    """Effect of a constant acceleration d [m/s^2] on [p, v, theta]."""
    return np.array([[dt**2 / 2], [dt], [0.0]])


def stack2(M):
    """Block-diagonal copy of M for the x and y axes."""
    return np.kron(np.eye(2), M)


def lqr_gain(p: StudyParams):
    """Infinite-horizon LQR gain K (u = -K x) and Riccati solution P."""
    A, B = axis_model(p.dt, p.k)
    Q = np.diag([p.q_pos, p.q_vel, p.q_th])
    return dlqr(A, B, Q, np.array([[p.r]]))
