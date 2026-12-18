"""The project's original MPC (maze_control.mpc.mpc_law) on the study law protocol."""
import copy

import numpy as np

from maze_control.common.config import load_params
from maze_control.mpc.mpc_law import MPCController
from maze_control.study.model import StudyParams


class OriginalMpcLaw:
    """MPCController with the weights, terminal cost, integral action and slack
    penalties of config/mpc.yaml, run at the study's period.

    Changed against the yaml, because the study plant differs from the robot:
    the rate is 1 / p.dt (50 Hz instead of 60), the horizon keeps its length in
    time (0.5 s), the model's dead time is 0 (the study plant has none, so the
    predictor is off) and the solve budget is off (a late plan is still used;
    solve times are reported instead). Tilt and rate limits are the study's.
    The controller outputs a tilt command; the plant takes a tilt rate, so the
    command is tracked in one period: omega = (u - theta) / dt.

    ``ramp = False``: the reference moves at the profile speed, as the original
    controller's does (the study MPC's starts from the ball's speed).
    """
    ramp = False

    def __init__(self, p: StudyParams):
        cfg = copy.deepcopy(load_params('mpc.yaml', 'maze_mpc_controller'))
        t_h = cfg['mpc']['horizon'] / float(cfg['rate_hz'])
        cfg['mpc']['horizon'] = int(round(t_h / p.dt))
        cfg['mpc']['solve_budget'] = np.inf
        cfg['model']['delay'] = 0.0
        limits = {'max_tilt': p.theta_max, 'max_rate': p.omega_max}
        self.p = p
        self.ctrl = MPCController.from_params(cfg['model'], cfg['mpc'], limits,
                                              1.0 / p.dt, cfg['model']['g'])
        self.N = self.ctrl.N
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.ctrl.reset()
        self.ctrl.u[:] = 0.0
        self.ctrl.theta[:] = 0.0
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0, 'status': ''}

    def step(self, ref, pos, vel, theta):
        c = self.ctrl
        c.theta = np.asarray(theta, float).copy()     # measured tilt, not the lag observer's
        u = c.step(ref, pos, vel, self.p.dt)
        t_solve, ok, slack = c.last_solve
        self.last = {'ok': bool(ok), 't_solve': float(t_solve), 'slack': float(slack),
                     'status': '' if ok else c.mode}
        return (u - np.asarray(theta, float)) / self.p.dt


class _OriginalPathLaw:
    """A project path controller (PidPathController or a subclass) on the study law
    protocol: it gets the maze's route as its path, every step the ball state and its
    own clock, and its tilt command is tracked in one period, omega = (u - theta) / dt
    (as OriginalMpcLaw). The study's horizon reference is not used: these controllers
    build their own target from the path (look-ahead and speed profile of their yaml).

    Changed against the yaml, because the study plant differs from the robot: the rate
    is 1 / p.dt, the model's dead time and max_age are 0 (the study plant has none), the
    tilt and rate limits are the study's, and done_radius is 0 (no goal pocket in the
    study plant; as scripts/compare/compare_controllers.py no_done).
    """
    N, ramp = 1, False
    CONFIG, NODE, CTRL = None, None, None

    def __init__(self, p: StudyParams, maze):
        cfg = copy.deepcopy(load_params(self.CONFIG, self.NODE))
        cfg['rate_hz'] = 1.0 / p.dt
        cfg['limits'] = {'max_tilt': p.theta_max, 'max_rate': p.omega_max}
        cfg['tracker']['done_radius'] = 0.0
        if 'model' in cfg:
            cfg['model']['delay'] = 0.0
            cfg['model']['max_age'] = 0.0
        self.p, self.cfg, self.path = p, cfg, np.asarray(maze.path, float)
        self.reset()

    def reset(self):
        self.ctrl = self.CTRL.from_params(self.cfg)
        self.ctrl.on_path(self.path)
        self.t = 0.0
        self.last = {'ok': True, 't_solve': 0.0, 'slack': 0.0, 'status': ''}

    def step(self, ref, pos, vel, theta):
        law = self.ctrl.pid
        if hasattr(law, 'theta'):
            law.theta = np.asarray(theta, float).copy()   # measured tilt, not the observer's
        self.ctrl.on_state(self.t, pos, vel)
        u = self.ctrl.update(self.t)
        self.t += self.p.dt
        return (u - np.asarray(theta, float)) / self.p.dt


class OriginalPidLaw(_OriginalPathLaw):
    """The project's PID with config/pid.yaml (3 cm look-ahead, speed mode)."""
    CONFIG, NODE = 'pid.yaml', None


class OriginalLqrLaw(_OriginalPathLaw):
    """The project's LQR with config/lqr.yaml (moving reference on the speed profile)."""
    CONFIG, NODE = 'lqr.yaml', None


def _bind():
    from maze_control.lqr.controller import LqrPathController
    from maze_control.pid.controller import PidPathController
    OriginalPidLaw.CTRL, OriginalLqrLaw.CTRL = PidPathController, LqrPathController


_bind()
