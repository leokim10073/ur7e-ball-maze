"""Study runner: horizon reference, closed loop and metrics."""
import numpy as np

from maze_control.common.path_tracker import PathTracker
from maze_control.common.scenarios import corridors_for
from maze_control.common.speed_profile import PROFILE_DS, build_profile, speed_at
from maze_control.mpc.mpc_law import HorizonRef
from maze_control.study.model import StudyParams
from maze_control.study.mpc import _certified_infeasible

_TOUCH = 1e-4        # a ball further than this outside every box is out [m]


def maze_corridors(maze):
    """``corridors_for`` with consecutive collinear axis-aligned segments (same
    direction) merged into one box
    (a straight run of cells is one box, grown by half_width as before).
    Returns (arc, corr (M, 4), pose_corr (n,))."""
    arc, corr, pose_corr = corridors_for(maze.path, maze.half_width)
    pts = np.asarray(maze.path, float).reshape(-1, 2)
    d = np.diff(pts, axis=0)
    if len(d) == 0:
        return arc, corr, pose_corr
    group = np.zeros(len(d), int)
    for j in range(1, len(d)):
        cross = d[j - 1, 0] * d[j, 1] - d[j - 1, 1] * d[j, 0]
        axis = min(abs(d[j - 1, 0]), abs(d[j - 1, 1])) < 1e-12     # axis-aligned only
        same = (axis and abs(cross) <= 1e-9 * np.linalg.norm(d[j - 1]) * np.linalg.norm(d[j])
                and d[j - 1] @ d[j] > 0.0)
        group[j] = group[j - 1] + (0 if same else 1)
    merged = np.array([[corr[group == g, 0].min(), corr[group == g, 1].max(),
                        corr[group == g, 2].min(), corr[group == g, 3].max()]
                       for g in range(group[-1] + 1)])
    return arc, merged, group[np.minimum(np.arange(len(pts)), len(d) - 1)]


class Route:
    """Tracker, speed profile and corridors of one maze (no delay shift)."""

    def __init__(self, maze, p: StudyParams):
        self.p = p
        self.tracker = PathTracker(goal_tol=p.goal_tol)
        self.tracker.set_path(maze.path)
        self.profile = build_profile(self.tracker, p.v_ref, p.v_turn, p.a_ref,
                                     p.corner_window, PROFILE_DS)
        self.arc, self.corr, self.pose_corr = maze_corridors(maze)
        self.goal = np.asarray(maze.goal, float)
        self._reached = False
        self._vel = None

    def update(self, pos, vel=None):
        pos = np.asarray(pos, float)
        self._vel = None if vel is None else np.asarray(vel, float)
        self.tracker.update(pos)
        self._reached = bool(np.linalg.norm(pos - self.goal) <= self.p.goal_tol)

    @property
    def reached(self):
        return self._reached

    def _speed(self, s):
        return speed_at(self.profile, s, self.tracker.length, self.p.v_ref,
                        self.p.slow_dist)

    def _bounds(self, s):
        i = int(np.clip(np.searchsorted(self.arc, s + 1e-12, side='right') - 1,
                        0, len(self.pose_corr) - 1))
        c = self.corr[self.pose_corr[i]]
        return c[[0, 2]], c[[1, 3]]

    def horizon_ref(self, N, dt, ramp=True):
        trk = self.tracker
        R, V = np.empty((2, N)), np.empty((2, N))
        lo, hi = np.empty((2, N)), np.empty((2, N))
        if self._reached:
            R[:], V[:] = self.goal.reshape(2, 1), 0.0
            for k in range(N):
                lo[:, k], hi[:, k] = self._bounds(trk.length)
            return HorizonRef(R, V, lo, hi)
        s = trk.progress
        v = 0.0
        if ramp and self._vel is not None:
            v = float(np.clip(self._vel @ trk.tangent_at(s), 0.0, self._speed(s)))
        for k in range(N):
            v = min(self._speed(s), v + self.p.a_ref * dt) if ramp else self._speed(s)
            s += dt * v
            R[:, k] = trk.point_at(s)
            V[:, k] = v * trk.tangent_at(s)
            lo[:, k], hi[:, k] = self._bounds(s)
        return HorizonRef(R, V, lo, hi)


def run_maze(law, plant, maze, p: StudyParams, T=None):
    """Closed loop until 0.5 s after the goal is reached, or T."""
    T = maze.T if T is None else T
    route = Route(maze, p)
    law.reset()
    rows, reached_at = [], np.nan
    n_max = int(round(T / p.dt))
    n_tail = int(round(0.5 / p.dt))
    stop = None
    for i in range(n_max):
        pos_m, vel_m, th_m = plant.measure()
        route.update(pos_m, vel_m)
        if route.reached and np.isnan(reached_at):
            reached_at = plant.t
            stop = i + n_tail
        ref = route.horizon_ref(law.N, p.dt, ramp=getattr(law, 'ramp', law.N > 1))
        omega = np.asarray(law.step(ref, pos_m, vel_m, th_m), float)
        lo = np.maximum(-p.omega_max, (-p.theta_max - plant.theta) / p.dt)
        hi = np.minimum(p.omega_max, (p.theta_max - plant.theta) / p.dt)
        omega = np.minimum(np.maximum(omega, lo), hi)
        rows.append((plant.t, plant.pos.copy(), plant.vel.copy(), plant.theta.copy(),
                     omega, bool(law.last['ok']), float(law.last['t_solve']),
                     float(law.last['slack']), str(law.last.get('status', '')),
                     bool(law.last.get('retried', False))))
        plant.step(omega, p.dt)
        if stop is not None and i >= stop:
            break
    t, pos, vel, theta, omega, ok, ts, sl, st, rt = zip(*rows)
    return {'t': np.array(t), 'pos': np.array(pos), 'vel': np.array(vel),
            'theta': np.array(theta), 'omega': np.array(omega),
            'ok': np.array(ok, bool), 't_solve': np.array(ts),
            'slack': np.array(sl), 'status': np.array(st, object),
            'retried': np.array(rt, bool),
            'reached_at': reached_at}


def _dist_to_boxes(pos, corr):
    """Distance of each pos (n, 2) to the nearest box (0 inside)."""
    dx = np.maximum(np.maximum(corr[:, 0] - pos[:, :1], pos[:, :1] - corr[:, 1]), 0.0)
    dy = np.maximum(np.maximum(corr[:, 2] - pos[:, 1:], pos[:, 1:] - corr[:, 3]), 0.0)
    return np.hypot(dx, dy).min(axis=1)


def metrics(log, maze, p: StudyParams):
    """Run metrics. ``contacts``, ``max_out`` and ``frac_out`` count the samples
    up to and including the one where the goal is reached (the whole run if it
    never is): afterwards the ball sits in the goal pocket, and the 0.5 s tail
    of the log is for plots only. The other keys cover the whole log.
    ``n_infeasible``: failed steps whose status certifies infeasibility (contains
    'infeasib', not 'inaccurate'); the other failed steps are ``n_solver_fail``.
    ``n_retried``: steps whose plan came from the exact-solver retry."""
    _, corr, _ = maze_corridors(maze)
    ra = log['reached_at']
    n = len(log['t'])
    if np.isfinite(ra):
        n = min(n, int(np.searchsorted(log['t'], ra + 1e-9, side='right')))
    d = _dist_to_boxes(log['pos'][:n], corr)
    out = d > _TOUCH
    entries = out[1:] & ~out[:-1]
    success = bool(np.isfinite(ra) and ra <= maze.T)
    ts = log['t_solve']
    bad = ~log['ok']
    n_inf = int(sum(_certified_infeasible(str(st)) for st in log['status'][bad]))
    return {'success': success,
            't_goal': float(ra) if success else float('nan'),
            'contacts': int(entries.sum()),
            'max_out': float(d.max()),
            'route_kept': bool(d.max() <= maze.half_width),
            'frac_out': float(out.mean()),
            'n_infeasible': n_inf,
            'n_solver_fail': int(bad.sum()) - n_inf,
            'n_retried': int(log['retried'].sum()),
            'solve_med_ms': float(np.median(ts) * 1e3),
            'solve_p99_ms': float(np.percentile(ts, 99) * 1e3),
            'over_budget': float((ts > p.dt).mean())}
