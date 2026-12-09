"""Per-run numbers for one ball run (#29, #8, #49), from what the chain publishes. Plain Python, no ROS.

A run starts at the first route planned after the recorder starts and ends when the ball's center
is inside the goal pocket (success), or when the caller gives up (timeout, Ctrl-C).

Two sources of ball positions:
- on_state: /ball/state, what perception estimates (sim and robot). wall_hits, cross_track_*.
- on_truth: the sim's ground-truth ball pose in the board frame (/sim/ball/pose, /sim/board/pose;
  sim only). wall_hits_truth, corridor_excursion_max_mm. On the robot these stay empty (NaN / None).

Times are in seconds on one clock (the node's: sim time in the sim, wall time on the robot).
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

Rect = Tuple[float, float, float, float]  # x_min, x_max, y_min, y_max, board frame, m

GAP_MAX = 0.2  # s; a longer gap in /ball/state makes the controllers level the board (contract 2)


def polyline_distance(p: Sequence[float], pts: np.ndarray) -> float:
    """Distance from point p to the polyline through pts (N x 2), m."""
    p = np.asarray(p, float)
    pts = np.asarray(pts, float)
    if len(pts) == 0:
        return float("nan")
    if len(pts) == 1:
        return float(np.linalg.norm(p - pts[0]))
    a, b = pts[:-1], pts[1:]
    ab = b - a
    len2 = np.einsum("ij,ij->i", ab, ab)
    t = np.where(len2 > 0, np.einsum("ij,ij->i", p - a, ab) / np.where(len2 > 0, len2, 1.0), 0.0)
    t = np.clip(t, 0.0, 1.0)
    closest = a + t[:, None] * ab
    return float(np.min(np.linalg.norm(closest - p, axis=1)))


def rect_distance(p: Sequence[float], rect: Rect) -> float:
    """Distance from point p to an axis-aligned rectangle (0 inside), m."""
    x0, x1, y0, y1 = rect
    return float(np.hypot(max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1)))


def corridor_excursion(p: Sequence[float], corridors: Sequence[Rect]) -> float:
    """How far the ball's center is outside every corridor (0 inside one), m. NaN with no corridors."""
    if not corridors:
        return float("nan")
    return min(rect_distance(p, r) for r in corridors)


class ContactCounter:
    """Counts wall contacts: one per approach within `tol` of a wall, ended only once the ball is
    `release` farther out again (so a ball rolling along a wall with noise counts once)."""

    def __init__(self, walls: Sequence[Rect], radius: float, tol: float, release: float):
        self.walls, self.radius, self.tol, self.release = list(walls), radius, tol, release
        self.count = 0
        self.min_clearance = float("inf")
        self._touching = False

    def update(self, p: Sequence[float]) -> float:
        clr = wall_clearance(p, self.walls, self.radius)
        self.min_clearance = min(self.min_clearance, clr)
        if not self._touching and clr < self.tol:
            self.count += 1
            self._touching = True
        elif self._touching and clr > self.tol + self.release:
            self._touching = False
        return clr


def wall_clearance(p: Sequence[float], walls: Sequence[Rect], radius: float) -> float:
    """Gap between the ball's surface and the nearest wall, m (negative = overlapping)."""
    if not walls:
        return float("inf")
    return min(rect_distance(p, r) for r in walls) - radius


def stamp_rate(stamps: Sequence[float], min_count: int = 10) -> float:
    """Message rate [Hz] over a run of stamps; nan with fewer than min_count or no time between them."""
    if len(stamps) < min_count or stamps[-1] <= stamps[0]:
        return float("nan")
    return (len(stamps) - 1) / (stamps[-1] - stamps[0])


# mpc_solve.csv: one row per /mpc/solve (maze_control/mpc/node.py: SOLVE_FIELDS, MODES), `t` on the
# same clock as states.csv.
MPC_SOLVE_COLUMNS = ["t", "solve_ms", "solver_ok", "mode", "n_fail", "slack_max_mm", "x", "y",
                     "bias_x_deg", "bias_y_deg"]
MPC_MODES = ("level", "ok", "fallback", "late")


def mpc_solve_row(t: float, data: Sequence[float]) -> Tuple:
    """One mpc_solve.csv row from the data of a /mpc/solve received at t; the mode as its name."""
    solve_ms, ok, mode, n_fail, slack, x, y, bias_x, bias_y = data
    mode = int(mode)
    name = MPC_MODES[mode] if 0 <= mode < len(MPC_MODES) else str(mode)
    return (t, round(solve_ms, 3), int(ok), name, int(n_fail), round(slack, 3), x, y,
            round(bias_x, 3), round(bias_y, 3))


# states.csv: one row per /ball/state. New columns go at the end so older readers keep working.
# tilt_cmd_* and tilt_state_* are the last /board/tilt_cmd and /board/tilt_state before the row
# (rad; NaN until the first one). plan counts the routes so far (1 = the first), so a replan is a
# step in it.
STATE_COLUMNS = ["t", "stamp", "x", "y", "vx", "vy", "tracking_ok", "cross_track", "wall_clearance",
                 "tilt_cmd_x", "tilt_cmd_y", "tilt_state_x", "tilt_state_y", "plan"]


@dataclass
class RunRecorder:
    goal: Tuple[float, float]
    goal_radius: float
    ball_radius: float
    walls: List[Rect] = field(default_factory=list)
    contact_tol: float = 0.0005  # m; ball surface this close to a wall counts as touching it
    contact_release: float = 0.0  # m; perception: as before (no hysteresis), so robot numbers match
    truth_release: float = 0.0005  # m; ground truth must leave the wall by tol + this to end a contact

    start_time: Optional[float] = None
    goal_time: Optional[float] = None
    plans: int = 0
    _path: Optional[np.ndarray] = None
    _touching: bool = False
    wall_hits: int = 0
    min_clearance: float = float("inf")
    cross_track: List[float] = field(default_factory=list)
    latencies: List[float] = field(default_factory=list)
    stamps: List[float] = field(default_factory=list)
    states: int = 0
    states_ok: int = 0
    max_cmd: List[float] = field(default_factory=lambda: [0.0, 0.0])
    max_state: List[float] = field(default_factory=lambda: [0.0, 0.0])
    samples: List[Tuple] = field(default_factory=list)  # one STATE_COLUMNS row per ball state
    _cmd: Tuple[float, float] = (float("nan"), float("nan"))  # last tilt_cmd (also before the run starts)
    _tilt: Tuple[float, float] = (float("nan"), float("nan"))  # last tilt_state
    truth_samples: List[Tuple] = field(default_factory=list)  # t, x, y, clearance, corridor excursion
    _corridors: List[Rect] = field(default_factory=list)
    _truth: Optional[ContactCounter] = None
    excursion_max: float = float("nan")

    def __post_init__(self):
        self._truth = ContactCounter(self.walls, self.ball_radius, self.contact_tol, self.truth_release)

    @property
    def running(self) -> bool:
        return self.start_time is not None and self.goal_time is None

    @property
    def done(self) -> bool:
        return self.goal_time is not None

    def on_route(self, t: float, pts: np.ndarray, corridors: Sequence[Rect] = ()) -> None:
        """A new plan (or replan). The first one starts the run. corridors: the route's ball-center
        safe regions (x_min, x_max, y_min, y_max), for the corridor excursion."""
        if self.done:
            return
        if self.start_time is None:
            self.start_time = t
        self.plans += 1
        self._path = np.asarray(pts, float).reshape(-1, 2)
        self._corridors = [tuple(map(float, c)) for c in corridors]

    def on_truth(self, t: float, x: float, y: float) -> None:
        """The sim's true ball center in the board frame, m (sim only)."""
        if not self.running:
            return
        clr = self._truth.update((x, y))
        exc = corridor_excursion((x, y), self._corridors)
        if not np.isnan(exc):
            self.excursion_max = exc if np.isnan(self.excursion_max) else max(self.excursion_max, exc)
        self.truth_samples.append((t, x, y, clr, exc))

    def on_state(self, t: float, stamp: float, x: float, y: float, vx: float, vy: float, ok: bool) -> None:
        if not self.running:
            return
        self.states += 1
        self.stamps.append(stamp)
        self.latencies.append(t - stamp)
        xt = clr = float("nan")
        if ok:
            self.states_ok += 1
            p = (x, y)
            if self._path is not None:
                xt = polyline_distance(p, self._path)
                self.cross_track.append(xt)
            clr = wall_clearance(p, self.walls, self.ball_radius)
            self.min_clearance = min(self.min_clearance, clr)
            if not self._touching and clr < self.contact_tol:
                self.wall_hits += 1
                self._touching = True
            elif self._touching and clr >= self.contact_tol + self.contact_release:
                self._touching = False
            if np.hypot(x - self.goal[0], y - self.goal[1]) < self.goal_radius:
                self.goal_time = t
        self.samples.append((t, stamp, x, y, vx, vy, int(ok), xt, clr, *self._cmd, *self._tilt, self.plans))

    def on_tilt_cmd(self, tx: float, ty: float) -> None:
        self._cmd = (tx, ty)
        if self.running:
            self.max_cmd = [max(self.max_cmd[0], abs(tx)), max(self.max_cmd[1], abs(ty))]

    def on_tilt_state(self, tx: float, ty: float) -> None:
        self._tilt = (tx, ty)
        if self.running:
            self.max_state = [max(self.max_state[0], abs(tx)), max(self.max_state[1], abs(ty))]

    def summary(self) -> Dict[str, float]:
        xt = np.asarray(self.cross_track, float)
        lat = np.asarray(self.latencies, float)
        st = np.sort(np.asarray(self.stamps, float))
        gaps = np.diff(st) if len(st) > 1 else np.zeros(0)
        out = {
            "success": self.done,
            "time_to_goal_s": (self.goal_time - self.start_time) if self.done else float("nan"),
            "replans": max(self.plans - 1, 0),
            "cross_track_mean_mm": float(xt.mean() * 1e3) if len(xt) else float("nan"),
            "cross_track_p95_mm": float(np.percentile(xt, 95) * 1e3) if len(xt) else float("nan"),
            "cross_track_max_mm": float(xt.max() * 1e3) if len(xt) else float("nan"),
            "wall_hits": self.wall_hits,
            "min_wall_clearance_mm": self.min_clearance * 1e3,
            "wall_hits_truth": self._truth.count if self.truth_samples else None,
            "min_wall_clearance_truth_mm": self._truth.min_clearance * 1e3 if self.truth_samples else float("nan"),
            "corridor_excursion_max_mm": self.excursion_max * 1e3,
            "max_tilt_cmd_deg": float(np.degrees(max(self.max_cmd))),
            "max_tilt_state_deg": float(np.degrees(max(self.max_state))),
            "tracking_ok_pct": 100.0 * self.states_ok / self.states if self.states else float("nan"),
            "state_rate_hz": (len(st) - 1) / (st[-1] - st[0]) if len(st) > 1 and st[-1] > st[0] else float("nan"),
            "state_gap_max_s": float(gaps.max()) if len(gaps) else float("nan"),
            "state_gaps_over_0.2s": int(np.sum(gaps > GAP_MAX)),
            "latency_median_ms": float(np.median(lat) * 1e3) if len(lat) else float("nan"),
            "latency_p95_ms": float(np.percentile(lat, 95) * 1e3) if len(lat) else float("nan"),
        }
        return out
