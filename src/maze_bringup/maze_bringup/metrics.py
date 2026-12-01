"""Per-run numbers for one ball run (#29, #8, #49), from what the chain publishes. Plain Python, no ROS.

A run starts at the first route planned after the recorder starts and ends when the ball's center
is inside the goal pocket (success), or when the caller gives up (timeout, Ctrl-C).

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


def wall_clearance(p: Sequence[float], walls: Sequence[Rect], radius: float) -> float:
    """Gap between the ball's surface and the nearest wall, m (negative = overlapping)."""
    if not walls:
        return float("inf")
    return min(rect_distance(p, r) for r in walls) - radius


@dataclass
class RunRecorder:
    goal: Tuple[float, float]
    goal_radius: float
    ball_radius: float
    walls: List[Rect] = field(default_factory=list)
    contact_tol: float = 0.0005  # m; ball surface this close to a wall counts as touching it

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
    samples: List[Tuple] = field(default_factory=list)  # t, stamp, x, y, vx, vy, ok, cross_track, clearance

    @property
    def running(self) -> bool:
        return self.start_time is not None and self.goal_time is None

    @property
    def done(self) -> bool:
        return self.goal_time is not None

    def on_route(self, t: float, pts: np.ndarray) -> None:
        """A new plan (or replan). The first one starts the run."""
        if self.done:
            return
        if self.start_time is None:
            self.start_time = t
        self.plans += 1
        self._path = np.asarray(pts, float).reshape(-1, 2)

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
            touching = clr < self.contact_tol
            if touching and not self._touching:
                self.wall_hits += 1
            self._touching = touching
            if np.hypot(x - self.goal[0], y - self.goal[1]) < self.goal_radius:
                self.goal_time = t
        self.samples.append((t, stamp, x, y, vx, vy, int(ok), xt, clr))

    def on_tilt_cmd(self, tx: float, ty: float) -> None:
        if self.running:
            self.max_cmd = [max(self.max_cmd[0], abs(tx)), max(self.max_cmd[1], abs(ty))]

    def on_tilt_state(self, tx: float, ty: float) -> None:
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
