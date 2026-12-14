"""The three study mazes: M1, M2 (route fixtures of maze_planning) and M3."""
import os
from dataclasses import dataclass

import numpy as np
import yaml

from maze_control.common.config import PKG_DIR

_DATA = os.path.join(PKG_DIR, '..', 'maze_planning', 'test', 'data')


@dataclass
class Maze:
    name: str
    path: np.ndarray        # (n, 2) route [m]
    half_width: float       # corridor half-width [m]
    T: float                # time limit [s]

    @property
    def start(self):
        return self.path[0]

    @property
    def goal(self):
        return self.path[-1]


def _route(fixture):
    with open(os.path.join(_DATA, fixture)) as f:
        return np.array(yaml.safe_load(f)['route'], float)


def _serpentine():
    pts = []
    for i, y in enumerate((0.12, 0.08, 0.04, 0.0, -0.04, -0.08, -0.12)):
        xs = (-0.12, 0.12) if i % 2 == 0 else (0.12, -0.12)
        pts += [[xs[0], y], [xs[1], y]]
    return np.array(pts)


MAZES = {
    'M1': Maze('M1', _route('L1.yaml'), 0.010, 25.0),
    'M2': Maze('M2', _route('L2.yaml'), 0.006, 40.0),
    'M3': Maze('M3', _serpentine(), 0.004, 50.0),
}
