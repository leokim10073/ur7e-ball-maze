import numpy as np
import pytest

from maze_control.study.mazes import MAZES
from maze_control.study.model import StudyParams
from maze_control.study.original import OriginalLqrLaw, OriginalPidLaw
from maze_control.study.plant import StudyPlant
from maze_control.study.runner import metrics, run_maze

P = StudyParams()


@pytest.mark.parametrize('cls', [OriginalPidLaw, OriginalLqrLaw])
def test_reaches_the_goal_of_m1_on_the_nominal_plant(cls):
    maze = MAZES['M1']
    law = cls(P, maze)
    assert (law.N, law.ramp) == (1, False)
    m = metrics(run_maze(law, StudyPlant(pos0=maze.start), maze, P), maze, P)
    assert m['success'] and m['max_out'] < 0.010      # inside the channel's 10 mm half-width


@pytest.mark.parametrize('cls', [OriginalPidLaw, OriginalLqrLaw])
def test_respects_the_study_limits(cls):
    maze = MAZES['M1']
    log = run_maze(cls(P, maze), StudyPlant(pos0=maze.start), maze, P)
    assert np.abs(log['omega']).max() <= P.omega_max + 1e-9
    assert np.abs(log['theta']).max() <= P.theta_max + 1e-9
