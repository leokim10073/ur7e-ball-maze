"""The batch runner (#8) moves the ball's start a few mm per run through sim_tools' ball_start_offset."""

import numpy as np
import pytest

from maze_sim_bringup.sim_tools_node import ball_in_board


def test_no_offset_is_ball_start():
    assert np.allclose(ball_in_board((-0.12, 0.12), 0.0125, [0.0, 0.0]), [-0.12, 0.12, 0.0125])


def test_offset_adds_in_the_board_frame():
    assert np.allclose(ball_in_board((-0.12, 0.12), 0.0125, [0.002, -0.003]), [-0.118, 0.117, 0.0125])


@pytest.mark.parametrize("bad", [[], [0.001], [0.0, 0.0, 0.0], None])
def test_wrong_length_is_an_error(bad):
    with pytest.raises(RuntimeError, match="ball_start_offset"):
        ball_in_board((-0.12, 0.12), 0.0125, bad)
