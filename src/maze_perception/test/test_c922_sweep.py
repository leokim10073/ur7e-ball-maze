"""c922_sweep's choice of setting and its clipping measure, without a camera."""

import numpy as np

from maze_perception.c922_sweep import Result, board_mask, fallback, recommend, saturated_pct


def _r(gain, exposure, fps=59.4, sat=0.0, markers=4):
    return Result(gain, exposure, fps, 130.0, sat, markers)


def test_recommend_shortest_exposure_then_lowest_gain():
    rs = [_r(255, 100), _r(150, 166), _r(200, 100), _r(100, 60, fps=29.7)]
    assert (recommend(rs, 4).gain, recommend(rs, 4).exposure) == (200, 100)


def test_recommend_needs_fps_no_clipping_and_all_markers():
    rs = [_r(255, 60, fps=29.7), _r(255, 80, sat=3.0), _r(255, 100, markers=3)]
    assert recommend(rs, 4) is None
    assert fallback(rs) == rs[1]  # all markers beats less clipping
    assert fallback([_r(0, 20, fps=29.7)]) is None


def test_saturation_counts_only_the_board_when_markers_are_seen():
    gray = np.zeros((100, 100), np.uint8)
    gray[:10, :10] = 255  # a lamp in the corner, off the board
    corners = {i: np.array([[x, y]] * 4, float) for i, (x, y) in enumerate([(30, 30), (70, 30), (70, 70)])}
    mask = board_mask(gray.shape, corners)
    assert saturated_pct(gray) == 1.0
    assert saturated_pct(gray, mask) == 0.0
    assert board_mask(gray.shape, {0: corners[0]}) is None


def test_saturation_counts_a_single_clipped_channel():
    # the yellow floor (2026-12-06): red at 255, gray level ~214, under SATURATED
    bgr = np.zeros((10, 10, 3), np.uint8)
    bgr[:] = (101, 215, 255)
    assert saturated_pct(bgr) == 100.0
    bgr[:] = (101, 215, 240)
    assert saturated_pct(bgr) == 0.0
