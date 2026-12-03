import copy
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from export_sim import MIN_CORRIDOR, walls_inside_plate  # noqa: E402
from levels import LEVELS  # noqa: E402
from maze_params import P, cell_center  # noqa: E402

LEVEL_KEYS = sorted(LEVELS)
SEAM_X, SEAM_Y = 150.0, 120.0
START_RING_R = 13.0


@pytest.mark.parametrize("level", LEVEL_KEYS)
def test_walls_inside_plate(level):
    assert walls_inside_plate(LEVELS[level]) == []


@pytest.mark.parametrize("level", LEVEL_KEYS)
def test_grid_fills_frame(level):
    L = LEVELS[level]
    assert L["n"] * L["cell"] + (L["n"] + 1) * P["wall_t"] == pytest.approx(P["base"] - 2 * P["margin"])


@pytest.mark.parametrize("level", LEVEL_KEYS)
def test_corridor_wide_enough(level):
    assert LEVELS[level]["cell"] > MIN_CORRIDOR


@pytest.mark.parametrize("level", LEVEL_KEYS)
def test_route_is_open(level):
    L = LEVELS[level]
    path = L["path"]
    assert path[0] == L["start"] and path[-1] == L["goal"]
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        assert max(abs(r0 - r1), abs(c0 - c1)) == 1, f"{(r0, c0)} -> {(r1, c1)} not neighbours"
        if r0 != r1 and c0 != c1:
            continue  # L1's path jumps diagonally between waypoints; only straight steps can be walled
        if r0 != r1:  # vertical step crosses the horizontal grid line below the upper row
            j, col = max(r0, r1), c0
            blocked = any(wj == j and a <= col <= b for wj, a, b in L["h_walls"])
        else:         # horizontal step crosses the vertical grid line right of the left column
            i, row = max(c0, c1), r0
            blocked = any(wi == i and a <= row <= b for wi, a, b in L["v_walls"])
        assert not blocked, f"wall between {(r0, c0)} and {(r1, c1)}"


@pytest.mark.parametrize("level", LEVEL_KEYS)
def test_goal_and_start_clear_of_seams(level):
    L = LEVELS[level]
    if L.get("joint") != "dovetail":
        pytest.skip("level has no dovetail seams")
    for cell, r in ((L["goal"], P["goal_d"] / 2), (L["start"], START_RING_R)):
        x, y = cell_center(L, cell)
        assert abs(x - SEAM_X) > r, f"{cell} circle crosses x={SEAM_X}"
        assert abs(y - SEAM_Y) > r, f"{cell} circle crosses y={SEAM_Y}"


def test_overhanging_level_is_caught():
    L = copy.deepcopy(LEVELS["L2"])
    L["cell"] = 36.0
    assert walls_inside_plate(L) != []


def test_l2_shape():
    assert len(LEVELS["L2"]["path"]) == 31
    assert LEVELS["L2"]["goal"] == (2, 2)
