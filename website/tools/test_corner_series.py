import numpy as np

from corner_series import progress_along, resample_on_progress

L_ROUTE = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])


def test_progress_on_l_shape():
    s, cross = progress_along(L_ROUTE, np.array([[0.5, 0.1], [1.1, 0.5]]))
    assert np.allclose(s, [0.5, 1.5])
    assert np.allclose(cross, [0.1, -0.1])


def test_progress_window_clamps():
    s = np.array([0.0, 0.3, 0.6, 0.9])
    v = np.array([1.0, 2.0, 3.0, 4.0])
    out = resample_on_progress(s, {"v": v}, np.array([0.0, 0.45, 0.9, 1.0]))
    assert np.allclose(out["v"], [1.0, 2.5, 4.0, 4.0])


def test_progress_keeps_first_pass():
    s = np.array([0.0, 0.5, 0.3, 0.6, 1.0])  # rolls back from 0.5 to 0.3
    v = np.array([0.0, 5.0, 99.0, 6.0, 10.0])
    out = resample_on_progress(s, {"v": v}, np.array([0.5, 0.55]))
    assert np.allclose(out["v"], [5.0, 5.5])


def test_route_tangent_on_l_shape():
    from corner_series import route_tangent
    assert np.allclose(route_tangent(L_ROUTE, np.array([0.5, 1.5])), [[1, 0], [0, 1]])


def test_split_along_across_left_positive():
    from corner_series import split_along_across
    along, across = split_along_across(np.array([[1.0, 0], [0, 1.0]]), np.array([[0.1, 0.2], [0.1, 0.2]]))
    assert np.allclose(along, [0.1, 0.2])
    assert np.allclose(across, [0.2, -0.1])


import os  # noqa: E402

import pytest  # noqa: E402


@pytest.mark.skipif(not os.path.isdir(os.path.expanduser("~/Downloads/20261209")), reason="no 12/09 bags")
def test_series_schema(tmp_path):
    import json
    import corner_series
    corner_series.main(out_path=str(tmp_path / "series.json"))
    d = json.load(open(tmp_path / "series.json"))
    assert d["window"] == [0.82, 1.07]
    n = len(d["grid_s"])
    keys = ("run", "t", "x", "y", "cross_mm", "speed", "cmd_along_deg", "cmd_across_deg",
            "state_along_deg", "state_across_deg")
    for src in ("robot", "sim"):
        assert sorted(d[src]) == ["lqr", "mpc", "pid"]
        for tr in d[src].values():
            for k in keys[1:]:
                assert len(tr[k]) == n, (src, k)
    for tr in d["robot"].values():
        assert len(tr["video_t"]) == n
        assert all(b >= a for a, b in zip(tr["video_t"], tr["video_t"][1:]))


def test_crop_box_rounds_odd_size_down_to_even():
    from build_clips import crop_box
    x, y, w, h = crop_box([np.array([[2.2, 5.2], [100.5, 201.5]])])
    assert (x, y, w, h) == (2, 5, 98, 196)


def test_crop_box_clamps_to_image():
    from build_clips import crop_box
    x, y, w, h = crop_box([np.array([[-10.0, -4.0], [300.0, 800.0]])], w=280, h=720)
    assert (x, y) == (0, 0)
    assert x + w <= 280 and y + h <= 720


def test_notes_sit_inside_the_window():
    from corner_series import NOTES
    for notes in NOTES.values():
        for n in notes:
            assert 0 <= n["mm"] <= 250 and n["text"]
