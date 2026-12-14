import os
import sys

import pytest

sys.path.insert(
    0,
    os.path.join(os.path.dirname(__file__), "..", "scripts", "stage5_figs"),
)
import compare_extract as ce  # noqa: E402


def _make(tmp_path, bag_name, run_name, ctrl="pid"):
    bag_root = tmp_path / "bag"
    data_root = tmp_path / "data"
    if bag_name:
        (bag_root / f"{ctrl}_record" / bag_name).mkdir(parents=True)
    if run_name:
        (data_root / f"{ctrl}_record" / run_name).mkdir(parents=True)
    bag_root.mkdir(exist_ok=True)
    data_root.mkdir(exist_ok=True)
    return bag_root, data_root


def test_match_pairs_by_controller_level_and_number(tmp_path):
    bag_root, data_root = _make(
        tmp_path, "L2_run1_20261209_170741",
        "20261209_170757_robot_pid_record_L2_1")
    runs = ce.match_runs(str(bag_root), str(data_root))
    assert [(r["ctrl"], r["level"], r["n"]) for r in runs] == [("pid", "L2", 1)]
    assert runs[0]["bag"].endswith("L2_run1_20261209_170741")
    assert runs[0]["run"].endswith("robot_pid_record_L2_1")


def test_match_refuses_far_times(tmp_path):
    bag_root, data_root = _make(
        tmp_path, "L2_run1_20261209_170741",
        "20261209_170957_robot_pid_record_L2_1")
    with pytest.raises(ValueError, match="pid L2 1"):
        ce.match_runs(str(bag_root), str(data_root))


def test_match_refuses_a_bag_without_a_run(tmp_path):
    bag_root, data_root = _make(tmp_path, "L2_run1_20261209_170741", None)
    with pytest.raises(ValueError, match="no run folder"):
        ce.match_runs(str(bag_root), str(data_root))


def test_match_refuses_a_run_without_a_bag(tmp_path):
    bag_root, data_root = _make(
        tmp_path, None, "20261209_170757_robot_pid_record_L2_1")
    with pytest.raises(ValueError, match="no bag"):
        ce.match_runs(str(bag_root), str(data_root))


def _line(n, length=1.0, dy=0.0):
    return [(length * i / (n - 1), dy) for i in range(n)]


def test_route_gap_ignores_start_offset_and_point_count():
    route = _line(241)
    # 8 mm off only in the first 10 mm, different point count
    path = [(x, 0.008 * max(0.0, 1 - x / 0.01)) for x, _ in _line(243)]
    assert ce.route_gap(path, route) < 0.001


def test_route_gap_sees_a_shift_along_the_whole_path():
    route = _line(241)
    path = _line(243, dy=0.008)
    assert ce.route_gap(path, route) == pytest.approx(0.008, abs=1e-6)


def test_start_offset_is_first_point_distance():
    assert ce.start_offset([(0.003, 0.004)], [(0.0, 0.0)]) == pytest.approx(0.005)
