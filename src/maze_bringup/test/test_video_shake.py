"""video_shake: the board edge's vertical motion in a side video, and its spectrum."""
import math

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from maze_bringup.video_shake import edge_track, tag_shake, video_shake  # noqa: E402


def _video(path, hz=6.0, amp_px=3.0, fps=60.0, seconds=4.0, size=(320, 240)):
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    for i in range(int(fps * seconds)):
        img = np.full((size[1], size[0], 3), 40, np.uint8)
        y = int(round(120 + amp_px * math.sin(2 * math.pi * hz * i / fps)))
        img[y:y + 20, 60:260] = 220  # a bright bar: the board's front edge at row y
        w.write(img)
    w.release()
    return path


def test_edge_track_follows_the_bar(tmp_path):
    t, y = edge_track(_video(tmp_path / "v.mp4"), roi=(100, 80, 120, 80))
    assert len(t) == 240
    assert np.ptp(y) == pytest.approx(6.0, abs=1.5)


def test_video_shake_finds_6hz(tmp_path):
    r = video_shake(_video(tmp_path / "v.mp4"), roi=(100, 80, 120, 80))
    assert r["peak_hz"] == pytest.approx(6.0, abs=0.3)
    assert r["M_px2"] > 10 * r["H_px2"]


def _shaky_camera_video(path, fps=60.0, seconds=4.0, size=(320, 240)):
    # the whole picture moves 3 px at 6 Hz (camera shake); the bar (board) sits still on it
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    for i in range(int(fps * seconds)):
        d = int(round(3 * math.sin(2 * math.pi * 6 * i / fps)))
        img = np.full((size[1], size[0], 3), 40, np.uint8)
        img[120 + d:140 + d, 60:260] = 220   # board
        img[30 + d:50 + d, 20:80] = 200      # a wall feature
        w.write(img)
    w.release()
    return path


def test_video_shake_ref_removes_camera_shake(tmp_path):
    v = _shaky_camera_video(tmp_path / "c.mp4")
    raw = video_shake(v, roi=(100, 80, 120, 80))
    rel = video_shake(v, roi=(100, 80, 120, 80), ref=(30, 10, 40, 60))
    assert rel["M_px2"] < 0.1 * raw["M_px2"]


def _tag_video(path, hz=6.0, amp_px=2.0, fps=60.0, seconds=4.0, size=(480, 320)):
    # tag 3 moves amp_px at hz (vertically); tag 7 sits still
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    gen = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    t3, t7 = (gen(d, i, 80) for i in (3, 7))
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    for i in range(int(fps * seconds)):
        img = np.full((size[1], size[0]), 255, np.uint8)
        y = 100 + amp_px * math.sin(2 * math.pi * hz * i / fps)
        m = np.float32([[1, 0, 60], [0, 1, y]])
        img = np.minimum(img, cv2.warpAffine(cv2.copyMakeBorder(t3, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255), m,
                                             size, borderValue=255))
        img[100:180, 320:400] = t7
        w.write(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    w.release()
    return path


def test_tag_shake_sees_the_moving_tag_only(tmp_path):
    rows = {r["tag"]: r for r in tag_shake(_tag_video(tmp_path / "t.mp4"))}
    assert set(rows) == {3, 7}
    assert rows[3]["seen"] > 0.95
    assert rows[3]["peak_hz"] == pytest.approx(6.0, abs=0.3)
    assert rows[3]["M_px2"] > 100 * rows[7]["M_px2"]
