import os

import numpy as np
import pytest

import bagread
from project import board_to_px

BAG = os.path.expanduser(
    "~/Downloads/20261209/pid_record/L2_run1_20261209_170741/L2_run1_20261209_170741_0.db3")
MARKERS = np.array([[-0.121, 0.179], [0.121, 0.179], [0.121, -0.179], [-0.121, -0.179]])


def test_origin_projects_to_translation():
    K = np.array([[1000.0, 0, 640], [0, 1000, 360], [0, 0, 1]])
    px = board_to_px(np.array([[0.0, 0.0], [0.1, 0.0]]), np.array([0, 0, 1.0]),
                     np.array([0, 0, 0, 1.0]), K, np.zeros(5))
    assert np.allclose(px, [[640, 360], [740, 360]])


def test_rotation_about_z_turns_x_into_y():
    K = np.array([[1000.0, 0, 640], [0, 1000, 360], [0, 0, 1]])
    s = np.sqrt(0.5)
    px = board_to_px(np.array([[0.1, 0.0]]), np.array([0, 0, 1.0]), np.array([0, 0, s, s]), K, np.zeros(5))
    assert np.allclose(px, [[640, 460]])


@pytest.mark.skipif(not os.path.exists(BAG), reason="12/09 bags not on this machine")
def test_real_marker_on_frame():
    _, pose = bagread.read_topic(BAG, "/perception/board_pose")[500]
    _, info = bagread.read_topic(BAG, "/camera/camera_info")[500]
    _, t, q = bagread.parse_pose_stamped(pose)
    _, _, K, D = bagread.parse_camera_info(info)
    px = board_to_px(MARKERS, t, q, K, D)
    assert ((px[:, 0] > 0) & (px[:, 0] < 1280) & (px[:, 1] > 0) & (px[:, 1] < 720)).all()
    d = np.linalg.norm(px[:, None] - px[None], axis=2) + np.eye(4) * 1e9
    assert d.min() > 150
