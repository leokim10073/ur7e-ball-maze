"""Project board-frame points into the overhead camera image."""
import cv2
import numpy as np


def _rvec(q):
    x, y, z, w = q
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return cv2.Rodrigues(R)[0]


def board_to_px(pts_board_m, t_cb, q_cb, K, D):
    """N x 2 (z = 0) or N x 3 board points (m) -> N x 2 pixels, given the board pose in the camera frame."""
    pts = np.asarray(pts_board_m, dtype=float)
    if pts.shape[1] == 2:
        pts = np.hstack([pts, np.zeros((len(pts), 1))])
    px, _ = cv2.projectPoints(pts, _rvec(q_cb), np.asarray(t_cb, float), np.asarray(K, float), np.asarray(D, float))
    return px.reshape(-1, 2)
