"""Ball speed with and without the Kalman filter, on the recorded robot run the home-page frame is from.

For the Perception chapter's "why a filter" figure. Reads the camera images of one bag (rosbag2 sqlite,
CompressedImage), runs the repo's Python perception on every frame (markers -> board pose -> ball), and
gives the ball's speed two ways: the plain difference of consecutive detections, and the velocity of the
repo's Kalman filter (ball_filter.py, real-board settings) fed the same detections.

    python3 website/v3/demo/build_filter.py <bag.db3>      (needs numpy, opencv with aruco, pyyaml)
"""
import json
import os
import sqlite3
import struct
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "../../.."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "src/maze_perception"))
from build_perception import CFG, wall_grid  # noqa: E402
from maze_perception import ball as B  # noqa: E402
from maze_perception.ball_filter import BallFilter  # noqa: E402
from maze_perception.board_pose import Camera, estimate_board_pose  # noqa: E402
from maze_perception.config import load_perception_config  # noqa: E402
from maze_perception.markers import MarkerDetector  # noqa: E402


def images(db3):
    """(stamp s, RGB image) of every /camera/image_raw/compressed message, in order."""
    con = sqlite3.connect("file:" + db3 + "?mode=ro", uri=True)
    tid, = con.execute("select id from topics where name='/camera/image_raw/compressed'").fetchone()
    for data, in con.execute("select data from messages where topic_id=? order by timestamp", (tid,)):
        sec, nsec = struct.unpack_from("<iI", data, 4)  # CDR header, then std_msgs/Header.stamp
        jpg = np.frombuffer(data, np.uint8, offset=bytes(data).index(b"\xff\xd8"))
        yield sec + nsec * 1e-9, cv2.cvtColor(cv2.imdecode(jpg, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)


def main(db3):
    cfg = load_perception_config(os.path.join(CFG, "perception_real.yaml"))
    cal = yaml.safe_load(open(os.path.join(CFG, "c922_calibration.yaml")))
    cam = Camera.from_camera_info(cal["camera_matrix"]["data"], cal["distortion_coefficients"]["data"],
                                  cal["image_width"], cal["image_height"])
    detector = MarkerDetector(cfg.board.dictionary, cfg.board.markers)
    walls, _ = wall_grid("L2")
    kf = BallFilter(cfg.tracking)
    t, raw, est = [], [], []
    for stamp, rgb in images(db3):
        pose = estimate_board_pose(detector.detect(rgb), cfg.board, cam, cfg.pose)
        det = B.locate_ball(rgb, pose, cam, cfg.ball, cfg.rectified, walls) if pose is not None else None
        e = kf.step(stamp, (det.x, det.y) if det is not None else None)
        t.append(stamp)
        raw.append((det.x, det.y) if det is not None else (np.nan, np.nan))
        est.append((e.vx, e.vy) if e is not None else (np.nan, np.nan))
    t, raw, est = np.array(t) - t[0], np.array(raw), np.array(est)
    dt = np.diff(t)
    diff = np.diff(raw, axis=0) / dt[:, None]  # velocity from two consecutive detections
    r3 = lambda a: [None if np.isnan(v) else round(float(v), 4) for v in a]  # noqa: E731
    ok = ~np.isnan(diff[:, 0]) & ~np.isnan(est[1:, 0])
    out = {"source": "maze_perception (Python) and ball_filter.py on every image of " + os.path.basename(db3),
           "frames": len(t), "ball_found": int((~np.isnan(raw[:, 0])).sum()), "dt_median_ms": round(float(np.median(dt)) * 1000, 2),
           "t": [round(float(v), 4) for v in t[1:]],
           "diff_speed": r3(np.hypot(diff[:, 0], diff[:, 1])), "kf_speed": r3(np.hypot(est[1:, 0], est[1:, 1])),
           "diff_vx": r3(diff[:, 0]), "kf_vx": r3(est[1:, 0]),
           "step_to_step_rms": {"diff": round(float(np.sqrt(np.nanmean(np.diff(diff[ok, 0]) ** 2))), 4),
                                "kf": round(float(np.sqrt(np.nanmean(np.diff(est[1:][ok, 0]) ** 2))), 4)}}
    json.dump(out, open(os.path.join(HERE, "assets", "filter.json"), "w"))
    print({k: out[k] for k in ("frames", "ball_found", "dt_median_ms", "step_to_step_rms")})


if __name__ == "__main__":
    main(sys.argv[1])
