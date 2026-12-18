"""What the board pose looks like from three markers and from two, on the home-page frame.

For the Perception chapter's "why at least three markers" figure. Runs the repo's marker detector on
website/v3/assets/frame/raw.jpg and fits the board to the three markers it finds, then to each pair of
them. A planar fit (OpenCV IPPE) always has two candidate poses; with few, small markers the camera can
hardly tell them apart. For each fit this writes both candidates' reprojection error, how far their
tilt is from the three-marker pose, and the 300 mm plate outline they imply in the image.

    python3 website/v3/demo/build_markers.py        (needs numpy, opencv with aruco, pyyaml)
"""
import itertools
import json
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "../../.."))
sys.path.insert(0, os.path.join(REPO, "src/maze_perception"))
from maze_perception.board_pose import Camera  # noqa: E402
from maze_perception.config import load_perception_config  # noqa: E402
from maze_perception.markers import MarkerDetector  # noqa: E402

CFG = os.path.join(REPO, "src/maze_perception/config")
BALL_PX = (619.7, 476.2)  # the ball in this frame (assets/frame/perception.json)
PLATE = np.array([[-.15, -.15, 0], [.15, -.15, 0], [.15, .15, 0], [-.15, .15, 0]], float)


def fits(ids, corners, board, cam):
    obj = np.vstack([board.marker_corners(i) for i in ids])
    img = np.vstack([np.asarray(corners[i], float).reshape(4, 2) for i in ids])
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, cam.K, cam.D, flags=cv2.SOLVEPNP_IPPE)
    out = []
    for rvec, tvec in zip(rvecs, tvecs):
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, cam.K, cam.D, rvec, tvec)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, cam.K, cam.D)
        err = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        out.append((cv2.Rodrigues(rvec)[0], tvec.ravel(), float(err.max()), float(np.sqrt((err ** 2).mean())), rvec, tvec))
    return out


def main():
    cfg = load_perception_config(os.path.join(CFG, "perception_real.yaml"))
    cal = yaml.safe_load(open(os.path.join(CFG, "c922_calibration.yaml")))
    cam = Camera.from_camera_info(cal["camera_matrix"]["data"], cal["distortion_coefficients"]["data"],
                                  cal["image_width"], cal["image_height"])
    rgb = cv2.cvtColor(cv2.imread(os.path.join(REPO, "website/v3/assets/frame/raw.jpg")), cv2.COLOR_BGR2RGB)
    corners = MarkerDetector(cfg.board.dictionary, cfg.board.markers).detect(rgb)
    ids = tuple(sorted(corners))
    ref = min(fits(ids, corners, cfg.board, cam), key=lambda f: f[2])

    und = cv2.undistortPoints(np.array([[BALL_PX]], float), cam.K, cam.D).reshape(2)

    def on_board(_px, R, t, z=0.0125):
        """Board (x, y) of the point at height z whose image is the ball's pixel."""
        ray = np.array([und[0], und[1], 1.0])
        n = R[:, 2]
        s_ = (n @ t + z) / (n @ ray)
        return ((ray * s_ - t) @ R)[:2]

    def describe(f):
        R, t, emax, erms, rvec, tvec = f
        tilt = float(np.degrees(np.arccos(np.clip(R[:, 2] @ ref[0][:, 2], -1, 1))))
        # where this fit puts the ball seen at BALL_PX, against where the three-marker pose puts it, mm
        ball = float(np.linalg.norm(on_board(BALL_PX, R, t) - on_board(BALL_PX, ref[0], ref[1])) * 1000)
        px, _ = cv2.projectPoints(PLATE, rvec, tvec, cam.K, cam.D)
        return {"reproj_max_px": round(emax, 2), "reproj_rms_px": round(erms, 2), "tilt_from_ref_deg": round(tilt, 2),
                "ball_offset_mm": round(ball, 1),
                "outline_px": [[round(float(a), 1), round(float(b), 1)] for a, b in px.reshape(-1, 2)]}

    out = {"source": "maze_perception marker detector + OpenCV IPPE on assets/frame/raw.jpg", "detected": list(ids),
           "markers_px": {str(i): np.round(np.asarray(corners[i]).reshape(4, 2), 1).tolist() for i in ids},
           "three": [describe(f) for f in sorted(fits(ids, corners, cfg.board, cam), key=lambda f: f[2])],
           "pairs": {"%d-%d" % p: [describe(f) for f in sorted(fits(p, corners, cfg.board, cam), key=lambda f: f[2])]
                     for p in itertools.combinations(ids, 2)}}
    json.dump(out, open(os.path.join(HERE, "assets", "markers.json"), "w"), indent=1)
    for k, v in [("three", out["three"])] + list(out["pairs"].items()):
        print(k, [(c["reproj_max_px"], c["tilt_from_ref_deg"], c["ball_offset_mm"]) for c in v])


if __name__ == "__main__":
    main()
