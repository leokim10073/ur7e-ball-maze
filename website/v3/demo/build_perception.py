"""Demo assets for the "one frame" variants: what perception computes from the home-page frame.

Runs the repo's Python perception (maze_perception: markers -> board pose -> rectified image -> ball) on
website/v3/assets/frame/raw.jpg, offline, with the C922 calibration and the real-board settings. The robot
ran the C++ port of the same steps (maze_perception_cpp); its recorded result is in frame.json, and this
script prints the difference. Also cuts the MuJoCo PID run's samples around the same point of the route.

    python3 website/v3/demo/build_perception.py        (needs numpy, opencv with aruco, pyyaml)
"""
import csv
import json
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "../../.."))
sys.path.insert(0, os.path.join(REPO, "src/maze_perception"))
from maze_perception import ball as B  # noqa: E402
from maze_perception.board_pose import (Camera, board_to_rectified, estimate_board_pose, rectified_coverage,  # noqa: E402
                                         rectify)
from maze_perception.config import load_perception_config  # noqa: E402
from maze_perception.markers import MarkerDetector  # noqa: E402

CFG = os.path.join(REPO, "src/maze_perception/config")
OUT = os.path.join(HERE, "assets")
SIM_RUN = "docs/data/sim_2026-12-10_main/L2/pid/20261210_145258_pid_L2_001"


def wall_grid(level="L2", res=0.0005):
    """WallGrid from the CAD wall boxes in website/data.js (mm), over the 300 mm plate."""
    s = open(os.path.join(REPO, "website/data.js")).read()
    walls = json.loads(s[s.index("{"):s.rindex("}") + 1])["levels"][level]["walls"]
    n = int(round(0.300 / res))
    cells = np.zeros((n, n), bool)
    for x0, y0, _, x1, y1, z1 in walls:
        if z1 <= 0:
            continue
        c0, c1 = [int(round((v / 1000 + 0.150) / res)) for v in (x0, x1)]
        r0, r1 = [int(round((v / 1000 + 0.150) / res)) for v in (y0, y1)]
        cells[max(r0, 0):r1, max(c0, 0):c1] = True
    return B.WallGrid(cells=cells, origin=(-0.150, -0.150), resolution=res), walls


def sim_window(frame):
    """The MuJoCo PID run around the sample closest to the frame's ball position on its first pass."""
    def read(name):
        rows = list(csv.DictReader(open(os.path.join(REPO, SIM_RUN, name))))
        return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    st, tr = read("states.csv"), read("truth.csv")
    series = json.load(open(os.path.join(REPO, "website/v3/assets/corner/series.json")))
    k = int(np.argmin(np.abs(np.array(series["grid_s"]) - frame["s"])))
    sim = series["sim"]["pid"]  # x, y in mm
    i = int(np.argmin(np.hypot(st["x"] * 1000 - sim["x"][k], st["y"] * 1000 - sim["y"][k])))
    assert np.hypot(st["x"][i] * 1000 - sim["x"][k], st["y"][i] * 1000 - sim["y"][k]) < 3.0, "sim sample mismatch"
    j = int(np.argmin(np.abs(tr["t"] - st["stamp"][i])))
    near = np.abs(st["stamp"] - st["stamp"][i]) <= 1.0
    deg = lambda v: [round(float(np.degrees(a)), 3) for a in v]  # noqa: E731
    return {
        "run": os.path.basename(SIM_RUN), "t": round(float(st["stamp"][i] - st["stamp"][0]), 3),
        "ball": {q: round(float(st[q][i]), 4) for q in ("x", "y", "vx", "vy")},
        "truth": {"x": round(float(tr["x"][j]), 4), "y": round(float(tr["y"][j]), 4),
                  "dt_ms": round(float(tr["t"][j] - st["stamp"][i]) * 1000, 1)},
        "cmd_deg": deg([st["tilt_cmd_x"][i], st["tilt_cmd_y"][i]]),
        "state_deg": deg([st["tilt_state_x"][i], st["tilt_state_y"][i]]),
        "track_mm": [[round(float(x) * 1000, 1), round(float(y) * 1000, 1)]
                     for x, y in zip(st["x"][:i + 1:2], st["y"][:i + 1:2])],
        "lag": {"t": [round(float(v), 3) for v in st["stamp"][near] - st["stamp"][i]],
                "cmd_x": deg(st["tilt_cmd_x"][near]), "cmd_y": deg(st["tilt_cmd_y"][near]),
                "state_x": deg(st["tilt_state_x"][near]), "state_y": deg(st["tilt_state_y"][near])},
    }


def main():
    os.makedirs(OUT, exist_ok=True)
    frame = json.load(open(os.path.join(REPO, "website/v3/assets/frame/frame.json")))
    cfg = load_perception_config(os.path.join(CFG, "perception_real.yaml"))
    cal = yaml.safe_load(open(os.path.join(CFG, "c922_calibration.yaml")))
    cam = Camera.from_camera_info(cal["camera_matrix"]["data"], cal["distortion_coefficients"]["data"],
                                  cal["image_width"], cal["image_height"])
    rgb = cv2.cvtColor(cv2.imread(os.path.join(REPO, "website/v3/assets/frame/raw.jpg")), cv2.COLOR_BGR2RGB)

    corners = MarkerDetector(cfg.board.dictionary, cfg.board.markers).detect(rgb)
    pose = estimate_board_pose(corners, cfg.board, cam, cfg.pose)
    assert pose is not None, "no board pose"
    walls, wall_boxes = wall_grid()
    det = B.locate_ball(rgb, pose, cam, cfg.ball, cfg.rectified, walls)
    assert det is not None, "no ball"

    # the image the ball finder works on, and its "not floor" map (the same calls find_ball makes)
    z = cfg.ball.radius
    rs = B.ball_resolution(cfg.ball, cfg.rectified)
    rect = rectify(rgb, pose, cam, rs, z)
    valid = rectified_coverage(pose, cam, rs, z)
    h, w = rect.shape[:2]
    poly = board_to_rectified(B.floor_outline(pose, cam, cfg.ball, z), rs)
    area = cv2.fillConvexPoly(np.zeros((h, w), np.uint8), np.round(poly * 16).astype(np.int32), 1,
                              lineType=cv2.LINE_8, shift=4).astype(bool) & valid
    wmask = B.wall_mask(pose, cam, walls, cfg.ball, rs, z)
    area &= ~wmask
    smooth = cv2.GaussianBlur(np.ascontiguousarray(rect), (0, 0), B.SMOOTH * rs.px_per_m / 1000)
    dist = B._not_floor(smooth, area, cfg.ball.not_floor, B._floor_model(smooth, area))
    score = np.zeros((h, w, 3), np.uint8)
    score[...] = (np.clip(dist, 0, 1) * 255).astype(np.uint8)[..., None]
    score[~area] = (58, 78, 110)  # left out of the search: walls, outside the floor
    up = 2
    big = lambda im, interp: cv2.resize(im, (w * up, h * up), interpolation=interp)  # noqa: E731
    cv2.imwrite(os.path.join(OUT, "rect.jpg"), cv2.cvtColor(big(rect, cv2.INTER_CUBIC), cv2.COLOR_RGB2BGR),
                [cv2.IMWRITE_JPEG_QUALITY, 88])
    cv2.imwrite(os.path.join(OUT, "notfloor.png"), cv2.cvtColor(big(score, cv2.INTER_NEAREST), cv2.COLOR_RGB2BGR))

    cam_b = -pose.R.T @ pose.t
    tilt = np.degrees(np.arccos(np.clip(-(pose.R[:, 2] @ np.array([0, 0, 1.0])), -1, 1)))
    rec = frame["ball"]
    recorded_markers = np.array(frame["markers_px"])
    mine = pose.board_to_pixel(np.array([cfg.board.markers[i] for i in sorted(cfg.board.markers)]), cam)
    out = {
        "source": "maze_perception (Python) run offline on assets/frame/raw.jpg; the robot ran the C++ port",
        "markers": {str(i): np.round(c, 1).tolist() for i, c in sorted(corners.items())},
        "reprojection_px": round(pose.reprojection_px, 2),
        "camera_height_m": round(float(cam_b[2]), 3),
        "board_tilt_to_camera_deg": round(float(tilt), 2),
        "outline_px": np.round(pose.board_to_pixel(
            np.array([[-.15, .15, 0], [.15, .15, 0], [.15, -.15, 0], [-.15, -.15, 0]]), cam), 1).tolist(),
        "rect": {"px_per_mm": rs.px_per_m / 1000 * up, "size": [w * up, h * up], "z_mm": z * 1000,
                 "search_px_per_mm": rs.px_per_m / 1000, "x_range_mm": [v * 1000 for v in rs.x_range],
                 "y_range_mm": [v * 1000 for v in rs.y_range]},
        "ball": {"x": round(det.x, 4), "y": round(det.y, 4), "score": round(det.score, 2),
                 "rect_px": [round(det.pixel[0] * up + (up - 1) / 2, 1), round(det.pixel[1] * up + (up - 1) / 2, 1)],
                 "radius_px": cfg.ball.radius * rs.px_per_m * up,
                 "image_px": np.round(pose.board_to_pixel(np.array([[det.x, det.y, z]]), cam)[0], 1).tolist()},
        "recorded_ball": {"x": rec["x"], "y": rec["y"]},
        "ball_minus_recorded_mm": round(float(np.hypot(det.x - rec["x"], det.y - rec["y"])) * 1000, 2),
        "markers_minus_recorded_px": round(float(np.max(np.linalg.norm(mine - recorded_markers, axis=1))), 2),
        "settings": {"min_score": cfg.ball.min_score, "not_floor": cfg.ball.not_floor,
                     "min_markers": cfg.pose.min_markers, "max_reprojection_px": cfg.pose.max_reprojection_px},
        "walls_mm": wall_boxes,
        "sim": sim_window(frame),
    }
    json.dump(out, open(os.path.join(OUT, "perception.json"), "w"))
    print({k: out[k] for k in ("reprojection_px", "camera_height_m", "board_tilt_to_camera_deg", "ball",
                               "recorded_ball", "ball_minus_recorded_mm", "markers_minus_recorded_px")})
    print("sim", {k: out["sim"][k] for k in ("run", "t", "ball", "truth", "cmd_deg", "state_deg")})


if __name__ == "__main__":
    main()
