"""Golden reference data for the C++ ball tracker's parity tests (src/maze_perception_cpp).

Runs the Python perception modules on a few synthetic scenes and the ball filter on a scripted
measurement sequence, and writes everything the C++ stages are compared against:

    case_<name>.png    camera image (saved as BGR; cv::imread gives BGR)
    case_<name>.yml    cv2.FileStorage: camera, marker corners, pose, grid, ball (see CASE_KEYS)
    rect_/cov_/wall_<name>.png   rectified image at ball_resolution(), z = radius; coverage and
                       wall mask as 0/255
    filter_sequence.yml   inputs t, meas (NaN for none) and outputs returned, est

Every stage after detection is computed from the Python pose, so each C++ stage can be tested alone.
Deterministic (fixed seed). Needs OpenCV >= 4.7 (the C++ side is 4.10; 4.5's aruco differs).

Run from the repo root, with src/maze_perception and src/maze_perception/test on PYTHONPATH and the
workspace installed (maze_cad_map):
    python3 src/maze_perception/test/make_golden.py [--out DIR]
"""

import argparse
import dataclasses
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

from conftest import PKG, REPO, board_image_with_ball, board_in_camera
from maze_perception import ball as ball_module
from maze_perception.ball import (LIGHTNESS_MIN, ball_resolution, floor_outline, locate_ball, rectified_coverage,
                                  wall_mask)
from maze_perception.ball_filter import BallFilter
from maze_perception.board_pose import Camera, estimate_board_pose, rectify
from maze_perception.config import load_perception_config
from maze_perception.markers import MarkerDetector
from test_ball import cad_wall_grid

DEFAULT_OUT = REPO / "src" / "maze_perception_cpp" / "test" / "data" / "golden"
MIN_CV = (4, 7)


def sim_camera():
    """The sim's C922 model (conftest.camera): 1280 x 720, 70.42 deg horizontal fov, no distortion."""
    w, h = 1280, 720
    f = (w / 2) / np.tan(np.radians(70.42) / 2)
    return Camera(K=np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]]), D=np.zeros(5), width=w, height=h)


def c922_camera():
    cal = yaml.safe_load((PKG / "config" / "c922_calibration.yaml").read_text())
    return Camera.from_camera_info(cal["camera_matrix"]["data"], cal["distortion_coefficients"]["data"],
                                   cal["image_width"], cal["image_height"])


def clearance(grid, x, y):
    """Distance (m) from (x, y) to the nearest wall cell center of the grid."""
    rows, cols = np.nonzero(grid.cells)
    cx = grid.origin[0] + (cols + 0.5) * grid.resolution
    cy = grid.origin[1] + (rows + 0.5) * grid.resolution
    return float(np.min(np.hypot(cx - x, cy - y)))


DARK_BALL_XY = (-0.05, 0.075)
PARITY_MM = 0.2  # test_ball.cpp's tolerance on the ball's x and y

# name -> camera, tilt, yaw, offset, ball (None: no ball), markers painted out, ball color (default grey)
CASES = {
    "level": dict(cam="sim", tilt=(0, 0), yaw=90, offset=(0, 0), ball=(0.05, -0.075)),
    "tilted": dict(cam="sim", tilt=(5, 0), yaw=75, offset=(0, 0), ball=(-0.0475, 0.1)),
    "wall_corner": dict(cam="sim", tilt=(4, 4), yaw=90, offset=(0.02, -0.01), ball="corner"),
    "distorted": dict(cam="c922", tilt=(0, -5), yaw=90, offset=(0, 0), ball=(0.0725, 0.0925)),
    "no_ball": dict(cam="sim", tilt=(0, 0), yaw=90, offset=(0, 0), ball=None),
    "two_markers": dict(cam="sim", tilt=(0, 0), yaw=90, offset=(0, 0), ball=(0.05, -0.075), drop=(1, 2)),
    # a ball darker than the floor: its lightness score is >= LIGHTNESS_MIN, so find_ball places it
    # by lightness (the branch for the real marble on the C922's MJPEG). Dark green: placed by color
    # instead, it lands more than PARITY_MM away, so the C++ parity test sees a skipped branch.
    "dark_ball": dict(cam="sim", tilt=(0, 0), yaw=90, offset=(0, 0), ball=DARK_BALL_XY, ball_rgb=(40, 90, 40)),
}


def write_case(name, spec, cfg, out, detector, grid):
    camera = sim_camera() if spec["cam"] == "sim" else c922_camera()
    r = cfg.ball.radius
    ball = spec["ball"]
    if ball == "corner":  # touching the outer left and bottom walls
        ball = (cfg.ball.floor[0] + r, cfg.ball.floor[2] + r)
    if ball is not None and name != "wall_corner":  # in free space: a ball radius and a cell from any wall
        assert clearance(grid, *ball) > r + grid.resolution, (name, ball, clearance(grid, *ball))
    R, t = board_in_camera(height=1.0, tilt_deg=spec["tilt"], yaw_deg=spec["yaw"], offset=spec["offset"])
    board = cfg.board
    if "drop" in spec:  # markers painted over with the background: render without them
        board = dataclasses.replace(board, markers={k: v for k, v in board.markers.items() if k not in spec["drop"]})
    render_cfg = dataclasses.replace(cfg, board=board)
    far = (10.0, 10.0)  # a ball outside the image: none drawn
    colors = {"ball_rgb": spec["ball_rgb"]} if "ball_rgb" in spec else {}
    rgb = board_image_with_ball(render_cfg, camera, R, t, ball if ball is not None else far, **colors)

    cv2.imwrite(str(out / f"case_{name}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    fs = cv2.FileStorage(str(out / f"case_{name}.yml"), cv2.FILE_STORAGE_WRITE)
    fs.write("K", camera.K)
    fs.write("D", np.asarray(camera.D, float).reshape(1, -1))
    fs.write("width", camera.width)
    fs.write("height", camera.height)
    keys = ["K", "D", "width", "height"]

    corners = detector.detect(rgb)
    for mid in sorted(corners):
        fs.write(f"corners_{mid}", corners[mid])
        keys.append(f"corners_{mid}")
    pose = estimate_board_pose(corners, cfg.board, camera, cfg.pose)
    fs.write("pose_found", int(pose is not None))
    keys.append("pose_found")
    result = dict(name=name, markers=sorted(corners), pose=pose is not None, ball=None, err_mm=None, lightness=None,
                  by_color_mm=None)

    if pose is not None:
        for key, val in (("R", pose.R), ("t", pose.t.reshape(3, 1)), ("quat", np.array([pose.quaternion()])),
                         ("reprojection_px", pose.reprojection_px)):
            fs.write(key, val)
            keys.append(key)
        rect_s = ball_resolution(cfg.ball, cfg.rectified)
        z = r
        rect = rectify(rgb, pose, camera, rect_s, z)
        cov = rectified_coverage(pose, camera, rect_s, z)
        wmask = wall_mask(pose, camera, grid, cfg.ball, rect_s, z)
        cv2.imwrite(str(out / f"rect_{name}.png"), cv2.cvtColor(rect, cv2.COLOR_RGB2BGR))
        cv2.imwrite(str(out / f"cov_{name}.png"), cov.astype(np.uint8) * 255)
        cv2.imwrite(str(out / f"wall_{name}.png"), wmask.astype(np.uint8) * 255)
        cam = -pose.R.T @ pose.t
        for key, val in (("walls", grid.cells.astype(np.uint8)), ("walls_origin", np.array([grid.origin], float)),
                         ("walls_resolution", grid.resolution), ("rect_px_per_m", rect_s.px_per_m),
                         ("rect_z", z), ("nadir", cam.reshape(1, 3)),
                         ("floor_outline", floor_outline(pose, camera, cfg.ball, z))):
            fs.write(key, val)
            keys.append(key)
        scores = []  # every _score_at locate_ball makes: [0] the score, [1] the lightness score
        score_at = ball_module._score_at
        ball_module._score_at = lambda *a: scores.append(score_at(*a)) or scores[-1]
        try:
            det = locate_ball(rgb, pose, camera, cfg.ball, cfg.rectified, grid)
        finally:
            ball_module._score_at = score_at
        result["lightness"] = scores[1] if len(scores) > 1 else None
        if det is not None:  # where color alone would have placed it
            light_min = ball_module.LIGHTNESS_MIN
            ball_module.LIGHTNESS_MIN = np.inf
            try:
                by_color = locate_ball(rgb, pose, camera, cfg.ball, cfg.rectified, grid)
            finally:
                ball_module.LIGHTNESS_MIN = light_min
            result["by_color_mm"] = 1000 * float(np.hypot(det.x - by_color.x, det.y - by_color.y))
        fs.write("ball_found", int(det is not None))
        keys.append("ball_found")
        if ball is not None:
            fs.write("ball_true", np.array([ball], float))
            keys.append("ball_true")
        if det is not None:
            for key, val in (("ball_x", det.x), ("ball_y", det.y), ("ball_score", det.score),
                             ("ball_pixel", np.array([det.pixel], float))):
                fs.write(key, val)
                keys.append(key)
            result["ball"] = (det.x, det.y, det.score)
            if ball is not None:
                result["err_mm"] = 1000 * float(np.hypot(det.x - ball[0], det.y - ball[1]))
    fs.release()
    return result, keys


def filter_sequence(cfg, out):
    s = cfg.tracking
    dt = 1 / 60
    rng = np.random.default_rng(0)
    t, meas = [], []
    clock = [0.0]

    def frame(m, stamp=None):
        if stamp is None:
            clock[0] += dt
            stamp = clock[0]
        t.append(stamp)
        meas.append((np.nan, np.nan) if m is None else (float(m[0]), float(m[1])))

    def roll(x0, y0, n, start=0):  # 0.3 m/s along +x with 0.4 mm of noise
        for i in range(start, start + n):
            frame((x0 + 0.3 * dt * i + rng.normal(0, 4e-4), y0 + rng.normal(0, 4e-4)))

    for _ in range(3):  # nothing seen yet
        frame(None)
    roll(-0.1, 0.02, 40)  # a start, then steady rolling
    frame(None)  # one missed frame, predicted through
    roll(-0.1, 0.02, 20, start=41)
    here = -0.1 + 0.3 * dt * 60
    frame((here, 0.02 + 0.05))  # a gated jump: 0.05 m off
    roll(-0.1, 0.02, 20, start=62)
    jump_x = -0.1 + 0.3 * dt * 82
    for k in range(s.max_rejects):  # max_rejects jumps in a row: the track restarts there
        frame((jump_x + 0.3 * dt * k, 0.02 + 0.05))
    roll(jump_x + 0.3 * dt * (s.max_rejects - 1), 0.07, 20, start=1)
    for _ in range(int(s.lost_reset / dt) + 10):  # lost for longer than lost_reset: forgotten
        frame(None)
    roll(0.05, -0.05, 20)  # found again: a new track
    frame((0.0, 0.0), stamp=t[-1])  # a repeated stamp: nothing returned
    roll(0.05, -0.05, 5, start=21)

    flt = BallFilter(s)
    returned, est = [], []
    for ti, m in zip(t, meas):
        e = flt.step(ti, None if np.isnan(m[0]) else m)
        returned.append(int(e is not None))
        est.append([0.0] * 9 if e is None else [e.x, e.y, e.vx, e.vy, *e.position_covariance, int(e.tracking_ok)])
    est = np.array(est)
    returned = np.array(returned)
    # the sequence must exercise every path
    ok = est[:, 8]
    assert returned.sum() == len(t) - 1 and returned[-6] == 0, "one repeated stamp"
    n_rej = int(np.sum((returned == 1) & (ok == 0) & (est[:, 0] != 0)))
    assert n_rej >= s.max_rejects, "gated frames (rejected jumps)"
    restart = np.nonzero((np.abs(np.diff(est[:, 1])) > 0.04) & (ok[1:] == 1))[0]
    assert len(restart) >= 1, "a restart at the jumped position"
    gap_start = 3 + 40 + 1 + 20 + 1 + 20 + s.max_rejects + 20
    assert np.all(est[gap_start + int(s.lost_reset / dt) + 2: gap_start + int(s.lost_reset / dt) + 10, :2] == 0), "forgotten"
    assert ok[:3].sum() == 0 and ok[3] == 1

    fs = cv2.FileStorage(str(out / "filter_sequence.yml"), cv2.FILE_STORAGE_WRITE)
    fs.write("t", np.array(t, float).reshape(-1, 1))
    fs.write("meas", np.array(meas, float))
    fs.write("returned", returned.reshape(-1, 1).astype(np.int32))
    fs.write("est", est)
    fs.release()
    return len(t), int(returned.sum()), int(ok.sum())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    out = ap.parse_args().out
    print("OpenCV", cv2.__version__)
    if tuple(int(v) for v in cv2.__version__.split(".")[:2]) < MIN_CV:
        sys.exit(f"OpenCV {cv2.__version__} is too old: the golden files need >= 4.7")
    out.mkdir(parents=True, exist_ok=True)
    cfg = load_perception_config(PKG / "config" / "perception.yaml")
    detector = MarkerDetector(cfg.board.dictionary, ids=cfg.board.markers)
    grid = cad_wall_grid("L1")

    results = {}
    for name, spec in CASES.items():
        res, keys = write_case(name, spec, cfg, out, detector, grid)
        results[name] = res
        b = res["ball"]
        print(f"{name:12s} markers={res['markers']} pose={int(res['pose'])} "
              + ("ball=none" if b is None else f"ball=({b[0]:+.4f}, {b[1]:+.4f}) score={b[2]:.2f}")
              + ("" if res["err_mm"] is None else f" err={res['err_mm']:.3f} mm")
              + ("" if res["lightness"] is None else f" lightness={res['lightness']:.3f}")
              + ("" if res["by_color_mm"] is None else f" by_color={res['by_color_mm']:.3f} mm"))
        print("             keys:", " ".join(keys))
    for name in ("level", "tilted", "wall_corner", "distorted", "dark_ball"):
        r = results[name]
        assert r["pose"] and r["ball"] is not None and r["err_mm"] < 1.0, (name, r)
    for name in ("level", "tilted", "wall_corner", "distorted"):  # placed by color
        assert results[name]["lightness"] < LIGHTNESS_MIN, (name, results[name])
    assert results["dark_ball"]["lightness"] >= LIGHTNESS_MIN, results["dark_ball"]  # placed by lightness
    assert results["dark_ball"]["by_color_mm"] > PARITY_MM, results["dark_ball"]  # and it matters
    assert results["no_ball"]["pose"] and results["no_ball"]["ball"] is None
    assert not results["two_markers"]["pose"], results["two_markers"]
    n, ret, used = filter_sequence(cfg, out)
    print(f"filter_sequence: {n} steps, {ret} returned, {used} measurements used")
    total = sum(f.stat().st_size for f in out.iterdir())
    print(f"{out}: {total / 1e6:.2f} MB")
    assert total < 4e6


if __name__ == "__main__":
    main()
