"""P6 lab kit without the lab: p6_check's arithmetic, the camera config files, the scripts' syntax."""

import dataclasses
import shutil
import subprocess

import cv2
import numpy as np
import pytest
import yaml

from conftest import PKG, REPO, board_in_camera, render_board
from maze_perception.board_pose import BoardPose
from maze_perception.markers import MarkerDetector
from maze_perception.p6_check import (GAP_MAX, cad_wall_rects, calibration_rms, check_spots, corner_spots, draw_spots,
                                      frame_stats, latency_stats, marker_layout, noise_stats, overlay_image)

R = 0.0125  # the 25 mm marble (#19)


def test_frame_stats():
    t = list(np.arange(120) / 60.0)
    t[60:] = [x + 0.25 for x in t[60:]]  # one 0.27 s stall
    s = frame_stats(t)
    assert s["frames"] == 120 and s["gaps_over"] == 1
    assert s["gap_median"] == pytest.approx(1 / 60) and s["gap_max"] == pytest.approx(1 / 60 + 0.25)
    assert frame_stats([1.0]) == {"frames": 1.0}
    assert GAP_MAX == 0.2  # #45: count gaps over 0.2 s


def test_latency_stats():
    s = latency_stats([0.010, 0.012, 0.011, 0.060])
    assert s["latency_median"] == pytest.approx(0.0115) and s["latency_max"] == 0.060
    assert latency_stats([]) == {}


@pytest.fixture(scope="module")
def walls():
    cad = REPO / "maze_CAD" / "scripts"
    if not cad.exists():
        pytest.skip("maze_CAD/scripts not in this checkout")
    pytest.importorskip("maze_cad_map")
    return cad_wall_rects(cad, "L1")


def test_corner_spots_touch_two_walls_and_no_more(walls):
    def gap(x, y, r):
        x0, x1, y0, y1 = r
        return np.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))

    spots = corner_spots(walls, R)
    assert len(spots) >= 5
    for x, y in spots:
        gaps = sorted(gap(x, y, w) for w in walls)
        assert gaps[0] == pytest.approx(R, abs=1e-6) and gaps[1] == pytest.approx(R, abs=1e-6)  # two walls
        assert all(g >= R - 1e-6 for g in gaps)  # clear of every wall


def test_five_test_spots(walls, cfg):
    named = check_spots(corner_spots(walls, R))
    assert [n for n, _ in named][:4] == ["top-left (-x, +y)", "top-right (+x, +y)", "bottom-right (+x, -y)",
                                         "bottom-left (-x, -y)"]
    # the maze's corners: a ball radius inside the outer walls' inner faces (ball.floor)
    c = cfg.ball.floor[1] - R
    np.testing.assert_allclose([p for _, p in named[:4]], [(-c, c), (c, c), (c, -c), (-c, -c)], atol=1e-6)
    assert np.hypot(*named[4][1]) < 0.06  # the middle one
    assert len({p for _, p in named}) == 5


def test_spot_map(walls, tmp_path):
    named = check_spots(corner_spots(walls, R))
    draw_spots(walls, named, tmp_path / "spots.png")
    assert (tmp_path / "spots.png").stat().st_size > 1000


def test_c922_config_matches_the_sim_camera():
    params = yaml.safe_load((PKG / "config" / "c922.yaml").read_text())["/**"]["ros__parameters"]
    assert (params["image_width"], params["image_height"], params["framerate"]) == (1280, 720, 60.0)
    assert params["frame_id"] == "camera_optical_frame" and params["pixel_format"] == "mjpeg2rgb"
    info = yaml.safe_load((PKG / "config" / "c922_nominal.yaml").read_text())
    assert (info["image_width"], info["image_height"]) == (1280, 720)
    K = np.array(info["camera_matrix"]["data"]).reshape(3, 3)
    sim = REPO / "src" / "maze_sim_description" / "config" / "sim.yaml"
    if sim.exists():
        hfov = yaml.safe_load(sim.read_text())["camera"]["hfov_deg"]
        assert K[0, 0] == pytest.approx(640 / np.tan(np.radians(hfov) / 2), rel=1e-4)
    P = np.array(info["projection_matrix"]["data"]).reshape(3, 4)
    np.testing.assert_allclose(P[:, :3], K)


def test_c922_calibration_is_usable():
    # The launch files' default camera_info: usb_cam's camera_info_manager needs these keys, the
    # name it checks, and the image size it streams; the intrinsics must be a C922's at 720p.
    info = yaml.safe_load((PKG / "config" / "c922_calibration.yaml").read_text())
    assert info["camera_name"] == "c922" and (info["image_width"], info["image_height"]) == (1280, 720)
    assert info["distortion_model"] == "plumb_bob" and len(info["distortion_coefficients"]["data"]) == 5
    K = np.array(info["camera_matrix"]["data"]).reshape(3, 3)
    assert 850 < K[0, 0] < 1050 and K[1, 1] == pytest.approx(K[0, 0], rel=0.01)
    assert abs(K[0, 2] - 640) < 60 and abs(K[1, 2] - 360) < 60
    assert np.array(info["projection_matrix"]["data"]).shape == (12,)
    for launch in ("camera.launch.py", "real.launch.py"):
        assert "config/c922_calibration.yaml" in (PKG / "launch" / launch).read_text()


def test_launch_files_compile():
    for f in (PKG / "launch").glob("*.launch.py"):
        compile(f.read_text(), str(f), "exec")


@pytest.mark.skipif(shutil.which("bash") is None, reason="no bash")
@pytest.mark.parametrize("script", ["c922_setup.sh", "preflight.sh", "record.sh"])
def test_script_syntax(script):
    path = PKG / "scripts" / script
    assert path.read_text().startswith("#!/usr/bin/env bash")
    subprocess.run(["bash", "-n", str(path)], check=True)


def test_noise_stats():
    rng = np.random.default_rng(0)
    xy = rng.normal([0.05, -0.02], 0.0003, (300, 2))
    v = rng.normal(0, 0.01, (300, 2))
    ns = noise_stats(np.column_stack([xy, v]))
    assert ns["frames"] == 300
    assert ns["std_x"] == pytest.approx(0.0003, rel=0.15) and ns["std_y"] == pytest.approx(0.0003, rel=0.15)
    assert ns["speed_rms"] == pytest.approx(np.sqrt(2) * 0.01, rel=0.15)
    assert noise_stats([]) == {"frames": 0.0}


def _corners(cfg, camera, board_cfg=None, **pose):
    R, t = board_in_camera(**pose)
    return MarkerDetector(cfg.board.dictionary, cfg.board.markers).detect(render_board(board_cfg or cfg, camera, R, t))


def test_marker_layout_on_a_good_board(cfg, camera):
    lay = marker_layout(_corners(cfg, camera, tilt_deg=(3, -2)), cfg.board, camera)
    assert lay["ids"] == [0, 1, 2, 3] and lay["fit_px"] < 1.0
    assert lay["printed_size"] == pytest.approx(cfg.board.marker_size, rel=0.02)
    assert all(np.hypot(*o) < 1.0 for o in lay["offset_mm"].values())
    assert all(abs(r) < 2.0 for r in lay["rotation_deg"].values())


def test_marker_layout_finds_stickers_printed_at_another_size(cfg, camera):
    # stickers printed at 40 mm on a board configured for 36 (and the other way round): the sweep
    # names the printed size
    for printed in (0.040, 0.032):
        other = dataclasses.replace(cfg, board=dataclasses.replace(cfg.board, marker_size=printed))
        lay = marker_layout(_corners(cfg, camera, board_cfg=other), cfg.board, camera)
        assert lay["printed_size"] == pytest.approx(printed, abs=0.0008)


def test_marker_layout_finds_a_moved_sticker(cfg, camera):
    corners = _corners(cfg, camera)
    corners[1] = corners[1] + (corners[1][1] - corners[1][0]) * (0.008 / cfg.board.marker_size)  # 8 mm along its top
    lay = marker_layout(corners, cfg.board, camera)
    assert np.hypot(*lay["offset_mm"][1]) == pytest.approx(8.0, abs=1.0)
    assert all(np.hypot(*lay["offset_mm"][i]) < 2.0 for i in (0, 2, 3))


def test_marker_layout_finds_a_turned_sticker(cfg, camera):
    corners = _corners(cfg, camera)
    corners[3] = np.roll(corners[3], 1, axis=0)  # stuck on a quarter turn
    lay = marker_layout(corners, cfg.board, camera)
    assert abs(lay["rotation_deg"][3]) == pytest.approx(90.0, abs=3.0)
    assert all(abs(lay["rotation_deg"][i]) < 3.0 for i in (0, 1, 2))


def test_marker_layout_needs_three_markers(cfg, camera):
    corners = _corners(cfg, camera)
    assert "fit_px" not in marker_layout({i: corners[i] for i in (0, 2)}, cfg.board, camera)


def _checkerboard_views(camera, cols=7, rows=6, square=0.025):
    """Synthetic grayscale views of a checkerboard from several poses, through `camera`."""
    sq_px = 40
    board = np.full(((rows + 3) * sq_px, (cols + 3) * sq_px), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                board[(r + 1) * sq_px:(r + 2) * sq_px, (c + 1) * sq_px:(c + 2) * sq_px] = 0
    h_px, w_px = board.shape
    s = square / sq_px  # m per board pixel; inner corner (0, 0) at board pixel (2, 2) * sq_px
    o = 2 * sq_px * s
    obj = np.array([[-o, -o, 0], [w_px * s - o, -o, 0], [w_px * s - o, h_px * s - o, 0], [-o, h_px * s - o, 0]])
    views = []
    for rx, ry, tx, ty, tz in [(0, 0, -0.1, -0.08, 0.6), (20, 0, 0.0, -0.08, 0.7), (0, 25, -0.15, -0.05, 0.6),
                               (-15, 15, -0.05, -0.1, 0.8), (10, -20, -0.2, 0.0, 0.7), (-20, -10, 0.05, -0.1, 0.65)]:
        rvec = cv2.Rodrigues(cv2.Rodrigues(np.radians([rx, 0, 0]))[0] @ cv2.Rodrigues(np.radians([0, ry, 0]))[0])[0]
        dst, _ = cv2.projectPoints(obj, rvec, np.array([tx, ty, tz]), camera.K, camera.D)
        src = np.float32([[0, 0], [w_px, 0], [w_px, h_px], [0, h_px]])
        H = cv2.getPerspectiveTransform(src, dst.reshape(4, 2).astype(np.float32))
        views.append(cv2.warpPerspective(board, H, (camera.width, camera.height), borderValue=128))
    return views


def test_calibration_rms_on_synthetic_views(camera):
    res = calibration_rms(_checkerboard_views(camera), 7, 6, 0.025)
    assert res["samples"] == 6 and res["rms"] < 0.3
    assert res["K"][0, 0] == pytest.approx(camera.K[0, 0], rel=0.03)
    assert calibration_rms(_checkerboard_views(camera)[:1], 9, 6, 0.025)["samples"] == 0  # wrong --size


def test_overlay_image(cfg, camera):
    R, t = board_in_camera()
    rgb = np.repeat(render_board(cfg, camera, R, t)[..., None], 3, axis=2)
    pose = BoardPose(R=R, t=t, marker_ids=(0, 1, 2, 3), reprojection_px=0.0)
    walls = [(-0.15, 0.15, 0.141, 0.15)]
    plain = overlay_image(rgb, pose, camera, cfg, walls)
    w, h = cfg.rectified.size
    assert plain.shape == (h, w, 3)
    det = type("D", (), {"x": 0.0, "y": 0.0, "score": 0.9})()
    marked = overlay_image(rgb, pose, camera, cfg, walls, det)
    assert (marked[h // 2 - 30:h // 2 + 30, w // 2 - 30:w // 2 + 30, 1] == 255).any()  # the green circle
    assert (plain[:20, w // 2, 2] > 200).any()  # the red wall outline at the top
