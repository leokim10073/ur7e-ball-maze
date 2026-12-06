"""P6 checks on the real camera (#45, docs/perception_lab.md), against ball_tracker as it runs.

    ros2 run maze_perception p6_check stream [--seconds 120]
        Frame rate and drop-outs (camera_info stamps), board found, ball tracked, capture-to-receive
        latency of /ball/state. Pass: >= 55 fps, no gap > 0.2 s, latency <= 50 ms, and with the ball
        rolled by hand, tracking_ok >= 98%.
    ros2 run maze_perception p6_check spots [--radius 0.0125] [--level L1]
        The ball pushed into five corners of the maze, where two walls fix its center to within a
        fraction of a mm: the four corners of the maze and the wall corner nearest the middle. Each
        is averaged over 2 s of /ball/state. Pass: within 3 mm. Writes p6_spots.png, a map of where
        the corners are.

    ros2 run maze_perception p6_check layout [--config perception_real.yaml]
        One frame: the board fit's worst corner (ball_tracker drops the board above
        pose.max_reprojection_px), the marker size the detected corners fit best (off board.marker_size:
        stickers printed at another size, or corners biased, e.g. a clipped white quiet zone), and
        each marker's center offset and turn on the board.
    ros2 run maze_perception p6_check overlay [--level L1] [--out p6_overlay.png]
        One frame, rectified top-down and brightened, with the CAD walls drawn on it and the ball the
        finder picks (or none): do the real walls sit on the CAD's, and is the ball what it found?
    ros2 run maze_perception p6_check noise [--seconds 10]
        The ball still in a corner: per-frame std of /ball/state's x and y, and the speed noise
        (#32 2.6, for tracking.measurement_noise). Pass: x and y within 0.5 mm.
    ros2 run maze_perception p6_check calib /tmp/calibrationdata.tar.gz --size 7x6 [--square 0.025]
        RMS reprojection error of a camera_calibration result, from its saved samples (Humble's
        calibrator does not print it for a mono camera). No ROS. Good < 0.3 px, usable < 0.5 px;
        a report, not a pass/fail: the corner test (spots) is what tells whether the calibration holds.

The arithmetic (frame statistics, the corner spots, the marker layout, the noise, the calibration
error, the overlay) is plain Python, tested without ROS.
"""

import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

Rect = Tuple[float, float, float, float]  # x_min, x_max, y_min, y_max, board frame, m

FPS_MIN, GAP_MAX, LATENCY_MAX, TRACKED_MIN, SPOT_MAX = 55.0, 0.2, 0.050, 0.98, 0.003
NOISE_MAX = 0.0005  # m, per-frame std of a still ball's position
LAYOUT_TOL, LAYOUT_ROT_MAX, SCALE_TOL = 0.005, 10.0, 0.03  # m off the config, deg, share of marker_size
# a black square of the config's size with a size hint means the corners, not the stickers, are off
SIZE_HINT = ("  <-- measure a black square: another size -> set board.marker_size to it;"
             " the config's -> the corners are biased (white clipped? lower GAIN/EXPOSURE)")


# --- arithmetic ---

def frame_stats(stamps: Sequence[float]) -> Dict[str, float]:
    """Frame rate and gaps from capture stamps (s)."""
    t = np.sort(np.asarray(stamps, float))
    if len(t) < 2:
        return {"frames": float(len(t))}
    gaps = np.diff(t)
    return {"frames": float(len(t)), "fps": (len(t) - 1) / (t[-1] - t[0]), "gap_median": float(np.median(gaps)),
            "gap_max": float(gaps.max()), "gaps_over": float(np.sum(gaps > GAP_MAX))}


def latency_stats(latencies: Sequence[float]) -> Dict[str, float]:
    a = np.asarray(latencies, float)
    if not len(a):
        return {}
    return {"latency_median": float(np.median(a)), "latency_p95": float(np.percentile(a, 95)),
            "latency_max": float(a.max())}


def cad_wall_rects(cad_scripts, level: str = "L1") -> List[Rect]:
    """Every wall of the level as a board-frame rectangle (maze_CAD/scripts, as maze_cad_map reads it)."""
    from maze_cad_map.cad_map import load_cad

    params, levels = load_cad(cad_scripts)
    half = params.P["base"] / 2
    return [((x - half) / 1000, (x + w - half) / 1000, (y - half) / 1000, (y + h - half) / 1000)
            for x, y, w, h in params.wall_rects(levels.LEVELS[level])]


def _gap(x: float, y: float, rect: Rect) -> float:
    x0, x1, y0, y1 = rect
    return float(np.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)))


def corner_spots(walls: Sequence[Rect], radius: float, tol: float = 1e-6) -> List[Tuple[float, float]]:
    """Where a ball of `radius` sits pushed into a corner between a horizontal and a vertical wall,
    touching both and no other: every such center, board frame, m."""
    horiz = [r for r in walls if r[1] - r[0] > r[3] - r[2]]
    vert = [r for r in walls if r[3] - r[2] >= r[1] - r[0]]
    out = []
    for h in horiz:
        for v in vert:
            for x in (v[0] - radius, v[1] + radius):
                for y in (h[2] - radius, h[3] + radius):
                    if abs(_gap(x, y, h) - radius) > tol or abs(_gap(x, y, v) - radius) > tol:
                        continue  # the wall does not reach this side of the other
                    if any(_gap(x, y, r) < radius - tol for r in walls):
                        continue  # inside a wall, or another wall in the way
                    if not any(np.hypot(x - a, y - b) < 1e-4 for a, b in out):
                        out.append((x, y))
    return out


def check_spots(spots: Sequence[Tuple[float, float]]) -> List[Tuple[str, Tuple[float, float]]]:
    """The five spots of the corner test: the maze's four corners and the corner nearest the middle."""
    pts = np.asarray(spots)
    named = []
    for name, sx, sy in (("top-left (-x, +y)", -1, 1), ("top-right (+x, +y)", 1, 1),
                         ("bottom-right (+x, -y)", 1, -1), ("bottom-left (-x, -y)", -1, -1)):
        i = int(np.argmax(sx * pts[:, 0] + sy * pts[:, 1]))
        named.append((name, tuple(pts[i])))
    used = {n[1] for n in named}
    rest = [p for p in map(tuple, pts) if p not in used]
    middle = min(rest, key=lambda p: np.hypot(*p))
    named.append(("middle", middle))
    return named


def draw_spots(walls: Sequence[Rect], spots, path, px_per_m: float = 2000.0) -> None:
    """A top-down map (board +y up, handle on the left) of the walls and the numbered spots."""
    import cv2

    size = int(0.3 * px_per_m)
    img = np.full((size, size, 3), 235, np.uint8)

    def px(x, y):
        return int(round((x + 0.15) * px_per_m)), int(round((0.15 - y) * px_per_m))

    for x0, x1, y0, y1 in walls:
        cv2.rectangle(img, px(x0, y1), px(x1, y0), (60, 60, 60), -1)
    for k, (name, (x, y)) in enumerate(spots, 1):
        cv2.circle(img, px(x, y), int(0.0125 * px_per_m), (200, 90, 30), 2)
        cv2.putText(img, str(k), (px(x, y)[0] - 8, px(x, y)[1] + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 90, 30), 2)
    cv2.putText(img, "handle", (4, size // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 200), 1)
    cv2.imwrite(str(path), img)


def noise_stats(states: Sequence[Tuple[float, float, float, float]]) -> Dict[str, float]:
    """Per-frame noise of a still ball from (x, y, vx, vy) states, m and m/s."""
    a = np.asarray(states, float).reshape(-1, 4)
    if len(a) < 2:
        return {"frames": float(len(a))}
    return {"frames": float(len(a)), "std_x": float(a[:, 0].std()), "std_y": float(a[:, 1].std()),
            "speed_rms": float(np.sqrt(np.mean(a[:, 2] ** 2 + a[:, 3] ** 2)))}


def _board_fit(corners, ids, board, camera):
    """(rvec, tvec, per-corner error px) of the board fit over the given markers, as
    estimate_board_pose does it but without rejecting anything."""
    import cv2

    obj = np.vstack([board.marker_corners(i) for i in ids])
    img = np.vstack([np.asarray(corners[i], float).reshape(4, 2) for i in ids])
    _, rvec, tvec = cv2.solvePnP(obj, img, camera.K, camera.D, flags=cv2.SOLVEPNP_IPPE)
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, camera.K, camera.D, rvec, tvec)
    err = np.linalg.norm(cv2.projectPoints(obj, rvec, tvec, camera.K, camera.D)[0].reshape(-1, 2) - img, axis=1)
    return rvec, tvec, err


def marker_layout(corners, board, camera) -> Dict:
    """Where the markers are against the config, from one frame's corners ({id: (4, 2) px}).

    fit_px: worst corner of the board fit over every marker seen (as estimate_board_pose, without
    its rejection), and per_marker_px. printed_size: the marker size that fits best (a sweep of
    0.7-1.3 x board.marker_size). Far from marker_size: the stickers are printed at another size,
    or, if a black square measures marker_size, the corners are biased (likely a clipped white quiet
    zone pulls them into the black: 34.6 for 36 mm stickers at EXPOSURE=125 GAIN=140, 2026-12-06).
    offset_mm: each marker's center, its corners back-projected onto the board plane as the
    `reference` markers fit it (the 3 that agree best when 4 are seen), minus the config's.
    rotation_deg: the in-plane turn of its top edge from board +x (0 = stuck on the right way)."""
    import dataclasses

    import cv2

    from maze_perception.board_pose import BoardPose

    ids = sorted(i for i in corners if i in board.markers)
    out: Dict = {"ids": ids}
    if len(ids) < 3:
        return out
    sizes = board.marker_size * np.linspace(0.7, 1.3, 61)
    worst = [_board_fit(corners, ids, dataclasses.replace(board, marker_size=s), camera)[2].max() for s in sizes]
    out["printed_size"] = float(sizes[int(np.nanargmin(worst))])  # an odd size's fit can fail (NaN)

    rvec, tvec, err = _board_fit(corners, ids, board, camera)
    out["fit_px"] = float(err.max())
    out["per_marker_px"] = {i: float(err[4 * k:4 * k + 4].max()) for k, i in enumerate(ids)}
    out["distance_m"] = float(np.linalg.norm(tvec))
    # the board as the three markers that agree best place it, so one moved sticker does not drag it
    ref = ids
    if len(ids) > 3:
        subsets = [[j for j in ids if j != i] for i in ids]
        ref = min(subsets, key=lambda s: _board_fit(corners, s, board, camera)[2].max())
    rv, tv, _ = _board_fit(corners, ref, board, camera)
    pose = BoardPose(R=cv2.Rodrigues(rv)[0], t=tv.ravel(), marker_ids=tuple(ref), reprojection_px=0.0)
    out["reference"] = ref
    out["offset_mm"], out["rotation_deg"] = {}, {}
    for i in ids:
        z = board.markers[i][2]
        q = pose.pixel_to_board(np.asarray(corners[i], float).reshape(4, 2), camera, z=z)[:, :2]  # TL TR BR BL
        out["offset_mm"][i] = tuple(1000 * (q.mean(axis=0) - np.asarray(board.markers[i][:2])))
        top = q[1] - q[0]
        out["rotation_deg"][i] = float(np.degrees(np.arctan2(top[1], top[0])))
    return out


def calibration_rms(images, cols: int, rows: int, square: float) -> Dict:
    """RMS reprojection error of a pinhole calibration, recomputed from its checkerboard samples
    (grayscale images; cols x rows inner corners, square m). Same model as camera_calibration's
    mono default (k3 fixed at 0)."""
    import cv2

    obj = np.zeros((cols * rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    obj_pts, img_pts, used, shape = [], [], [], None
    for k, img in enumerate(images):
        shape = img.shape[::-1]
        ok, c = cv2.findChessboardCorners(img, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH)
        if not ok:
            continue
        c = cv2.cornerSubPix(img, c, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
        obj_pts.append(obj)
        img_pts.append(c)
        used.append(k)
    if not obj_pts:
        return {"samples": 0}
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, shape, None, None, flags=cv2.CALIB_FIX_K3)
    per = [float(np.sqrt(np.mean(np.sum((cv2.projectPoints(o, r, t, K, D)[0] - i) ** 2, axis=2))))
           for o, i, r, t in zip(obj_pts, img_pts, rvecs, tvecs)]
    return {"samples": len(obj_pts), "rms": float(rms), "K": K, "D": D.ravel(), "per_sample": dict(zip(used, per)),
            "distance_m": [float(np.linalg.norm(t)) for t in tvecs]}


def read_calibration_tar(path) -> List[Tuple[str, np.ndarray]]:
    """The sample images (name, grayscale) in camera_calibration's calibrationdata.tar.gz."""
    import tarfile

    import cv2

    out = []
    with tarfile.open(path) as tar:
        for m in sorted(tar.getmembers(), key=lambda m: m.name):
            if m.name.endswith(".png"):
                data = np.frombuffer(tar.extractfile(m).read(), np.uint8)
                out.append((m.name, cv2.imdecode(data, cv2.IMREAD_GRAYSCALE)))
    return out


def overlay_image(rgb, pose, camera, cfg, wall_rects: Sequence[Rect], detection=None) -> np.ndarray:
    """BGR top-down view of the board at floor level, brightened (CLAHE), with the CAD walls'
    outlines (red) and the ball detection (green circle) or 'no ball'."""
    import cv2

    from maze_perception.board_pose import board_to_rectified, rectify

    rect = rectify(rgb, pose, camera, cfg.rectified, 0.0)
    lab = cv2.cvtColor(np.ascontiguousarray(rect[..., :3]), cv2.COLOR_RGB2LAB)
    lab[..., 0] = cv2.createCLAHE(clipLimit=4.0, tileGridSize=(8, 8)).apply(lab[..., 0])
    vis = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    h = vis.shape[0]
    for x0, x1, y0, y1 in wall_rects:
        (c0, r0), (c1, r1) = board_to_rectified(np.array([[x0, y1], [x1, y0]]), cfg.rectified)
        cv2.rectangle(vis, (int(round(c0)), int(round(r0))), (int(round(c1)), int(round(r1))), (0, 0, 255), 1)
    if detection is not None:
        c, r = board_to_rectified(np.array([[detection.x, detection.y]]), cfg.rectified)[0]
        rp = int(round(cfg.ball.radius * cfg.rectified.px_per_m))
        cv2.circle(vis, (int(round(c)), int(round(r))), rp, (0, 255, 0), 2)
        cv2.putText(vis, f"ball {1000 * detection.x:+.0f},{1000 * detection.y:+.0f} mm  score {detection.score:.2f}",
                    (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    else:
        cv2.putText(vis, "no ball", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(vis, "+y up, red: CAD walls at floor level", (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (0, 0, 255), 1)
    return vis


# --- ROS ---

@dataclass
class _Collected:
    info_stamps: list
    states: list  # (stamp, receive time, x, y, tracking_ok, vx, vy)
    poses: int


def _collect(seconds: float) -> _Collected:
    import rclpy
    from maze_interfaces.msg import BallState
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CameraInfo

    from maze_perception.board_node import SENSOR_QOS

    node = rclpy.create_node("p6_check")
    got = _Collected([], [], 0)

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_state(m):
        got.states.append((stamp(m), time.time(), m.x, m.y, m.tracking_ok, m.vx, m.vy))

    def on_pose(_):
        got.poses += 1

    node.create_subscription(CameraInfo, "/camera/camera_info", lambda m: got.info_stamps.append(stamp(m)), SENSOR_QOS)
    node.create_subscription(BallState, "/ball/state", on_state, SENSOR_QOS)
    node.create_subscription(PoseStamped, "/perception/board_pose", on_pose, 10)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    return got


def _verdict(ok: bool) -> str:
    return "pass" if ok else "FAIL"


def stream(seconds: float) -> int:
    print(f"listening {seconds:.0f} s (roll the ball by hand for the tracking number) ...")
    got = _collect(seconds)
    fs = frame_stats(got.info_stamps)
    if fs["frames"] < 2:
        print("no /camera/camera_info: is the camera running (real.launch.py)?")
        return 1
    print(f"camera      {fs['fps']:.1f} fps   [{_verdict(fs['fps'] >= FPS_MIN)}: >= {FPS_MIN:.0f}]")
    print(f"gaps        median {1000 * fs['gap_median']:.1f} ms, max {1000 * fs['gap_max']:.0f} ms, "
          f"{int(fs['gaps_over'])} over {1000 * GAP_MAX:.0f} ms   [{_verdict(fs['gaps_over'] == 0)}]")
    print(f"board       found in {100 * got.poses / fs['frames']:.0f}% of frames")
    if not got.states:
        print("no /ball/state: is ball_tracker running? (it needs /maze/map)")
        return 1
    tracked = sum(s[4] for s in got.states) / len(got.states)
    # capture time on this machine's clock (usb_cam stamps with it) to when the message got here
    ls = latency_stats([recv - st for st, recv, *_ in got.states])
    print(f"ball        tracking_ok in {100 * tracked:.1f}% of {len(got.states)} states   "
          f"[{_verdict(tracked >= TRACKED_MIN)}: >= {100 * TRACKED_MIN:.0f}%]")
    print(f"latency     capture to here: median {1000 * ls['latency_median']:.1f} ms, "
          f"p95 {1000 * ls['latency_p95']:.1f}, max {1000 * ls['latency_max']:.1f}   "
          f"[{_verdict(ls['latency_p95'] <= LATENCY_MAX)}: <= 50 ms]")
    print("(the camera's own exposure and USB delay come on top; measure total latency against the arm, #32 stage 2)")
    return 0


def spots(radius: float, cad_scripts: str, level: str, seconds: float = 2.0) -> int:
    walls = cad_wall_rects(cad_scripts, level)
    named = check_spots(corner_spots(walls, radius))
    draw_spots(walls, named, "p6_spots.png")
    print(f"{len(named)} spots for a {2000 * radius:.0f} mm ball (map: p6_spots.png; board +y up, handle on -x):")
    for k, (name, (x, y)) in enumerate(named, 1):
        print(f"  {k}. {name:22} x {1000 * x:+7.1f} mm, y {1000 * y:+7.1f} mm")
    results = []
    for k, (name, (x, y)) in enumerate(named, 1):
        input(f"\n{k}. Push the ball into the {name} corner (touching both walls, board level), then Enter ")
        got = _collect(seconds)
        pts = np.array([(s[2], s[3]) for s in got.states if s[4]])
        if not len(pts):
            print("   no tracked /ball/state: ball not found")
            results.append(float("inf"))
            continue
        m, sd = pts.mean(axis=0), pts.std(axis=0)
        err = float(np.hypot(m[0] - x, m[1] - y))
        results.append(err)
        print(f"   measured x {1000 * m[0]:+7.1f}, y {1000 * m[1]:+7.1f} mm (jitter {1000 * sd.max():.2f} mm), "
              f"off by {1000 * err:.1f} mm   [{_verdict(err <= SPOT_MAX)}: <= 3 mm]")
    print(f"\n{sum(e <= SPOT_MAX for e in results)}/{len(results)} spots within 3 mm")
    return 0 if all(e <= SPOT_MAX for e in results) else 1


def _grab():
    """One camera image (RGB) and the camera from camera_info."""
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image

    from maze_perception.board_node import SENSOR_QOS
    from maze_perception.board_pose import Camera
    from maze_perception.ros_image import image_to_rgb

    node = rclpy.create_node("p6_check")
    got = {}
    node.create_subscription(Image, "/camera/image_raw", lambda m: got.setdefault("img", m), SENSOR_QOS)
    node.create_subscription(CameraInfo, "/camera/camera_info", lambda m: got.setdefault("info", m), SENSOR_QOS)
    end = time.monotonic() + 5.0
    while len(got) < 2 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if len(got) < 2:
        return None, None
    i = got["info"]
    return image_to_rgb(got["img"]), Camera.from_camera_info(i.k, i.d, i.width, i.height)


def _frame(config):
    from maze_perception.config import load_perception_config
    from maze_perception.markers import MarkerDetector

    cfg = load_perception_config(config)
    rgb, camera = _grab()
    if rgb is None:
        print("no /camera/image_raw and /camera/camera_info: is the camera running (camera.launch.py)?")
        return None
    corners = MarkerDetector(cfg.board.dictionary, cfg.board.markers).detect(rgb)
    print(f"config {config}: marker {1000 * cfg.board.marker_size:g} mm; camera fx {camera.K[0, 0]:.1f}; "
          f"markers seen {sorted(corners)}")
    return cfg, rgb, camera, corners


def layout(config) -> int:
    got = _frame(config)
    if got is None:
        return 1
    cfg, _, camera, corners = got
    lay = marker_layout(corners, cfg.board, camera)
    if "fit_px" not in lay:
        print(f"only {len(lay['ids'])} board markers seen: need 3 (lighting, focus, all four in view?)")
        return 1
    limit = cfg.pose.max_reprojection_px
    print(f"board fit   worst corner {lay['fit_px']:.1f} px, camera {lay['distance_m']:.2f} m away   "
          f"[{_verdict(lay['fit_px'] <= limit)}: <= {limit:g} px, else ball_tracker drops the board]")
    size, cfg_size = lay["printed_size"], cfg.board.marker_size
    size_ok = abs(size / cfg_size - 1) <= SCALE_TOL
    print(f"marker size fits best at {1000 * size:.1f} mm, config {1000 * cfg_size:g} mm   [{_verdict(size_ok)}]"
          + ("" if size_ok else SIZE_HINT))
    print(f"markers     against the board as ids {lay['reference']} place it: center off the config (mm), "
          f"turn (deg), worst corner of the full fit (px)")
    ok = lay["fit_px"] <= limit and size_ok
    for i in lay["ids"]:
        dx, dy = lay["offset_mm"][i]
        rot = lay["rotation_deg"][i]
        bad = np.hypot(dx, dy) > 1000 * LAYOUT_TOL or abs(rot) > LAYOUT_ROT_MAX
        ok = ok and not bad
        print(f"  id {i}: x {dx:+5.1f}  y {dy:+5.1f}   turn {rot:+6.1f}   {lay['per_marker_px'][i]:.1f} px"
              + ("   <-- moved or turned" if bad else ""))
    return 0 if ok else 1


def overlay(config, cad_scripts, level, radius, out) -> int:
    from maze_cad_map.cad_map import FREE, build_map

    from maze_perception.ball import WallGrid, locate_ball
    from maze_perception.board_pose import estimate_board_pose

    got = _frame(config)
    if got is None:
        return 1
    cfg, rgb, camera, corners = got
    pose = estimate_board_pose(corners, cfg.board, camera, cfg.pose)
    if pose is None:
        print("no board pose: run p6_check layout")
        return 1
    m = build_map(cad_scripts, level)
    walls = WallGrid(cells=m.grid != FREE, origin=m.origin, resolution=m.resolution)
    if radius > 0:
        from dataclasses import replace
        cfg = replace(cfg, ball=replace(cfg.ball, radius=radius))
    det = locate_ball(rgb, pose, camera, cfg.ball, cfg.rectified, walls)
    import cv2
    cv2.imwrite(out, overlay_image(rgb, pose, camera, cfg, cad_wall_rects(cad_scripts, level), det))
    print(f"board fit {pose.reprojection_px:.1f} px; ball " + (
        f"at x {1000 * det.x:+.1f}, y {1000 * det.y:+.1f} mm, score {det.score:.2f} (min_score {cfg.ball.min_score:g})"
        if det else "not found") + f"; image: {out}")
    return 0


def noise(seconds: float) -> int:
    input(f"Ball still in a corner (pushed against both walls), then Enter; {seconds:.0f} s ")
    got = _collect(seconds)
    ns = noise_stats([(s[2], s[3], s[5], s[6]) for s in got.states if s[4]])
    if ns["frames"] < 2:
        print("no tracked /ball/state: is ball_tracker running and the ball found?")
        return 1
    ok = max(ns["std_x"], ns["std_y"]) <= NOISE_MAX
    print(f"{int(ns['frames'])} frames: std x {1000 * ns['std_x']:.2f} mm, y {1000 * ns['std_y']:.2f} mm   "
          f"[{_verdict(ok)}: <= 0.5 mm]; speed noise {1000 * ns['speed_rms']:.1f} mm/s rms")
    print("-> tracking.measurement_noise (perception.yaml) about the larger std")
    return 0 if ok else 1


def calib(tar, size, square) -> int:
    cols, rows = (int(v) for v in size.lower().split("x"))
    samples = read_calibration_tar(tar)
    res = calibration_rms([img for _, img in samples], cols, rows, square)
    if not res["samples"]:
        print(f"no {cols}x{rows} board in the {len(samples)} samples of {tar}: --size is inner corners")
        return 1
    K = res["K"]
    print(f"{res['samples']} of {len(samples)} samples, board {min(res['distance_m']):.2f}-"
          f"{max(res['distance_m']):.2f} m away (median {np.median(res['distance_m']):.2f})")
    print(f"RMS reprojection {res['rms']:.3f} px   (good < 0.3, usable < 0.5; what counts is p6_check spots)")
    print(f"fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}  D {np.round(res['D'], 4)}")
    worst = sorted(res["per_sample"].items(), key=lambda kv: -kv[1])[:5]
    print("worst samples: " + ", ".join(f"{samples[k][0]} {e:.2f} px" for k, e in worst))
    print("(samples much nearer than the board will be are out of focus and raise the RMS)")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="P6 checks on the real camera (#45)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("stream", help="frame rate, gaps, board, tracking, latency")
    s.add_argument("--seconds", type=float, default=120.0)
    p = sub.add_parser("spots", help="ball pushed into five maze corners against the CAD")
    p.add_argument("--radius", type=float, default=0.0125, help="ball radius, m (the 25 mm marble)")
    p.add_argument("--cad-scripts", default="maze_CAD/scripts")
    p.add_argument("--level", default="L1")
    p.add_argument("--seconds", type=float, default=2.0, help="averaging time per spot")
    lay = sub.add_parser("layout", help="markers on the board against the config, from one frame")
    lay.add_argument("--config", default=None, help="default: the installed perception_real.yaml")
    ov = sub.add_parser("overlay", help="top-down image with the CAD walls and the ball found")
    ov.add_argument("--config", default=None, help="default: the installed perception_real.yaml")
    ov.add_argument("--cad-scripts", default="maze_CAD/scripts")
    ov.add_argument("--level", default="L1")
    ov.add_argument("--radius", type=float, default=0.0125, help="ball radius, m; 0 = the config's")
    ov.add_argument("--out", default="p6_overlay.png")
    n = sub.add_parser("noise", help="still ball: per-frame noise of /ball/state")
    n.add_argument("--seconds", type=float, default=10.0)
    c = sub.add_parser("calib", help="RMS reprojection of a camera_calibration tarball (no ROS)")
    c.add_argument("tar", help="calibrationdata.tar.gz from the calibrator's SAVE")
    c.add_argument("--size", required=True, help="inner corners, e.g. 7x6 (as given to cameracalibrator)")
    c.add_argument("--square", type=float, default=0.025, help="m; only the board distances depend on it")
    args = ap.parse_args(argv)

    if args.cmd == "calib":
        return calib(args.tar, args.size, args.square)
    if getattr(args, "cad_scripts", None) and not Path(args.cad_scripts).is_dir():
        print(f"{args.cad_scripts} not found: run from the repo root or pass --cad-scripts")
        return 1
    config = getattr(args, "config", None)
    if args.cmd in ("layout", "overlay") and config is None:
        from ament_index_python.packages import get_package_share_directory
        config = str(Path(get_package_share_directory("maze_perception")) / "config" / "perception_real.yaml")

    import rclpy

    rclpy.init()
    try:
        if args.cmd == "stream":
            return stream(args.seconds)
        if args.cmd == "layout":
            return layout(config)
        if args.cmd == "overlay":
            return overlay(config, args.cad_scripts, args.level, args.radius, args.out)
        if args.cmd == "noise":
            return noise(args.seconds)
        return spots(args.radius, args.cad_scripts, args.level, args.seconds)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
