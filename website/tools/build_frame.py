"""Home-page frame: one real overhead image from the PID record run in the chapter 05 corner, with the
recorded values that belong to it. Run inside maze-sim from anywhere."""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import bagread  # noqa: E402
import pick_corner as pc  # noqa: E402
from corner_series import first_pass, progress_along  # noqa: E402
from project import board_to_px  # noqa: E402

BAG_ROOT = os.path.expanduser("~/Downloads/20261209")
STAGE5 = os.path.join(pc.REPO, "docs/data/stage5_2026-12-09")
MARKERS = np.array([[-0.121, 0.179], [0.121, 0.179], [0.121, -0.179], [-0.121, -0.179]])
BALL_R = 0.0125
ARROW_M_PER_DEG = 0.015  # 1 degree of tilt is drawn as 15 mm on the board
FRAME_CTRL = "pid"


def states(ctrl):
    return pc.load_states(os.path.join(STAGE5, f"{ctrl}_record", pc.RUNS[ctrl]))


def bag_path(ctrl):
    return glob.glob(os.path.join(BAG_ROOT, pc.BAGS[ctrl], "*.db3"))[0]


def at_progress(d, route, s_target):
    """Index into d of the first-pass sample closest to route progress s_target."""
    s, _ = progress_along(route, np.c_[d["x"], d["y"]])
    k = first_pass(s)
    return k[np.argmin(np.abs(s[k] - s_target))], s


def deg(v):
    return [round(float(np.degrees(a)), 3) for a in v]


def main(out_dir=os.path.join(pc.OUT, "frame")):
    os.makedirs(out_dir, exist_ok=True)
    route = pc.l2_route()
    d = states(FRAME_CTRL)
    i, s = at_progress(d, route, sum(pc.CORNER_S) / 2)
    stamp = d["stamp"][i]

    bag = bag_path(FRAME_CTRL)
    imgs = [bagread.parse_compressed_image(m) for _, m in bagread.read_topic(bag, "/camera/image_raw/compressed")]
    j = int(np.argmin([abs(t - stamp) for t, _ in imgs]))
    poses = [bagread.parse_pose_stamped(m) for _, m in bagread.read_topic(bag, "/perception/board_pose")]
    p = min(poses, key=lambda q: abs(q[0] - imgs[j][0]))
    w, h, K, D = bagread.parse_camera_info(bagread.read_topic(bag, "/camera/camera_info")[0][1])
    open(os.path.join(out_dir, "raw.jpg"), "wb").write(imgs[j][1])

    def px(pts):
        return np.round(board_to_px(pts, p[1], p[2], K, D), 1).tolist()

    others = {}
    for c in ("lqr", "mpc"):
        dc = states(c)
        ic, _ = at_progress(dc, route, s[i])
        others[c] = {"run": pc.RUNS[c], "cmd_deg": deg([dc["tilt_cmd_x"][ic], dc["tilt_cmd_y"][ic]])}

    ball = np.array([d["x"][i], d["y"][i]])
    cmds = {"pid": [d["tilt_cmd_x"][i], d["tilt_cmd_y"][i]],
            **{c: np.radians(others[c]["cmd_deg"]) for c in others}}
    arrows = {}
    for c, v in cmds.items():
        end = ball + np.degrees(np.asarray(v, float)) * ARROW_M_PER_DEG
        arrows[c] = px(np.array([[*ball, BALL_R], [*end, BALL_R]]))

    near = np.abs(d["stamp"] - stamp) <= 1.0
    cmd = np.nan_to_num(np.c_[d["tilt_cmd_x"], d["tilt_cmd_y"]][near])
    frame = {
        "run": pc.RUNS[FRAME_CTRL], "bag_image_index": j, "t": round(float(stamp - d["stamp"][0]), 3),
        "s": round(float(s[i]), 4), "size": [int(w), int(h)],
        "markers_px": px(MARKERS),
        "ball_px": px(np.array([[d["x"][i], d["y"][i], BALL_R]]))[0],
        "ball": {k: round(float(d[k][i]), 4) for k in ("x", "y", "vx", "vy")},
        "route_px": px(route),
        "cmd_deg": deg([d["tilt_cmd_x"][i], d["tilt_cmd_y"][i]]),
        "state_deg": deg([d["tilt_state_x"][i], d["tilt_state_y"][i]]),
        "others": others,
        "arrows_px": arrows,
        "lag": {"t": [round(float(v), 3) for v in d["stamp"][near] - stamp],
                "cmd_x": deg(cmd[:, 0]), "cmd_y": deg(cmd[:, 1]),
                "state_x": deg(d["tilt_state_x"][near]), "state_y": deg(d["tilt_state_y"][near])},
    }
    json.dump(frame, open(os.path.join(out_dir, "frame.json"), "w"))
    return frame


if __name__ == "__main__":
    f = main()
    print(f["run"], "image", f["bag_image_index"], "t", f["t"], "s", f["s"], "cmd", f["cmd_deg"], f["others"])
