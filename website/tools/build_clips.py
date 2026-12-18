"""Cut the chapter 05 corner out of the annotated 12/09 overhead videos, one clip per controller.
Run inside maze-sim (needs ffmpeg with libx264): python3 website/tools/build_clips.py"""
import glob
import json
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import bagread  # noqa: E402
import pick_corner as pc  # noqa: E402
from corner_series import progress_along  # noqa: E402
from project import board_to_px  # noqa: E402

BAG_ROOT = os.path.expanduser("~/Downloads/20261209")
MARGIN_M = 0.04
PAD_S = 0.4  # video kept before and after the window
SERIES = os.path.join(pc.OUT, "corner", "series.json")


def crop_box(pts_px_list, w=1280, h=720):
    """Even-sized x, y, width, height covering every point set, inside the image."""
    allp = np.vstack(pts_px_list)
    x0, y0 = np.floor(allp.min(0)).astype(int)
    x1, y1 = np.ceil(allp.max(0)).astype(int)
    x0, y0 = max(x0, 0), max(y0, 0)
    x1, y1 = min(x1, w), min(y1, h)
    cw, ch = (x1 - x0) // 2 * 2, (y1 - y0) // 2 * 2
    return int(x0), int(y0), int(cw), int(ch)


def window_outline(route):
    """Route points inside the corner window, pushed out by MARGIN_M in every direction."""
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    s = np.linspace(*pc.CORNER_S, 60)
    mid = np.c_[np.interp(s, seg, route[:, 0]), np.interp(s, seg, route[:, 1])]
    ring = MARGIN_M * np.c_[np.cos(np.linspace(0, 2 * np.pi, 12)), np.sin(np.linspace(0, 2 * np.pi, 12))]
    return (mid[:, None, :] + ring[None]).reshape(-1, 2)


def median_pose(bag):
    poses = [bagread.parse_pose_stamped(m) for _, m in bagread.read_topic(bag, "/perception/board_pose")]
    t = np.median([p[1] for p in poses], axis=0)
    q = np.median([p[2] for p in poses], axis=0)
    _, _, K, D = bagread.parse_camera_info(bagread.read_topic(bag, "/camera/camera_info")[0][1])
    return t, q / np.linalg.norm(q), K, D


def main():
    series = json.load(open(SERIES))
    outline = window_outline(pc.l2_route())
    pts = []
    for c in ("pid", "lqr", "mpc"):
        bag = glob.glob(os.path.join(BAG_ROOT, pc.BAGS[c], "*.db3"))[0]
        pts.append(board_to_px(outline, *median_pose(bag)))
    x, y, w, h = crop_box(pts)
    out_dir = os.path.dirname(SERIES)
    for c in ("pid", "lqr", "mpc"):
        tr = series["robot"][c]
        t0 = max(tr["video_t"][0] - PAD_S, 0.0)
        dur = tr["video_t"][-1] + PAD_S - t0
        src = os.path.join(BAG_ROOT, pc.BAGS[c] + ".mp4")
        mp4 = os.path.join(out_dir, f"{c}.mp4")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{t0:.3f}", "-i", src, "-t", f"{dur:.3f}",
                        "-vf", f"crop={w}:{h}:{x}:{y}", "-c:v", "libx264", "-crf", "26", "-g", "1", "-preset", "slow",
                        "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-an", mp4], check=True)
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", mp4, "-frames:v", "1", "-q:v", "3",
                        os.path.join(out_dir, f"{c}.jpg")], check=True)
        tr["clip_t0"] = round(t0, 4)
        tr["clip"] = f"{c}.mp4"
    series["crop"] = {"x": x, "y": y, "w": w, "h": h}
    json.dump(series, open(SERIES, "w"))
    print("crop", x, y, w, h)


if __name__ == "__main__":
    main()
