"""MuJoCo corner clips from a record_sim_runs.sh folder, drawn like the robot videos (cyan route, yellow ball
trail of the last 2 s, green ring on the ball), plus the matching sim tracks in series.json.
Run inside maze-sim: python3 website/tools/build_sim_clips.py runs/website_sim_<time> [pid lqr mpc]"""
import ast
import glob
import json
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import pick_corner as pc  # noqa: E402
from build_clips import MARGIN_M, PAD_S, SERIES, crop_box, window_outline  # noqa: E402
from corner_series import track  # noqa: E402
from project import board_to_px  # noqa: E402

FPS = 60
SCALE = 2  # the sim board is small in the image; upscale before drawing so the lines stay sharp
BALL_R = 0.0125


# The 12/10 batch ran with /ball/state at 62 Hz and 16 ms perception latency. A machine that cannot keep up
# with rendering, perception and the recorder at once gives runs that do not represent the controllers.
MIN_STATE_HZ = 55.0
MAX_LATENCY_MS = 30.0


def too_slow(row):
    """True for a runs.csv row from a run where the sim chain could not keep up."""
    return float(row["state_rate_hz"]) < MIN_STATE_HZ or float(row["latency_median_ms"]) > MAX_LATENCY_MS


def frame_at(stamps, t):
    """Index of the latest frame with stamp <= t (the first frame before the recording starts)."""
    return np.clip(np.searchsorted(stamps, t, side="right") - 1, 0, len(stamps) - 1)


def main(folder, ctrls=("pid", "lqr", "mpc")):
    import csv
    import cv2
    rows = {r["controller"]: r for r in csv.DictReader(open(os.path.join(folder, "runs.csv")))}
    slow = [c for c in ctrls if c in rows and too_slow(rows[c])]
    for c in slow:
        print(c, "skipped: /ball/state at", rows[c]["state_rate_hz"], "Hz, latency", rows[c]["latency_median_ms"],
              "ms; this machine could not keep up, run record_sim_runs.sh on a faster one")
    ctrls = [c for c in ctrls if c not in slow]
    if not ctrls:
        return
    cam = open(os.path.join(folder, "camera.mp4.camera.txt")).read().splitlines()
    cx, cy, _, _ = ast.literal_eval(cam[0].split(" ", 1)[1])
    K = np.array(ast.literal_eval(cam[1].split(" ", 1)[1])).reshape(3, 3)
    D = np.array(ast.literal_eval(cam[2].split(" ", 1)[1]))
    stamps = np.genfromtxt(os.path.join(folder, "camera_stamps.csv"), delimiter=",", names=True)["stamp"]
    pose = np.genfromtxt(os.path.join(folder, "board_pose.csv"), delimiter=",", names=True)
    cap = cv2.VideoCapture(os.path.join(folder, "camera.mp4"))
    frames = []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        frames.append(f)
    route = pc.l2_route()
    series = json.load(open(SERIES))
    grid = np.array(series["grid_s"])
    out_dir = os.path.dirname(SERIES)

    def pose_at(t):
        i = int(np.argmin(np.abs(pose["stamp"] - t)))
        p = pose[i]
        return np.array([p["tx"], p["ty"], p["tz"]]), np.array([p["qx"], p["qy"], p["qz"], p["qw"]])

    def px(pts, t):
        return board_to_px(pts, *pose_at(t), K, D) - [cx, cy]

    for c in ctrls:
        runs = glob.glob(os.path.join(folder, c, "*"))
        if not runs:
            print(c, "no run in", folder)
            continue
        d = pc.load_states(runs[0])
        tr = track(d, route, grid, d["stamp"])  # video_t holds the sim stamp until the clip exists
        t_win = np.array(tr["video_t"])
        t0, t1 = t_win[0] - PAD_S, t_win[-1] + PAD_S
        mid = 0.5 * (t0 + t1)
        x, y, w, h = crop_box([px(window_outline(route), mid)], w=frames[0].shape[1], h=frames[0].shape[0])
        times = np.arange(t0, t1, 1 / FPS)
        idx = frame_at(stamps, times)
        mp4 = os.path.join(out_dir, f"sim_{c}.mp4")
        enc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                                "-s", f"{w * SCALE}x{h * SCALE}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
                                "-crf", "26", "-g", "1", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                                "-an", mp4], stdin=subprocess.PIPE)
        for t, i in zip(times, idx):
            img = cv2.resize(frames[i][y:y + h, x:x + w], (w * SCALE, h * SCALE), interpolation=cv2.INTER_CUBIC)
            off = np.array([x, y])

            def pts(p):
                return ((px(p, stamps[i]) - off) * SCALE).astype(np.int32)

            cv2.polylines(img, [pts(route)], False, (214, 201, 47), 2, cv2.LINE_AA)
            k = (d["stamp"] <= stamps[i]) & (d["stamp"] >= stamps[i] - 2.0)
            if k.sum() > 1:
                cv2.polylines(img, [pts(np.c_[d["x"][k], d["y"][k]])], False, (46, 210, 242), 2, cv2.LINE_AA)
            if k.any():
                j = np.flatnonzero(k)[-1]
                b = pts(np.array([[d["x"][j], d["y"][j], BALL_R]]))[0]
                cv2.circle(img, tuple(int(v) for v in b), 9 * SCALE, (60, 200, 60), 2, cv2.LINE_AA)
            enc.stdin.write(img.tobytes())
        enc.stdin.close()
        enc.wait()
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", mp4, "-frames:v", "1", "-q:v", "3",
                        os.path.join(out_dir, f"sim_{c}.jpg")], check=True)
        tr["video_t"] = np.round(t_win - t0, 4).tolist()
        series["sim"][c] = {"run": os.path.basename(runs[0]), "clip": f"sim_{c}.mp4", "clip_t0": 0.0,
                            "source": os.path.basename(os.path.normpath(folder)), **tr}
        print(c, "crop", x, y, w, h, "frames", len(times), "run", os.path.basename(runs[0]))
    json.dump(series, open(SERIES, "w"))


if __name__ == "__main__":
    main(sys.argv[1], tuple(sys.argv[2:]) or ("pid", "lqr", "mpc"))
