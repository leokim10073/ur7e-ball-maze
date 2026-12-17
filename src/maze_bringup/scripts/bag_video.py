#!/usr/bin/env python3
"""Robot-run bags (docker/lab_run_ctrl.sh) -> H.264 mp4s at the camera's rate.

    bag_video.py <bag dir or folder of bags> [--plain] [--force] [--runs runs/robot_YYYYMMDD]

A folder (e.g. bags/20261209) converts every bag under it; each mp4 is written next to its bag
(<bag>.mp4, or <bag>.plain.mp4 with --plain). Bags with an mp4 already are skipped unless --force.

The overlay, drawn on the camera image with /perception/board_pose and /camera/camera_info:
- cyan: the planned path (/maze/path, the plan in force at each frame);
- yellow: the ball's trail over the last 2 s (/ball/state); green circle: the ball now;
- text: controller, level, run, the run time (t = 0: the run's first states.csv stamp, found under
  --runs from the bag's <ctrl>_<tag>/<level>_run<n>_* name; else the bag's first /maze/path), and the
  tilt commanded / measured (deg).
--plain writes the camera image only. Needs ffmpeg and a sourced ROS 2 workspace (rosbag2_py).
"""
import argparse
import bisect
import glob
import os
import re
import subprocess
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

_HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "maze_perception"))  # the repo's copy first
from maze_perception.board_pose import BoardPose, Camera  # noqa: E402

BALL_R = 0.0125  # m
TRAIL_S = 2.0
IMAGES = "/camera/image_raw/compressed"
BAG_NAME = re.compile(r"(L\d)_run(\d+)_(\d{8})_\d{6}$")


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    out = {k: [] for k in types}
    while reader.has_next():
        name, data, t = reader.read_next()
        out[name].append((t / 1e9, deserialize_message(data, types[name])))
    return out


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Series:
    """Time-sorted (t, item) pairs; at(t) is the last item at or before t."""

    def __init__(self, pairs):
        pairs = sorted(pairs, key=lambda p: p[0])
        self.t = [p[0] for p in pairs]
        self.items = [p[1] for p in pairs]

    def at(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        return self.items[i] if i >= 0 else None

    def window(self, t0, t1):
        return self.items[bisect.bisect_left(self.t, t0):bisect.bisect_right(self.t, t1)]


def run_info(bag, runs_root):
    """(label, states.csv or None) from the bag path .../<ctrl>_<tag>/<level>_run<n>_<date>_<time>."""
    m = BAG_NAME.search(os.path.basename(bag))
    group = os.path.basename(os.path.dirname(bag))
    if not m:
        return os.path.basename(bag), None
    level, n, date = m.groups()
    label = f"{group.split('_')[0].upper()} {level} run {n} ({date[:4]}-{date[4:6]}-{date[6:]})"
    root = runs_root or os.path.join("runs", f"robot_{date}")
    hits = sorted(glob.glob(os.path.join(root, group, f"*_{level}_{n}", "states.csv")))
    return label, (hits[-1] if hits else None)


def put_text(img, txt, org, scale):
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 1, cv2.LINE_AA)


def convert(bag, out, plain, label, states, crf):
    d = read_bag(bag)
    imgs = d.get(IMAGES, [])
    if not imgs or not d.get("/camera/camera_info"):
        print(f"SKIP {bag}: no camera images in the bag")
        return 1
    info = d["/camera/camera_info"][0][1]
    cam = Camera.from_camera_info(info.k, info.d, info.width, info.height)
    poses = Series((stamp(m), m.pose) for _, m in d.get("/perception/board_pose", []))
    balls = Series((stamp(m), m) for _, m in d.get("/ball/state", []))
    paths = Series(d.get("/maze/path", []))  # receive time: the plan in force
    cmds = Series((stamp(m), m) for _, m in d.get("/board/tilt_cmd", []))
    tilts = Series((stamp(m), m) for _, m in d.get("/board/tilt_state", []))

    if states:
        t0 = float(np.genfromtxt(states, delimiter=",", names=True, usecols=(1,), max_rows=1)["stamp"])
    else:
        t0 = paths.t[0] if paths.t else stamp(imgs[0][1])

    w, h = info.width, info.height
    dur = stamp(imgs[-1][1]) - stamp(imgs[0][1])
    fps = (len(imgs) - 1) / dur if dur > 0 else 60.0
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24",
                           "-s", f"{w}x{h}", "-r", f"{fps:.3f}", "-i", "-", "-c:v", "libx264", "-preset", "medium",
                           "-crf", str(crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", out],
                          stdin=subprocess.PIPE)
    legend = "cyan: planned path   yellow: ball, last 2 s   green: ball now"
    for _, m in imgs:
        t = stamp(m)
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        if img.shape[:2] != (h, w):
            img = cv2.resize(img, (w, h))
        if not plain:
            p = poses.at(t)
            if p is not None:
                pose = BoardPose(quat_to_R(p.orientation), np.array([p.position.x, p.position.y, p.position.z]),
                                 (), 0.0)

                def to_px(xy):
                    xy = np.asarray(xy, float).reshape(-1, 2)
                    return pose.board_to_pixel(np.column_stack([xy, np.full(len(xy), BALL_R)]), cam)

                path = paths.at(t)
                if path is not None and path.poses:
                    px = np.round(to_px([[q.pose.position.x, q.pose.position.y] for q in path.poses])).astype(np.int32)
                    cv2.polylines(img, [px.reshape(-1, 1, 2)], False, (255, 255, 0), 2, cv2.LINE_AA)
                    cv2.circle(img, tuple(int(v) for v in px[-1]), 8, (255, 255, 0), 2, cv2.LINE_AA)
                trail = [b for b in balls.window(t - TRAIL_S, t) if b.tracking_ok]
                if len(trail) > 1:
                    px = np.round(to_px([[b.x, b.y] for b in trail])).astype(np.int32)
                    cv2.polylines(img, [px.reshape(-1, 1, 2)], False, (0, 220, 255), 2, cv2.LINE_AA)
                if trail:
                    b = trail[-1]
                    c, edge = to_px([[b.x, b.y], [b.x + BALL_R, b.y]])
                    r = max(4, int(round(np.linalg.norm(edge - c))))
                    cv2.circle(img, tuple(int(v) for v in np.round(c)), r + 3, (0, 255, 0), 2, cv2.LINE_AA)
            lines = [label] if label else []
            lines.append(f"t = {t - t0:+6.2f} s")
            c, s = cmds.at(t), tilts.at(t)
            if c is not None:
                lines.append(f"tilt cmd   x {np.degrees(c.tilt_x):+5.2f}  y {np.degrees(c.tilt_y):+5.2f} deg")
            if s is not None:
                lines.append(f"tilt state x {np.degrees(s.tilt_x):+5.2f}  y {np.degrees(s.tilt_y):+5.2f} deg")
            for k, txt in enumerate(lines):
                put_text(img, txt, (16, 30 + 28 * k), 0.75)
            put_text(img, legend, (16, h - 16), 0.6)
        ff.stdin.write(img.tobytes())
    ff.stdin.close()
    ff.wait()
    if ff.returncode != 0:
        print(f"FAIL {bag}: ffmpeg exit {ff.returncode}")
        return 1
    print(f"{out}: {len(imgs)} frames at {fps:.2f} fps, {os.path.getsize(out) / 1e6:.1f} MB"
          + ("" if states else "  (no states.csv found: t = 0 is the first /maze/path)"))
    return 0


def find_bags(path):
    path = path.rstrip("/")
    if os.path.isfile(os.path.join(path, "metadata.yaml")) or glob.glob(os.path.join(path, "*.db3")):
        return [path]
    return sorted(os.path.dirname(f) for f in glob.glob(os.path.join(path, "**", "*.db3"), recursive=True)
                  if os.path.dirname(f) != path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", help="a bag folder, or a folder of bags (searched recursively)")
    ap.add_argument("--plain", action="store_true", help="camera image only, no overlay")
    ap.add_argument("--force", action="store_true", help="overwrite existing mp4s")
    ap.add_argument("--runs", help="run_report root holding <ctrl>_<tag>/ (default runs/robot_<date>)")
    ap.add_argument("--crf", type=int, default=23, help="x264 quality, lower = better and bigger")
    a = ap.parse_args()
    bags = sorted(set(find_bags(a.path)))
    if not bags:
        print(f"no bags under {a.path}")
        return 1
    bad = 0
    for bag in bags:
        out = bag + (".plain" if a.plain else "") + ".mp4"
        if os.path.exists(out) and not a.force:
            print(f"have {out}")
            continue
        label, states = run_info(bag, a.runs)
        try:
            bad += convert(bag, out, a.plain, label, states, a.crf)
        except Exception as e:  # one bad bag shouldn't stop the batch
            print(f"FAIL {bag}: {type(e).__name__}: {e}")
            bad += 1
    print(f"{len(bags)} bags, {bad} skipped or failed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
