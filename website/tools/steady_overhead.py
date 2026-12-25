#!/usr/bin/env python3
"""Take the fast board shake out of an overhead-camera run video, full frame.

    steady_overhead.py IN.mp4 OUT.mp4 [--cut 0.8] [--mask-png mask.png]

The camera is fixed, so only the board layer is moved. Per frame:
  1. detect the four ArUco markers (16 corners, subpixel), fill gaps by interpolation;
  2. low-pass the corner tracks at --cut Hz with filtfilt (zero lag): slow tilting stays;
  3. warp the frame by the homography raw corners -> smoothed corners;
  4. keep the warped frame only inside a feathered mask that follows the board
     (the board between the markers, the markers, the gripper tab above it);
     everything else (text, arm, room) is the original frame, untouched.
Then the markers are detected again in the result and the shake is measured the same way.
Prints one line of numbers; the input file is never written to.
"""
import argparse
import json
import subprocess

import cv2
import numpy as np
from scipy.signal import butter, filtfilt

ap = argparse.ArgumentParser()
ap.add_argument('src')
ap.add_argument('dst')
ap.add_argument('--cut', type=float, default=0.8)
ap.add_argument('--grow', type=int, default=14, help='px the mask reaches past the board')
ap.add_argument('--marker-grow', type=int, default=12, help='px past each marker: white border + shake')
ap.add_argument('--feather', type=float, default=3.0)
ap.add_argument('--mask-png', default=None, help='write the mask of the middle frame over the frame')
a = ap.parse_args()

D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
PRM = cv2.aruco.DetectorParameters_create()
PRM.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
IDS = [0, 1, 2, 3]


def tracks(path):
    """(n, 16, 2) marker corners per frame, NaN where a marker was not found; fps."""
    c = cv2.VideoCapture(path)
    fps = c.get(cv2.CAP_PROP_FPS)
    rows = []
    while True:
        ok, f = c.read()
        if not ok:
            break
        p = np.full((16, 2), np.nan)
        cs, ids, _ = cv2.aruco.detectMarkers(f, D, parameters=PRM)
        if ids is not None:
            for q, k in zip(cs, ids.ravel()):
                if k in IDS:
                    j = IDS.index(k)
                    p[4 * j:4 * j + 4] = q[0]
        rows.append(p)
    c.release()
    return np.array(rows), fps


def fill(P):
    P = P.copy()
    t = np.arange(len(P))
    for i in range(P.shape[1]):
        for j in range(2):
            g = ~np.isnan(P[:, i, j])
            P[:, i, j] = np.interp(t, t[g], P[g, i, j])
    return P


P_raw, fps = tracks(a.src)
n = len(P_raw)
missing = np.isnan(P_raw[:, ::4, 0]).mean(0)
P = fill(P_raw)
B, A = butter(2, a.cut / (fps / 2))
Q = filtfilt(B, A, P, axis=0)


def shake(X):
    """rms distance of the corners from their own low-passed track, px."""
    return float(np.sqrt(((X - filtfilt(B, A, X, axis=0)) ** 2).sum(-1).mean()))


# the mask, drawn once on the middle frame's smoothed corners and carried by the board
ref = n // 2
h, w = 720, 1280
M0 = np.zeros((h, w), np.uint8)

def grown(img, px):
    k = 2 * px + 1
    return cv2.dilate(img, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))


# The board sits between the markers: in x it ends at their inner edges, in y at their outer
# edges. Not the hull of the markers, which would also carry the floor (and a cable) beside it.
cx, cy = Q[ref].mean(0)
quad = [max(Q[ref][4 * j:4 * j + 4].tolist(), key=lambda p: abs(p[1] - cy) - abs(p[0] - cx))
        for j in range(4)]
quad = cv2.convexHull(np.array(quad, np.float32)).astype(np.int32)
cv2.fillConvexPoly(M0, quad, 255)
top = sorted(Q[ref].tolist(), key=lambda p: p[1])[:8]          # the two upper markers
mx = float(np.mean([p[0] for p in top]))
ty = float(np.mean([p[1] for p in top]))
cv2.rectangle(M0, (int(mx - 70), int(ty - 110)), (int(mx + 70), int(ty + 20)), 255, -1)   # gripper tab
M0 = grown(M0, a.grow)
MK = np.zeros((h, w), np.uint8)
for j in range(4):                                            # each marker with its white border
    cv2.fillConvexPoly(MK, Q[ref][4 * j:4 * j + 4].astype(np.int32), 255)
M0 = cv2.GaussianBlur(np.maximum(M0, grown(MK, a.marker_grow)), (0, 0), a.feather)

enc = subprocess.Popen(
    ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{h}',
     '-r', f'{fps:.6f}', '-i', '-', '-c:v', 'libx264', '-crf', '18', '-preset', 'slow',
     '-pix_fmt', 'yuv420p', '-movflags', '+faststart', a.dst], stdin=subprocess.PIPE)
c = cv2.VideoCapture(a.src)
for i in range(n):
    ok, f = c.read()
    H, _ = cv2.findHomography(P[i].astype(np.float32), Q[i].astype(np.float32), 0)
    g = cv2.warpPerspective(f, H, (w, h), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
    K, _ = cv2.findHomography(Q[ref].astype(np.float32), Q[i].astype(np.float32), 0)
    m = cv2.warpPerspective(M0, K, (w, h)).astype(np.float32)[..., None] / 255
    out = (g.astype(np.float32) * m + f.astype(np.float32) * (1 - m)).round().clip(0, 255).astype(np.uint8)
    enc.stdin.write(out.tobytes())
    if a.mask_png and i == ref:
        v = f.copy()
        v[..., 2] = np.maximum(v[..., 2], (m[..., 0] * 255).astype(np.uint8))
        cv2.imwrite(a.mask_png, v)
c.release()
enc.stdin.close()
enc.wait()

R_raw, _ = tracks(a.dst)
print(json.dumps({
    'src': a.src.split('/')[-1], 'frames': n, 'fps': round(fps, 3),
    'missing_per_marker': [round(float(x), 3) for x in missing],
    'missing_after': [round(float(x), 3) for x in np.isnan(R_raw[:, ::4, 0]).mean(0)],
    'shake_before_px': round(shake(P), 3), 'shake_after_px': round(shake(fill(R_raw)), 3),
    'slow_motion_range_px': round(float(np.ptp(Q, axis=0).max()), 1)}))
