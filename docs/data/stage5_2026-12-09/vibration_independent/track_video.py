#!/usr/bin/env python3
"""Side video -> per-frame ArUco corner pixels (board) and the shift of two static background patches.
Usage: track_video.py VIDEO.mov OUT.npz"""
import sys
import cv2
import numpy as np

BG = [(0, 560, 260, 300), (700, 0, 700, 150)]   # x, y, w, h of static patches (wall outlet; picture frame)


def main(video, out):
    cap = cv2.VideoCapture(video)
    fps = cap.get(cv2.CAP_PROP_FPS)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                  cv2.aruco.DetectorParameters())
    p = det.getDetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det.setDetectorParameters(p)
    corners = []          # per frame: {id: 4x2}
    bg = []
    ref = None
    win = None
    tms = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        tms.append(cap.get(cv2.CAP_PROP_POS_MSEC))
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        c, ids, _ = det.detectMarkers(g)
        corners.append({int(i): q.reshape(4, 2) for q, i in zip(c, ids.flatten())} if ids is not None else {})
        patches = [np.float32(g[y:y + h, x:x + w]) for x, y, w, h in BG]
        if ref is None:
            ref = patches
            win = [cv2.createHanningWindow((q.shape[1], q.shape[0]), cv2.CV_32F) for q in patches]
        bg.append([cv2.phaseCorrelate(r, q, w)[0] for r, q, w in zip(ref, patches, win)])
    ids = sorted({i for f in corners for i in f})
    arr = np.full((len(corners), len(ids), 4, 2), np.nan)
    for k, f in enumerate(corners):
        for i, q in f.items():
            arr[k, ids.index(i)] = q
    np.savez(out, fps=fps, ids=np.array(ids), corners=arr, bg=np.array(bg), t=np.array(tms) / 1e3)
    print(out, fps, len(corners), ids, "seen frac", np.isfinite(arr[:, :, 0, 0]).mean(0).round(2))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
