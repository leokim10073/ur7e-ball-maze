"""video_shake <video>... [--roi x,y,w,h] --out <dir>: the board's vertical motion in a side video.

Without --roi: every ArUco tag (DICT_4X4_50) is tracked, its centre's vertical motion as band powers
per tag (tag_shake.csv), and the tracks (<video>_tags.npz: t, tag<id> N x 2). With --roi: one edge, as below.

In the ROI (a box around a stretch of the board's front edge), each frame's edge row is the row of
maximum mean vertical gradient (of the first frame's polarity, so the bar's other edge never wins), refined to sub-pixel by a parabola through its neighbours. The row
track (px, mean removed) gives the L, M and H band powers (px^2) and the peak frequency in 2-30 Hz.
--ref x,y,w,h: a static edge (the wall) tracked the same way and subtracted, to cancel camera shake.
Writes video_shake.csv (one row per video) and <video>_shake.png (track and PSD).
"""
import argparse
import csv
from pathlib import Path

import numpy as np

from maze_bringup.vibration import BANDS, band_power, peak_freq


def edge_track(path, roi):
    """(t, y): frame times (s) and the edge row (px, in the ROI) per frame."""
    import cv2
    x, y0, w, h = roi
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS) or 60.0
    ts, ys = [], []
    i = 0
    sign = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        g = cv2.cvtColor(frame[y0:y0 + h, x:x + w], cv2.COLOR_BGR2GRAY).astype(np.float32)
        signed = np.diff(g, axis=0).mean(axis=1)
        if sign is None:  # the edge's polarity (dark above or below), fixed from the first frame
            sign = 1.0 if signed[int(np.argmax(np.abs(signed)))] > 0 else -1.0
        prof = sign * signed
        k = int(np.argmax(prof))
        if 0 < k < len(prof) - 1:
            a, b, c = prof[k - 1], prof[k], prof[k + 1]
            den = a - 2 * b + c
            k = k + (0.5 * (a - c) / den if den != 0 else 0.0)
        ts.append(i / fps)
        ys.append(k + 0.5)
        i += 1
    cap.release()
    return np.array(ts), np.array(ys)


def video_shake(path, roi, ref=None):
    """Band powers of the edge track in roi; with ref (a static edge, e.g. on the wall), of roi minus ref,
    so the camera's own shake cancels."""
    t, y = edge_track(path, roi)
    if ref is not None:
        y = y - edge_track(path, ref)[1]
    fs = 1.0 / float(np.median(np.diff(t)))
    y = y - y.mean()
    b = band_power(y, fs, BANDS)
    return {"fps": fs, "frames": len(t), "ptp_px": float(np.ptp(y)), "L_px2": b["L"], "M_px2": b["M"],
            "H_px2": b["H"], "peak_hz": peak_freq(y, fs, 2.0, min(30.0, fs / 2 - 0.1)), "_t": t, "_y": y}


def tag_tracks(path, dictionary="DICT_4X4_50"):
    """(t, {tag id: N x 2 centre (px), nan where not seen}) for every ArUco tag seen in the video."""
    import cv2
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    if hasattr(cv2.aruco, "ArucoDetector"):  # OpenCV >= 4.7
        detect = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers
    else:
        params = cv2.aruco.DetectorParameters_create()
        detect = lambda g: cv2.aruco.detectMarkers(g, d, parameters=params)  # noqa: E731
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS) or 60.0
    seen = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        corners, ids, _ = detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        seen.append({} if ids is None else {int(i): c.reshape(4, 2).mean(axis=0) for i, c in zip(ids.ravel(), corners)})
    cap.release()
    n = len(seen)
    tracks = {}
    for k in sorted({i for s in seen for i in s}):
        a = np.full((n, 2), np.nan)
        for j, s in enumerate(seen):
            if k in s:
                a[j] = s[k]
        tracks[k] = a
    return np.arange(n) / fps, tracks


def tag_shake(path, dictionary="DICT_4X4_50", tracks=None):
    """Per tag: the fraction of frames it was seen in and its vertical centre motion (px, gaps filled
    linearly) as L, M, H band powers and the peak frequency in 2-30 Hz."""
    t, tracks = tracks or tag_tracks(path, dictionary)
    fs = 1.0 / float(np.median(np.diff(t)))
    rows = []
    for k, a in tracks.items():
        ok = np.isfinite(a[:, 1])
        row = {"tag": k, "seen": float(ok.mean())}
        if ok.sum() >= 64:
            y = np.interp(t, t[ok], a[ok, 1])
            y = y - y.mean()
            row.update({f"{b}_px2": v for b, v in band_power(y, fs, BANDS).items()})
            row["ptp_px"] = float(np.ptp(y))
            row["peak_hz"] = peak_freq(y, fs, 2.0, min(30.0, fs / 2 - 0.1))
        rows.append(row)
    return rows


def _plot(r, png, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from scipy.signal import welch
    fig, ax = plt.subplots(2, 1, figsize=(8, 5))
    ax[0].plot(r["_t"], r["_y"], lw=0.6)
    ax[0].set_xlabel("s")
    ax[0].set_ylabel("edge row (px)")
    f, p = welch(r["_y"], fs=r["fps"], nperseg=min(512, len(r["_y"]) // 2))
    ax[1].semilogy(f, p, lw=0.8)
    for lo, hi in BANDS.values():
        ax[1].axvspan(lo, hi, alpha=0.08)
    ax[1].set_xlabel("Hz")
    ax[1].set_ylabel("px^2/Hz")
    fig.suptitle(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(png, dpi=90)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("videos", nargs="+")
    ap.add_argument("--roi", help="x,y,w,h in pixels: track an edge here; without it, track the ArUco tags")
    ap.add_argument("--ref", help="x,y,w,h of a static edge (the wall): subtracted to cancel camera shake")
    ap.add_argument("--out", default="video_shake_out")
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if not args.roi:
        rows = []
        for v in args.videos:
            v = Path(v)
            t, tracks = tag_tracks(v)
            np.savez(out / f"{v.parent.name}_{v.stem}_tags.npz", t=t, **{f"tag{k}": a for k, a in tracks.items()})
            for r in tag_shake(v, tracks=(t, tracks)):
                rows.append({"video": f"{v.parent.name}_{v.stem}", **r})
                print(rows[-1])
        _write(out / "tag_shake.csv", rows)
        return
    roi = tuple(int(v) for v in args.roi.split(","))
    ref = tuple(int(v) for v in args.ref.split(",")) if args.ref else None
    rows = []
    for v in args.videos:
        v = Path(v)
        r = video_shake(v, roi, ref)
        name = f"{v.parent.name}_{v.stem}"
        _plot(r, out / f"{name}_shake.png", f"{name} roi {roi} ref {ref}")
        rows.append({"video": name, **{k: v for k, v in r.items() if not k.startswith("_")}})
        print(name, f"peak {r['peak_hz']:.2f} Hz, M {r['M_px2']:.3g} px2")
    _write(out / "video_shake.csv", rows)


def _write(path, rows):
    """Append rows to a csv (header on a new file)."""
    keys = list(dict.fromkeys(k for r in rows for k in r))
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, restval="")
        if new:
            w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
