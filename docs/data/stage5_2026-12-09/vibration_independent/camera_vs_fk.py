#!/usr/bin/env python3
"""Overhead camera board pose (/perception/board_pose, PnP on 4 markers) against the FK tilt
(/board/tilt_state): does the board move in a way the joint encoders do not see?
Usage: camera_vs_fk.py NPZ_DIR [PLOT.png]"""
import glob
import os
import sys
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation as R

BANDS = [(0.5, 3), (3, 6), (6, 10), (10, 15), (15, 30)]


def cam_tilt(bp):
    rot = R.from_quat(bp[:, 5:9])
    r0 = R.from_quat(bp[:20, 5:9]).mean()
    rv = (r0.inv() * rot).as_rotvec()          # in the board (home) frame
    return np.column_stack([rv[:, 1], -rv[:, 0]]), rv[:, 2]   # tilt_x = +about y, tilt_y = -about x; yaw


def band(x, fs):
    f, P = signal.welch(x, fs=fs, nperseg=256, detrend="linear")
    df = f[1] - f[0]
    return [np.sqrt(P[(f >= lo) & (f < hi)].sum() * df) for lo, hi in BANDS], f, P


def main(npz_dir, plot=None):
    print("bands Hz:", BANDS)
    print("run | lag ms (camera stamp vs FK) | fit gain xx yy | rest noise deg (x,y) | "
          "camera tilt rms deg per band x | residual (camera - fitted FK) rms deg per band x | same y: camera | residual")
    spectra = {}
    for path in sorted(glob.glob(os.path.join(npz_dir, "*_run*.npz"))):
        name = os.path.basename(path)[:-4]
        d = np.load(path)
        bp, st, cmd = d["bp"], d["st"], d["cmd"]
        tilt, yaw = cam_tilt(bp)
        t = bp[:, 1]
        fs = 1.0 / np.median(np.diff(t))
        move = (t >= cmd[0, 1]) & (t <= cmd[-1, 1])
        rest = t < cmd[0, 1] - 0.1
        noise = np.degrees(tilt[rest].std(0)) if rest.sum() > 20 else (np.nan, np.nan)
        best = None
        for lag in np.arange(-0.03, 0.06, 0.002):
            fk = np.column_stack([np.interp(t[move] - lag, st[:, 1], st[:, 2 + i]) for i in range(2)])
            A = np.column_stack([fk, np.ones(len(fk))])
            coef, *_ = np.linalg.lstsq(A, tilt[move], rcond=None)
            res = tilt[move] - A @ coef
            e = np.sqrt(np.mean(res ** 2))
            if best is None or e < best[0]:
                best = (e, lag, coef, res)
        _, lag, coef, res = best
        tu = np.arange(t[move][0], t[move][-1], 1 / fs)
        out = []
        for i in range(2):
            c = np.degrees(np.interp(tu, t[move], tilt[move][:, i]))
            r = np.degrees(np.interp(tu, t[move], res[:, i]))
            bc, f, Pc = band(c, fs)
            br, _, Pr = band(r, fs)
            out += [bc, br]
            spectra[(name, i)] = (f, Pc, Pr)
        print("%-12s | %3.0f | %.3f %.3f | %.3f %.3f | %s | %s | %s | %s" % (
            name, lag * 1e3, coef[0, 0], coef[1, 1], noise[0], noise[1],
            *[" ".join("%.3f" % v for v in o) for o in out]))
    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(2, 3, figsize=(17, 9))
        for k, c in enumerate(("pid", "lqr", "mpc")):
            for i in range(2):
                a = axs[i, k]
                for (name, ax), (f, Pc, Pr) in spectra.items():
                    if name.startswith(c) and ax == i:
                        a.semilogy(f, np.sqrt(Pc), "C0", lw=0.6, alpha=0.6)
                        a.semilogy(f, np.sqrt(Pr), "C3", lw=0.6, alpha=0.6)
                a.set_title("%s tilt_%s: camera tilt (blue), camera - FK residual (red) [deg/rtHz]" % (c, "xy"[i]), fontsize=9)
                a.grid(alpha=0.3, which="both"); a.set_xlabel("Hz")
        plt.tight_layout(); plt.savefig(plot, dpi=75)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
