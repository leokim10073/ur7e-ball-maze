#!/usr/bin/env python3
"""Side video (track_video.py output) against the FK tilt of the matching bag (extract_bag.py output).
The marker pixels are fitted as a linear function of the FK tilt (small angles, rigid board) below 3 Hz,
after finding the time offset; the same map then turns the pixels into a "video tilt" that is compared
with the FK tilt per frequency. Background patches give the camera's own shake.
Usage: video_vs_fk.py VID_NPZ_DIR BAG_NPZ_DIR [PLOT.png]"""
import glob
import os
import sys
import numpy as np
from scipy import signal

# video (creation_time, UTC) -> bag; epoch of creation_time is only used as a first guess
RUN = lambda level, ctrl, i: "%s_%s_run%s" % (ctrl.lower(), level, i)
BANDS = [(0.5, 3), (3, 6), (6, 10), (10, 15), (15, 30)]
MARKER_MM = 36.0


def band(x, fs):
    f, P = signal.welch(x, fs=fs, nperseg=256, detrend="linear")
    df = f[1] - f[0]
    return [np.sqrt(P[(f >= lo) & (f < hi)].sum() * df) for lo, hi in BANDS]


def main(vid_dir, bag_dir, plot=None):
    print("bands Hz:", BANDS)
    acc = {}
    for path in sorted(glob.glob(os.path.join(vid_dir, "*.npz"))):
        level, ctrl, i = os.path.basename(path)[:-4].split("_")
        v = np.load(path)
        b = np.load(os.path.join(bag_dir, RUN(level, ctrl, i) + ".npz"))
        st, cmd = b["st"], b["cmd"]
        fps = float(v["fps"])
        n = len(v["corners"])
        tv = np.arange(n) / fps
        ok = [k for k in range(len(v["ids"])) if np.isfinite(v["corners"][:, k, 0, 0]).mean() > 0.98]
        cen = v["corners"][:, ok].mean(2)                      # frames x markers x 2
        px_per_mm = np.nanmedian(np.linalg.norm(v["corners"][:, ok, 0] - v["corners"][:, ok, 1], axis=-1)) / MARKER_MM
        ch = cen.reshape(n, -1)
        for c in range(ch.shape[1]):                           # fill the few missing frames
            m = np.isfinite(ch[:, c]); ch[:, c] = np.interp(tv, tv[m], ch[m, c])
        bgs = v["bg"]                                          # frames x patches x 2, px
        # FK tilt on a uniform grid, low-passed for the fit
        tg = np.arange(st[0, 1], st[-1, 1], 1 / fps)
        fk = np.column_stack([np.interp(tg, st[:, 1], st[:, 2 + a]) for a in range(2)])
        sos = signal.butter(2, 3.0, fs=fps, output="sos")
        fk_lp = signal.sosfiltfilt(sos, fk, axis=0)
        ch_lp = signal.sosfiltfilt(sos, ch - ch.mean(0), axis=0)
        # offset: slide the bag's active part (commands flowing) along the video
        act = (tg >= cmd[0, 1]) & (tg <= cmd[-1, 1])
        i0 = np.argmax(act); L = act.sum()
        best = None
        for s in range(0, n - L):
            A = np.column_stack([fk_lp[i0:i0 + L], np.ones(L)])
            coef, res, *_ = np.linalg.lstsq(A, ch_lp[s:s + L], rcond=None)
            e = np.sum((ch_lp[s:s + L] - A @ coef) ** 2)
            if best is None or e < best[0]:
                best = (e, s, coef)
        e, s, coef = best
        # refine the offset to a fraction of a frame
        fine = None
        for d in np.arange(-1, 1.01, 0.1):
            fks = np.column_stack([np.interp(tg[i0:i0 + L] - d / fps, st[:, 1], st[:, 2 + a]) for a in range(2)])
            fks = signal.sosfiltfilt(sos, fks, axis=0)
            A = np.column_stack([fks, np.ones(L)])
            cf, *_ = np.linalg.lstsq(A, ch_lp[s:s + L], rcond=None)
            ee = np.sum((ch_lp[s:s + L] - A @ cf) ** 2)
            if fine is None or ee < fine[0]:
                fine = (ee, d, cf)
        _, dfrac, coef = fine
        M = coef[:2].T                                         # channels x 2: px per rad
        seg = ch[s:s + L] - ch[s:s + L].mean(0)
        vt = np.degrees(seg @ np.linalg.pinv(M).T)             # video tilt, deg
        fkd = np.degrees(np.column_stack([np.interp(tg[i0:i0 + L] - dfrac / fps, st[:, 1], st[:, 2 + a]) for a in range(2)]))
        fkd -= fkd.mean(0); vt -= vt.mean(0)
        fit_r2 = 1 - np.sum((signal.sosfiltfilt(sos, vt - fkd, axis=0)) ** 2) / np.sum(signal.sosfiltfilt(sos, fkd, axis=0) ** 2)
        bgseg = bgs[s:s + L] - bgs[s:s + L].mean(0)
        # the same background shift expressed as the tilt it would fake: every channel moves by the patch's shift
        fake = np.degrees(np.tile(bgseg.mean(1), (1, len(ok))) @ np.linalg.pinv(M).T)
        row = [RUN(level, ctrl, i), len(ok), px_per_mm, s / fps, fit_r2]
        txt = "%-12s markers %d  %.2f px/mm  video offset %.2f s  fit R2(<3 Hz) %.3f" % tuple(row)
        for a in range(2):
            bv, bf, br, bk = band(vt[:, a], fps), band(fkd[:, a], fps), band(vt[:, a] - fkd[:, a], fps), band(fake[:, a], fps)
            txt += "\n     tilt_%s rms deg per band: video %s | FK %s | video-FK %s | camera shake as tilt %s" % (
                "xy"[a], *[" ".join("%.3f" % q for q in z) for z in (bv, bf, br, bk)])
            f, Pff = signal.welch(fkd[:, a], fs=fps, nperseg=128)
            _, Pfv = signal.csd(fkd[:, a], vt[:, a], fs=fps, nperseg=128)
            _, Pvv = signal.welch(vt[:, a], fs=fps, nperseg=128)
            for key in ((ctrl, a), ("all", a)):
                q = acc.setdefault(key, [0, 0, 0])
                q[0] = q[0] + Pff * L; q[1] = q[1] + Pfv * L; q[2] = q[2] + Pvv * L
        txt += "\n     background patch shift rms px (x,y): %s ; far-edge px per deg: %.1f" % (
            np.round(bgseg.std(0).ravel(), 3).tolist(), np.abs(M).max() * np.pi / 180)
        print(txt)
    print("\ntransfer FK tilt -> video tilt (gain, phase deg, coherence), all runs pooled")
    for key, (Pff, Pfv, Pvv) in sorted(acc.items(), key=str):
        H = Pfv / Pff; coh = np.abs(Pfv) ** 2 / (Pff * Pvv)
        print(" ", key, " ".join("%.1fHz g%.2f ph%+.0f c%.2f |" % (f[k], abs(H[k]), np.degrees(np.angle(H[k])), coh[k]) for k in range(2, 34, 2)))
    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 2, figsize=(13, 4.5))
        for a in range(2):
            Pff, Pfv, Pvv = acc[("all", a)]
            axs[a].semilogy(f, np.sqrt(Pvv / Pvv.size), label="video tilt"); axs[a].semilogy(f, np.sqrt(Pff / Pff.size), label="FK tilt (encoders)")
            axs[a].set_title("tilt_%s, all 18 videos pooled (relative ASD)" % "xy"[a]); axs[a].set_xlabel("Hz"); axs[a].legend(); axs[a].grid(alpha=0.3, which="both")
        plt.tight_layout(); plt.savefig(plot, dpi=80)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
