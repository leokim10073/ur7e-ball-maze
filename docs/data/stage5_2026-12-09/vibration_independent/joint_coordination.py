#!/usr/bin/env python3
"""Do the joints move in the ratio a pure tilt needs, what does the board center do meanwhile, and
which joint signals carry the 6-12 Hz motion the overhead camera sees past the encoders.
Usage: joint_coordination.py W   (W holds npz/ from extract_bag.py)"""
import glob, os, sys
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation as Rot
import joint_breakdown as jb  # noqa: E402  (prints its own tables when imported with argv)

NAMES, HOME, FS, BANDS = jb.NAMES, jb.HOME, jb.FS, jb.BANDS


def jac_center(q):
    """6x6, board frame: rows 0-2 velocity of the board center, 3-5 angular velocity."""
    T = np.eye(4); T[:3, :3] = Rot.from_euler("z", np.pi).as_matrix(); z, o = [], []
    for i in range(6):
        z.append(T[:3, 2].copy()); o.append(T[:3, 3].copy()); T = T @ jb.dh(i, q[i])
    Th = np.eye(4); Th[:3, :3] = Rot.from_euler("xyz", jb.GRASP_RPY).as_matrix(); Th[:3, 3] = jb.GRASP_XYZ
    Tb = np.eye(4); Tb[:3, 3] = -np.asarray(jb.HANDLE_C); T = T @ Th @ Tb
    R, p = T[:3, :3], T[:3, 3]
    return np.vstack([np.array([R.T @ np.cross(z[i], p - o[i]) for i in range(6)]).T, np.array([R.T @ z[i] for i in range(6)]).T])


J = jac_center(HOME)
Ji = np.linalg.inv(J)
ex = Ji @ np.array([0, 0, 0, 0, 1, 0.0])   # joint rates for a unit tilt_x rate about the board center
ey = Ji @ np.array([0, 0, 0, -1, 0, 0.0])  # unit tilt_y rate
print("joint rates a pure tilt about the board center needs (rad/s per rad/s), home pose")
for i in range(6):
    print("%-8s tilt_x %+.3f   tilt_y %+.3f" % (NAMES[i], ex[i], ey[i]))
print("cond(J) = %.1f" % np.linalg.cond(J))

fb = [(0.5, 1), (1, 2), (2, 4), (4, 6), (6, 9), (9, 12), (12, 20), (20, 30)]
acc = {}; cen = []; coh = {}; peaks = []
for path in sorted(glob.glob(sys.argv[1] + "/npz/*_run*.npz")):
    d = np.load(path); js, st, bp, cmd = d["js"], d["st"], d["bp"], d["cmd"]
    t = js[:, 1]; tu = np.arange(t[0], t[-1], 1 / FS)
    q = np.column_stack([np.interp(tu, t, js[:, 2 + i]) for i in range(6)])
    qd = np.column_stack([np.interp(tu, t, js[:, 8 + i]) for i in range(6)])
    ef = np.column_stack([np.interp(tu, t, js[:, 14 + i]) for i in range(6)])
    # (1) joint-to-joint transfer inside the tilt_x group, reference wrist_1 (index 3)
    for i in (1, 2):
        f, Pxx = signal.welch(qd[:, 3], fs=FS, nperseg=1024); _, Pxy = signal.csd(qd[:, 3], qd[:, i], fs=FS, nperseg=1024)
        a = acc.setdefault(i, [0, 0]); a[0] += Pxx * len(tu); a[1] += Pxy * len(tu)
    # (2) what the whole joint set does to the board center (encoders only), linear at home
    tw = (q - HOME) @ J.T
    cen.append([jb.band_rms(tw[:, k] * 1e3) for k in range(3)] + [jb.band_rms(np.degrees(tw[:, 5]))])
    # (3) camera tilt minus FK tilt, 6-12 Hz, against each joint's velocity and effort
    rot = Rot.from_quat(bp[:, 5:9]); r0 = Rot.from_quat(bp[:20, 5:9]).mean(); rv = (r0.inv() * rot).as_rotvec()
    tc = bp[:, 1] - 0.017; t6 = np.arange(cmd[0, 1], cmd[-1, 1], 1 / 62.5)
    res = np.column_stack([np.interp(t6, tc, [rv[:, 1], -rv[:, 0]][k]) - np.interp(t6, st[:, 1], st[:, 2 + k]) for k in range(2)])
    lp = signal.butter(4, 25, fs=FS, output="sos")
    row = []
    for k in range(2):
        for name, X in (("vel", qd), ("eff", ef)):
            for i in range(6):
                x = np.interp(t6, tu, signal.sosfiltfilt(lp, X[:, i]))
                f6, C = signal.coherence(res[:, k], x, fs=62.5, nperseg=128)
                coh.setdefault((k, name, i), []).append(C[(f6 >= 6) & (f6 < 12)].mean())
    pk = []
    for x, fs in [(res[:, 0], 62.5), (res[:, 1], 62.5)] + [(qd[:, i], FS) for i in range(6)] + [(ef[:, i], FS) for i in range(6)]:
        f_, P = signal.welch(x - x.mean(), fs=fs, nperseg=int(fs * 2.048)); m = (f_ >= 5) & (f_ < 15)
        pk.append(f_[m][np.argmax(P[m])])
    peaks.append(pk)

print("\n(1) measured joint velocity relative to wrist_1, all runs pooled (expected from the pure tilt_x ratio above)")
for i in (1, 2):
    H = acc[i][1] / acc[i][0]
    print("%-8s expected gain %.3f phase %+.0f deg" % (NAMES[i], abs(ex[i] / ex[3]), 0 if ex[i] / ex[3] > 0 else 180))
    for a, b in fb:
        m = (f >= a) & (f < b); h = H[m].mean()
        print("   %4g-%-4g Hz  gain %.3f  phase %+.1f deg  (%.1f ms)" % (a, b, abs(h), np.degrees(np.angle(h)), np.angle(h * np.sign(ex[i] / ex[3])) / (2 * np.pi * (a + b) / 2) * 1e3))

cen = np.array(cen)
print("\n(2) board center motion the encoders give (linear FK at home), median over runs [min-max]")
print("        " + "  ".join("%5g-%-5g" % b for b in BANDS) + " Hz")
for k, nm in enumerate(["x mm", "y mm", "z mm", "yaw deg"]):
    print("%-7s " % nm + "  ".join("%.3g [%.3g-%.3g]" % (np.median(cen[:, k, b]), cen[:, k, b].min(), cen[:, k, b].max()) for b in range(len(BANDS))))

print("\n(3) coherence in 6-12 Hz between (overhead camera tilt - FK tilt) and each joint signal, median over runs [min-max]")
for k in range(2):
    for name in ("vel", "eff"):
        print("residual tilt_%s vs %s: " % ("xy"[k], name) + "  ".join("%s %.2f [%.2f-%.2f]" % (NAMES[i], np.median(coh[(k, name, i)]), min(coh[(k, name, i)]), max(coh[(k, name, i)])) for i in range(6)))

peaks = np.array(peaks)
lab = ["cam-FK x", "cam-FK y"] + ["vel " + n for n in NAMES] + ["eff " + n for n in NAMES]
print("\n(4) largest PSD bin in 5-15 Hz per run: median [min-max], and correlation over runs with the cam-FK x peak")
for j, l in enumerate(lab):
    print("%-12s %.1f Hz [%.1f-%.1f]   r = %+.2f" % (l, np.median(peaks[:, j]), peaks[:, j].min(), peaks[:, j].max(), np.corrcoef(peaks[:, 0], peaks[:, j])[0, 1]))

# (5) the two yaw joints against wrist_1: a pure tilt needs only the small fixed ratio printed at the top
print("\n(5) shoulder_pan and wrist_2 velocity relative to wrist_1, all runs pooled: gain (needed gain), coherence")
acc5 = {}
for path in sorted(glob.glob(sys.argv[1] + "/npz/*_run*.npz")):
    js = np.load(path)["js"]; t = js[:, 1]; tu = np.arange(t[0], t[-1], 1 / FS)
    qd = np.column_stack([np.interp(tu, t, js[:, 8 + i]) for i in range(6)])
    for i in (0, 4):
        f, Pxx = signal.welch(qd[:, 3], fs=FS, nperseg=1024); _, Pxy = signal.csd(qd[:, 3], qd[:, i], fs=FS, nperseg=1024); _, Pyy = signal.welch(qd[:, i], fs=FS, nperseg=1024)
        a = acc5.setdefault(i, [0, 0, 0]); a[0] += Pxx * len(tu); a[1] += Pxy * len(tu); a[2] += Pyy * len(tu)
for i in (0, 4):
    Pxx, Pxy, Pyy = acc5[i]
    print("%-8s needed %.3f: " % (NAMES[i], abs(ex[i] / ex[3])) + "  ".join("%g-%g Hz %.3f c%.2f" % (a, b, abs(Pxy[(f >= a) & (f < b)].sum()) / Pxx[(f >= a) & (f < b)].sum(), abs(Pxy[(f >= a) & (f < b)].sum()) ** 2 / (Pxx[(f >= a) & (f < b)].sum() * Pyy[(f >= a) & (f < b)].sum())) for a, b in fb))
    print("         total velocity rms ratio to wrist_1: " + "  ".join("%g-%g Hz %.3f" % (a, b, np.sqrt(Pyy[(f >= a) & (f < b)].sum() / Pxx[(f >= a) & (f < b)].sum())) for a, b in fb))
print("peak-frequency correlation over runs: vel sh_pan vs cam-FK y r = %+.2f, eff sh_pan vs cam-FK y r = %+.2f, vel sh_pan vs eff sh_pan r = %+.2f" % (
    np.corrcoef(peaks[:, 1], peaks[:, 2])[0, 1], np.corrcoef(peaks[:, 1], peaks[:, 8])[0, 1], np.corrcoef(peaks[:, 2], peaks[:, 8])[0, 1]))
