#!/usr/bin/env python3
"""Per-joint look at the recorded /joint_states: who moves the board, and does any joint look odd.
Usage: joint_breakdown.py W [fig.png]   (W holds npz/ from extract_bag.py)"""
import glob, os, sys
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation as Rot

D = [0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996]
A = [0.0, -0.425, -0.3922, 0.0, 0.0, 0.0]
AL = [np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0]
GRASP_XYZ, GRASP_RPY, HANDLE_C = [0, 0, 0.137], [3.141593, -1.570796, 3.141593], [-0.175, 0, 0]
HOME = np.array([3.1890, -2.6259, -1.3633, 0.8559, 1.5166, -4.7434])
NAMES = ["sh_pan", "sh_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
FAR = np.array([0.121, 0.179, 0.0])  # tag 1, the corner far from the handle, board frame
BANDS = [(0.5, 3), (3, 6), (6, 12), (12, 30), (30, 100), (100, 240)]
FS = 500.0


def dh(i, th):
    ct, st, ca, sa = np.cos(th), np.sin(th), np.cos(AL[i]), np.sin(AL[i])
    return np.array([[ct, -st * ca, st * sa, A[i] * ct], [st, ct * ca, -ct * sa, A[i] * st], [0, sa, ca, D[i]], [0, 0, 0, 1.0]])


def board_jac(q):
    """Per joint, in the board frame: angular velocity (3) and velocity of the far corner (3)."""
    T = np.eye(4); T[:3, :3] = Rot.from_euler("z", np.pi).as_matrix()
    z, o = [], []
    for i in range(6):
        z.append(T[:3, 2].copy()); o.append(T[:3, 3].copy()); T = T @ dh(i, q[i])
    Th = np.eye(4); Th[:3, :3] = Rot.from_euler("xyz", GRASP_RPY).as_matrix(); Th[:3, 3] = GRASP_XYZ
    Tb = np.eye(4); Tb[:3, 3] = -np.asarray(HANDLE_C)
    T = T @ Th @ Tb
    Rb, p = T[:3, :3], T[:3, 3] + T[:3, :3] @ FAR
    return np.array([Rb.T @ z[i] for i in range(6)]).T, np.array([Rb.T @ np.cross(z[i], p - o[i]) for i in range(6)]).T


def band_rms(x, fs=FS):
    f, P = signal.welch(x - x.mean(), fs=fs, nperseg=1024)
    df = f[1] - f[0]
    return [np.sqrt(P[(f >= a) & (f < b)].sum() * df) for a, b in BANDS]


def main():
    Jw, Jv = board_jac(HOME)
    print("Jacobian at home, board frame. tilt_x = rot about +y, tilt_y = rot about -x.")
    print("joint     d(tilt_x)/dq  d(tilt_y)/dq  d(yaw)/dq  far-corner z mm per mrad")
    for i in range(6):
        print("%-8s  %+.3f        %+.3f        %+.3f     %+.3f" % (NAMES[i], Jw[1, i], -Jw[0, i], Jw[2, i], Jv[2, i]))

    rows = {k: [] for k in ["q", "qd", "eff", "tx", "ty", "z", "dq_ratio", "dq_coh", "eff_coh", "line60", "peak"]}
    chk = []
    Pacc = None
    for path in sorted(glob.glob(sys.argv[1] + "/npz/*_run*.npz")):
        d = np.load(path); js, st = d["js"], d["st"]
        t = js[:, 1]; tu = np.arange(t[0], t[-1], 1 / FS)
        q = np.column_stack([np.interp(tu, t, js[:, 2 + i]) for i in range(6)])
        qd = np.column_stack([np.interp(tu, t, js[:, 8 + i]) for i in range(6)])
        ef = np.column_stack([np.interp(tu, t, js[:, 14 + i]) for i in range(6)])
        dq = q - HOME
        # check: sum of joint parts vs the node's FK tilt
        fk = np.column_stack([np.interp(tu, st[:, 1], st[:, 2]), np.interp(tu, st[:, 1], st[:, 3])])
        lin = np.column_stack([dq @ Jw[1], dq @ -Jw[0]])
        chk.append([np.corrcoef(lin[:, k], fk[:, k])[0, 1] for k in range(2)] + [np.std(lin[:, k] - fk[:, k]) / np.std(fk[:, k]) for k in range(2)])
        r = {k: [] for k in rows}
        for i in range(6):
            r["q"].append(band_rms(np.degrees(q[:, i]) * 1e3))          # mdeg
            r["qd"].append(band_rms(qd[:, i] * 1e3))                    # mrad/s
            r["eff"].append(band_rms(ef[:, i]))
            r["tx"].append(band_rms(np.degrees(dq[:, i] * Jw[1, i])))   # deg
            r["ty"].append(band_rms(np.degrees(dq[:, i] * -Jw[0, i])))
            r["z"].append(band_rms(dq[:, i] * Jv[2, i] * 1e3))          # mm
            num = np.gradient(q[:, i], 1 / FS)
            f, Pnn = signal.welch(num, fs=FS, nperseg=1024); _, Pvv = signal.welch(qd[:, i], fs=FS, nperseg=1024)
            _, C = signal.coherence(num, qd[:, i], fs=FS, nperseg=1024)
            _, Ce = signal.coherence(qd[:, i], ef[:, i], fs=FS, nperseg=1024)
            r["dq_ratio"].append([np.sqrt(Pnn[(f >= a) & (f < b)].sum() / max(Pvv[(f >= a) & (f < b)].sum(), 1e-30)) for a, b in BANDS])
            r["dq_coh"].append([C[(f >= a) & (f < b)].mean() for a, b in BANDS])
            r["eff_coh"].append([Ce[(f >= a) & (f < b)].mean() for a, b in BANDS])
            m = (f > 40) & (f < 90)
            r["line60"].append([Pvv[np.argmin(abs(f - 60))] / np.median(Pvv[m])])
            hi = (f >= 5) & (f < 240); k = np.argmax(Pvv[hi] * f[hi] ** 0)  # largest velocity PSD above 5 Hz
            r["peak"].append([f[hi][k]])
        for k in rows:
            rows[k].append(r[k])
        f, P = signal.welch(qd, fs=FS, nperseg=2048, axis=0)
        Pacc = P if Pacc is None else Pacc + P

    chk = np.array(chk)
    print("\ncheck, linear sum of joint parts vs node FK tilt over %d runs: corr x %.4f-%.4f, y %.4f-%.4f; rms error / rms x %.3f-%.3f, y %.3f-%.3f" % (
        len(chk), chk[:, 0].min(), chk[:, 0].max(), chk[:, 1].min(), chk[:, 1].max(), chk[:, 2].min(), chk[:, 2].max(), chk[:, 3].min(), chk[:, 3].max()))
    hdr = "joint     " + "  ".join("%5g-%-5g" % b for b in BANDS) + "   (Hz; median over runs [min-max])"
    def table(key, title, fmt="%.3g"):
        a = np.array(rows[key])
        print("\n" + title + "\n" + hdr)
        for i in range(6):
            print("%-8s  " % NAMES[i] + "  ".join((fmt + " [" + fmt + "-" + fmt + "]") % (np.median(a[:, i, b]), a[:, i, b].min(), a[:, i, b].max()) for b in range(a.shape[2])))
    table("q", "joint position rms, mdeg")
    table("qd", "joint velocity rms, mrad/s")
    table("tx", "joint's own part of tilt_x, deg rms (parts can cancel)")
    table("ty", "joint's own part of tilt_y, deg rms (parts can cancel)")
    table("z", "joint's own part of far-corner height, mm rms (parts can cancel)")
    table("eff", "effort rms (as published by the driver)")
    table("dq_ratio", "d(position)/dt rms over reported velocity rms", "%.2f")
    table("dq_coh", "coherence d(position)/dt vs reported velocity", "%.2f")
    table("eff_coh", "coherence velocity vs effort", "%.2f")
    a = np.array(rows["line60"]); p = np.array(rows["peak"])
    print("\n60 Hz line in velocity (PSD at 60 Hz / median 40-90 Hz) and largest velocity PSD bin above 5 Hz")
    for i in range(6):
        print("%-8s  line %.1f [%.1f-%.1f]   peak %.1f Hz [%.1f-%.1f]" % (NAMES[i], np.median(a[:, i]), a[:, i].min(), a[:, i].max(), np.median(p[:, i]), p[:, i].min(), p[:, i].max()))

    if len(sys.argv) > 2:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
        for i in range(6):
            ax[0].loglog(f[1:], np.sqrt(Pacc[1:, i] / len(chk)), label=NAMES[i])
            ax[1].loglog(f[1:], np.sqrt(Pacc[1:, i] / len(chk)) / (2 * np.pi * f[1:]) * abs(Jv[2, i]) * 1e3, label=NAMES[i])
        ax[0].set(title="Joint velocity spectrum, mean of %d runs" % len(chk), xlabel="Hz", ylabel="rad/s per sqrt(Hz)")
        ax[1].set(title="Same, as far-corner height each joint makes alone", xlabel="Hz", ylabel="mm per sqrt(Hz)")
        for x in ax: x.grid(True, which="both", alpha=0.3); x.set_xlim(0.5, 250)
        ax[0].legend(fontsize=8); fig.tight_layout(); fig.savefig(sys.argv[2], dpi=110)


if __name__ == "__main__":
    main()
