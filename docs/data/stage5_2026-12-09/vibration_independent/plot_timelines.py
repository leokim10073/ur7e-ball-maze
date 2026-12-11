#!/usr/bin/env python3
"""Two figures from the bag npz files. Usage: plot_timelines.py NPZ_DIR OUT_DIR"""
import os
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main(npz, out):
    # 1: command, FK tilt and ball velocity, 8 s of L2 run 1 per controller
    fig, axs = plt.subplots(6, 1, figsize=(18, 20))
    for k, c in enumerate(["pid", "lqr", "mpc"]):
        d = np.load(os.path.join(npz, "%s_L2_run1.npz" % c))
        cmd, st, ball = d["cmd"], d["st"], d["ball"]
        t0 = cmd[0, 1]
        for i in range(2):
            ax = axs[2 * k + i]
            ax.plot(st[:, 1] - t0, np.degrees(st[:, 2 + i]), label="tilt_state (FK) [deg]", lw=1)
            ax.step(cmd[:, 1] - t0, np.degrees(cmd[:, 2 + i]), where="post", label="tilt_cmd [deg]", lw=0.8)
            ax2 = ax.twinx()
            ax2.plot(ball[:, 1] - t0, ball[:, 4 + i] * 100, "g", lw=0.6, alpha=0.6)
            ax2.set_ylabel("ball v [cm/s] (green)")
            ax.set_xlim(4, 12); ax.set_title("%s L2 run1 tilt_%s" % (c, "xy"[i])); ax.grid(alpha=0.3); ax.legend(loc="upper left")
    plt.tight_layout(); plt.savefig(os.path.join(out, "fig_cmd_state_ball.png"), dpi=60); plt.close()

    # 2: overhead camera tilt against FK tilt
    fig, axs = plt.subplots(4, 1, figsize=(18, 14))
    for k, n in enumerate(["mpc_L2_run1", "lqr_L1_run2"]):
        d = np.load(os.path.join(npz, n + ".npz"))
        bp, st, cmd = d["bp"], d["st"], d["cmd"]
        rv = (R.from_quat(bp[:20, 5:9]).mean().inv() * R.from_quat(bp[:, 5:9])).as_rotvec()
        tx = np.degrees(rv[:, 1]); t = bp[:, 1] - 0.017 - cmd[0, 1]
        ax = axs[2 * k]
        ax.plot(st[:, 1] - cmd[0, 1], np.degrees(st[:, 2]), label="FK tilt_x (encoders)")
        ax.plot(t, tx, ".-", ms=3, lw=0.8, label="overhead camera tilt_x (PnP)")
        ax.step(cmd[:, 1] - cmd[0, 1], np.degrees(cmd[:, 2]), where="post", lw=0.5, color="gray", label="tilt_cmd")
        ax.set_xlim(2, 8); ax.legend(); ax.grid(alpha=0.3); ax.set_title(n + " [deg]")
        ax = axs[2 * k + 1]
        res = tx - np.interp(t + cmd[0, 1], st[:, 1], np.degrees(st[:, 2]))
        ax.plot(t, res - np.median(res), label="camera - FK tilt_x [deg]")
        ax.set_xlim(2, 8); ax.set_ylim(-1.5, 1.5); ax.legend(); ax.grid(alpha=0.3)
    plt.tight_layout(); plt.savefig(os.path.join(out, "fig_camera_vs_fk_time.png"), dpi=60); plt.close()


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
