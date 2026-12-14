#!/usr/bin/env python3
"""Record logs (states.csv): where do the ball-velocity swings that drive the tilt come from?
Usage: analyze_states.py docs/data/stage5_2026-12-09"""
import glob
import os
import sys
import numpy as np
from scipy import signal


def load(path):
    a = np.genfromtxt(path, delimiter=",", names=True)
    return a


def main(root):
    print("run | n | rest: v rms mm/s (x,y), pos rms um | moving: band 1.5-10 Hz v rms mm/s near wall (<2 mm) / free (>5 mm), "
          "share near wall | tilt_state 1.5-10 Hz rms deg near wall / free | v sign flips per s near wall / free")
    for c in ("pid", "lqr", "mpc"):
        for path in sorted(glob.glob(os.path.join(root, c + "_record", "2026*", "states.csv"))):
            a = load(path)
            t = a["stamp"]
            name = os.path.basename(os.path.dirname(path)).split("robot_")[1]
            has_cmd = np.isfinite(a["tilt_cmd_x"])
            first = np.argmax(has_cmd)
            rest = slice(0, first)
            v_rest = (np.std(a["vx"][rest]), np.std(a["vy"][rest])) if first > 20 else (np.nan, np.nan)
            p_rest = np.hypot(np.std(a["x"][rest]), np.std(a["y"][rest])) if first > 20 else np.nan
            m = slice(first, len(t))
            tt = t[m]
            fs = 1.0 / np.median(np.diff(tt))
            sos = signal.butter(2, [1.5, 10], btype="band", fs=fs, output="sos")
            vh = np.hypot(signal.sosfiltfilt(sos, a["vx"][m]), signal.sosfiltfilt(sos, a["vy"][m]))
            th = np.hypot(signal.sosfiltfilt(sos, np.nan_to_num(a["tilt_state_x"][m])),
                          signal.sosfiltfilt(sos, np.nan_to_num(a["tilt_state_y"][m])))
            wc = a["wall_clearance"][m]
            # "near" = within 0.25 s of a sample closer than 2 mm to a wall
            k = int(0.25 * fs)
            near = np.convolve((wc < 0.002).astype(float), np.ones(2 * k + 1), "same") > 0
            free = ~near & (wc > 0.005)
            rms = lambda x, q: np.sqrt(np.mean(x[q] ** 2)) if q.sum() > 10 else np.nan
            def flips(q):
                n = 0
                for v in (a["vx"][m], a["vy"][m]):
                    s = np.sign(v) * (np.abs(v) > 0.01)
                    n += np.sum((s[1:] * s[:-1] < 0) & q[1:])
                return n / max(q.sum() / fs, 1e-9)
            print("%-22s %5d | %.2f %.2f, %.0f | %.1f / %.1f, %.2f | %.2f / %.2f | %.1f / %.1f" % (
                name, len(t), v_rest[0] * 1e3, v_rest[1] * 1e3, p_rest * 1e6,
                rms(vh, near) * 1e3, rms(vh, free) * 1e3, near.mean(),
                np.degrees(rms(th, near)), np.degrees(rms(th, free)), flips(near), flips(free)))


if __name__ == "__main__":
    main(sys.argv[1])
