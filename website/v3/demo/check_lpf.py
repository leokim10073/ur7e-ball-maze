#!/usr/bin/env python3
"""Recompute the low-pass table of the Integration chapter from the recorded tilt commands.

    python3 website/v3/demo/check_lpf.py docs/data/stage5_2026-12-09

Each filter is applied causally to tilt_cmd_x / tilt_cmd_y of every *_record run (resampled to 60 Hz).
Printed: rms of the commanded tilt rate kept in 0.5-3 Hz and left in 6-12 Hz, and the phase delay at 1 Hz.
"""
import glob
import sys

import numpy as np
from scipy import signal


def band(x, lo, hi, fs=60):
    f, p = signal.welch(x, fs=fs, nperseg=min(256, len(x)))
    m = (f >= lo) & (f <= hi)
    return np.sqrt(np.trapz(p[m], f[m]))


def main(root):
    filters = {"1st order, 5 Hz": signal.butter(1, 5, fs=60), "2nd order, 5 Hz": signal.butter(2, 5, fs=60),
               "2nd order, 4 Hz": signal.butter(2, 4, fs=60), "2nd order, 8 Hz": signal.butter(2, 8, fs=60)}
    rows = {k: [] for k in filters}
    for path in sorted(glob.glob(f"{root}/*_record/*/states.csv")):
        d = np.genfromtxt(path, delimiter=",", names=True)
        for axis in ("tilt_cmd_x", "tilt_cmd_y"):
            ok = ~np.isnan(d[axis])
            t, u = d["t"][ok], d[axis][ok]
            if len(u) < 200:
                continue
            tu = np.arange(t[0], t[-1], 1 / 60)
            uu = np.interp(tu, t, u)
            for k, (b, a) in filters.items():
                r0, r1 = np.diff(uu) * 60, np.diff(signal.lfilter(b, a, uu)) * 60
                rows[k].append((band(r1, 0.5, 3) / band(r0, 0.5, 3), band(r1, 6, 12) / band(r0, 6, 12)))
    for k, (b, a) in filters.items():
        v = np.array(rows[k])
        _, h = signal.freqz(b, a, worN=[1.0], fs=60)
        print(f"{k}: {len(v)} axis-runs, steering kept {100*v[:,0].mean():.0f}%, shake band left "
              f"{100*v[:,1].mean():.0f}%, delay at 1 Hz {-np.angle(h[0])/(2*np.pi)*1000:.0f} ms")


if __name__ == "__main__":
    main(sys.argv[1])
