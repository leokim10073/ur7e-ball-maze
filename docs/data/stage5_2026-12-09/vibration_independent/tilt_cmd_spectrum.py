#!/usr/bin/env python3
"""Spectrum of the commanded tilt rate (/board/tilt_cmd, 60 Hz) per controller, with the band where
the cameras see the board move more than the encoders. Usage: tilt_cmd_spectrum.py W fig.png"""
import glob, os, sys
import numpy as np
from scipy import signal
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

BAND = (6.0, 12.0)      # board resonance band: cameras see 5-12x the encoder tilt here (sections 3, 8)
PEAK = (6.3, 9.3)       # resonance peak: per-run peak of overhead camera tilt_x minus FK
FS = 60.0
acc = {}
for p in sorted(glob.glob(sys.argv[1] + "/npz/*_run*.npz")):
    c = np.load(p)["cmd"]; n = os.path.basename(p)[:3]
    tu = np.arange(c[0, 1], c[-1, 1], 1 / FS)
    for k in (0, 1):
        x = np.gradient(np.interp(tu, c[:, 1], c[:, 2 + k]), 1 / FS)
        f, P = signal.welch(x, fs=FS, nperseg=128)
        a = acc.setdefault((n, k), [0, 0]); a[0] += P * len(tu); a[1] += len(tu)
df = f[1] - f[0]
fig, ax = plt.subplots(1, 2, figsize=(12, 4.3), sharey=True)
print("commanded tilt rate, rad/s rms: 0.5-3 Hz | 6-12 Hz | ratio | largest bin in 5-15 Hz")
for (n, k), (P, N) in sorted(acc.items()):
    P = P / N
    lo, hi = np.sqrt(P[(f >= 0.5) & (f < 3)].sum() * df), np.sqrt(P[(f >= BAND[0]) & (f < BAND[1])].sum() * df)
    m = (f >= 5) & (f < 15)
    print("%s tilt_%s  %.3f | %.3f | %.2f | %.1f Hz" % (n, "xy"[k], lo, hi, hi / lo, f[m][np.argmax(P[m])]))
    ax[k].semilogy(f[1:], np.sqrt(P[1:]), label=n.upper())
for k in (0, 1):
    ax[k].axvspan(*BAND, color="tab:red", alpha=0.10, label="board resonance band, 6-12 Hz")
    ax[k].axvspan(*PEAK, color="tab:red", alpha=0.18, label="resonance peak, 6.3-9.3 Hz")
    ax[k].set(title="Commanded tilt_%s rate (/board/tilt_cmd)" % "xy"[k], xlabel="Hz", xlim=(0, 30)); ax[k].grid(True, which="both", alpha=0.3)
ax[0].set_ylabel("rad/s per sqrt(Hz)"); ax[1].legend(fontsize=8)
fig.tight_layout(); fig.savefig(sys.argv[2], dpi=110)
