#!/usr/bin/env python3
"""Rebuild tilt_control's output from a bag (it was not recorded): replay reference.cpp on the recorded
tilt_cmd, then per board axis  w_cmd = k_rot * (target - tilt_state) + feedforward  (small-angle form of
tilt_controller.cpp; the joint estimator, IK and joint accel limit are left out).
Usage: rebuild_lowlevel.py NPZ_DIR [PLOT.png]"""
import glob
import os
import sys
import numpy as np
from scipy import signal

P = dict(max_tilt=0.087, max_rate=0.5, max_accel=8.0, smoothing_tau=0.012, feedforward_tau=0.008,
         filter_position=False, k_rot=20.0)
K_MAX_PERIOD, K_CORR_TAU, K_RATE_TAU, K_STILL = 0.1, 0.02, 0.006, 1e-4
BANDS = [(0.5, 3), (3, 10), (10, 30), (30, 55), (55, 65), (65, 115), (115, 125), (125, 250)]


class Shaper:
    """reference.cpp, one axis pair."""

    def __init__(self, measured):
        m = np.clip(measured, -P["max_tilt"], P["max_tilt"])
        self.command = m.copy(); self.ramp_from = m.copy(); self.held = m.copy(); self.filtered = m.copy()
        self.value = m.copy(); self.target = m.copy()
        self.time = 0.0; self.ramp_start = 0.0; self.last_change = -1.0; self.period = 0.0
        self.rate = np.zeros(2); self.command_rate = np.zeros(2); self.ff = np.zeros(2)

    def set_command(self, tilt):
        c = np.clip(tilt, -P["max_tilt"], P["max_tilt"])
        if np.array_equal(c, self.command):
            return
        if self.last_change >= 0.0:
            iv = self.time - self.last_change
            if 0.0 < iv <= K_MAX_PERIOD:
                self.period = 0.5 * (self.period + iv) if self.period > 0.0 else iv
        self.last_change = self.time
        self.ramp_from = self.held.copy(); self.ramp_start = self.time; self.command = c

    def step(self, dt):
        self.time += dt
        s = min((self.time - self.ramp_start) / self.period, 1.0) if self.period > 0.0 else 1.0
        self.held = self.ramp_from + s * (self.command - self.ramp_from)
        alpha = 1.0 - np.exp(-dt / P["smoothing_tau"])
        prev = self.filtered.copy()
        self.filtered += alpha * (self.held - self.filtered)
        beta = 1.0 - np.exp(-dt / K_RATE_TAU)
        self.command_rate += beta * ((self.filtered - prev) / dt - self.command_rate)
        frate = np.clip(self.command_rate, -P["max_rate"], P["max_rate"])
        a = P["max_accel"]; dv = a * dt
        stop = lambda d: a * (np.sqrt(dt * dt + 2.0 * d / a) - dt)
        for i in range(2):
            e = self.filtered[i] - self.value[i]
            corr = min(stop(abs(e)), abs(e) / K_CORR_TAU)
            v_des = frate[i] + np.copysign(corr, e)
            e_cmd = self.command[i] - self.value[i]
            v_stop = stop(abs(e_cmd))
            v_des = min(v_des, v_stop) if e_cmd >= 0.0 else max(v_des, -v_stop)
            v = np.clip(v_des, self.rate[i] - dv, self.rate[i] + dv)
            v = np.clip(v, -P["max_rate"], P["max_rate"])
            if abs(frate[i]) <= K_STILL and abs(e) < abs(v) * dt and abs(e / dt - self.rate[i]) <= dv:
                v = e / dt
            nxt = np.clip(self.value[i] + v * dt, -P["max_tilt"], P["max_tilt"])
            self.rate[i] = (nxt - self.value[i]) / dt
            self.value[i] = nxt
        g = 1.0 - np.exp(-dt / P["feedforward_tau"])
        self.ff += g * (self.rate - self.ff)
        self.target += g * (self.value - self.target)


def rebuild(d):
    cmd, st = d["cmd"], d["st"]
    off = np.median(st[:, 0] - st[:, 1])            # bag receive time - header stamp of the joint state
    tc = cmd[:, 0] - off                             # command arrival on the joint-state stamp's clock
    k0 = np.searchsorted(st[:, 1], tc[0])
    sh = Shaper(st[k0, 2:4]); j = 0
    rows = []
    for k in range(k0 + 1, len(st)):
        t = st[k, 1]
        if t > tc[-1] + 0.05:
            break
        while j < len(tc) and tc[j] <= t:
            sh.set_command(cmd[j, 2:4]); j += 1
        dt = t - st[k - 1, 1]
        if not (0.0 < dt <= 0.02):
            continue
        sh.step(dt)
        tgt = sh.target if P["filter_position"] else sh.value
        w = P["k_rot"] * (tgt - st[k, 2:4]) + sh.ff
        rows.append([t, *sh.value, *sh.ff, *w, *st[k, 2:4], *sh.held, sh.period])
    return np.array(rows)


def band(x, fs=500.0):
    f, Pxx = signal.welch(x, fs=fs, nperseg=2048, detrend="linear")
    df = f[1] - f[0]
    return [np.sqrt(Pxx[(f >= lo) & (f < hi)].sum() * df) for lo, hi in BANDS], f, Pxx


def main(npz_dir, plot=None):
    print("bands Hz:", BANDS)
    print("run axis | rebuilt w_cmd rms deg/s per band | measured tilt rate rms deg/s per band | "
          "rms(ref - state) deg | ff share of w_cmd rms | max |w_cmd| deg/s")
    keep = {}
    for path in sorted(glob.glob(os.path.join(npz_dir, "*_run*.npz"))):
        name = os.path.basename(path)[:-4]
        r = rebuild(np.load(path))
        tu = np.arange(r[0, 0], r[-1, 0], 0.002)
        keep[name] = r
        for i, ax in enumerate("xy"):
            w = np.degrees(np.interp(tu, r[:, 0], r[:, 5 + i]))
            s = np.degrees(np.interp(tu, r[:, 0], r[:, 7 + i]))
            ff = np.degrees(np.interp(tu, r[:, 0], r[:, 3 + i]))
            bw, _, _ = band(w)
            bs, _, _ = band(np.gradient(s, 0.002))
            err = np.degrees(r[:, 1 + i] - r[:, 7 + i])
            print("%-12s %s | %s | %s | %.3f | %.2f | %.1f" % (
                name, ax, " ".join("%.2f" % v for v in bw), " ".join("%.2f" % v for v in bs),
                np.sqrt(np.mean(err ** 2)), np.std(ff) / np.std(w), np.abs(w).max()))
    np.save(os.path.join(npz_dir, "rebuilt.npy"), keep, allow_pickle=True)
    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(3, 2, figsize=(16, 11))
        for k, c in enumerate(("pid", "lqr", "mpc")):
            r = keep[c + "_L2_run1"]
            t = r[:, 0] - r[0, 0]
            a = axs[k, 0]
            a.plot(t, np.degrees(r[:, 6]), lw=0.7, label="rebuilt w_cmd y")
            a.plot(t, np.degrees(np.gradient(r[:, 8], r[:, 0])), lw=0.7, label="measured d/dt tilt_state y")
            a.set_xlim(6, 9); a.set_ylabel("deg/s"); a.set_title(c + " L2 run1: tilt rate, 3 s"); a.legend(); a.grid(alpha=0.3)
            a = axs[k, 1]
            tu = np.arange(r[0, 0], r[-1, 0], 0.002)
            for col, lab in ((6, "rebuilt w_cmd y"), (None, "measured rate y")):
                x = np.interp(tu, r[:, 0], r[:, 6]) if col else np.gradient(np.interp(tu, r[:, 0], r[:, 8]), 0.002)
                _, f, Pxx = band(np.degrees(x))
                a.loglog(f[1:], np.sqrt(Pxx[1:]), lw=0.8, label=lab)
            a.axvline(60, color="k", lw=0.4, ls=":"); a.set_title(c + " L2 run1: ASD [deg/s/rtHz]"); a.legend(); a.grid(alpha=0.3, which="both")
        plt.tight_layout(); plt.savefig(plot, dpi=75)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
