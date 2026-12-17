#!/usr/bin/env python3
"""Board vibration sweep (tilt_probe sine runs, 2026-12-16): gain/phase per run, the x mode's natural
frequency and damping, and figures.

    vibration_sweep.py <data dir with sweep_index.txt and the run folders> [--out <dir>]

sweep_index.txt lines: <axis> <freq Hz> <amplitude deg> <run folder> (folder relative to the repo or to
the data dir; only the basename is used). Writes into --out (default: the data dir):
  gain_phase.csv, bode.png, ringdown.png, fits.yaml
Gain/phase: least squares of sin, cos, offset and a linear trend at the drive frequency over the steady
window (WIN after the first nonzero command; tilt_probe fades in over 0-1 s and out over 5-6 s of a 6 s
sine). Phase is relative to the command, in (-360, 0] (a lag), unwrapped along frequency per series.
"""
import argparse
import os
import sys

import numpy as np
import yaml

WIN = (2.0, 4.9)          # s after command start: past the fade-in and ~1 s of build-up
RING = (6.05, 7.0)        # s after command start: command is 0 from 6 s; the probe stops at ~7 s


def load(d, name):
    return np.genfromtxt(os.path.join(d, f"{name}.csv"), delimiter=",", names=True)


def t_start(cmd, ax):
    nz = np.flatnonzero(np.abs(cmd[f"tilt_{ax}"]) > 0)
    return cmd["t"][nz[0]]


def fit_sine(t, y, f):
    """Amplitude, phase (rad, of A sin(wt + phi)), residual std, amplitude std error."""
    w = 2 * np.pi * f
    A = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones_like(t), t - t.mean()])
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ c
    s = res.std(ddof=4)
    cov = s ** 2 * np.linalg.inv(A.T @ A)
    amp = np.hypot(c[0], c[1])
    amp_se = np.sqrt((c[0] ** 2 * cov[0, 0] + c[1] ** 2 * cov[1, 1]) / max(amp ** 2, 1e-30))
    return amp, np.arctan2(c[1], c[0]), s, amp_se


def analyse_run(d, ax, f):
    cmd, st, ar = load(d, "cmd"), load(d, "tilt_state"), load(d, "aruco")
    t0 = t_start(cmd, ax)
    other = "y" if ax == "x" else "x"
    out = {}
    for name, a in (("cmd", cmd), ("state", st), ("aruco", ar)):
        m = (a["t"] - t0 >= WIN[0]) & (a["t"] - t0 <= WIN[1])
        tt = a["t"][m] - t0
        out[name] = fit_sine(tt, a[f"tilt_{ax}"][m], f)
        if name == "aruco":
            out["aruco_cross"] = fit_sine(tt, a[f"tilt_{other}"][m], f)
            out["aruco_fs"] = (m.sum() - 1) / (tt[-1] - tt[0])
    return out


def wrap_lag(p):
    """Radians -> degrees in (-360, 0]."""
    d = np.degrees(p) % 360.0
    return d - 360.0 if d > 0 else d


def unwrap_series(freqs, phases):
    order = np.argsort(freqs)
    p = np.array(phases, float)[order]
    u = np.degrees(np.unwrap(np.radians(p)))
    u -= 360.0 * np.ceil(u[0] / 360.0)  # first point in (-360, 0]
    out = np.empty_like(u)
    out[order] = u
    return out


def damped(t, A, zeta, fn, phi, c):
    wn = 2 * np.pi * fn
    wd = wn * np.sqrt(max(1 - zeta ** 2, 1e-6))
    return A * np.exp(-zeta * wn * t) * np.sin(wd * t + phi) + c


def ringdown(d, ax):
    from scipy.optimize import curve_fit
    cmd, ar, st = load(d, "cmd"), load(d, "aruco"), load(d, "tilt_state")
    t0 = t_start(cmd, ax)
    m = (ar["t"] - t0 >= RING[0]) & (ar["t"] - t0 <= RING[1])
    t, y = ar["t"][m] - t0 - RING[0], ar[f"tilt_{ax}"][m]
    ms = (st["t"] - t0 >= RING[0]) & (st["t"] - t0 <= RING[1])
    arm_pp = float(np.degrees(np.ptp(st[f"tilt_{ax}"][ms]))) if ms.any() else float("nan")
    best = None
    for fn0 in (7.0, 7.5, 8.0, 8.5):
        for phi0 in np.linspace(-np.pi, np.pi, 8, endpoint=False):
            try:
                p, cov = curve_fit(damped, t, y, p0=[np.ptp(y) / 2, 0.05, fn0, phi0, y.mean()],
                                   bounds=([0, 0.0, 5.0, -10, -1], [1, 0.5, 11.0, 10, 1]), maxfev=20000)
            except RuntimeError:
                continue
            r = np.sqrt(np.mean((y - damped(t, *p)) ** 2))
            if best is None or r < best[2]:
                best = (p, cov, r)
    p, cov, r = best
    se = np.sqrt(np.diag(cov))
    return {"t": t, "y": y, "p": p, "se": se, "rms": r, "n": int(m.sum()),
            "fs": (m.sum() - 1) / (t[-1] - t[0]) if m.sum() > 1 else float("nan"), "arm_pp_deg": arm_pp}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("data")
    ap.add_argument("--out")
    a = ap.parse_args()
    out_dir = a.out or a.data
    rows = []
    for line in open(os.path.join(a.data, "sweep_index.txt")):
        if not line.strip() or line.startswith("#"):
            continue
        ax, f, amp, folder = line.split()[:4]
        d = os.path.join(a.data, os.path.basename(folder))
        r = analyse_run(d, ax, float(f))
        c, s, ar, cr = r["cmd"], r["state"], r["aruco"], r["aruco_cross"]
        rows.append(dict(axis=ax, freq=float(f), amp_deg=float(amp), run=os.path.basename(folder),
                         cmd_deg=np.degrees(c[0]),
                         state_gain=s[0] / c[0], state_gain_se=s[3] / c[0], state_phase=wrap_lag(s[1] - c[1]),
                         aruco_gain=ar[0] / c[0], aruco_gain_se=ar[3] / c[0], aruco_phase=wrap_lag(ar[1] - c[1]),
                         rel_gain=ar[0] / s[0], rel_phase=wrap_lag(ar[1] - s[1]),
                         cross_gain=cr[0] / c[0], aruco_resid_deg=np.degrees(ar[2]), aruco_fs=r["aruco_fs"]))
    # unwrap along frequency per axis and series (two amplitudes at x 7 Hz: unwrap each amplitude set with the rest)
    # main series: one run per frequency (the smallest amplitude), unwrapped along frequency; a second run at
    # the same frequency takes the branch nearest the main one. Steps > 90 deg between neighbours (x 6 -> 7 Hz)
    # leave the branch ambiguous: see the README.
    for ax in ("x", "y"):
        idx = [i for i, r in enumerate(rows) if r["axis"] == ax]
        main = {}
        for i in idx:
            f = rows[i]["freq"]
            if f not in main or rows[i]["amp_deg"] < rows[main[f]]["amp_deg"]:
                main[f] = i
        fs = sorted(main)
        if not fs:
            continue
        for key in ("state_phase", "aruco_phase", "rel_phase"):
            u = unwrap_series(fs, [rows[main[f]][key] for f in fs])
            ref = dict(zip(fs, u))
            for i in idx:
                v = rows[i][key]
                rows[i][key] = float(v + 360.0 * np.round((ref[rows[i]["freq"]] - v) / 360.0))
    keys = list(rows[0].keys())
    with open(os.path.join(out_dir, "gain_phase.csv"), "w") as fh:
        fh.write(",".join(keys) + "\n")
        for r in sorted(rows, key=lambda r: (r["axis"], r["freq"], r["amp_deg"])):
            fh.write(",".join(f"{r[k]:.5g}" if isinstance(r[k], float) else str(r[k]) for k in keys) + "\n")

    # --- x mode: half-power width on the board/arm ratio, and ring-down ---
    xs = sorted([r for r in rows if r["axis"] == "x"], key=lambda r: r["freq"])
    fx = np.array([r["freq"] for r in xs])
    gx = np.array([r["rel_gain"] for r in xs])
    # one point per frequency: prefer 0.08 deg near the peak
    uniq = {}
    for r in xs:
        if r["freq"] not in uniq or r["amp_deg"] < uniq[r["freq"]]["amp_deg"]:
            uniq[r["freq"]] = r
    fu = np.array(sorted(uniq))
    gu = np.array([uniq[f]["rel_gain"] for f in fu])
    k = int(np.argmax(gu))
    half = gu[k] / np.sqrt(2)

    def cross(i0, i1):
        f0, f1, g0, g1 = fu[i0], fu[i1], gu[i0], gu[i1]
        return f0 + (half - g0) * (f1 - f0) / (g1 - g0)

    lo = next((cross(i, i + 1) for i in range(k - 1, -1, -1) if gu[i] < half <= gu[i + 1]), None)
    hi = next((cross(i, i + 1) for i in range(k, len(fu) - 1) if gu[i] >= half > gu[i + 1]), None)
    hp = {"peak_freq_hz": float(fu[k]), "peak_board_over_arm": float(gu[k]), "half_power_level": float(half),
          "f_low_hz": None if lo is None else float(lo), "f_high_hz": None if hi is None else float(hi)}
    if lo is not None and hi is not None:
        fn = np.sqrt(lo * hi)
        hp.update(fn_hz=float(fn), zeta=float((hi - lo) / (2 * fn)))

    rd = {}
    rd_plot = []
    for r in xs:
        if 6.9 <= r["freq"] <= 8.1:
            res = ringdown(os.path.join(a.data, r["run"]), "x")
            A, z, fn, _, _ = res["p"]
            rd[f"x_{r['freq']:.1f}Hz_{r['amp_deg']:.2f}deg"] = {
                "run": r["run"], "fn_hz": float(fn), "fn_se": float(res["se"][2]), "zeta": float(z),
                "zeta_se": float(res["se"][1]), "start_amp_deg": float(np.degrees(A)),
                "fit_rms_deg": float(np.degrees(res["rms"])), "samples": res["n"], "fs_hz": float(res["fs"]),
                "arm_tilt_state_pp_deg": res["arm_pp_deg"]}
            rd_plot.append((r, res))
    fits = {"window_s": list(WIN), "ring_window_s": list(RING), "half_power_x_board_over_arm": hp, "ringdown_x": rd}
    with open(os.path.join(out_dir, "fits.yaml"), "w") as fh:
        yaml.safe_dump(fits, fh, sort_keys=False)

    # --- figures ---
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    for j, ax in enumerate(("x", "y")):  # an axis with no runs leaves its panels empty
        rr = sorted([r for r in rows if r["axis"] == ax], key=lambda r: r["freq"])
        for key, lab, col in (("state", "tilt_state (arm FK) / cmd", "C0"), ("aruco", "ArUco tilt / cmd", "C3")):
            for amp, mk in ((0.25, "o"), (0.08, "s")):
                sel = [r for r in rr if abs(r["amp_deg"] - amp) < 1e-6]
                if not sel:
                    continue
                f = [r["freq"] for r in sel]
                axs[0, j].errorbar(f, [r[f"{key}_gain"] for r in sel], yerr=[2 * r[f"{key}_gain_se"] for r in sel],
                                   fmt=mk + "-", color=col, ms=5, capsize=2,
                                   label=f"{lab}, {amp} deg", mfc=col if amp == 0.25 else "white")
                axs[1, j].plot(f, [r[f"{key}_phase"] for r in sel], mk + "-", color=col, ms=5,
                               mfc=col if amp == 0.25 else "white")
        axs[0, j].set_yscale("log")
        axs[0, j].axhline(1, color="0.6", lw=0.8)
        axs[0, j].set_title(f"axis {ax}")
        axs[0, j].set_ylabel("gain (log)")
        axs[1, j].set_ylabel("phase vs cmd (deg)")
        axs[1, j].set_xlabel("drive frequency (Hz)")
        axs[0, j].grid(True, which="both", alpha=0.3)
        axs[1, j].grid(True, alpha=0.3)
    axs[0, 0].legend(fontsize=7)
    fig.suptitle("2026-12-16 sine sweep: board tilt response (bars: 2 s.e. of the fit)")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "bode.png"), dpi=120)

    if rd_plot:
        fig, axs = plt.subplots(len(rd_plot), 1, figsize=(8, 2.2 * len(rd_plot)), sharex=True)
        axs = np.atleast_1d(axs)
        for axp, (r, res) in zip(axs, rd_plot):
            tt = np.linspace(0, res["t"][-1], 400)
            axp.plot(res["t"], np.degrees(res["y"]), ".", ms=4, label="ArUco tilt_x")
            axp.plot(tt, np.degrees(damped(tt, *res["p"])), "-", lw=1,
                     label=f"fit fn {res['p'][2]:.2f} Hz, zeta {res['p'][1]:.3f}")
            axp.set_title(f"x {r['freq']} Hz, {r['amp_deg']} deg: free ringing after the command ends", fontsize=9)
            axp.set_ylabel("deg")
            axp.legend(fontsize=7, loc="upper right")
            axp.grid(alpha=0.3)
        axs[-1].set_xlabel(f"s after command end (+{RING[0] - 6:.2f})")
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "ringdown.png"), dpi=120)

    for r in sorted(rows, key=lambda r: (r["axis"], r["freq"], r["amp_deg"])):
        print(f"{r['axis']} {r['freq']:4.1f} Hz {r['amp_deg']:.2f} deg | state {r['state_gain']:.2f}x {r['state_phase']:7.1f} | "
              f"aruco {r['aruco_gain']:5.2f}x +-{2 * r['aruco_gain_se']:.2f} {r['aruco_phase']:7.1f} | board/arm "
              f"{r['rel_gain']:5.2f}x {r['rel_phase']:7.1f} | cross {r['cross_gain']:.2f}x | fs {r['aruco_fs']:.1f}")
    print(yaml.safe_dump(fits, sort_keys=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
