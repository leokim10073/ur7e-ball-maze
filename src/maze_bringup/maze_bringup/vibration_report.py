"""vibration_report <dir>... [--out <dir>]: board-vibration metrics for every run_report folder below the dirs.

Reads each folder's states.csv (one row per ball state, ~60 Hz) and summary.yaml. Writes vibration.csv
(one row per run) and <run>_psd.png (tilt command / measured tilt and cross-track spectra).
Band powers are in deg^2 (tilt) and mm^2 (cross-track). See maze_bringup.vibration for the bands.
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import yaml

from maze_bringup.vibration import (BANDS, at_limit_fraction, band_power, jumps_near, peak_freq, resample,
                                    sign_flip_rate, step_rms)

FS = 60.0
STILL_SPEED = 0.01      # m/s
STILL_ROWS = 30         # consecutive rows (0.5 s)
JUMP = math.radians(0.5)
JUMP_WINDOW = 2         # samples
DEG = 180.0 / math.pi


def _load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) if r[k] not in ("", None) else math.nan for r in rows])
            for k in rows[0]} if rows else {}


def _still_runs(speed):
    """[(start, end)) index ranges where speed < STILL_SPEED for at least STILL_ROWS rows."""
    out, start = [], None
    for i, s in enumerate(np.r_[speed, np.inf]):
        if s < STILL_SPEED:
            start = i if start is None else start
        elif start is not None:
            if i - start >= STILL_ROWS:
                out.append((start, i))
            start = None
    return out


def _bands(t, y, scale):
    tg, yg, _ = resample(t, y * scale, FS)
    try:
        return band_power(yg, FS, BANDS), yg
    except ValueError:
        return {k: math.nan for k in BANDS}, yg


def run_metrics(states_csv, max_tilt=0.08):
    """Vibration metrics of one run. Keys per axis (suffix _x/_y); see the module doc."""
    d = _load(states_csv)
    t = d["t"]
    m = {}
    dt = np.diff(t) * 1e3
    m["dt_p50_ms"] = float(np.percentile(dt, 50)) if len(dt) else math.nan
    m["dt_p99_ms"] = float(np.percentile(dt, 99)) if len(dt) else math.nan
    m["gaps"] = resample(t, np.zeros_like(t), FS)[2]
    ct, ctg = _bands(t, d["cross_track"], 1e3)
    for k, v in ct.items():
        m[f"ct_{k}_mm2"] = v
    m["ct_peak_hz"] = peak_freq(ctg, FS, 0.3, 8.0) if len(ctg) >= 32 else math.nan
    speed = np.hypot(d["vx"], d["vy"])
    for a in ("x", "y"):
        cmd, state = d[f"tilt_cmd_{a}"], d[f"tilt_state_{a}"]
        ok = np.isfinite(cmd)
        c = cmd[ok]
        cb, cg = _bands(t, cmd, DEG)
        sb, _ = _bands(t, state, DEG)
        for k in BANDS:
            m[f"cmd_{k}_deg2_{a}"] = cb[k]
            m[f"state_{k}_deg2_{a}"] = sb[k]
        total = sum(cb.values())
        m[f"cmd_H_share_{a}"] = cb["H"] / total if total > 0 else math.nan
        m[f"cmd_peak_hz_{a}"] = peak_freq(cg, FS, 0.3, 8.0) if len(cg) >= 32 else math.nan
        m[f"cmd_step_rms_deg_{a}"] = step_rms(c) * DEG
        still = [np.diff(cmd[s:e][np.isfinite(cmd[s:e])]) for s, e in _still_runs(speed)]
        still = np.concatenate(still) if still else np.array([])
        m[f"cmd_step_rms_still_deg_{a}"] = float(np.sqrt(np.mean(still ** 2))) * DEG if len(still) else math.nan
        m[f"cmd_flip_hz_{a}"] = sign_flip_rate(c, FS)
        m[f"cmd_at_limit_{a}"] = at_limit_fraction(c, max_tilt)
        plan = d["plan"][ok]
        events = np.flatnonzero(np.diff(plan) != 0)
        m[f"jumps_at_replan_{a}"], m[f"jumps_total_{a}"] = jumps_near(c, events, JUMP, JUMP_WINDOW)
    return m


def _plot(states_csv, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from scipy.signal import welch
    d = _load(states_csv)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for name, scale, ax in (("tilt_cmd_x", DEG, ax1), ("tilt_cmd_y", DEG, ax1), ("tilt_state_x", DEG, ax1),
                            ("tilt_state_y", DEG, ax1), ("cross_track", 1e3, ax2)):
        _, y, _ = resample(d["t"], d[name] * scale, FS)
        if len(y) >= 32:
            f, p = welch(y, fs=FS, nperseg=min(256, len(y) // 2), detrend="constant")
            ax.semilogy(f, p, label=name, ls="--" if "state" in name else "-")
    for ax in (ax1, ax2):
        for (lo, hi), c in zip(BANDS.values(), ("#eef", "#efe", "#fee")):
            ax.axvspan(lo, hi, color=c, zorder=0)
        ax.legend(fontsize=7)
    ax1.set_ylabel("deg^2/Hz")
    ax2.set_ylabel("mm^2/Hz")
    ax2.set_xlabel("Hz")
    ax1.set_title(Path(states_csv).parent.name, fontsize=9)
    fig.tight_layout()
    fig.savefig(png, dpi=90)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--out", default="vibration_out")
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for states in sorted(p for d in args.dirs for p in Path(d).rglob("states.csv")):
        run = states.parent
        summ = yaml.safe_load(open(run / "summary.yaml")) if (run / "summary.yaml").exists() else {}
        row = {"run": run.name, "controller": summ.get("controller", ""), "level": summ.get("level", ""),
               "run_no": summ.get("run", "")}
        row.update(run_metrics(states))
        rows.append(row)
        _plot(states, out / f"{run.name}_psd.png")
    if rows:
        with open(out / "vibration.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(f"{len(rows)} runs -> {out / 'vibration.csv'}")


if __name__ == "__main__":
    main()
