#!/usr/bin/env python3
"""Per-run numbers for the vibration analysis. Usage: analyze_bags.py NPZ_DIR  (npz from extract_bag.py)"""
import glob
import os
import sys
import numpy as np
from scipy import signal

G57 = 5.0 / 7.0 * 9.81
BANDS = [(0.5, 1), (1, 3), (3, 6), (6, 10), (10, 30), (30, 250)]
RATE_LIMIT = {"pid": 0.4, "lqr": 0.3, "mpc": 0.3}


def swings(t, x, thr):
    """Zigzag turning points of x with reversal threshold thr -> (times, values)."""
    idx, val = [0], [x[0]]
    direction = 0
    for i in range(1, len(x)):
        if direction >= 0 and x[i] > val[-1] and direction == 1:
            idx[-1], val[-1] = i, x[i]
        elif direction <= 0 and x[i] < val[-1] and direction == -1:
            idx[-1], val[-1] = i, x[i]
        elif direction != 1 and x[i] - val[-1] > thr:
            idx.append(i); val.append(x[i]); direction = 1
        elif direction != -1 and val[-1] - x[i] > thr:
            idx.append(i); val.append(x[i]); direction = -1
    return t[np.array(idx)], np.array(val)


def band_rms(x, fs, weight=None):
    f, P = signal.welch(x, fs=fs, nperseg=min(len(x), int(fs * 4)), detrend="linear")
    if weight is not None:
        P = P * weight(f)
    df = f[1] - f[0]
    return [np.sqrt(P[(f >= lo) & (f < hi)].sum() * df) for lo, hi in BANDS]


def main(npz_dir):
    rows = {}
    for path in sorted(glob.glob(os.path.join(npz_dir, "*.npz"))):
        name = os.path.basename(path)[:-4]
        ctrl = name[:3]
        d = np.load(path)
        cmd, st, ball = d["cmd"], d["st"], d["ball"]
        t0, t1 = cmd[0, 1], cmd[-1, 1]
        tu = np.arange(t0, t1, 0.002)
        out = {}
        for i, ax in enumerate("xy"):
            s = np.degrees(np.interp(tu, st[:, 1], st[:, 2 + i]))
            c = np.degrees(np.interp(tu, cmd[:, 1], cmd[:, 2 + i]))  # linear interp = first-order hold
            out["state_rms_" + ax] = band_rms(s, 500)
            out["cmd_rms_" + ax] = band_rms(c, 500)
            out["state_rate_rms_" + ax] = band_rms(s, 500, lambda f: (2 * np.pi * f) ** 2)
            # edge displacement spectrum-free numbers
            ts, vs = swings(tu, s, 0.5)
            p2p = np.abs(np.diff(vs)); half = np.diff(ts)
            out["swings_per_s_" + ax] = len(p2p) / (t1 - t0)
            out["swing_p2p_med_" + ax] = float(np.median(p2p)) if len(p2p) else 0
            out["swing_halfperiod_med_" + ax] = float(np.median(half)) if len(half) else 0
            # command at the slew limit, per message
            r = np.diff(cmd[:, 2 + i]) / np.diff(cmd[:, 1])
            out["cmd_at_rate_limit_" + ax] = float((np.abs(r) > 0.95 * RATE_LIMIT[ctrl]).mean())
            # arm transfer cmd -> state
            f, Pcc = signal.welch(c, fs=500, nperseg=1000)
            _, Pcs = signal.csd(c, s, fs=500, nperseg=1000)
            _, coh = signal.coherence(c, s, fs=500, nperseg=1000)
            H = Pcs / Pcc
            out["arm_tf_" + ax] = [(fq, abs(H[k]), np.degrees(np.angle(H[k])), coh[k])
                                   for fq in (1, 2, 3, 5, 8, 12, 20) for k in [np.argmin(abs(f - fq))]]
            # tracking error state - cmd shifted by best lag
            lags = np.arange(0, 60)
            errs = [np.sqrt(np.mean((s[l:] - c[:len(c) - l]) ** 2)) for l in lags]
            out["lag_ms_" + ax] = int(lags[int(np.argmin(errs))] * 2)
            out["err_rms_at_lag_" + ax] = float(min(errs))
            out["overshoot_p95_" + ax] = float(np.percentile(np.abs(s), 99.5) - np.percentile(np.abs(c), 99.5))
            # ball: is the measured velocity swing what the tilt can produce by rolling?
            tb = np.arange(max(t0, ball[0, 1]), min(t1, ball[-1, 1]), 1 / 60)
            v = np.interp(tb, ball[:, 1], ball[:, 4 + i])
            th = np.interp(tb, st[:, 1], st[:, 2 + i])
            sos = signal.butter(2, [1.5, 10], btype="band", fs=60, output="sos")
            vh = signal.sosfiltfilt(sos, v)
            vmod = signal.sosfiltfilt(sos, np.cumsum(G57 * np.sin(th)) / 60)
            out["ball_v_hp_rms_" + ax] = float(np.sqrt(np.mean(vh ** 2)))
            out["ball_v_from_tilt_rms_" + ax] = float(np.sqrt(np.mean(vmod ** 2)))
        rows[name] = out
    np.save(os.path.join(npz_dir, "bag_numbers.npy"), rows, allow_pickle=True)

    def p(title, key, fmt="%.3f"):
        print("\n" + title)
        for n, o in rows.items():
            vals = []
            for ax in "xy":
                v = o[key + "_" + ax]
                vals.append(" ".join(fmt % q for q in v) if isinstance(v, list) else fmt % v)
            print("  %-12s x: %s | y: %s" % (n, vals[0], vals[1]))

    print("bands Hz:", BANDS)
    p("tilt_state rms per band [deg]", "state_rms", "%.4f")
    p("tilt_cmd (first-order hold) rms per band [deg]", "cmd_rms", "%.4f")
    p("tilt_state rate rms per band [deg/s]", "state_rate_rms", "%.2f")
    p("swings of tilt_state > 0.5 deg: reversals per s", "swings_per_s", "%.2f")
    p("  median peak-to-peak [deg]", "swing_p2p_med", "%.2f")
    p("  median half period [s]", "swing_halfperiod_med", "%.3f")
    p("share of tilt_cmd steps at the controller's rate limit", "cmd_at_rate_limit", "%.2f")
    p("state vs cmd: best lag [ms]", "lag_ms", "%d")
    p("  rms error at that lag [deg]", "err_rms_at_lag", "%.3f")
    p("ball v, 1.5-10 Hz band, measured rms [m/s]", "ball_v_hp_rms", "%.4f")
    p("  same band, predicted from tilt_state by rolling (5/7 g sin) [m/s]", "ball_v_from_tilt_rms", "%.4f")
    print("\narm transfer cmd -> state (freq Hz, gain, phase deg, coherence), mean over runs")
    for ctrl in ("pid", "lqr", "mpc"):
        for ax in "xy":
            a = np.array([o["arm_tf_" + ax] for n, o in rows.items() if n.startswith(ctrl)])
            m = a.mean(0)
            print("  %s %s: " % (ctrl, ax) + "  ".join("%g Hz %.2f %+.0f %.2f" % tuple(r) for r in m))


if __name__ == "__main__":
    main(sys.argv[1])
