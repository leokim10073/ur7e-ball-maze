"""bag_vibration <bag dir>... --out <dir>: vibration metrics a 60 Hz states.csv can't give, from a recorded bag.

- qd_line_60hz: the 60 Hz line (the tilt_cmd rate) in the measured joint velocities, as the PSD at
  60 +- 1 Hz over the median PSD in 40-90 Hz, max over the joints (H4).
- tilt_state_{M,H}_deg2: the FK board tilt (/board/tilt_state, ~500 Hz) in the M and H bands, x + y.
- cam_minus_fk_{M,H}_deg2: the camera's board tilt (/perception/board_pose) minus the FK tilt, after a
  least-squares map from FK (x, y) to the camera's (roll, pitch) (axes, signs and offset differ), at 60 Hz;
  cam_noise_{M,H}_deg2: the same before the first tilt_cmd, the camera's own floor (H5).
- cmd_dt_p99_ms, cmd_bursts: /board/tilt_cmd inter-arrival p99 and the count under 5 ms (H6).
- cmd_qd_{M,H}, cmd_qd_line_60hz: the same on /forward_velocity_controller/commands when the bag has it
  (recorded since 2026-12-10, or rebuilt by replay_tilt_control.sh).
Times: header stamps for /joint_states and /perception/board_pose, bag receive time for the rest.
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
from scipy.signal import welch

from maze_bringup.vibration import BANDS, band_power, resample

DEG = 180.0 / math.pi
STAMPED = {"/joint_states", "/perception/board_pose"}
VEL_CMD = "/forward_velocity_controller/commands"
TOPICS = ["/joint_states", "/board/tilt_cmd", "/board/tilt_state", "/perception/board_pose", VEL_CMD]


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def read_bag(path, topics):
    """{topic: {"t": ..., fields...}} for the topics present. JointState -> q, qd (N x 6); BoardTilt -> x, y;
    PoseStamped -> roll, pitch (of the pose's z axis); Float64MultiArray -> data (N x k)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {m.name: m.type for m in r.get_all_topics_and_types()}
    want = [t for t in topics if t in types]
    if not want:  # an empty filter would read every topic
        return {}
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    raw = {t: [] for t in want}
    while r.has_next():
        topic, data, ns = r.read_next()
        msg = deserialize_message(data, cls[topic])
        raw[topic].append((_stamp(msg) if topic in STAMPED else ns * 1e-9, msg))
    out = {}
    for topic, items in raw.items():
        if not items:
            continue
        t = np.array([x[0] for x in items])
        msgs = [x[1] for x in items]
        typ = types[topic]
        if typ.endswith("JointState"):
            names = list(msgs[0].name)
            order = [names.index(j) for j in sorted(names, key=_joint_key)][:6]
            out[topic] = {"t": t, "q": np.array([[m.position[i] for i in order] for m in msgs]),
                          "qd": np.array([[m.velocity[i] if len(m.velocity) > i else math.nan for i in order]
                                          for m in msgs])}
        elif typ.endswith("BoardTilt"):
            out[topic] = {"t": t, "x": np.array([m.tilt_x for m in msgs]), "y": np.array([m.tilt_y for m in msgs])}
        elif typ.endswith("PoseStamped"):
            rp = np.array([_roll_pitch(m.pose.orientation) for m in msgs])
            out[topic] = {"t": t, "roll": rp[:, 0], "pitch": rp[:, 1]}
        elif typ.endswith("Float64MultiArray"):
            out[topic] = {"t": t, "data": np.array([list(m.data) for m in msgs])}
    return out


_UR = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]


def _joint_key(name):
    for i, j in enumerate(_UR):
        if name.startswith(j):
            return i
    return 99


def _roll_pitch(q):
    """Roll and pitch of the pose's z axis (the board normal) in the parent frame."""
    x, y, z, w = q.x, q.y, q.z, q.w
    nx, ny, nz = 2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)
    return math.atan2(-ny, nz), math.atan2(nx, nz)


def _fs(t):
    return 1.0 / float(np.median(np.diff(t)))


def _line(qd, fs, f0=60.0):
    """PSD at f0 +- 1 Hz over the median PSD in 40-90 Hz, max over the columns."""
    best = math.nan
    for col in np.atleast_2d(qd.T):
        col = col[np.isfinite(col)]
        if len(col) < 256 or fs < 2 * 90:
            continue
        f, p = welch(col, fs=fs, nperseg=1024 if len(col) >= 2048 else len(col) // 2, detrend="constant")
        floor = np.median(p[(f >= 40) & (f <= 90)])
        peak = p[(f >= f0 - 1) & (f <= f0 + 1)].max()
        r = peak / floor if floor > 0 else (math.inf if peak > 0 else 0.0)
        best = r if math.isnan(best) else max(best, r)
    return best


def _bands_sum(t, cols, fs, scale=1.0):
    tot = {k: 0.0 for k in BANDS}
    for c in cols:
        _, y, _ = resample(t, c * scale, fs)
        try:
            for k, v in band_power(y, fs, BANDS).items():
                tot[k] += v
        except ValueError:
            return {k: math.nan for k in BANDS}
    return tot


def bag_metrics(path):
    d = read_bag(path, TOPICS)
    m = {}
    js = d.get("/joint_states")
    m["qd_line_60hz"] = _line(js["qd"], _fs(js["t"])) if js else math.nan
    ts = d.get("/board/tilt_state")
    if ts:
        b = _bands_sum(ts["t"], (ts["x"], ts["y"]), _fs(ts["t"]), DEG)
        m["tilt_state_M_deg2"], m["tilt_state_H_deg2"] = b["M"], b["H"]
    else:
        m["tilt_state_M_deg2"] = m["tilt_state_H_deg2"] = math.nan
    cmd = d.get("/board/tilt_cmd")
    first_cmd = cmd["t"][0] if cmd else math.inf
    if cmd and len(cmd["t"]) > 2:
        dt = np.diff(cmd["t"]) * 1e3
        m["cmd_dt_p99_ms"], m["cmd_bursts"] = float(np.percentile(dt, 99)), int(np.sum(dt < 5.0))
    else:
        m["cmd_dt_p99_ms"], m["cmd_bursts"] = math.nan, 0
    m.update(_cam_minus_fk(d.get("/perception/board_pose"), ts, first_cmd))
    vc = d.get(VEL_CMD)
    if vc:
        fs = _fs(vc["t"])
        b = _bands_sum(vc["t"], vc["data"].T, min(fs, 500.0))
        m["cmd_qd_M"], m["cmd_qd_H"] = b["M"], b["H"]
        m["cmd_qd_line_60hz"] = _line(vc["data"], fs)
    return m


def _cam_minus_fk(cam, ts, first_cmd, fs=60.0):
    nan = {k: math.nan for k in ("cam_minus_fk_M_deg2", "cam_minus_fk_H_deg2", "cam_noise_M_deg2", "cam_noise_H_deg2",
                                 "cam_lag_ms")}
    if not cam or not ts or len(cam["t"]) < 64:
        return nan
    t0, t1 = max(cam["t"][0], ts["t"][0]) + 0.1, min(cam["t"][-1], ts["t"][-1]) - 0.1
    grid = np.arange(t0, t1, 1 / fs)
    cams = [np.interp(grid, cam["t"], np.unwrap(c)) for c in (cam["roll"], cam["pitch"])]

    def residual(lag):
        """Camera minus the best linear map of FK shifted by lag (camera stamps late by lag), rad."""
        g = grid - lag
        fk = np.c_[np.interp(g, ts["t"], ts["x"]), np.interp(g, ts["t"], ts["y"]), np.ones(len(grid))]
        return [y - fk @ np.linalg.lstsq(fk, y, rcond=None)[0] for y in cams]

    # the camera's stamp and the joint states' clock need not agree: pick the lag (-100..100 ms) that
    # explains the most, else a pure delay shows up as a "wobble" proportional to the tilt rate
    lags = np.arange(-0.1, 0.1001, 0.002)
    lag = min(lags, key=lambda L: sum(float(np.sum(r ** 2)) for r in residual(L)))
    res = [r * DEG for r in residual(lag)]
    out = dict(nan)
    out["cam_lag_ms"] = float(lag * 1e3)
    try:
        b = [band_power(r, fs, BANDS) for r in res]
        out["cam_minus_fk_M_deg2"] = b[0]["M"] + b[1]["M"]
        out["cam_minus_fk_H_deg2"] = b[0]["H"] + b[1]["H"]
    except ValueError:
        return nan
    pre = grid < first_cmd
    if pre.sum() >= 64:
        b = [band_power(r[pre], fs, BANDS) for r in res]
        out["cam_noise_M_deg2"] = b[0]["M"] + b[1]["M"]
        out["cam_noise_H_deg2"] = b[0]["H"] + b[1]["H"]
    return out


def _plot(path, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = read_bag(path, ["/joint_states", VEL_CMD])
    fig, ax = plt.subplots(figsize=(8, 4))
    for topic, key, ls in (("/joint_states", "qd", "-"), (VEL_CMD, "data", "--")):
        if topic in d:
            fs = _fs(d[topic]["t"])
            for j, col in enumerate(d[topic][key].T):
                col = col[np.isfinite(col)]
                if len(col) >= 256:
                    f, p = welch(col, fs=fs, nperseg=min(1024, len(col) // 2), detrend="constant")
                    ax.semilogy(f, p, ls=ls, lw=0.8, label=f"{key} {_UR[j]}" if j < 6 else None)
    ax.axvline(60, color="k", lw=0.5)
    ax.set_xlabel("Hz")
    ax.set_ylabel("(rad/s)^2/Hz")
    ax.set_title(Path(path).name, fontsize=9)
    ax.legend(fontsize=6, ncol=2)
    fig.tight_layout()
    fig.savefig(png, dpi=90)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--out", default="bag_vibration_out")
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for b in args.bags:
        b = Path(b)
        if not (b / "metadata.yaml").exists():
            continue
        row = {"bag": f"{b.parent.name}/{b.name}"}
        row.update(bag_metrics(b))
        rows.append(row)
        _plot(b, out / f"{b.parent.name}_{b.name}_qd_psd.png")
        print(row["bag"], "done")
    if rows:
        keys = sorted({k for r in rows for k in r}, key=lambda k: (k != "bag", k))
        with open(out / "bag_vibration.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys, restval="")
            w.writeheader()
            w.writerows(rows)
    print(f"{len(rows)} bags -> {out / 'bag_vibration.csv'}")


if __name__ == "__main__":
    main()
