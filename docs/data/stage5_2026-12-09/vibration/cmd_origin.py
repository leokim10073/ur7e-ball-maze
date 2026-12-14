"""cmd_origin.py <bag root> <video_vs_fk.csv> <out dir>: where the 2-8 Hz in /board/tilt_cmd comes from.

Per bag, per axis of the tilt command (as sent by PID / LQR / MPC):
1. reversals: sign changes of the command slope (dead band 0.02 rad/s) per second, and the share of
   command steps at the controller's rate limit (>= 95 % of max_rate).
2. harmonics: command PSD (Welch, 4 s windows). Power in the fundamental band F (1.5-5 Hz) and the
   shake band S (6.5-10 Hz). A rate-limited triangle wave puts 1/81 of its fundamental power in the
   3rd harmonic and 1/625 in the 5th, so if S is only harmonics, S/F is about 1-2 %. The same ratio
   is computed for a pure triangle built from this run's own reversal times (same slope, same turns),
   so the two can be compared directly.
3. wall hits: from /ball/state and /maze/map. A hit = ball within radius + 4 mm of a wall cell and a
   velocity change over 4 frames (0.13 s) of more than 0.12 m/s (tilt alone can give about 0.075).
   For each reversal: is there a hit in the 0.3 s before it? Compared with chance by shifting the hit
   times circularly (200 shifts of 1 s or more).
Across runs: Spearman correlation of command S power with the far tag's rest (video minus FK) in 5-10 Hz.
Run in maze-sim with maze_bringup on PYTHONPATH and the workspace sourced."""
import csv, glob, os, sys
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.signal import welch
from scipy.stats import spearmanr

bag_root, vfk_csv, out = sys.argv[1:4]
Path(out).mkdir(parents=True, exist_ok=True)
MAX_RATE = {"pid": 0.4, "lqr": 0.3, "mpc": 0.3}     # src/maze_control/config/*.yaml
R_BALL = 0.0125                                      # planner.yaml
DEAD = float(os.environ.get("DEAD", 0.02))           # rad/s
WIN = float(os.environ.get("WIN", 0.3))              # s, hit-before-reversal window
F_BAND, S_BAND = (1.5, 5.0), (6.5, 10.0)
rng = np.random.default_rng(0)


def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {m.name: m.type for m in r.get_all_topics_and_types()}
    want = ["/board/tilt_cmd", "/ball/state", "/maze/map"]
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
    cls = {t: get_message(types[t]) for t in want if t in types}
    cmd, ball, grid = [], [], None
    while r.has_next():
        topic, data, ns = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == "/board/tilt_cmd":
            cmd.append((ns * 1e-9, m.tilt_x, m.tilt_y))
        elif topic == "/ball/state":
            ball.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.x, m.y, m.vx, m.vy, m.tracking_ok))
        elif grid is None:
            g = m.walls
            grid = (np.array(g.data, dtype=int).reshape(g.info.height, g.info.width), g.info.resolution,
                    g.info.origin.position.x, g.info.origin.position.y)
    return np.array(cmd), np.array(ball), grid


def psd(y, fs):
    return welch(y - y.mean(), fs=fs, window="hann", nperseg=min(int(round(4 * fs)), len(y) // 2), detrend="constant")


def band(f, p, lo, hi):
    m = (f >= lo) & (f < hi)
    return float(np.trapz(p[m], f[m]))


def reversals(y, fs):
    """indices where the slope sign (with dead band, sign held through it) changes."""
    s = np.diff(y) * fs
    sg = np.zeros_like(s)
    last = 0.0
    for i, v in enumerate(s):
        if abs(v) > DEAD:
            last = np.sign(v)
        sg[i] = last
    return np.where((sg[1:] != sg[:-1]) & (sg[:-1] != 0))[0] + 1, s


def triangle(n, idx, fs, rate):
    """a pure triangle through this run's reversal times: slope +-rate, turning at idx."""
    turns = set(idx.tolist())
    tri, d = np.zeros(n), 1.0
    for i in range(1, n):
        if i in turns:
            d = -d
        tri[i] = tri[i - 1] + d * rate / fs
    return tri


rows = []
for b in sorted(glob.glob(f"{bag_root}/*_record/L*_run*")):
    if not Path(b, "metadata.yaml").exists():
        continue
    ctrl = Path(b).parent.name.split("_")[0]
    cmd, ball, grid = read(b)
    if len(cmd) < 100:
        continue
    t = cmd[:, 0]
    fs = round(1 / np.median(np.diff(t)))
    tg = np.arange(t[0], t[-1], 1 / fs)
    dur = tg[-1] - tg[0]
    # wall hits
    hits = np.array([])
    if grid is not None and len(ball):
        occ, res, ox, oy = grid
        dist = distance_transform_edt(occ < 50) * res          # m to the nearest wall cell
        bt, bx, by, vx, vy, ok = ball.T
        m = (bt >= t[0]) & (bt <= t[-1]) & (ok > 0.5)
        bt, bx, by, vx, vy = bt[m], bx[m], by[m], vx[m], vy[m]
        col = np.clip(((bx - ox) / res).astype(int), 0, occ.shape[1] - 1)
        row = np.clip(((by - oy) / res).astype(int), 0, occ.shape[0] - 1)
        near = dist[row, col] <= R_BALL + 0.004 + res / 2
        dv = np.zeros(len(bt))
        dv[2:-2] = np.hypot(vx[4:] - vx[:-4], vy[4:] - vy[:-4])
        cand = np.where(near & (dv > 0.12))[0]
        # one hit per event: keep the first frame of each run of candidates
        keep = cand[np.r_[True, np.diff(cand) > 3]] if len(cand) else cand
        hits = bt[keep]
    for ax, col_i in (("x", 1), ("y", 2)):
        y = np.interp(tg, t, cmd[:, col_i])
        idx, s = reversals(y, fs)
        at_lim = float(np.mean(np.abs(s) >= 0.95 * MAX_RATE[ctrl]))
        f, p = psd(y, fs)
        F, S = band(f, p, *F_BAND), band(f, p, *S_BAND)
        tri = triangle(len(y), idx, fs, MAX_RATE[ctrl])
        ft, pt = psd(tri, fs)
        Ft, St = band(ft, pt, *F_BAND), band(ft, pt, *S_BAND)
        # reversal <- hit within 0.3 s before
        rt = tg[idx]
        def frac(h):
            if len(h) == 0 or len(rt) == 0:
                return float("nan")
            return float(np.mean([np.any((h <= r) & (h > r - WIN)) for r in rt]))
        obs = frac(hits)
        chance = float(np.nanmean([frac(t[0] + (hits - t[0] + rng.uniform(1, dur - 1)) % dur) for _ in range(200)])) \
            if len(hits) else float("nan")
        rows.append({"bag": f"{Path(b).parent.name}/{Path(b).name}", "ctrl": ctrl, "axis": ax, "fs": fs,
                     "dur_s": round(dur, 1), "rev_per_s": round(len(idx) / dur, 2),
                     "cycle_hz": round(len(idx) / dur / 2, 2), "at_rate_limit": round(at_lim, 3),
                     "peak_hz": round(float(f[(f >= 0.5) & (f < 10)][np.argmax(p[(f >= 0.5) & (f < 10)])]), 2),
                     "F_deg2": round(F * (180 / np.pi) ** 2, 4), "S_deg2": round(S * (180 / np.pi) ** 2, 5),
                     "S_over_F_pct": round(100 * S / F, 2), "tri_S_over_F_pct": round(100 * St / Ft, 2),
                     "hits": len(hits), "hits_per_s": round(len(hits) / dur, 2),
                     "rev_after_hit": round(obs, 3), "rev_after_hit_chance": round(chance, 3)})
        print(rows[-1])

tag = os.environ.get("TAG", "")
with open(f"{out}/cmd_origin{tag}.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0]))
    w.writeheader(); w.writerows(rows)

# across runs: command S power (x + y) vs the far tag's rest in 5-10 Hz
S = {}
for r in rows:
    S[r["bag"]] = S.get(r["bag"], 0.0) + r["S_deg2"]
pairs = [(S[v["bag"]], float(v["res_P_px2"])) for v in csv.DictReader(open(vfk_csv))
         if v["tag"] == "tag1" and v["bag"] in S]
rho, pv = spearmanr(*zip(*pairs))
print(f"cmd S vs tag1 rest 5-10 Hz: n={len(pairs)} spearman={rho:.2f} p={pv:.3f}")
with open(f"{out}/cmd_origin_vs_video.txt", "w") as fh:
    fh.write(f"cmd S (6.5-10 Hz, x+y, deg^2) vs tag1 rest (5-10 Hz, px^2): n={len(pairs)} spearman={rho:.2f} p={pv:.3f}\n")
    for a, c in pairs:
        fh.write(f"{a:.5f},{c:.3f}\n")
