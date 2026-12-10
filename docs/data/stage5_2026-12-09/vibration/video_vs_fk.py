"""video_vs_fk.py <tags dir> <bag root> <video root> <out csv> <creation_times.csv>: per side video, fit each tag's vertical
track to the bag's FK tilt (tilt_state x, y, plus an offset) at the lag that fits best, then split the
tag's M and H band power into the part FK explains and the residual (px^2), with the residual's
peak frequency in 2-30 Hz, a P band (5-10 Hz) around that peak, and each tag's still floor (the
frames before the bag's first tilt_cmd, board held still) in the same bands. Run in maze-sim with maze_bringup on PYTHONPATH."""
import csv, datetime, glob, subprocess, sys
from pathlib import Path
import numpy as np
from maze_bringup.bag_vibration import read_bag
from maze_bringup.vibration import BANDS, band_power, peak_freq
B = dict(BANDS, P=(5.0, 10.0))  # P: around the 6.6-9.6 Hz peak

tags_dir, bag_root, vid_root, out_csv, ct_csv = sys.argv[1:6]   # ct_csv: name,creation_time (ffprobe)
CT = dict(l.strip().split(",", 1) for l in open(ct_csv) if l.strip())
bags = sorted(b for b in glob.glob(f"{bag_root}/*_record/L*_run*") if Path(b, "metadata.yaml").exists())
def bag_start(b):  # bag dir name is local time
    return datetime.datetime.strptime("_".join(Path(b).name.split("_")[2:4]), "%Y%m%d_%H%M%S").timestamp()
rows = []
for npz in sorted(glob.glob(f"{tags_dir}/*_tags.npz")):
    name = Path(npz).name[:-len("_tags.npz")]           # e.g. L2_PID_1
    lv, ctrl, k = name.split("_")
    mov = f"{vid_root}/{lv}/{ctrl}_{k}.mov"
    ct = CT[name]
    t0 = datetime.datetime.fromisoformat(ct.replace("Z", "+00:00")).timestamp()
    z = np.load(npz)
    tv = z["t"] + t0
    cands = [b for b in bags if f"/{ctrl.lower()}_record/{lv}_" in b and t0 - 5 < bag_start(b) < tv[-1]]
    if not cands:
        print(name, "no bag"); continue
    b = min(cands, key=lambda b: abs(bag_start(b) - t0))
    bd = read_bag(b, ["/board/tilt_state", "/board/tilt_cmd"])
    ts, first_cmd = bd["/board/tilt_state"], bd["/board/tilt_cmd"]["t"][0]
    fs = 1 / np.median(np.diff(z["t"]))
    for tag in ("tag0", "tag1"):
        if tag not in z.files: continue
        y = z[tag][:, 1]; ok = np.isfinite(y)
        if ok.mean() < 0.9: continue
        y = np.interp(z["t"], z["t"][ok], y[ok])
        best = None
        for lag in np.arange(-4.0, 4.0, 1 / fs):        # bag clock = video clock + lag
            g = tv + lag
            m = (g > ts["t"][0] + 0.5) & (g < ts["t"][-1] - 0.5)
            if m.sum() < 5 * fs: continue
            A = np.c_[np.interp(g[m], ts["t"], ts["x"]), np.interp(g[m], ts["t"], ts["y"]), np.ones(m.sum())]
            coef, *_ = np.linalg.lstsq(A, y[m], rcond=None)
            r = y[m] - A @ coef
            r2 = 1 - r.var() / y[m].var()
            if best is None or r2 > best[0]: best = (r2, lag, coef, A @ coef, r, y[m])
        r2, lag, coef, fit, res, ym = best
        bf, br, by = (band_power(v - v.mean(), fs, B) for v in (fit, res, ym))
        # still floor: the tag before the bag's first command (the board held still), same bands
        still = y[(tv + lag) < first_cmd - 0.2]
        bs = band_power(still - still.mean(), fs, B) if len(still) >= 128 else {k: float("nan") for k in B}
        rows.append({"video": name, "bag": f"{Path(b).parent.name}/{Path(b).name}", "tag": tag, "lag_s": round(lag, 3),
                     "r2": round(r2, 4), "px_per_deg": round(float(np.hypot(*coef[:2])) * np.pi / 180, 2),
                     **{f"tag_{k}_px2": round(by[k], 4) for k in B}, **{f"fk_{k}_px2": round(bf[k], 4) for k in B},
                     **{f"res_{k}_px2": round(br[k], 4) for k in B},
                     "res_peak_hz": round(peak_freq(res - res.mean(), fs, 2.0, 29.9), 2),
                     "still_s": round(len(still) / fs, 1), **{f"still_{k}_px2": round(bs[k], 4) for k in B}})
        print(rows[-1])
with open(out_csv, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
