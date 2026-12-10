"""transfer.py <data dir> <replays dir> <bag root> <out dir>: two checks behind VIBRATION.md.

1. cmd_to_fk.csv: per run (states.csv), the transfer from tilt command to measured (FK) tilt, per axis:
   |H| = |Pxy| / Pxx and the coherence, averaged over 2-4 Hz and 4-8 Hz (60 Hz grid, 4 s Welch windows).
2. replay_coherence.csv: per replay, the coherence of the rebuilt joint velocity commands with the
   measured joint velocities, per band, on the moving joints (1, 2, 3, 5), after the 6 ms lag.
Run in maze-sim with maze_bringup on PYTHONPATH."""
import csv, glob, sys
from pathlib import Path
import numpy as np
from scipy.signal import coherence, csd, welch
from maze_bringup.bag_vibration import VEL_CMD, read_bag
from maze_bringup.vibration import BANDS, resample

data, replays, bag_root, out = sys.argv[1:5]
Path(out).mkdir(parents=True, exist_ok=True)

def mean_in(f, v, lo, hi):
    m = (f >= lo) & (f < hi)
    return float(np.mean(v[m]))

rows = []
for f in sorted(glob.glob(f"{data}/*_record/**/states.csv", recursive=True)):
    r = list(csv.DictReader(open(f)))
    t = np.array([float(x["t"]) for x in r])
    row = {"run": str(Path(f).parent.relative_to(data))}
    for ax in ("x", "y"):
        c = np.array([float(x[f"tilt_cmd_{ax}"] or "nan") for x in r])
        s = np.array([float(x[f"tilt_state_{ax}"] or "nan") for x in r])
        ok = np.isfinite(c) & np.isfinite(s)
        _, cg, _ = resample(t[ok], c[ok], 60.0)
        _, sg, _ = resample(t[ok], s[ok], 60.0)
        n = min(240, len(cg) // 2)
        fr, pxy = csd(cg, sg, fs=60.0, nperseg=n)
        _, pxx = welch(cg, fs=60.0, nperseg=n)
        _, coh = coherence(cg, sg, fs=60.0, nperseg=n)
        for lo, hi in ((2, 4), (4, 8)):
            row[f"gain_{ax}_{lo}_{hi}"] = round(mean_in(fr, np.abs(pxy) / pxx, lo, hi), 3)
            row[f"coh_{ax}_{lo}_{hi}"] = round(mean_in(fr, coh, lo, hi), 3)
    rows.append(row)
with open(f"{out}/cmd_to_fk.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

rows = []
for rep in sorted(glob.glob(f"{replays}/*/metadata.yaml")):
    rep = Path(rep).parent
    ctrl, lv, run = rep.name.split("_")
    orig = [b for b in glob.glob(f"{bag_root}/{ctrl}_record/{lv}_{run}_*") if Path(b, "metadata.yaml").exists()][0]
    o = read_bag(orig, ["/joint_states", "/board/tilt_cmd"]); p = read_bag(rep, [VEL_CMD, "/board/tilt_cmd"])
    js, cmd = o["/joint_states"], p[VEL_CMD]
    tj = js["t"] - o["/board/tilt_cmd"]["t"][0] - 0.006
    tc = cmd["t"] - p["/board/tilt_cmd"]["t"][0]
    g = np.arange(max(tj[0], tc[0]) + 0.1, min(tj[-1], tc[-1]) - 0.1, 1 / 500)
    row = {"replay": rep.name, "bag": Path(orig).name}
    for k, (lo, hi) in BANDS.items():
        cs = []
        for j in (1, 2, 3, 5):
            fr, coh = coherence(np.interp(g, tc, cmd["data"][:, j]), np.interp(g, tj, js["qd"][:, j]), fs=500, nperseg=2000)
            cs.append(mean_in(fr, coh, lo, hi))
        row[f"coh_{k}"] = round(float(np.mean(cs)), 3)
    rows.append(row)
with open(f"{out}/replay_coherence.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
