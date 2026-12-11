"""Sim (latest main) vs robot 2026-12-09 record runs: outcome and command/tilt bands, per level and controller."""
import csv, glob, sys, yaml
import numpy as np
from pathlib import Path
V = sys.argv[1]
rows = []
def add(platform, summ_dirs, vib_csv):
    vib = {r["run"]: r for r in csv.DictReader(open(vib_csv))}
    for d in summ_dirs:
        s = yaml.safe_load(open(Path(d, "summary.yaml")))
        v = vib.get(Path(d).name)
        if v is None: continue
        f = lambda k: float(v[k + "_x"]) + float(v[k + "_y"])
        rows.append(dict(p=platform, lv=s["level"], c=s["controller"], ok=s["end"] == "goal",
                         t=s.get("time_to_goal_s"), wh=s["wall_hits"], ct=s["cross_track_mean_mm"], rp=s["replans"],
                         cM=f("cmd_M_deg2"), sM=f("state_M_deg2"), cH=f("cmd_H_deg2"), sH=f("state_H_deg2"),
                         flip=(float(v["cmd_flip_hz_x"]) + float(v["cmd_flip_hz_y"])) / 2,
                         lim=(float(v["cmd_at_limit_x"]) + float(v["cmd_at_limit_y"])) / 2))
add("robot", sorted(glob.glob(f"{V}/docs/data/stage5_2026-12-09/*_record/2026*")), f"{V}/docs/data/stage5_2026-12-09/vibration/vibration.csv")
add("sim", sorted(glob.glob("L*/*/2026*")), "vibration/vibration.csv")
med = lambda a: f"{np.median(a):.3g}" if a else "-"
rng = lambda a: f"{min(a):.3g}-{max(a):.3g}" if a else "-"
print("| Level | Ctrl | Platform | Goal | Time median (s) | Wall hits median | Cross-track mean (mm) | Replans median | cmd M (deg²) | tilt M (deg²) | cmd H (deg²) | tilt H (deg²) | sign flips (Hz) | at limit |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
for lv in ("L1", "L2"):
    for c in ("pid", "lqr", "mpc"):
        for p in ("robot", "sim"):
            g = [r for r in rows if (r["p"], r["lv"], r["c"]) == (p, lv, c)]
            if not g: continue
            G = lambda k: [r[k] for r in g if r[k] is not None]
            t = [r["t"] for r in g if r["ok"]]
            print(f"| {lv} | {c.upper()} | {p} | {sum(r['ok'] for r in g)}/{len(g)} | {med(t)} | {med(G('wh'))} | {med(G('ct'))} | {med(G('rp'))} | "
                  f"{rng(G('cM'))} | {rng(G('sM'))} | {rng(G('cH'))} | {rng(G('sH'))} | {rng(G('flip'))} | {rng(G('lim'))} |")
