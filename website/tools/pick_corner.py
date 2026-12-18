"""Plot cross-track error against route progress for every L2 run, to choose the corner for chapter 05.

Run inside maze-sim from the repo root: python3 website/tools/pick_corner.py
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from corner_series import progress_along  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ROBOT = os.path.join(REPO, "docs/data/stage5_2026-12-09/{c}_record/*_L2_*")
SIM = os.path.join(REPO, "docs/data/sim_2026-12-10_main/L2/{c}/*")
OUT = os.path.join(REPO, "website/v3/assets")
CTRL = {"pid": "#2A7AD5", "lqr": "#EE6F2D", "mpc": "#0FA985"}

# Decided in corner_choice.md (Task 3).
CORNER_S = (0.82, 1.07)
RUNS = {"pid": "20261209_170847_robot_pid_record_L2_2",
        "lqr": "20261209_171105_robot_lqr_record_L2_1",
        "mpc": "20261209_171547_robot_mpc_record_L2_3"}
BAGS = {"pid": "pid_record/L2_run2_20261209_170830",
        "lqr": "lqr_record/L2_run1_20261209_171041",
        "mpc": "mpc_record/L2_run3_20261209_171528"}
SIM_RUNS = {"pid": "20261210_145258_pid_L2_001",
            "lqr": "20261210_145220_lqr_L2_000",
            "mpc": "20261210_145332_mpc_L2_001"}


def l2_route():
    s = open(os.path.join(REPO, "website/data.js")).read()
    return np.array(json.loads(s[s.index("{"):s.rindex("}") + 1])["levels"]["L2"]["route"]) / 1000.0


def load_states(folder):
    d = np.genfromtxt(os.path.join(folder, "states.csv"), delimiter=",", names=True)
    return d[d["tracking_ok"] > 0]


def runs(pattern):
    return {c: sorted(glob.glob(pattern.format(c=c))) for c in CTRL}


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    route = l2_route()
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for ax, (name, pat) in zip(axes, (("robot 12/09 record", ROBOT), ("MuJoCo 12/10", SIM))):
        for c, folders in runs(pat).items():
            for f in folders:
                d = load_states(f)
                s, cr = progress_along(route, np.c_[d["x"], d["y"]])
                ax.plot(s, cr * 1000, color=CTRL[c], lw=0.8, alpha=0.8)
        ax.set_title(name)
        ax.set_ylabel("cross-track (mm)")
        ax.grid(alpha=0.3)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    for ax in axes:
        ax.set_xticks(np.arange(0, seg[-1], 0.05), minor=True)
    axes[1].set_xlabel("route progress s (m)")
    os.makedirs(OUT, exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "corner_choice.png"), dpi=90)
    print("route length", seg[-1])


if __name__ == "__main__":
    main()
