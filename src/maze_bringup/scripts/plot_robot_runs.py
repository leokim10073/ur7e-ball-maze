#!/usr/bin/env python3
"""Robot runs like the sim's c3 path figure: the ball's path over the CAD walls per controller
(green: goal, red: not), plus per-run time series (speed, cross-track, wall clearance) with
stalls marked. Reads run_report folders (summary.yaml + states.csv).

    python3 src/maze_bringup/scripts/plot_robot_runs.py runs/robot_<date> -o <out_prefix> [--level L1]
    python3 src/maze_bringup/scripts/plot_robot_runs.py docs/data/stage5_2026-12-07 -o docs/figures/stage5_L1_2026-12-07
Run from the repo root (maze_CAD/scripts is read for the walls and the goal). Runs tracked < 50 %%
(--min-tracking) are skipped: no ball, nothing to plot. One panel per <root>/<group>/ folder (pid, lqr,
pid_integral, ...), sorted by name: the folder, not the summary's controller, so variants of one
controller get their own panels.
"""
import argparse
import glob
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

GREEN, RED, WALL, INK2, ORANGE, BLUE = "#2a9d55", "#d1495b", "#777777", "#52514e", "#eb6834", "#2a78d6"


def cad(level):
    sys.path.insert(0, os.path.join(os.getcwd(), "maze_CAD", "scripts"))
    import maze_params as mp
    import levels as lv
    L = lv.LEVELS[level]
    half = mp.P["base"] / 2
    walls = [(x - half, y - half, w, h) for x, y, w, h in mp.wall_rects(L)]
    gx, gy = mp.cell_center(L, L["goal"])
    sx, sy = mp.cell_center(L, L["start"])
    return walls, (gx - half, gy - half), mp.P["goal_d"] / 2, (sx - half, sy - half)


def load(run):
    s = yaml.safe_load(open(os.path.join(run, "summary.yaml")))
    d = np.genfromtxt(os.path.join(run, "states.csv"), delimiter=",", names=True)
    return s, d


def stalls(t, x, y, ok, dmax=0.010, tmin=2.0):
    """(t0, t1) spans of at least tmin s where the tracked ball stays within dmax of where the span
    started (speed alone is too noisy: a stuck ball rocks at 5-30 mm/s)."""
    slow = np.zeros(len(t), bool)
    j = 0
    for i in range(len(t)):
        while t[j] < t[i] - tmin:
            j += 1
        k = slice(j, i + 1)
        if ok[k].all() and np.hypot(x[k] - x[i], y[k] - y[i]).max() < dmax and t[i] - t[j] >= tmin * 0.9:
            slow[j:i + 1] = True
    out, i = [], 0
    while i < len(t):
        if slow[i]:
            j = i
            while j + 1 < len(t) and slow[j + 1]:
                j += 1
            if t[j] - t[i] >= tmin:
                out.append((t[i], t[j]))
            i = j + 1
        else:
            i += 1
    return out


def board(ax, walls, goal, goal_r, start):
    for x, y, w, h in walls:
        ax.add_patch(plt.Rectangle((x, y), w, h, color=WALL, lw=0))
    ax.add_patch(plt.Circle(goal, goal_r, fill=False, ls="--", color="k", lw=1))
    ax.plot(*start, marker="s", ms=6, mfc="none", color=INK2)
    ax.set_xlim(-150, 150); ax.set_ylim(-150, 150); ax.set_aspect("equal")
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.grid(alpha=0.3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", help="folder with <controller>/<run>/summary.yaml")
    ap.add_argument("-o", "--out", required=True, help="output prefix (<out>_paths.png, <out>_<label>.png)")
    ap.add_argument("--level", default="L1")
    ap.add_argument("--min-tracking", type=float, default=50.0, help="skip runs tracked less than this %%")
    a = ap.parse_args()
    walls, goal, goal_r, start = cad(a.level)

    runs = sorted(glob.glob(os.path.join(a.root, "*", "*", "summary.yaml")))
    by_ctrl = {}
    for f in runs:
        run = os.path.dirname(f)
        s, d = load(run)
        if (s.get("tracking_ok_pct") or 0) < a.min_tracking:
            print(f"skip {run}: tracking {s.get('tracking_ok_pct')}% (end {s.get('end')})")
            continue
        by_ctrl.setdefault(os.path.basename(os.path.dirname(run)), []).append((run, s, d))   # folder: pid, pid_integral, ...

    # 1. paths per controller, like c3_*_sim_paths.png
    ctrls = sorted(by_ctrl)
    fig, axs = plt.subplots(1, len(ctrls), figsize=(5.6 * len(ctrls), 5.6), squeeze=False)
    for ax, c in zip(axs[0], ctrls):
        board(ax, walls, goal, goal_r, start)
        n_ok = 0
        for run, s, d in by_ctrl[c]:
            m = d["tracking_ok"] > 0
            col = GREEN if s.get("success") else RED
            n_ok += bool(s.get("success"))
            ax.plot(d["x"][m] * 1e3, d["y"][m] * 1e3, color=col, lw=1.1, alpha=0.8)
            if not s.get("success"):
                ax.plot(d["x"][m][-1] * 1e3, d["y"][m][-1] * 1e3, "kx", ms=8)
            t = d["t"] - d["t"][0]
            v = np.hypot(d["vx"], d["vy"])
            for t0, t1 in stalls(t, d["x"], d["y"], d["tracking_ok"]):
                k = (t >= t0) & (t <= t1)
                ax.plot(np.median(d["x"][k]) * 1e3, np.median(d["y"][k]) * 1e3, "o", ms=5 + 1.5 * (t1 - t0),
                        mfc="none", color=ORANGE, mew=1.5)
        ax.set_title(f"{c} ({by_ctrl[c][0][1].get('controller_config', '')}): {n_ok}/{len(by_ctrl[c])} goal", fontsize=10)
    fig.suptitle(f"{a.level}, robot: ball paths from /ball/state\n(green: goal, red: not, x: where it stopped; "
                 "orange: stalled > 2 s, size = duration; dashed: goal)", fontsize=9)
    fig.tight_layout()
    fig.savefig(a.out + "_paths.png", dpi=130)
    print("wrote", a.out + "_paths.png")

    # 2. one figure per run: path coloured by time + time series
    for c in ctrls:
        for run, s, d in by_ctrl[c]:
            t = d["t"] - d["t"][0]
            m = d["tracking_ok"] > 0
            v = np.hypot(d["vx"], d["vy"]) * 1e3
            st = stalls(t, d["x"], d["y"], d["tracking_ok"])
            fig = plt.figure(figsize=(14, 6.2))
            gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.5])
            ax = fig.add_subplot(gs[:, 0]); board(ax, walls, goal, goal_r, start)
            sc = ax.scatter(d["x"][m] * 1e3, d["y"][m] * 1e3, c=t[m], s=4, cmap="viridis")
            fig.colorbar(sc, ax=ax, fraction=0.046, pad=0.02, label="t (s)")
            for t0, t1 in st:
                k = (t >= t0) & (t <= t1)
                ax.annotate(f"{t1 - t0:.0f} s", (np.median(d["x"][k]) * 1e3, np.median(d["y"][k]) * 1e3),
                            xytext=(8, 8), textcoords="offset points", color=ORANGE, fontsize=9, weight="bold")
            ok = "goal" if s.get("success") else s.get("end")
            ax.set_title(f"{os.path.basename(run)}\n{ok}, {s.get('time_to_goal_s') or '-'} s, "
                         f"{s.get('wall_hits')} wall hits, {s.get('replans')} replans", fontsize=9)
            rows = [("speed (mm/s)", v, None),
                    ("cross-track (mm)", d["cross_track"] * 1e3, None),
                    ("wall clearance (mm)", d["wall_clearance"] * 1e3, 0.0)]
            for i, (lab, y, ref) in enumerate(rows):
                a2 = fig.add_subplot(gs[i, 1])
                a2.plot(t, np.where(m, y, np.nan), color=BLUE if i != 2 else INK2, lw=1)
                if ref is not None:
                    a2.axhline(ref, color=RED, lw=0.8, ls="--")
                for t0, t1 in st:
                    a2.axvspan(t0, t1, color=ORANGE, alpha=0.15, lw=0)
                a2.set_ylabel(lab); a2.grid(alpha=0.3)
                if i < 2:
                    a2.tick_params(labelbottom=False)
            a2.set_xlabel("t from the first route (s); orange: stalled > 2 s")
            fig.tight_layout()
            out = f"{a.out}_{os.path.basename(run)}.png"
            fig.savefig(out, dpi=120)
            plt.close(fig)
            print("wrote", out, "stalls:", [(round(a0, 1), round(b0 - a0, 1)) for a0, b0 in st])


if __name__ == "__main__":
    main()
