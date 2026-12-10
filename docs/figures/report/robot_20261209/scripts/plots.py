import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

D = Path(sys.argv[1])
OUT = Path(sys.argv[2])
OUT.mkdir(parents=True, exist_ok=True)
rows = json.loads((D / "runs.json").read_text())
traces = json.loads((D / "traces.json").read_text())
walls = json.loads((D / "walls.json").read_text())

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": "#999999",
                     "axes.labelcolor": "#191919", "xtick.color": "#666666", "ytick.color": "#666666",
                     "axes.spines.top": False, "axes.spines.right": False})
TXT, TXT2, GRID = "#191919", "#666666", "#e6e6e6"
CTRL = ["pid", "lqr", "mpc"]
NAME = {"pid": "PID", "lqr": "LQR", "mpc": "MPC"}
COL = {"pid": "#257de0", "lqr": "#f47230", "mpc": "#00b894"}   # categorical slots 1-3
GOAL = {"L1": (0.12, -0.072), "L2": (-0.04114, 0.04114)}

# ---------------------------------------------------------------- 1. paths
fig, axs = plt.subplots(2, 3, figsize=(12, 8.4))
for i, lv in enumerate(["L1", "L2"]):
    for j, c in enumerate(CTRL):
        ax = axs[i, j]
        ax.add_patch(Rectangle((-0.15, -0.15), 0.3, 0.3, fc="#faf7ef", ec="none"))
        for x0, x1, y0, y1 in walls[lv]:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#555555", ec="none"))
        ax.add_patch(Circle(GOAL[lv], 0.017, fc="none", ec=TXT, lw=1.2, ls="--"))
        runs = [r for r in rows if r["controller"] == c and r["level"] == lv]
        for r in runs:
            b = np.array(traces[f"{c}_{lv}_{r['run']}"]["ball"])
            ax.plot(b[:, 1], b[:, 2], color=COL[c], lw=1.4, alpha=0.75, solid_capstyle="round")
            for d, sx, sy in r["stalls"]:
                ax.plot(sx / 1e3, sy / 1e3, marker="o", ms=9, mfc="none", mec=TXT, mew=1.5)
        b0 = np.array(traces[f"{c}_{lv}_{runs[0]['run']}"]["ball"])[0]
        ax.plot(b0[1], b0[2], marker="s", ms=7, color=TXT)
        ts = [r["time_s"] for r in runs]
        hits = [r["wall_hits"] for r in runs]
        ax.set_title(f"{NAME[c]} · {lv}   {len(runs)}/{len(runs)} goal · median {np.median(ts):.1f} s · "
                     f"mean {np.mean(hits):.0f} contacts", fontsize=10, color=TXT, loc="left")
        ax.set_xlim(-0.155, 0.155)
        ax.set_ylim(-0.155, 0.155)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
fig.text(0.01, 0.005, "Ball centre from /ball/state, one line per run, robot 2026-12-09 afternoon.  "
         "■ start   ◌ goal pocket   ○ stall > 0.5 s (LQR L2 run 3: 3.3 s at the tile seam, (129, −22) mm)",
         fontsize=9, color=TXT2)
fig.tight_layout(rect=(0, 0.02, 1, 1))
fig.savefig(OUT / "robot_paths_20261209.png", dpi=200, facecolor="white")
plt.close(fig)

# ---------------------------------------------------------------- 2. time and contacts (two charts, one axis each)
fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
for ax, key, lab in [(axs[0], "time_s", "time to goal (s)"), (axs[1], "wall_hits", "wall contacts per run")]:
    xt, xl = [], []
    for i, lv in enumerate(["L1", "L2"]):
        for j, c in enumerate(CTRL):
            x = i * 4 + j
            v = np.array([r[key] for r in rows if r["controller"] == c and r["level"] == lv], float)
            jit = np.linspace(-0.12, 0.12, len(v)) if len(v) > 1 else [0]
            ax.scatter(x + np.asarray(jit), v, s=46, color=COL[c], edgecolor="white", linewidth=1.5, zorder=3)
            ax.plot([x - 0.3, x + 0.3], [np.median(v)] * 2, color=TXT, lw=2, zorder=4)
            ax.text(x + 0.34, np.median(v), f"{np.median(v):.1f}" if key == "time_s" else f"{np.median(v):.0f}",
                    va="center", fontsize=8.5, color=TXT)
            xt.append(x)
            xl.append(NAME[c])
        ax.text(i * 4 + 1, -0.17, lv, transform=ax.get_xaxis_transform(), ha="center", fontsize=10.5,
                weight="bold", color=TXT)
    ax.set_xticks(xt, xl)
    ax.set_ylim(0, None)
    ax.set_ylabel(lab)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
axs[0].set_title("Time to goal, robot (dots: runs, bar: median)", loc="left", fontsize=11, color=TXT)
axs[1].set_title("Wall contacts per run, from /ball/state", loc="left", fontsize=11, color=TXT)
fig.text(0.01, 0.01, "All 20 runs reached the goal. Contacts: estimated ball surface within 0.5 mm of a CAD wall.\n"
         "At its closest the estimate sits 2–4 mm inside a wall, so compare contacts between controllers, not as absolute counts.",
         fontsize=8.5, color=TXT2)
fig.tight_layout(rect=(0, 0.08, 1, 1))
fig.savefig(OUT / "robot_time_contacts_20261209.png", dpi=200, facecolor="white")
plt.close(fig)

# ---------------------------------------------------------------- 3. speed over time, L2, median run of each
fig, axs = plt.subplots(3, 1, figsize=(10, 6.4), sharex=True, sharey=True)
for ax, c in zip(axs, CTRL):
    runs = sorted([r for r in rows if r["controller"] == c and r["level"] == "L2"], key=lambda r: r["time_s"])
    r = runs[len(runs) // 2]
    b = np.array(traces[f"{c}_L2_{r['run']}"]["ball"])
    t = b[:, 0] - b[0, 0]
    v = np.hypot(np.gradient(b[:, 1], b[:, 0]), np.gradient(b[:, 2], b[:, 0]))
    k = 9
    vs = np.convolve(v, np.ones(k) / k, mode="same")
    ax.plot(t, vs * 1e3, color=COL[c], lw=2)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.text(0.995, 0.95, f"{NAME[c]}  ({r['run'].replace('run', 'run ')}, {r['time_s']:.1f} s, mean "
            f"{r['mean_speed_mm_s']:.0f} mm/s)", transform=ax.transAxes, va="top", ha="right", fontsize=10, color=TXT)
    ax.set_ylabel("mm/s")
axs[0].set_title("Ball speed on L2, median run of each controller (robot, 2026-12-09)", loc="left",
                 fontsize=11, color=TXT)
axs[-1].set_xlabel("time since the route was planned (s)")
axs[0].set_ylim(0, 300)
fig.tight_layout()
fig.savefig(OUT / "robot_speed_L2_20261209.png", dpi=200, facecolor="white")
plt.close(fig)

# ---------------------------------------------------------------- table
lines = ["| Level | Controller | Goal | Time median (s) | Time range (s) | Wall contacts / run | "
         "Mean speed (mm/s) | Cross-track mean (mm) | Cmd at limit (%) | Stall > 0.5 s |",
         "|---|---|---|---|---|---|---|---|---|---|"]
for lv in ["L1", "L2"]:
    for c in CTRL:
        rs = [r for r in rows if r["controller"] == c and r["level"] == lv]
        t = [r["time_s"] for r in rs]
        lines.append(f"| {lv} | {NAME[c]} | {sum(r['success'] for r in rs)}/{len(rs)} | {np.median(t):.1f} | "
                     f"{min(t):.1f}–{max(t):.1f} | {np.mean([r['wall_hits'] for r in rs]):.1f} | "
                     f"{np.mean([r['mean_speed_mm_s'] for r in rs]):.0f} | "
                     f"{np.mean([r['xt_mean_mm'] for r in rs]):.1f} | "
                     f"{np.mean([r['at_limit_pct'] for r in rs]):.0f} | "
                     f"{sum(r['stall_s'] for r in rs):.1f} s |")
(OUT / "summary_table.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines))
