"""Stage 5 L1 MPC figures (mpc/, main 5ce3942, v_ref 0.2): the seven-figure set of README.md.
python3 src/maze_bringup/scripts/stage5_figs/l1_mpc.py <repo root> <.../docs/data/stage5_2026-12-07> <out dir>
Run 1: run_report started on plan 2, 2.02 s late; its first 2 s have no samples."""
import sys, os, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S
REPO, ROOT, OUT = sys.argv[1:4]
INK, SUB = fs.INK, fs.SUB
rng = lambda v, f="%.1f": (f + "–" + f) % (min(v), max(v))
V_REF, V_TURN = 200.0, 80.0          # mpc.yaml v_ref, v_turn [mm/s]
A = S.Analysis(REPO, ROOT, OUT, "L1", "mpc", [("mpc", "192606", "goal"), ("mpc", "192638", "goal"), ("mpc", "192707", "goal")])
R = A.runs; C = A.C


def impact(q):
    """[(t, speed)] per wall hit: the highest speed in the 0.15 s before the contact begins."""
    d = q["d"]; out = []
    for i, _, _ in q["hits"]:
        m = d["good"] & (d["t"] >= d["t"][i] - 0.15) & (d["t"] <= d["t"][i])
        out.append((d["t"][i] + q["off"], float(np.nanmax(d["speed"][m]))))
    return out


IMP = [impact(q) for q in R]; allv = np.array([v for im in IMP for _, v in im])
H, RP = A.events(); SP, XT = A.pooled("speed"), A.pooled("xt")
A.fig1(f"all three runs reach the goal in {rng([q['time'] for q in R])} s with no stall, but with {len(H)} wall hits")
A.fig2(f"no stall in any run; a wall hit every {sum(q['time'] - q['off'] for q in R) / len(H):.1f} s and a replan every {sum(q['time'] - q['off'] for q in R) / len(RP):.1f} s")
A.fig3("fast everywhere (speed p95 %.0f mm/s), wide at the corners: path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(SP, 95), np.nanpercentile(XT, 95), np.nanmax(XT)))
A.fig4(f"{len(H)} wall hits and {len(RP)} replans in {A.n} runs ({len(H) / A.n:.1f} and {len(RP) / A.n:.1f} per run)")
A.fig5(); A.fig6()

# ---------- fig7: speed in time, the three runs overlaid, with the speed going into each wall hit
RC = fs.RUN_STEPS[C]
fig, ax = plt.subplots(figsize=(13, 5.8))
for q, col, im in zip(R, RC, IMP):
    d = q["d"]; g = d["good"]; t = d["t"] + q["off"]
    ax.plot(t[g], d["speed"][g], color=col, lw=1.8, zorder=3)
    ax.plot([a for a, _ in im], [v for _, v in im], ls="", marker="x", ms=7, mew=1.6, color=INK, zorder=6)
    k = int(np.argmax(d["speed"][g])); ax.annotate(f"Run {q['n']}", (t[g][k], d["speed"][g][k]), xytext=(0, 5), textcoords="offset points",
                                                  ha="center", fontsize=9, color=INK)
ax.axhline(V_REF, color=SUB, lw=1, ls=(0, (4, 3))); ax.axhline(V_TURN, color=SUB, lw=1, ls=(0, (1, 2)))
ax.text(0.05, V_REF + 3, "v_ref 200 mm/s (straights)", fontsize=8.5, color=SUB, va="bottom")
ax.text(0.05, V_TURN + 3, "v_turn 80 mm/s (corners)", fontsize=8.5, color=SUB, va="bottom")
ax.set_ylim(0, 250); ax.set_xlim(0, 10.2); ax.grid(axis="y"); ax.set_xlabel(A.tlabel); ax.set_ylabel("ball speed (mm/s)")
fs.suptitle(fig, "L1", C, f"{int((allv > V_TURN).sum())} of {len(allv)} wall hits come in faster than v_turn; median {np.median(allv):.0f} mm/s, fastest {allv.max():.0f} mm/s")
fs.legend_row(fig, [fs.h_path(C, f"Run {q['n']}", col) for q, col in zip(R, RC)]
              + [plt.Line2D([], [], ls="", marker="x", ms=7, mew=1.6, color=INK, label="wall hit, at the top speed of the 0.15 s before it")], y=.94)
fig.tight_layout(rect=(0, 0, 1, .9)); fig.savefig(f"{OUT}/s5-l1-mpc-fig7-impact-speed.png"); plt.close(fig)
A.report(); print("impact speeds", np.sort(allv).round(0), "peak per run", [round(float(np.nanmax(q["d"]["speed"][q["d"]["good"]]))) for q in R])
