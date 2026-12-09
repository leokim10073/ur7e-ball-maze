"""Stage 5 L1 LQR figures (lqr/ + lqr_retest/, main 5ce3942, same code and config): the seven-figure set of
README.md. python3 src/maze_bringup/scripts/stage5_figs/l1_lqr.py <repo root> <.../docs/data/stage5_2026-12-07> <out dir>
Void (not drawn): lqr/191251, lqr/191348 (tilt_control halted, the board never moved)."""
import sys, os, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S
REPO, ROOT, OUT = sys.argv[1:4]
INK, SUB = fs.INK, fs.SUB
rng = lambda v, f="%.1f": (f + "–" + f) % (min(v), max(v))

A = S.Analysis(REPO, ROOT, OUT, "L1", "lqr", [("lqr", "190916", "goal"), ("lqr", "191518", "goal"), ("lqr", "191610", "goal"),
               ("lqr_retest", "193140", "goal"), ("lqr_retest", "193444", "goal"), ("lqr_retest", "193516", "goal")])
R = A.runs; C = A.C; gx, gy = A.goal
clean = [q for q in R if not q["st"]]; stalled = [q for q in R if q["st"]]
dgoal = lambda q: np.hypot(q["d"]["x"] - gx, q["d"]["y"] - gy)
near = [q for q in stalled if np.hypot(q["st"][0][2] - gx, q["st"][0][3] - gy) < 40]      # stalled next to the goal
far = [q for q in stalled if q not in near]
dn = [np.hypot(q["st"][0][2] - gx, q["st"][0][3] - gy) for q in near]
A.fig1(f"{len(stalled)} of {A.n} runs stop: {len(near)} at {rng(dn, '%.0f')} mm from the goal, {len(far)} at the tip of the lower wall")
A.fig2(f"without a stall {rng([q['time'] for q in clean])} s; the stalls cost {rng([q['stall_s'] for q in stalled])} s each")
SP, XT = A.pooled("speed"), A.pooled("xt")
A.fig3("fast on the straights (speed p95 %.0f mm/s); path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(SP, 95), np.nanpercentile(XT, 95), np.nanmax(XT)))
H, RP = A.events()
A.fig4(f"{len(H)} wall hits and {len(RP)} replans in {A.n} runs ({len(H) / A.n:.1f} and {len(RP) / A.n:.1f} per run)")
A.fig5(); A.fig6()

# ---------- fig7: distance to the goal in time, the six runs overlaid
fig, ax = plt.subplots(figsize=(13, 5.8))
for q in R:
    d = q["d"]; g = d["good"]; st = bool(q["st"]); col = fs.STEPS[C][2] if q in near else fs.CTRL[C] if q in far else fs.STEPS[C][0]
    ax.plot(d["t"][g] + q["off"], dgoal(q)[g], color=col, lw=2 if st else 1.4, zorder=4 if st else 3)
    for t0, t1, x, y in q["st"][:1]:
        t1 = q["st"][-1][1]; dd = np.hypot(x - gx, y - gy)
        below = q in near and dd == min(dn)
        ax.annotate(f"Run {q['n']}: still for {q['stall_s']:.1f} s at {dd:.0f} mm", ((t0 + t1) / 2 + q["off"], dd), xytext=(0, -9 if below else 7),
                    textcoords="offset points", ha="center", va="top" if below else "bottom", fontsize=9, color=INK)
ax.axhline(20, color=SUB, lw=1, ls=(0, (4, 3))); ax.axhline(fs.GOAL_R, color=INK, lw=1)
ax.set_yscale("log"); ax.set_ylim(10, 320); ax.set_yticks([10, 17, 20, 30, 50, 100, 200, 300]); ax.set_yticklabels(["10", "17", "20", "30", "50", "100", "200", "300"])
ax.minorticks_off(); ax.grid(axis="y"); ax.set_xlim(0, 19.5); ax.set_xlabel(A.tlabel); ax.set_ylabel("distance from the ball to the goal centre (mm, log scale)")
fs.suptitle(fig, "L1", C, f"{len(near)} runs stop {rng(dn, '%.0f')} mm from the goal, just outside goal_tol, and creep in after {rng([q['stall_s'] for q in near])} s")
fs.legend_row(fig, [fs.h_path(C, f"stall next to the goal (Run {', '.join(str(q['n']) for q in near)})", fs.STEPS[C][2]),
                    fs.h_path(C, f"stall at the wall tip (Run {', '.join(str(q['n']) for q in far)})"),
                    fs.h_path(C, f"no stall (Run {', '.join(str(q['n']) for q in clean)})", fs.STEPS[C][0]),
                    plt.Line2D([], [], color=SUB, lw=1, ls=(0, (4, 3)), label="goal_tol 20 mm (controller: reached)"),
                    plt.Line2D([], [], color=INK, lw=1, label="goal radius 17 mm (run_report: goal)")], y=.94)
fig.tight_layout(rect=(0, 0, 1, .9)); fig.savefig(f"{OUT}/s5-l1-lqr-fig7-goal-approach.png"); plt.close(fig)
A.report(); print("near", [(q["n"], round(x, 1)) for q, x in zip(near, dn)], "far", [q["n"] for q in far])
