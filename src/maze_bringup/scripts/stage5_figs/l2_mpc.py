"""Stage 5 L2 MPC figures (mpc_L2/, main 5ce3942, v_ref 0.2): the seven-figure set of README.md.
python3 src/maze_bringup/scripts/stage5_figs/l2_mpc.py <repo root> <.../docs/data/stage5_2026-12-07> <out dir>
Void (not drawn; the board never moved): 205001, 210656, 210710, 211802, 211951.
Outcomes: in Runs 1-3 the goal flag came from the phantom ball at the goal, with the real
ball 23-26 mm from the goal and rolling towards it (Run 1: within one frame of it) = "goal, phantom flag"."""
import sys, os, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S
REPO, ROOT, OUT = sys.argv[1:4]
INK, SUB = fs.INK, fs.SUB
rng = lambda v, f="%.1f": (f + "–" + f) % (min(v), max(v))
XW = 128.57                      # ball centre with the ball on the right outer wall (perception clamps here) [mm]
A = S.Analysis(REPO, ROOT, OUT, "L2", "mpc", [("mpc_L2", "204855", "goal, phantom flag"), ("mpc_L2", "205048", "goal, phantom flag"),
                                              ("mpc_L2", "205247", "goal, phantom flag"), ("mpc_L2", "212210", "goal")])
R = A.runs; C = A.C
H, RP = A.events(); SP, XT = A.pooled("speed"), A.pooled("xt")
rw = lambda P: int(((P[:, 0] > 115) & (P[:, 1] > -35) & (P[:, 1] < 110)).sum())
room = lambda P: int(((abs(P[:, 0]) < 100) & (P[:, 1] > -18) & (P[:, 1] < 100)).sum())      # the open room around the goal
nst = [q for q in R if q["st"]]
A.fig1(f"all four reach the goal area in {rng([q['time'] for q in R], '%.0f')} s; Runs {' and '.join(str(q['n']) for q in nst)} stop on the way")
A.fig2("Runs 1 and 2 never stop; Run 3 stands still for %.0f s and Run 4 for %.0f s" % (R[2]["stall_s"], R[3]["stall_s"]))
A.fig3("fast in the corridors (speed p95 %.0f mm/s), far off the path in the open room (path error up to %.0f mm)" % (np.nanpercentile(SP, 95), np.nanmax(XT)))
A.fig4(f"{len(H)} wall hits and {len(RP)} replans in {A.n} runs; {room(H)} hits and {room(RP)} replans are in the open room around the goal")
A.fig5(); A.fig6()

# ---------- fig7: the pass down the right corridor (runs overlaid; same figure as L2 PID's and L2 LQR's, but to the corner)
RC = ["#8fe0cd", "#2fc4a6", "#008e72", "#005c4a"]        # four runs: fs.RUN_STEPS has three steps
fig, (a0, a1) = plt.subplots(2, 1, figsize=(11, 7.4), sharex=True)
seam_v, onwall, dur, stopped = [], [], [], set()
for q, col in zip(R, RC):
    d = q["d"]; t, x, y, g = d["t"], d["x"], d["y"], d["good"]
    i0 = int(np.argmax(g & (x > 115) & (y < 110))); i1 = i0 + int(np.argmax(y[i0:] < -105))
    m = g[i0:i1]; tt = t[i0:i1][m]; xs = x[i0:i1][m]; ys = y[i0:i1][m]
    sp = np.convolve(np.hypot(np.gradient(xs, tt), np.gradient(ys, tt)), np.ones(5) / 5, "same")
    still = np.zeros(len(tt), bool)                      # a stall is drawn as its dot, not as the jitter around it
    for t0, t1, sx, sy in q["st"]: still |= (tt > t0) & (tt < t1)
    gap = np.where(still, np.nan, XW - xs); sp = np.where(still, np.nan, sp); seam_v.append(float(np.nanmin(sp[(ys < -20) & (ys > -40)]))); onwall.append(100 * float((XW - xs < 0.5).mean())); dur.append(tt[-1] - tt[0])
    a0.plot(ys, gap, color=col, lw=2); a1.plot(ys, sp, color=col, lw=2)
    for t0, t1, sx, sy in q["st"]:
        if sx > 115 and tt[0] <= t0 <= tt[-1]:
            stopped.add(q["n"]); a1.plot(sy, 0, "o", ms=9, mfc=col, mec="white", mew=1.5, zorder=5, clip_on=False)
            a1.annotate(f"Run {q['n']}: {t1 - t0:.0f} s", (sy, 0), xytext=(0, 9), textcoords="offset points", ha="center", fontsize=9, color=INK)
a0.axhline(6.07, color=SUB, lw=1, ls=(0, (4, 3))); a0.axhline(0, color=INK, lw=1)
a0.text(20, 6.3, "corridor centre (planned path)", fontsize=8.5, color=SUB, va="bottom")
a0.text(20, 0.4, "0 = touching the wall", fontsize=8.5, color=INK, va="bottom")
a0.set_title("Gap to the right outer wall: on the wall for %.0f / %.0f / %.0f / %.0f %% of the pass" % tuple(onwall))
a1.set_title("Ball speed (5-sample mean): slowest at the seam %s mm/s; pass takes %.1f / %.1f / %.1f / %.1f s"
             % (" / ".join("0 (stop)" if q["n"] in stopped else "%.0f" % v for q, v in zip(R, seam_v)), *dur))
a0.set_ylabel("gap (mm)"); a1.set_ylabel("speed (mm/s)"); a1.set_xlabel("board y (mm)  →  direction of travel")
a0.set_ylim(-0.8, 13); a1.set_ylim(0, float(np.ceil(max(np.nanmax(l.get_ydata()) for l in a1.lines) / 50) * 50)); a0.set_xlim(118, -108)
for a in (a0, a1):
    a.grid(axis="y"); a.axvline(-30, color=SUB, lw=0.8, ls=(0, (4, 3)))
ngo = A.n - len(stopped)
fs.suptitle(fig, "L2", C, f"MPC rides the right outer wall too; {ngo} of {A.n} passes cross the tile seam without a stop")
fs.legend_row(fig, [fs.h_path(C, f"Run {q['n']}", col) for q, col in zip(R, RC)]
              + [plt.Line2D([], [], ls="", marker="o", ms=8, mfc=RC[2], mec="white", label="stall ≥ 2 s"),
                 plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam y = −30 / corridor centre")], y=0.95)
fig.tight_layout(rect=(0, 0, 1, 0.91)); fig.savefig(f"{OUT}/s5-l2-mpc-fig7-wall-riding.png"); plt.close(fig)
A.report(); print("seam min speed", np.round(seam_v), "on wall %", np.round(onwall), "pass s", np.round(dur, 1), "room hits", room(H), "room replans", room(RP), "right hits", rw(H))
