"""Stage 5 L2 LQR figures (lqr_L2/, main 5ce3942): the seven-figure set of README.md.
python3 src/maze_bringup/scripts/stage5_figs/l2_lqr.py <repo root> <.../docs/data/stage5_2026-12-07> <out dir>
Void (not drawn): 202829 (CPU overload, ball state 14 Hz), 204522 (the board never moved).
Outcomes: Run 2's goal flag came from a phantom ball at the goal while the real ball was on
the right wall = lost; Run 3's releases from both traps fit a push by hand = assisted."""
import sys, os, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S
REPO, ROOT, OUT = sys.argv[1:4]
INK, SUB = fs.INK, fs.SUB
rng = lambda v, f="%.1f": (f + "–" + f) % (min(v), max(v))
XW = 128.57                      # ball centre with the ball on the right outer wall (perception clamps here) [mm]
A = S.Analysis(REPO, ROOT, OUT, "L2", "lqr", [("lqr_L2", "204003", "timeout, assisted?"), ("lqr_L2", "204354", "lost, false goal"),
                                              ("lqr_L2", "204630", "goal, assisted?")])
R = A.runs; C = A.C
at_wall = lambda s: s[2] > 120 and -32 < s[3] < -2           # trap A: right outer wall, before the seam at y = -30
at_tip = lambda s: abs(s[2] + 78) < 6 and abs(s[3] + 61) < 6   # trap B: tip of the wall at (-65, -59)
wa = [sum(b - a for a, b, x, y in q["st"] if at_wall((a, b, x, y))) for q in R]
wb = [sum(b - a for a, b, x, y in q["st"] if at_tip((a, b, x, y))) for q in R]
H, RP = A.events(); SP, XT = A.pooled("speed"), A.pooled("xt")
rw = lambda P: int(((P[:, 0] > 115) & (P[:, 1] > -35) & (P[:, 1] < 110)).sum())
A.fig1("every run stops on the right outer wall (%.0f, %.0f, %.0f s); two stop again at a wall tip (%s s)" % (*wa, ", ".join("%.0f" % v for v in wb if v)))
A.fig2("the ball stands still for %.0f, %.0f and %.0f s of the three runs" % tuple(q["stall_s"] for q in R))
A.fig3("slowest along the right outer wall and at the wall tip; path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(XT, 95), np.nanmax(XT)))
A.fig4(f"{rw(H)} of {len(H)} wall hits and {rw(RP)} of {len(RP)} replans are in the right corridor")
A.fig5(); A.fig6()

# ---------- fig7: wall riding down the right corridor, up to the first stop (runs overlaid; same figure as L2 PID's)
RC = fs.RUN_STEPS[C]
fig, (a0, a1) = plt.subplots(2, 1, figsize=(11, 7.4), sharex=True)
stops, onwall = [], []
for q, col in zip(R, RC):
    d = q["d"]; t, x, y, g = d["t"], d["x"], d["y"], d["good"]
    i0 = int(np.argmax(g & (x > 115) & (y < 110))); i1 = int(np.argmax(t >= q["st"][0][0] + 0.3))
    m = g[i0:i1]; tt = t[i0:i1][m]; xs = x[i0:i1][m]; ys = y[i0:i1][m]
    sp = np.convolve(np.hypot(np.gradient(xs, tt), np.gradient(ys, tt)), np.ones(5) / 5, "same")
    gap = XW - xs; last_off = len(gap) - 1 - int(np.argmax(gap[::-1] >= 0.5)); touch = ys[min(last_off + 1, len(ys) - 1)]
    stops.append(ys[-1]); onwall.append(touch - ys[-1])
    a0.plot(ys, gap, color=col, lw=2); a1.plot(ys, sp, color=col, lw=2)
    a0.plot(touch, 0, marker="|", ms=12, mew=2, color=col, zorder=5)
    a1.plot(ys[-1], 0, "o", ms=9, mfc=col, mec="white", mew=1.5, zorder=5, clip_on=False)
    for a, v in ((a0, gap), (a1, sp)):
        a.annotate(f"Run {q['n']}", (ys[0], v[0]), xytext=(-5, 0), textcoords="offset points", ha="right", va="center", fontsize=9, color=INK)
a0.axhline(6.07, color=SUB, lw=1, ls=(0, (4, 3))); a0.axhline(0, color=INK, lw=1)
a0.text(20, 6.3, "corridor centre (planned path)", fontsize=8.5, color=SUB, va="bottom")
a0.text(20, 0.4, "0 = touching the wall", fontsize=8.5, color=INK, va="bottom")
a0.set_title("Gap to the right outer wall: on the wall for the last %.0f / %.0f / %.0f mm (tick = from here on)" % tuple(onwall))
a1.set_title("Ball speed (5-sample mean): first stop at y = %.0f / %.0f / %.0f mm" % tuple(stops))
a0.set_ylabel("gap (mm)"); a1.set_ylabel("speed (mm/s)"); a1.set_xlabel("board y (mm)  →  direction of travel")
a0.set_ylim(-0.8, 13); a1.set_ylim(0, float(np.ceil(max(l.get_ydata().max() for l in a1.lines) / 50) * 50)); a0.set_xlim(118, -34)
for a in (a0, a1):
    a.grid(axis="y"); a.axvline(-30, color=SUB, lw=0.8, ls=(0, (4, 3)))
fs.suptitle(fig, "L2", C, "the ball rides the right outer wall, slows down and stops before the tile seam")
fs.legend_row(fig, [fs.h_path(C, f"Run {q['n']}", col) for q, col in zip(R, RC)]
              + [plt.Line2D([], [], ls="", marker="o", ms=8, mfc=RC[1], mec="white", label="first stop"),
                 plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam y = −30 / corridor centre")], y=0.95)
fig.tight_layout(rect=(0, 0, 1, 0.91)); fig.savefig(f"{OUT}/s5-l2-lqr-fig7-wall-riding.png"); plt.close(fig)
A.report(); print("trap A s", wa, "trap B s", wb, "stops y", stops, "on wall mm", onwall, "hits right", rw(H), "replans right", rw(RP))
