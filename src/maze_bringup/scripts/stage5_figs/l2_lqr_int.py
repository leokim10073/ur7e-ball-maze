"""Stage 5 L2 LQR with the integral on (lqr_qint/, 2026-12-08: q_int 10000, i_zone 0.03, i_max 3 deg; 3/3 goal):
the seven-figure set of README.md. fig7: tilt command and path error in time.
python3 src/maze_bringup/scripts/stage5_figs/l2_lqr_int.py <repo root> <.../docs/data/stage5_2026-12-08> <out dir>"""
import sys, os, glob, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S
REPO, ROOT, OUT = sys.argv[1:4]
fs.DATE = "2026-12-08, integral on"
A = S.Analysis(REPO, ROOT, OUT, "L2", "lqr", [("lqr_qint", "172233", "goal"), ("lqr_qint", "172311", "goal"), ("lqr_qint", "172349", "goal")])
A.tag = "s5-l2-lqr-int"
R = A.runs; H, RP = A.events(); XT = A.pooled("xt"); T = [q["time"] for q in R]
A.fig1("all %d runs reach the goal, in %.1f to %.1f s" % (A.n, min(T), max(T)))
A.fig2("the ball stands still for %s s of the %d runs" % (", ".join("%.0f" % q["stall_s"] for q in R), A.n))
A.fig3("path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(XT, 95), np.nanmax(XT)))
A.fig4(f"{len(H)} wall hits and {len(RP)} replans in {A.n} runs")
A.fig5(); A.fig6()
peak, sat = S.fig_tilt(A)
A.report(); print("tilt peak deg", peak, "at cap %", sat)
