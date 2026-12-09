"""Stage 5 L2 PID figures in the shared style (README.md).
python3 src/maze_bringup/scripts/stage5_figs/l2_pid.py <repo root (maze_CAD; src/maze_control with pid/unstick.py for the unstick marks)> <.../docs/data/stage5_2026-12-07> <out dir>"""
import sys, os, glob, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs
REPO, ROOT, OUT = sys.argv[1:4]
sys.path.insert(0, os.path.join(REPO, "src", "maze_control"))
try:   # PR #93's unstick; without it the 'would trigger' marks are left out
    from maze_control.common.config import load_params
    from maze_control.pid.unstick import Unstick
except ImportError:
    Unstick = None
C = "pid"; BLUE = fs.CTRL[C]; S2 = fs.STEPS[C][2]; INK, SUB = fs.INK, fs.SUB
fs.setup(); walls, goal, start = fs.cad(REPO, "L2")
SEAMS = [("x", 0), ("y", -30)]
XW = 128.57                      # ball centre with the ball on the right outer wall (perception clamps here) [mm]
# (run id, outcome, late start s: planner plan 1 -> run_report "run started")
RUNS = [("195839", "timeout", 0.0), ("200608", "goal, assisted?", 2.07), ("200944", "goal, assisted?", 1.94)]
LOG = {"195839": "195708_L2_run1", "200608": "200504_L2_run2", "200944": "200842_L2_run3"}   # logs are named by launch time

def triggers(d):
    """Times the unstick stall test would fire (position only: the command is taken as a push all the time,
    so this is an early bound; after a trigger the test restarts, the back-off cannot be replayed)."""
    if Unstick is None:
        return []
    u = Unstick(**load_params("pid.yaml")["unstick"]); out = []; t = d["t"]
    for k in range(1, len(t)):
        if not d["good"][k]: u.reset(); continue
        if u.update(np.array([d["x"][k], d["y"][k]]) / 1e3, np.array([0.08, 0.0]), 9.0, t[k] - t[k - 1]) is not None:
            out.append(t[k]); u.reset()
    return out

runs = []
for n, (rid, outcome, late) in enumerate(RUNS):
    r = glob.glob(f"{ROOT}/pid_L2/*{rid}*")[0]; d = fs.load(r)
    import yaml
    s = yaml.safe_load(open(r + "/summary.yaml")); logged = s["time_to_goal_s"] if s["success"] else 90.0
    q = dict(n=n + 1, d=d, late=late, time=logged + late, st=fs.stalls(d), hits=fs.wall_hits(d), s=s,
             rp=fs.replans(d, f"{ROOT}/pid_L2/logs/{LOG[rid]}.pid.log"), trig=triggers(d))
    q["title"] = f"Run {n + 1} ({outcome}, {q['time']:.1f} s" + (f"; logged {logged:.1f})" if late else ")")
    runs.append(q)
px = lambda d: (np.where(d["good"], d["x"], np.nan), np.where(d["good"], d["y"], np.nan))
at_wall = lambda s: s[2] > 120 and -32 < s[3] < -10
seam_h = plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam (x = 0, y = −30)")

# ---------- fig1: paths
fig, axs = plt.subplots(1, 3, figsize=(15, 5.9))
for ax, q in zip(axs, runs):
    d = q["d"]; fs.board(ax, walls, goal, start, seams=SEAMS); ax.plot(*px(d), color=BLUE, lw=1.5, zorder=3)
    fs.mark_stalls(ax, q["st"], C); fs.mark_hits(ax, d, q["hits"]); ax.set_title(q["title"])
    nrp = q["s"]["replans"]
    ax.text(-138, -137, f"{len(q['hits'])} wall hits, {nrp} replans", fontsize=8.5, color=SUB,
            bbox=dict(fc="white", ec="none", pad=1, alpha=0.8), zorder=8)
    if ax is not axs[0]: ax.set_ylabel("")
wall_s = [sum(b - a for a, b, x, y in q["st"] if at_wall((a, b, x, y))) for q in runs]
fs.suptitle(fig, "L2", C, f"every run stops at the same stretch of the right outer wall ({wall_s[0]:.0f}, {wall_s[1]:.0f}, {wall_s[2]:.0f} s)")
fs.event_legend(fig, C, y=0.94, extra=[seam_h])
fig.tight_layout(rect=(0, 0, 1, 0.91)); fig.savefig(f"{OUT}/s5-l2-pid-fig1-paths.png"); plt.close(fig)

# ---------- fig2: timeline
fig, ax = plt.subplots(figsize=(13, 4.3))
for i, q in enumerate(runs):
    e = fs.timeline(ax, i, q["d"], q["st"], q["hits"], C, q["rp"], q["late"])
    ax.text(e + 0.6, i, f"{q['time']:.1f} s", va="center", fontsize=9, color=INK)
    if q["trig"]:
        ax.plot(q["trig"][0] + q["late"], i - 0.47, marker="v", ms=7, color=INK, ls="none", zorder=5, clip_on=False)
ax.set_yticks(range(3)); ax.set_yticklabels([fs.run_label(f"Run {q['n']}", o) for q, (_, o, _) in zip(runs, RUNS)])
ax.set_xlim(0, 97); ax.set_ylim(2.6, -0.75); ax.set_xlabel("time since plan 1 (s)")
ax.spines["left"].set_visible(False); ax.tick_params(axis="y", length=0)
fs.timeline_legend(fig, C, replans=True, late=True, y=0.925,
                   extra=[plt.Line2D([], [], ls="", marker="v", ms=7, color=INK, label="unstick (PR #93) would first trigger, offline")] if Unstick else [])
tot = [sum(b - a for a, b, _, _ in q["st"]) for q in runs]
fs.suptitle(fig, "L2", C, f"the ball stands still for {tot[0]:.0f}, {tot[1]:.0f} and {tot[2]:.0f} s of the three runs")
fig.tight_layout(rect=(0, 0, 1, 0.88)); fig.savefig(f"{OUT}/s5-l2-pid-fig2-timeline.png"); plt.close(fig)

# ---------- fig3-board (same block as l1_pid.py, plus the tile seams)
from matplotlib.colors import LinearSegmentedColormap
S0 = fs.STEPS[C][0]; n = len(runs); cm = LinearSegmentedColormap.from_list("ramp", ["#d6e6f9", BLUE, S2])
X, Y, SP, XT = (np.concatenate([q["d"][k][q["d"]["good"]] for q in runs]) for k in ("x", "y", "speed", "xt"))
fig, axs = plt.subplots(1, 2, figsize=(13.5, 8))
for ax, val, vmax, lab, ttl, ext, desc in [(axs[0], SP, 140, "ball speed (mm/s)", "Ball speed", "max", True), (axs[1], XT, 40, "distance from the planned path (mm)", "Path error", "neither", False)]:
    fs.board(ax, walls, goal, start, seams=SEAMS); ok = ~np.isnan(val); o = np.argsort(val[ok])[::-1] if desc else np.argsort(val[ok])
    m = ax.scatter(X[ok][o], Y[ok][o], c=val[ok][o], cmap=cm, s=7, vmin=0, vmax=vmax, lw=0, zorder=3)
    cb = fig.colorbar(m, ax=ax, orientation="horizontal", fraction=.04, pad=.1, extend=ext); cb.set_label(lab); cb.outline.set_visible(False); ax.set_title(ttl)
axs[1].set_ylabel("")
fs.suptitle(fig, "L2", C, "slowest along the right outer wall and after the corners; path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(XT, 95), np.nanmax(XT)))
fs.legend_row(fig, [plt.Line2D([], [], ls="", marker="o", ms=4, mfc=BLUE, mec="none", label=f"one tracked sample, {n} runs pooled")] + fs.h_board() + [seam_h], y=.945)
fig.tight_layout(rect=(0, 0, 1, .91)); fig.savefig(f"{OUT}/s5-l2-pid-fig3-board.png"); plt.close(fig)

# ---------- fig4-events
fig, axs = plt.subplots(1, 2, figsize=(13.5, 7.9))
for ax in axs:
    fs.board(ax, walls, goal, start, seams=SEAMS)
    for q in runs: ax.plot(*px(q["d"]), color=S0, lw=.9, zorder=2)
H = np.array([(q["d"]["x"][k], q["d"]["y"][k]) for q in runs for _, _, k in q["hits"]])
RP = np.array([(q["d"]["x"][i], q["d"]["y"][i]) for q in runs for i in q["rp"] if q["d"]["good"][i]])
rw = lambda P: int(((P[:, 0] > 115) & (P[:, 1] > -35) & (P[:, 1] < 110)).sum())
axs[0].plot(H[:, 0], H[:, 1], ls="", marker="x", ms=6, mew=1.3, color=INK, zorder=6); axs[0].set_title(f"Wall hits: {len(H)} in {n} runs")
axs[1].plot(RP[:, 0], RP[:, 1], ls="", marker="o", ms=5.5, mfc="white", mec=INK, mew=1.0, zorder=6)
axs[1].set_title(f"Replans: {len(RP)} in {n} runs"); axs[1].set_ylabel("")
fs.suptitle(fig, "L2", C, f"{rw(RP)} of {len(RP)} replans are in the right corridor; few hits there, because the ball stays on the wall")
fs.legend_row(fig, [fs.h_path(C, f"ball paths, {n} runs", S0), fs.h_hit(), fs.h_replan()] + fs.h_board() + [seam_h], y=.94)
fig.tight_layout(rect=(0, .02, 1, .9)); fig.savefig(f"{OUT}/s5-l2-pid-fig4-events.png"); plt.close(fig)

# ---------- fig5-runs, fig6-walls (shared blocks of s5_figset)
import s5_figset as S
for r in runs: r["off"] = r["late"]; r["name"] = f"Run {r['n']}"
S.fig_runs(runs, "L2", C, f"{OUT}/s5-l2-pid-"); S.fig_walls(runs, "L2", C, f"{OUT}/s5-l2-pid-")

# ---------- fig7: wall riding down the right corridor, up to the first stop (runs overlaid)
RC = fs.RUN_STEPS[C]
fig, (a0, a1) = plt.subplots(2, 1, figsize=(11, 7.4), sharex=True)
stops, onwall = [], []
for q, col in zip(runs, RC):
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
a0.set_ylim(-0.8, 13); a1.set_ylim(0, 180); a0.set_xlim(118, -34)
for a in (a0, a1):
    a.grid(axis="y"); a.axvline(-30, color=SUB, lw=0.8, ls=(0, (4, 3)))
fs.suptitle(fig, "L2", C, "the ball rides the right outer wall, slows down and stops before the tile seam")
fs.legend_row(fig, [fs.h_path(C, f"Run {q['n']}", col) for q, col in zip(runs, RC)]
              + [plt.Line2D([], [], ls="", marker="o", ms=8, mfc=RC[1], mec="white", label="first stop"),
                 plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam y = −30 / corridor centre")], y=0.95)
fig.tight_layout(rect=(0, 0, 1, 0.91)); fig.savefig(f"{OUT}/s5-l2-pid-fig7-wall-riding.png"); plt.close(fig)

for q in runs:
    st = q["st"]
    print(q["title"], "| stalls", len(st), "total %.1f s" % sum(b - a for a, b, _, _ in st), "right wall %.1f s" % sum(b - a for a, b, x, y in st if at_wall((a, b, x, y))),
          "| hits", len(q["hits"]), "summary", q["s"]["wall_hits"], "| replans", len(q["rp"]), "summary", q["s"]["replans"], "| first trigger", q["trig"][:1])
