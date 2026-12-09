"""Sim L2, floor field (sim_floor.yaml, seed 0), LQR and MPC with the integral on x 10 runs: the stage 5 figure
set (README.md) for the sim batch, laid out as sim_l1.py's, next to the robot's L2 figures (l2_lqr_int.py, l2_mpc_int.py).

    python3 src/maze_bringup/scripts/stage5_figs/sim_l2.py <repo root> <batch dir (batch_sim --out)> <out dir> [<.../docs/data/stage5_2026-12-08>]

As sim_l1.py: fig1 one panel per controller with its runs overlaid; replans from the `plan` column; fig5 with a
fourth axis (tilt command and state); fig6 sim vs robot, the robot rows from lqr_qint/ and mpc_int2/ (2026-12-08).
A run that did not reach the goal is drawn with its end as the outcome and its logged length as the time.
"""
import glob, os, sys
import numpy as np, yaml
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S

REPO, BATCH, OUT = sys.argv[1:4]
os.makedirs(OUT, exist_ok=True)
INK, SUB = fs.INK, fs.SUB
LEVEL = "L2"
CTRLS = ("lqr", "mpc")
SIM_TAG = os.environ.get("SIM_TAG", "sim, floor seed 0, integral on, 2026-12-09")  # e.g. "sim 62.5 Hz, floor seed 0, 2026-12-08"


def load_sim(ctrl):
    runs = []
    for n, r in enumerate(sorted(glob.glob(f"{BATCH}/{ctrl}/*/"))):
        d = fs.load(r)
        a = np.genfromtxt(os.path.join(r, "states.csv"), delimiter=",", names=True)
        for k in ("tilt_cmd_x", "tilt_cmd_y", "tilt_state_x", "tilt_state_y"):
            d[k] = np.degrees(a[k]) if np.nanmax(np.abs(a[k])) < 0.5 else a[k]  # rad in the log -> deg
        s = yaml.safe_load(open(r + "summary.yaml"))
        plan = a["plan"]
        rp = np.flatnonzero(np.diff(plan) > 0) + 1
        ok = bool(s["success"])
        t = s["time_to_goal_s"] if ok else d["t"][-1]
        q = dict(n=n + 1, d=d, s=s, outcome="goal" if ok else s.get("end", "timeout"), late=0.0, logged=t, time=t,
                 st=fs.stalls(d), hits=fs.wall_hits(d), rp=rp, off=0.0, id=os.path.basename(r.rstrip("/")))
        q["title"] = f"Run {n + 1} ({q['outcome']}, {t:.1f} s)"
        q["stall_s"] = sum(b - a_ for a_, b, _, _ in q["st"])
        runs.append(q)
    return runs


class SimAnalysis(S.Analysis):
    def events(self):  # a run set with no wall hits (or replans) gives a 1-D empty array: keep it 2-D
        return tuple(a if np.size(a) else np.empty((0, 2)) for a in super().events())

    def __init__(self, ctrl, runs):
        fs.setup()
        self.level, self.C, self.out = LEVEL, ctrl, OUT
        self.col, self.S0, self.S2 = fs.CTRL[ctrl], fs.STEPS[ctrl][0], fs.STEPS[ctrl][2]
        self.walls, self.goal, self.start = fs.cad(REPO, LEVEL)
        self.seams = S.SEAMS[LEVEL]
        self.seam_h = [plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam (x = 0, y = −30)")]
        self.tag = f"sim-l2-{ctrl}"
        self.runs, self.n = runs, len(runs)
        self.any_late = False
        self.tlabel = "time since plan 1 (s)"

    def title(self, fig, finding):
        fig.suptitle(f"L2 {self.C.upper()}, {SIM_TAG}: {finding}", x=0.01, y=0.99, ha="left",
                     fontsize=12, fontweight="bold", color=INK)

    def fig2(self, finding, extra=None):  # 10 rows: the robot sets stop at 6
        n = self.n
        fig, ax = plt.subplots(figsize=(13, 1.6 + 0.55 * n)); tmax = max(q["time"] for q in self.runs)
        for i, q in enumerate(self.runs):
            e = fs.timeline(ax, i, q["d"], q["st"], q["hits"], self.C, q["rp"], q["off"])
            ax.text(e + tmax * .008, i, f"{q['time']:.1f} s", va="center", fontsize=9, color=INK)
        ax.set_yticks(range(n)); ax.set_yticklabels([fs.run_label(f"Run {q['n']}", q["outcome"]) for q in self.runs])
        ax.set_xlim(0, tmax * 1.08); ax.set_ylim(n - .4, -.75); ax.set_xlabel(self.tlabel)
        ax.spines["left"].set_visible(False); ax.tick_params(axis="y", length=0)
        fs.timeline_legend(fig, self.C, replans=True, late=False, y=.955)
        self.title(fig, finding); self.save(fig, "fig2-timeline", (0, 0, 1, .925))

    def fig5(self, finding):
        q, med = self.median_run(); d = q["d"]; tt = d["t"]; g = d["good"]
        up = lambda v, base, step: base if np.nanmax(v[g]) <= base else float(np.ceil(np.nanmax(v[g]) / step) * step)
        fig, axs = plt.subplots(4, 1, figsize=(11, 10.4), sharex=True)
        rows = [("speed (mm/s)", d["speed"], (0, up(d["speed"], 160, 50))), ("path error (mm)", d["xt"], (0, up(d["xt"], 45, 10))),
                ("wall clearance (mm)", d["clr"], (-3, 45))]
        for ax, (lab, v, lim) in zip(axs, rows):
            ax.plot(tt, np.where(g, v, np.nan), color=self.col, lw=1.6); ax.set_ylim(*lim); ax.set_ylabel(lab)
        ax = axs[3]
        for k, ls in (("x", "-"), ("y", (0, (4, 2)))):
            ax.plot(tt, d[f"tilt_cmd_{k}"], color=self.col, lw=1.4, ls=ls)
            ax.plot(tt, d[f"tilt_state_{k}"], color=self.S2, lw=1.0, ls=ls, alpha=.8)
        ax.axhline(4.58, color=SUB, lw=.8, ls=":"); ax.axhline(-4.58, color=SUB, lw=.8, ls=":"); ax.set_ylabel("tilt (deg)")
        for ax in axs:
            for i, j, k in q["hits"]: ax.axvspan(tt[i] - .04, tt[j] + .04, color=fs.REST, alpha=.35, lw=0)
            for i in q["rp"]: ax.axvline(tt[i], color=SUB, lw=.8, ls=(0, (3, 2)))
            ax.grid(axis="y")
        axs[2].axhline(0, color=INK, lw=.8); axs[3].set_xlabel(self.tlabel); axs[3].set_xlim(0, np.ceil(tt[-1]) + .5)
        axs[0].set_title(f"{q['title']}: closest to the median run time ({med:.1f} s)")
        on_wall = sum(tt[j] - tt[i] for i, j, _ in q["hits"])
        self.title(fig, finding(q, on_wall) if callable(finding) else finding)
        fs.legend_row(fig, [plt.Line2D([], [], color=self.col, lw=1.6, label="measured / tilt command"),
                            plt.Line2D([], [], color=self.S2, lw=1.0, label="tilt state"),
                            plt.Line2D([], [], color=SUB, lw=1, label="x solid, y dashed"),
                            plt.Line2D([], [], color=SUB, lw=.8, ls=":", label="tilt cap 4.58°"),
                            plt.Rectangle((0, 0), 1, 1, color=fs.REST, alpha=.35, lw=0, label="wall hit"),
                            plt.Line2D([], [], color=SUB, lw=.8, ls=(0, (3, 2)), label="replan")], y=.955)
        self.save(fig, "fig5-run", (0, 0, 1, .93))


R = {c: load_sim(c) for c in CTRLS}
rng = lambda v, f="%.1f": (f + "–" + f) % (min(v), max(v)) if len(v) else "–"

# ---------- fig1: one panel per controller, its runs overlaid
fs.setup()
walls, goal, start = fs.cad(REPO, LEVEL)
fig, axs = plt.subplots(1, 2, figsize=(11.4, 6.8))
for k, (ax, c) in enumerate(zip(axs, CTRLS)):
    fs.board(ax, walls, goal, start, seams=S.SEAMS[LEVEL])
    runs = R[c]
    for q in runs:
        x, y = S.Analysis.px(q["d"]); ax.plot(x, y, color=fs.CTRL[c], lw=1.0, alpha=.45, zorder=3)
    for q in runs:   # seconds only on the longest stall of the panel: the stalls of several runs share one spot
        fs.mark_stalls(ax, q["st"], c, label_min=float("inf")); fs.mark_hits(ax, q["d"], q["hits"])
    longest = max((st for q in runs for st in q["st"]), key=lambda st: st[1] - st[0], default=None)
    if longest and longest[1] - longest[0] >= 4:
        ax.annotate(f"longest {longest[1] - longest[0]:.0f} s", longest[2:], xytext=(16, 0), textcoords="offset points", va="center",
                    fontsize=9, color=INK, fontweight="bold", zorder=9, bbox=dict(fc="white", ec="none", pad=1, alpha=0.85))
    ok = [q for q in runs if q["outcome"] == "goal"]
    nh = sum(len(q["hits"]) for q in runs); nr = sum(len(q["rp"]) for q in runs)
    ax.set_title(f"{c.upper()}: {len(ok)}/{len(runs)} goal, median {np.median([q['time'] for q in ok]):.1f} s" if ok else f"{c.upper()}: 0/{len(runs)} goal")
    ax.text(-138, -137, f"{nh} wall hits, {nr} replans in {len(runs)} runs", fontsize=8.5, color=SUB,
            bbox=dict(fc="white", ec="none", pad=1, alpha=0.8), zorder=8)
    if k: ax.set_ylabel("")
fig.suptitle(f"L2, {SIM_TAG}: LQR and MPC, {len(R[CTRLS[0]])} runs each overlaid", x=0.01, y=0.99, ha="left", fontsize=12, fontweight="bold")
fs.legend_row(fig, [plt.Line2D([], [], color=fs.CTRL[c], lw=1.5, label=f"{c.upper()} ball paths") for c in CTRLS]
              + [plt.Line2D([], [], ls="", marker="o", ms=8, mfc=INK, mec="white", label="stall ≥ 2 s (size = duration)"), fs.h_hit()] + fs.h_board() + [plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam")], y=.935)
fig.tight_layout(rect=(0, .01, 1, .9)); fig.savefig(f"{OUT}/sim-l2-fig1-paths.png"); plt.close(fig); print("wrote fig1")

# ---------- figs 2-5 per controller
for c in CTRLS:
    A = SimAnalysis(c, R[c]); runs = A.runs
    ok = [q for q in runs if q["outcome"] == "goal"]; stalled = [q for q in runs if q["st"]]
    A.fig2(f"{len(ok)}/{A.n} reach the goal in {rng([q['time'] for q in ok])} s; {len(stalled)} run{'s' if len(stalled) != 1 else ''} stall{'' if len(stalled) != 1 else 's'}")
    SP, XT = A.pooled("speed"), A.pooled("xt")
    A.fig3("speed p95 %.0f mm/s; path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(SP, 95), np.nanpercentile(XT, 95), np.nanmax(XT)))
    H, RP = A.events()
    A.fig4(f"{len(H)} wall hits and {len(RP)} replans in {A.n} runs ({len(H) / A.n:.1f} and {len(RP) / A.n:.1f} per run)")
    A.fig5(lambda q, w: f"one run: {len(q['hits'])} wall hits ({w:.1f} s on a wall), {len(q['rp'])} replans, top speed {np.nanmax(q['d']['speed'][q['d']['good']]):.0f} mm/s")

# ---------- fig6: sim vs robot, per controller
ROBOT = {c: None for c in CTRLS}   # L2, 2026-12-08, integral on: goal runs of lqr_qint/ and mpc_int2/ (summary.yaml)
if len(sys.argv) > 4:
    root = sys.argv[4]
    for c, f in (("lqr", "lqr_qint"), ("mpc", "mpc_int2")):
        rows = dict(time=[], hits=[], replans=[])
        for r in sorted(glob.glob(f"{root}/{f}/*_robot_*/")):
            s = yaml.safe_load(open(r + "summary.yaml"))
            if s.get("success"):
                rows["time"].append(s["time_to_goal_s"]); rows["hits"].append(s["wall_hits"]); rows["replans"].append(s["replans"])
        ROBOT[c] = rows
fig, axs = plt.subplots(1, 3, figsize=(15, 5.2))
for ax, (key, lab) in zip(axs, [("time", "time to goal (s), goal runs"), ("hits", "wall hits per run"), ("replans", "replans per run")]):
    for i, c in enumerate(CTRLS):
        sim = [q["time"] for q in R[c] if q["outcome"] == "goal"] if key == "time" else \
              [len(q["hits"]) for q in R[c]] if key == "hits" else [len(q["rp"]) for q in R[c]]
        rob = (ROBOT.get(c) or {}).get(key, [])
        for j, (vals, mk, fc) in enumerate([(sim, "o", fs.CTRL[c]), (rob, "s", "white")]):
            if not len(vals): continue
            xs = i + (j - .5) * .32 + np.linspace(-.06, .06, len(vals))
            ax.plot(xs, vals, ls="", marker=mk, ms=6, mfc=fc, mec=fs.CTRL[c], mew=1.3)
            ax.plot([i + (j - .5) * .32 - .12, i + (j - .5) * .32 + .12], [np.median(vals)] * 2, color=INK, lw=1.5)
    ax.set_xticks(range(len(CTRLS))); ax.set_xticklabels([c.upper() for c in CTRLS]); ax.set_xlim(-.6, len(CTRLS) - .4); ax.set_title(lab); ax.grid(axis="y"); ax.set_ylim(bottom=0)
fig.suptitle(f"L2, integral on: sim with the floor field (filled) vs robot 2026-12-08 (hollow); bar = median", x=0.01, y=0.99, ha="left", fontsize=12, fontweight="bold")
fs.legend_row(fig, [plt.Line2D([], [], ls="", marker="o", ms=6, mfc=SUB, mec=SUB, label="sim, one run"),
                    plt.Line2D([], [], ls="", marker="s", ms=6, mfc="white", mec=SUB, label="robot, one run"),
                    plt.Line2D([], [], color=INK, lw=1.5, label="median")], y=.92)
fig.tight_layout(rect=(0, 0, 1, .88)); fig.savefig(f"{OUT}/sim-l2-fig6-sim-vs-robot.png"); plt.close(fig); print("wrote fig6")

for c in CTRLS:
    for q in R[c]:
        print(c, q["title"], "stalls", [(round(a, 1), round(b - a, 1), round(x), round(y)) for a, b, x, y in q["st"]],
              "hits", len(q["hits"]), "replans", len(q["rp"]))
    print(c, "robot", ROBOT.get(c))
