"""Stage 5 L1 PID: the seven figures of the shared set (README.md, section 5).
python3 src/maze_bringup/scripts/stage5_figs/l1_pid.py <repo root (maze_CAD)> <.../docs/data/stage5_2026-12-07> <out dir>
Runs drawn: the configuration on main. Run 1-3 = pid_integral (PR #86 branch), Run 4-6 = pid_retest (main 5ce3942).
Not drawn: the pre-#86 baseline (pid/), the unmerged A/B variants (pid_thresholds, pid_displacement), void run 184406."""
import sys, os, glob, yaml, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs
REPO, ROOT, OUT = sys.argv[1:4]
LEVEL, C = "L1", "pid"; BLUE = fs.CTRL[C]; S0, S1, S2 = fs.STEPS[C]; INK, SUB = fs.INK, fs.SUB
PRE = f"{OUT}/s5-l1-pid-"
fs.setup(); walls, goal, start = fs.cad(REPO, LEVEL)
VOID = ("184406_robot_pid_integral_L1_1",)
LATE = {5: 0.66}                           # run_report started this late (planner plan 1 -> "run started")
runs = []
for v in ("pid_integral", "pid_retest"):
    rs = [r for r in sorted(glob.glob(f"{ROOT}/{v}/2026*")) if not r.endswith(VOID)]
    logs = sorted(glob.glob(f"{ROOT}/{v}/logs/*.pid.log"))
    for n, r in enumerate(rs):
        k = len(runs) + 1; d = fs.load(r); s = yaml.safe_load(open(r + "/summary.yaml")); late = LATE.get(k, 0.0)
        q = dict(k=k, d=d, s=s, late=late, time=s["time_to_goal_s"] + late, logged=s["time_to_goal_s"], st=fs.stalls(d), hits=fs.wall_hits(d),
                 rp=fs.replans(d, logs[n]) if logs else None, name=f"Run {k}", outcome="goal")
        q["off"] = max(q["time"] - d["t"][-1], 0.0)   # run time before the first state sample (late start, or the ball not tracked yet)
        q["title"] = f"{q['name']} (goal, {q['time']:.1f} s" + (f"; logged {q['logged']:.1f})" if late else ")"); runs.append(q)
n = len(runs); px = lambda d: (np.where(d["good"], d["x"], np.nan), np.where(d["good"], d["y"], np.nan))
tmin, tmax = min(q["time"] for q in runs), max(q["time"] for q in runs); nh = sum(len(q["hits"]) for q in runs)

# ---------- fig1-paths
fig, axs = plt.subplots(2, 3, figsize=(13.5, 9.6))
for q, ax in zip(runs, axs.flat):
    d = q["d"]; fs.board(ax, walls, goal, start); ax.plot(*px(d), color=BLUE, lw=1.6, zorder=3)
    fs.mark_stalls(ax, q["st"], C); fs.mark_hits(ax, d, q["hits"]); ax.set_title(q["title"])
    if q["k"] <= 3: ax.set_xlabel("")
    if q["k"] not in (1, 4): ax.set_ylabel("")
    ax.text(-138, -137, f"{len(q['hits'])} wall hits, {q['s']['replans']} replans", fontsize=8.5, color=SUB)
fs.suptitle(fig, LEVEL, C, f"all {n} runs reach the goal in {tmin:.1f} to {tmax:.1f} s with no stall")
fs.event_legend(fig, C, y=0.955)
fig.tight_layout(rect=(0, 0, 1, .92)); fig.savefig(PRE + "fig1-paths.png"); plt.close(fig)

# ---------- fig2-timeline
fig, ax = plt.subplots(figsize=(13, 5.6))
for i, q in enumerate(runs):
    e = fs.timeline(ax, i, q["d"], q["st"], q["hits"], C, q["rp"], q["off"] if q["off"] > 0.05 else 0.0)
    ax.text(e + .15, i, f"{q['time']:.1f} s" + (f"; logged {q['logged']:.1f}" if q["late"] else ""), va="center", fontsize=9, color=INK)
ax.set_yticks(range(n)); ax.set_yticklabels([fs.run_label(q["name"], q["outcome"]) for q in runs]); ax.set_xlim(0, 17); ax.set_ylim(n - .3, -.7)
ax.set_xlabel("time since plan 1 (s)"); ax.spines["left"].set_visible(False); ax.tick_params(axis="y", length=0)
ax.set_title("Runs 1 to 3 have no controller log, so no replan ticks")
fs.suptitle(fig, LEVEL, C, f"no run stalls; {nh} wall hits in {n} runs")
fs.timeline_legend(fig, C, late=True, y=0.925)
fig.tight_layout(rect=(0, 0, 1, .87)); fig.savefig(PRE + "fig2-timeline.png"); plt.close(fig)

# ---------- fig3-board
cm = LinearSegmentedColormap.from_list("ramp", ["#d6e6f9", BLUE, S2])
X, Y, SP, XT = (np.concatenate([q["d"][k][q["d"]["good"]] for q in runs]) for k in ("x", "y", "speed", "xt"))
fig, axs = plt.subplots(1, 2, figsize=(13.5, 8))
for ax, val, vmax, lab, ttl, ext, desc in [(axs[0], SP, 140, "ball speed (mm/s)", "Ball speed", "max", True), (axs[1], XT, 40, "distance from the planned path (mm)", "Path error", "neither", False)]:
    fs.board(ax, walls, goal, start); ok = ~np.isnan(val); o = np.argsort(val[ok])[::-1] if desc else np.argsort(val[ok])
    m = ax.scatter(X[ok][o], Y[ok][o], c=val[ok][o], cmap=cm, s=7, vmin=0, vmax=vmax, lw=0, zorder=3)
    cb = fig.colorbar(m, ax=ax, orientation="horizontal", fraction=.04, pad=.1, extend=ext); cb.set_label(lab); cb.outline.set_visible(False); ax.set_title(ttl)
axs[1].set_ylabel("")
fs.suptitle(fig, LEVEL, C, "slowest on the −x middle leg; path error p95 %.0f mm, max %.0f mm" % (np.nanpercentile(XT, 95), np.nanmax(XT)))
fs.legend_row(fig, [plt.Line2D([], [], ls="", marker="o", ms=4, mfc=BLUE, mec="none", label=f"one tracked sample, {n} runs pooled")] + fs.h_board(), y=.945)
fig.tight_layout(rect=(0, 0, 1, .91)); fig.savefig(PRE + "fig3-board.png"); plt.close(fig)

# ---------- fig4-events
fig, axs = plt.subplots(1, 2, figsize=(13.5, 7.9))
for ax in axs:
    fs.board(ax, walls, goal, start)
    for q in runs: ax.plot(*px(q["d"]), color=S0, lw=.9, zorder=2)
H = np.array([(q["d"]["x"][k], q["d"]["y"][k]) for q in runs for _, _, k in q["hits"]])
axs[0].plot(H[:, 0], H[:, 1], ls="", marker="x", ms=6, mew=1.3, color=INK, zorder=6); axs[0].set_title(f"Wall hits: {len(H)} in {n} runs")
lg = [q for q in runs if q["rp"] is not None]; RP = np.array([(q["d"]["x"][i], q["d"]["y"][i]) for q in lg for i in q["rp"]])
axs[1].plot(RP[:, 0], RP[:, 1], ls="", marker="o", ms=5.5, mfc="white", mec=INK, mew=1.0, zorder=6)
axs[1].set_title(f"Replans: {len(RP)} in the {len(lg)} runs with a controller log (runs {lg[0]['k']} to {lg[-1]['k']})"); axs[1].set_ylabel("")
fs.suptitle(fig, LEVEL, C, "wall hits and replans sit at the lower wall tip, the right turn and under the upper wall")
fs.legend_row(fig, [fs.h_path(C, f"ball paths, {n} runs", S0), fs.h_hit(), fs.h_replan()] + fs.h_board(), y=.94)
fig.tight_layout(rect=(0, .02, 1, .9)); fig.savefig(PRE + "fig4-events.png"); plt.close(fig)

# ---------- fig5-runs, fig6-walls (shared blocks of s5_figset)
import s5_figset as S
for r in runs: r["off"] = r["off"] if r["off"] > 0.05 else 0.0
S.fig_runs(runs, LEVEL, C, PRE); S.fig_walls(runs, LEVEL, C, PRE)
med = float(np.median([q["time"] for q in runs])); q = min(lg, key=lambda r: abs(r["time"] - med)); d = q["d"]

# ---------- fig7-finding: legs
rows = []
for q in runs:
    d = q["d"]; t, x, y = d["t"], d["x"], d["y"]; ds = np.hypot(np.diff(x), np.diff(y))
    i0 = int(np.argmax(d["speed"] > 20)); iA = int(np.argmax(x > 120)); iB = iA + int(np.argmax(x[iA:] < -105)); e = len(t) - 1
    seg = [(i0, iA), (iA, iB), (iB, e)]; rows.append((q, t[i0], [t[b] - t[a] for a, b in seg], [ds[a:b].sum() / (t[b] - t[a]) for a, b in seg]))
LEG = ["top leg (+x)", "middle leg (−x)", "bottom leg (+x)"]; LC = [S0, BLUE, S2]
fig, (a0, a1) = plt.subplots(1, 2, figsize=(13.5, 5.6)); yy = np.arange(n); left = np.array([r[0]["off"] if r[0]["off"] > 0.05 else 0.0 for r in rows])
a0.barh(yy, left, height=.6, color="white", edgecolor=SUB, lw=.6, hatch="////", label="no state samples yet")
for k in range(4):
    w = np.array([r[1] if k == 0 else r[2][k - 1] for r in rows]); a0.barh(yy, w, left=left, height=.6, color=fs.GRID if k == 0 else LC[k - 1], edgecolor="white", lw=2, label="wait before moving" if k == 0 else LEG[k - 1]); left = left + w
for i, r in enumerate(rows): a0.text(left[i] + .15, i, f"{r[0]['time']:.1f} s", va="center", fontsize=9, color=INK)
a0.set_yticks(yy); a0.set_yticklabels([fs.run_label(r[0]["name"], "goal") for r in rows]); a0.set_ylim(n - .4, -.6); a0.set_xlabel("time since plan 1 (s)"); a0.set_xlim(0, 16); a0.grid(axis="x")
a0.spines["left"].set_visible(False); a0.tick_params(axis="y", length=0); a0.set_title("Time per leg")
rng = np.random.default_rng(1); V = np.array([r[3] for r in rows]); MID = np.array([r[2][1] / (r[0]["time"]) for r in rows])
for k in range(3):
    a1.plot(k + rng.uniform(-.12, .12, n), V[:, k], "o", ms=9, mfc=LC[k], mec="white", mew=1.5)
    a1.plot([k - .25, k + .25], [V[:, k].mean()] * 2, color=INK, lw=1.5); a1.text(k + .3, V[:, k].mean(), f"mean {V[:, k].mean():.0f}", va="center", fontsize=9, color=INK)
a1.set_xticks(range(3)); a1.set_xticklabels(LEG); a1.set_xlim(-.6, 2.8); a1.set_ylim(0, 120); a1.set_ylabel("path speed (mm/s)"); a1.grid(axis="y"); a1.set_title("Path speed per leg")
h, _ = a0.get_legend_handles_labels()
fs.suptitle(fig, LEVEL, C, f"the −x middle leg takes {100 * MID.min():.0f} to {100 * MID.max():.0f} % of each run, at {V[:, 1].min():.0f} to {V[:, 1].max():.0f} mm/s")
fs.legend_row(fig, h + [plt.Line2D([], [], ls="", marker="o", ms=8, mfc=BLUE, mec="white", label="one run (shade = leg)"), plt.Line2D([], [], color=INK, lw=1.5, label=f"mean of the {n} runs")], y=.93)
fig.tight_layout(rect=(0, 0, 1, .88)); fig.savefig(PRE + "fig7-legs.png"); plt.close(fig)

print("times", [round(q["time"], 2) for q in runs], "hits", [len(q["hits"]) for q in runs], nh, "replans", [q["s"]["replans"] for q in runs], "on map", len(RP), "stalls", sum(len(q["st"]) for q in runs))
print("xt max", np.nanmax(d["xt"]), "legs speed range", V.min(0).round(), V.max(0).round(), V.mean(0).round(), "mid share", MID.round(2))
