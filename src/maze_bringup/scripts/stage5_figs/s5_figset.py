"""Figures 1 to 6 of the stage 5 figure set (README.md, section 5), for any level x controller.
The same blocks as l1_pid.py, with the level, controller and run list as arguments. Used by
l1_lqr.py, l1_mpc.py, l2_lqr.py, l2_mpc.py; each of those adds its own fig7 (the finding).\nfig_runs and fig_walls (fig5, fig6) are plain functions, so the two PID scripts call them too.

    import s5_figset as S
    A = S.Analysis(REPO, ROOT, OUT, "L1", "lqr", [("lqr", "190916", "goal"), ...])
    A.fig1("finding"); A.fig2("finding"); A.fig3("finding"); A.fig4("finding"); A.fig5(); A.fig6()
"""
import glob, os, re
import numpy as np, yaml
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import s5_figstyle as fs

TINT = {"pid": "#d6e6f9", "lqr": "#fde3d3", "mpc": "#d0f3ea"}      # light end of the fig3 ramp
SEAMS = {"L1": [], "L2": [("x", 0), ("y", -30)]}
TIMEOUT = 90.0
INK, SUB = fs.INK, fs.SUB


def find_log(logs_dir, folder):
    """Logs are named by launch time: find the one whose report log says it wrote this run folder.
    Returns (log prefix, planner's 'plan 1' stamp, late start s = that stamp -> run_report 'run started')."""
    for rep in sorted(glob.glob(os.path.join(logs_dir, "*.report.log"))):
        txt = open(rep).read()
        if folder in txt:
            pre = rep[:-len(".report.log")]
            t_run = float(re.search(r"\[(\d+\.\d+)\] \[run_report\]: run started", txt).group(1))
            t_p1 = float(re.search(r"\[(\d+\.\d+)\] \[planner\]: plan 1:", open(pre + ".planner.log").read()).group(1))
            return pre, t_p1, t_run - t_p1
    raise FileNotFoundError(folder)


def replans(d, node_log):
    """As fs.replans, for any controller: the PID and LQR nodes log 'new path', the MPC node 'new route'."""
    ts = [float(m) for m in re.findall(r"\[(\d+\.\d+)\] \[maze_\w+\]: new (?:path|route)", open(node_log).read())][1:]
    return np.array([np.searchsorted(d["T"], z) for z in ts if z <= d["T"][-1]], dtype=int)


def run_colors(ctrl, n):
    """n shades of the controller's hue, light -> dark, for runs overlaid on one axis (3 runs = fs.RUN_STEPS)."""
    cm = LinearSegmentedColormap.from_list("runs", fs.RUN_STEPS[ctrl])
    return [cm(v) for v in np.linspace(0, 1, n)]


def _head(fig, level, ctrl, finding, handles):
    H = fig.get_figheight(); fs.suptitle(fig, level, ctrl, finding, y=1 - 0.08 / H)
    if (len(finding) + 30) * 13.8 > fig.get_figwidth() * 150: print("WARNING: title may not fit:", finding)
    fs.legend_row(fig, handles, y=1 - 0.45 / H)
    return (0, 0, 1, 1 - 0.74 / H)


def fig_runs(runs, level, ctrl, prefix, finding=None):
    """fig5-runs: three runs (pick3) overlaid in time (speed, path error, wall clearance). runs: dicts with name, d, off.
    Axis limits are the set's (160 mm/s, 45 mm, -3..45 mm); speed and path error widen (next 50 mm/s / 10 mm)
    only where a run would be clipped."""
    runs, which = pick3(runs); cols = run_colors(ctrl, len(runs)); G = lambda k: np.concatenate([q["d"][k][q["d"]["good"]] for q in runs])
    up = lambda v, base, step: base if np.nanmax(v) <= base else float(np.ceil(np.nanmax(v) / step) * step)
    rows = [("speed (mm/s)", "speed", (0, up(G("speed"), 160, 50))), ("path error (mm)", "xt", (0, up(G("xt"), 45, 10))),
            ("wall clearance (mm)", "clr", (-3, 45))]
    fig, axs = plt.subplots(3, 1, figsize=(11, 8.2), sharex=True); tend = 0
    for q, col in zip(runs, cols):
        d = q["d"]; tt = d["t"] + q["off"]; g = d["good"]; e = np.flatnonzero(g)[-1]; tend = max(tend, tt[-1])
        for ax, (_, k, _) in zip(axs, rows):
            ax.plot(tt, np.where(g, d[k], np.nan), color=col, lw=1.3)
            ax.plot(tt[e], d[k][e], "o", ms=6, mfc=col, mec="white", mew=1.2, zorder=5)
    for ax, (lab, _, lim) in zip(axs, rows): ax.set_ylim(*lim); ax.set_ylabel(lab); ax.grid(axis="y")
    axs[2].axhline(fs.HIT_TOL, color=INK, lw=.9, ls=(0, (4, 3))); axs[2].set_xlabel("time since plan 1 (s)"); axs[2].set_xlim(0, np.ceil(tend) + .5)
    top = [float(np.nanmax(q["d"]["speed"][q["d"]["good"]])) for q in runs]; err = [float(np.nanmax(q["d"]["xt"][q["d"]["good"]])) for q in runs]
    finding = finding or f"{which} in time: top speed {min(top):.0f} to {max(top):.0f} mm/s, largest path error {min(err):.0f} to {max(err):.0f} mm"
    rect = _head(fig, level, ctrl, finding, [plt.Line2D([], [], color=c, lw=1.6, label=q["name"]) for q, c in zip(runs, cols)]
                 + [plt.Line2D([], [], ls="", marker="o", ms=6, mfc=cols[len(cols) // 2], mec="white", label="last tracked sample"),
                    plt.Line2D([], [], color=INK, lw=.9, ls=(0, (4, 3)), label="wall hit below 0.5 mm clearance")])
    fig.tight_layout(rect=rect); f = prefix + "fig5-runs.png"; fig.savefig(f); plt.close(fig); print("wrote", f)


def pick3(runs):
    """Figures 5 and 6 draw three runs (user, 2026-12-08: more is unreadable): the last three of the set."""
    sub = runs[-3:]
    return sub, ("the 3 runs" if len(runs) == 3 else f"runs {sub[0]['name'][4:]} to {sub[-1]['name'][4:]} of {len(runs)}")


def fig_walls(runs, level, ctrl, prefix, finding=None, ymax=20):
    """fig6-walls: wall clearance in time, three runs overlaid, axis cut at ymax. Every dip under the dashed line
    (0.5 mm, run_report's contact tolerance) is one wall hit (fs.wall_hits), marked x in the run's shade; the
    legend gives each run's count. runs: dicts with name, d, off, hits."""
    runs, which = pick3(runs); cols = run_colors(ctrl, len(runs))
    fig, ax = plt.subplots(figsize=(11, 5.2)); tend = 0
    for q, col in zip(runs, cols):
        d = q["d"]; tt = d["t"] + q["off"]; tend = max(tend, tt[-1])
        ax.plot(tt, np.where(d["good"], d["clr"], np.nan), color=col, lw=1.4)
        ax.plot([tt[k] for _, _, k in q["hits"]], [max(d["clr"][k], -3.2) for _, _, k in q["hits"]], ls="", marker="x", ms=6, mew=1.4, color=col, zorder=5)
    ax.axhline(fs.HIT_TOL, color=INK, lw=.9, ls=(0, (4, 3)), zorder=4)
    ax.set_ylim(-4.5, ymax); ax.grid(axis="y"); ax.set_ylabel("wall clearance (mm)"); ax.set_xlabel("time since plan 1 (s)"); ax.set_xlim(0, np.ceil(tend) + .5)
    nh = [len(q["hits"]) for q in runs]
    finding = finding or f"{which}: {', '.join(map(str, nh))} wall hits, each dip under the dashed line is one"
    rect = _head(fig, level, ctrl, finding, [plt.Line2D([], [], color=c, lw=1.6, marker="x", ms=6, mew=1.4, label=f"{q['name']}: {len(q['hits'])} wall hits") for q, c in zip(runs, cols)]
                 + [plt.Line2D([], [], color=INK, lw=.9, ls=(0, (4, 3)), label="0.5 mm: below = wall hit"),
                    plt.Line2D([], [], ls="", marker="x", ms=6, mew=1.4, color=SUB, label=f"one wall hit (deepest sample); axis cut at {ymax} mm")])
    fig.tight_layout(rect=rect); f = prefix + "fig6-walls.png"; fig.savefig(f); plt.close(fig); print("wrote", f)


def fig_tilt(A, bias=None, cap=4.58):
    """fig7-tilt for a controller with an integral: the three runs overlaid in time. Top: tilt command, the larger
    of |x| and |y| (states.csv tilt_cmd_*, #91), against the per-axis cap. Middle (bias given): the integral's
    tilt bias |b| per run, bias = [(t since the first state sample, deg)]. Bottom: path error."""
    runs, which = pick3(A.runs); cols = run_colors(A.C, len(runs)); n = 3 if bias else 2
    fig, axs = plt.subplots(n, 1, figsize=(11, 2.6 * n + 1.6), sharex=True); tend = 0; peak, sat = [], []
    for k, (q, col) in enumerate(zip(runs, cols)):
        d = q["d"]; tt = d["t"] + q["off"]; tend = max(tend, tt[-1])
        cmd = np.degrees(np.fmax(np.abs(d["tcx"]), np.abs(d["tcy"])))
        axs[0].plot(tt, cmd, color=col, lw=1.2); peak.append(float(np.nanmax(cmd))); sat.append(100 * float(np.nanmean(cmd[~np.isnan(cmd)] > cap - 0.05)))
        if bias: axs[1].plot(bias[k][0] + q["off"], bias[k][1], color=col, lw=1.2)
        axs[-1].plot(tt, np.where(d["good"], d["xt"], np.nan), color=col, lw=1.2)
    axs[0].axhline(cap, color=INK, lw=.9, ls=(0, (4, 3))); axs[0].set_ylabel("tilt command (deg)"); axs[0].set_ylim(0, 5)
    if bias: axs[1].set_ylabel("integral bias |b| (deg)"); axs[1].set_ylim(bottom=0)
    axs[-1].set_ylabel("path error (mm)"); axs[-1].set_ylim(bottom=0); axs[-1].set_xlabel("time since plan 1 (s)"); axs[-1].set_xlim(0, np.ceil(tend) + .5)
    for ax in axs: ax.grid(axis="y")
    finding = "the command is at the %.2f° cap for %s %% of each run" % (cap, ", ".join("%.0f" % v for v in sat))
    rect = _head(fig, A.level, A.C, finding, [plt.Line2D([], [], color=c, lw=1.6, label=q["name"]) for q, c in zip(runs, cols)]
                 + [plt.Line2D([], [], color=INK, lw=.9, ls=(0, (4, 3)), label=f"tilt cap per axis, {cap}°")])
    fig.tight_layout(rect=rect); f = f"{A.out}/{A.tag}-fig7-tilt.png"; fig.savefig(f); plt.close(fig); print("wrote", f)
    return peak, sat


class Analysis:
    def __init__(self, repo, root, out, level, ctrl, runs, late_min=0.3):
        """runs: [(variant folder, run id (HHMMSS), outcome words)], in time order = Run 1..n."""
        fs.setup()
        self.level, self.C, self.out = level, ctrl, out
        self.col, self.S0, self.S2 = fs.CTRL[ctrl], fs.STEPS[ctrl][0], fs.STEPS[ctrl][2]
        self.walls, self.goal, self.start = fs.cad(repo, level)
        self.seams = SEAMS[level]
        self.seam_h = [plt.Line2D([], [], color=SUB, lw=0.8, ls=(0, (4, 3)), label="tile seam (x = 0, y = −30)")] if self.seams else []
        self.tag = f"s5-{level.lower()}-{ctrl}"
        self.runs = []
        for n, (var, rid, outcome) in enumerate(runs):
            r = glob.glob(f"{root}/{var}/*_{rid}_*")[0]; d = fs.load(r)
            s = yaml.safe_load(open(r + "/summary.yaml"))
            pre, t_p1, late = find_log(f"{root}/{var}/logs", os.path.basename(r))
            late = late if late > late_min else 0.0
            logged = s["time_to_goal_s"] if s["time_to_goal_s"] else TIMEOUT
            q = dict(n=n + 1, d=d, s=s, outcome=outcome, late=late, logged=logged, time=logged + late, st=fs.stalls(d),
                     hits=fs.wall_hits(d), rp=replans(d, f"{pre}.{ctrl}.log"), log=pre, id=rid)
            q["name"] = f"Run {n + 1}"
            q["title"] = f"Run {n + 1} ({outcome}, {q['time']:.1f} s" + (f"; logged {logged:.1f})" if late else ")")
            off = d["T"][0] - t_p1          # run time before the first state sample: late start, or ball not tracked yet
            q["off"] = off if off > 0.05 else 0.0
            q["stall_s"] = sum(b - a for a, b, _, _ in q["st"])
            self.runs.append(q)
        self.n = len(self.runs)
        self.any_late = any(q["off"] for q in self.runs)
        self.tlabel = "time since plan 1 (s)"

    # helpers -------------------------------------------------------------------------------------------
    @staticmethod
    def px(d):
        return np.where(d["good"], d["x"], np.nan), np.where(d["good"], d["y"], np.nan)

    def board(self, ax):
        fs.board(ax, self.walls, self.goal, self.start, seams=self.seams)

    def title(self, fig, finding):
        fs.suptitle(fig, self.level, self.C, finding)
        if (len(finding) + 30) * 13.8 > fig.get_figwidth() * 150:
            print("WARNING: title may not fit:", finding)

    def save(self, fig, slug, rect):
        fig.tight_layout(rect=rect); f = f"{self.out}/{self.tag}-{slug}.png"; fig.savefig(f); plt.close(fig); print("wrote", f)

    def pooled(self, key):
        return np.concatenate([q["d"][key][q["d"]["good"]] for q in self.runs])

    # fig1: one board panel per run ---------------------------------------------------------------------
    def fig1(self, finding):
        n = self.n
        rows, cols, size, top, ly = {3: (1, 3, (15, 5.9), .91, .94), 4: (2, 2, (10.4, 11.2), .915, .962),
                                     6: (2, 3, (13.5, 9.6), .93, .955)}[n]
        fig, axs = plt.subplots(rows, cols, figsize=size); axs = np.atleast_2d(axs)
        for k, (ax, q) in enumerate(zip(axs.flat, self.runs)):
            d = q["d"]; self.board(ax); ax.plot(*self.px(d), color=self.col, lw=1.5, zorder=3)
            fs.mark_stalls(ax, q["st"], self.C); fs.mark_hits(ax, d, q["hits"]); ax.set_title(q["title"])
            ax.text(-138, -137, f"{len(q['hits'])} wall hits, {len(q['rp'])} replans", fontsize=8.5, color=SUB,
                    bbox=dict(fc="white", ec="none", pad=1, alpha=0.8), zorder=8)
            if k % cols: ax.set_ylabel("")
            if k // cols < rows - 1: ax.set_xlabel("")
        self.title(fig, finding)
        if cols == 2:      # the row does not fit a two-column figure: two rows of three
            fig.legend(handles=[fs.h_path(self.C), fs.h_stall(self.C), fs.h_hit()] + fs.h_board() + self.seam_h, loc="upper left",
                       bbox_to_anchor=(0.005, ly), ncol=3, fontsize=8.5, handletextpad=0.5, columnspacing=1.4)
        else:
            fs.event_legend(fig, self.C, y=ly, extra=self.seam_h)
        self.save(fig, "fig1-paths", (0, 0, 1, top))

    # fig2: timeline ------------------------------------------------------------------------------------
    def fig2(self, finding, extra=None):
        n = self.n; hgt = {3: 4.3, 4: 4.9, 6: 5.6}[n]
        fig, ax = plt.subplots(figsize=(13, hgt)); tmax = max(q["time"] for q in self.runs)
        for i, q in enumerate(self.runs):
            e = fs.timeline(ax, i, q["d"], q["st"], q["hits"], self.C, q["rp"], q["off"])
            ax.text(e + tmax * .008, i, f"{q['time']:.1f} s", va="center", fontsize=9, color=INK)
            if extra: extra(ax, i, q)
        ax.set_yticks(range(n)); ax.set_yticklabels([fs.run_label(f"Run {q['n']}", q["outcome"]) for q in self.runs])
        ax.set_xlim(0, tmax * 1.08); ax.set_ylim(n - .4, -.75); ax.set_xlabel(self.tlabel)
        ax.spines["left"].set_visible(False); ax.tick_params(axis="y", length=0)
        ly, top = {3: (.925, .88), 4: (.93, .89), 6: (.94, .9)}[n]
        fs.timeline_legend(fig, self.C, replans=True, late=self.any_late, y=ly)
        self.title(fig, finding); self.save(fig, "fig2-timeline", (0, 0, 1, top))

    # fig3: pooled speed and path-error maps ------------------------------------------------------------
    def fig3(self, finding):
        cm = LinearSegmentedColormap.from_list("ramp", [TINT[self.C], self.col, self.S2])
        X, Y, SP, XT = (self.pooled(k) for k in ("x", "y", "speed", "xt"))
        fig, axs = plt.subplots(1, 2, figsize=(13.5, 8))
        for ax, val, vmax, lab, ttl, desc in [(axs[0], SP, 140, "ball speed (mm/s)", "Ball speed", True),
                                              (axs[1], XT, 40, "distance from the planned path (mm)", "Path error", False)]:
            self.board(ax); ok = ~np.isnan(val); o = np.argsort(val[ok])[::-1] if desc else np.argsort(val[ok])
            m = ax.scatter(X[ok][o], Y[ok][o], c=val[ok][o], cmap=cm, s=7, vmin=0, vmax=vmax, lw=0, zorder=3)
            cb = fig.colorbar(m, ax=ax, orientation="horizontal", fraction=.04, pad=.1,
                              extend="max" if np.nanmax(val) > vmax else "neither")
            cb.set_label(lab); cb.outline.set_visible(False); ax.set_title(ttl)
        axs[1].set_ylabel("")
        self.title(fig, finding)
        fs.legend_row(fig, [plt.Line2D([], [], ls="", marker="o", ms=4, mfc=self.col, mec="none",
                                       label=f"one tracked sample, {self.n} runs pooled")] + fs.h_board() + self.seam_h, y=.945)
        self.save(fig, "fig3-board", (0, 0, 1, .91))

    # fig4: pooled wall hits and replans ----------------------------------------------------------------
    def events(self):
        H = np.array([(q["d"]["x"][k], q["d"]["y"][k]) for q in self.runs for _, _, k in q["hits"]])
        RP = np.array([(q["d"]["x"][i], q["d"]["y"][i]) for q in self.runs for i in q["rp"] if q["d"]["good"][i]])
        return H, RP

    def fig4(self, finding):
        n = self.n; H, RP = self.events()
        fig, axs = plt.subplots(1, 2, figsize=(13.5, 7.9))
        for ax in axs:
            self.board(ax)
            for q in self.runs: ax.plot(*self.px(q["d"]), color=self.S0, lw=.9, zorder=2)
        axs[0].plot(H[:, 0], H[:, 1], ls="", marker="x", ms=6, mew=1.3, color=INK, zorder=6)
        axs[0].set_title(f"Wall hits: {len(H)} in {n} runs")
        axs[1].plot(RP[:, 0], RP[:, 1], ls="", marker="o", ms=5.5, mfc="white", mec=INK, mew=1.0, zorder=6)
        axs[1].set_title(f"Replans: {len(RP)} in {n} runs"); axs[1].set_ylabel("")
        self.title(fig, finding)
        fs.legend_row(fig, [fs.h_path(self.C, f"ball paths, {n} runs", self.S0), fs.h_hit(), fs.h_replan()] + fs.h_board() + self.seam_h, y=.94)
        self.save(fig, "fig4-events", (0, .02, 1, .9))

    # fig5: all runs in time, overlaid; fig6: wall clearance, one row per run ------------------------------
    def median_run(self):
        med = float(np.median([q["time"] for q in self.runs]))
        return min(self.runs, key=lambda r: abs(r["time"] - med)), med

    def fig5(self, finding=None):
        fig_runs(self.runs, self.level, self.C, f"{self.out}/{self.tag}-", finding)

    def fig6(self, finding=None):
        fig_walls(self.runs, self.level, self.C, f"{self.out}/{self.tag}-", finding)

    def report(self):
        for q in self.runs:
            d = q["d"]; g = d["good"]
            print(q["title"], "| late %.2f off %.2f end %.2f" % (q["late"], q["off"], d["t"][-1] + q["off"]), "| stalls", [(round(a, 1), round(b - a, 1), round(x), round(y)) for a, b, x, y in q["st"]],
                  "| hits", len(q["hits"]), "summary", q["s"]["wall_hits"], "| replans", len(q["rp"]), "summary", q["s"]["replans"],
                  "| speed max %.0f p95 %.0f | xt p95 %.1f max %.1f | first (%.0f, %.0f)" % (
                      np.nanmax(d["speed"][g]), np.nanpercentile(d["speed"][g], 95), np.nanpercentile(d["xt"][g], 95), np.nanmax(d["xt"][g]), d["x"][0], d["y"][0]))
