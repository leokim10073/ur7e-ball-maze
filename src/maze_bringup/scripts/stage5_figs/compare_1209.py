"""Controller comparison of the 20 record runs of 2026-12-09 (PID / LQR / MPC, levels L1 and L2): tables and figures.

    PYTHONPATH=src/maze_bringup:src/maze_control python3 compare_1209.py <repo> <data_root> <out_figs>
    ... compare_1209.py changes <part3_changes.csv> <part3_params.yaml> <changes.png>   (Part 3 figure only)

Tables go to <data_root>/compare/, figures to <out_figs>. Only the <ctrl>_record folders are read; the numbers
come from s5_compare. No tests, no p-values: every run is a dot. Floats are written with 4 significant digits.
"""
import csv
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import s5_figstyle as fs  # noqa: E402
import s5_compare as sc  # noqa: E402

fs.DATE = "2026-12-09"
CTRLS = ("pid", "lqr", "mpc")
LEVELS = ("L1", "L2")
NAME = re.compile(r"^\d{8}_\d{6}_robot_(pid|lqr|mpc)_record_(L\d)_(\d+)$")
SLACK_NOTE = "off the centre line, not a wall"
FIG = (13.333, 7.5)   # 16:9


# ---------------------------------------------------------------- tables

def num(v):
    """A value as the CSV and the summary see it: ints stay, floats get 4 significant digits, NaN / None -> None."""
    if v is None or isinstance(v, str):
        return v
    if isinstance(v, (bool, np.bool_)):
        return int(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    v = float(v)
    return float(("%.4g" % v)) if np.isfinite(v) else None


def clean(row):
    return {k: num(v) for k, v in row.items()}


def cell(v):
    if v is None:
        return ""
    return str(v)


def write_csv(path, rows, first=()):
    """rows: list of dicts (already clean). Columns: `first`, then the other keys in order of appearance."""
    cols = list(first) + [k for k in dict.fromkeys(k for r in rows for k in r) if k not in first]
    with open(path, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(cols)
        for r in rows:
            w.writerow([cell(r.get(c)) for c in cols])
    return cols


def merge(row, extra, prefix, taken):
    """Add extra to row; a key already taken gets `prefix_` in front."""
    for k, v in extra.items():
        key = k if k not in taken else "%s_%s" % (prefix, k)
        assert key not in taken, key
        taken.add(key); row[key] = v


def find_runs(root):
    out = []
    for ctrl in CTRLS:
        base = os.path.join(root, ctrl + "_record")
        for name in sorted(os.listdir(base)):
            m = NAME.match(name)
            if m:
                assert m.group(1) == ctrl, name
                out.append(dict(ctrl=ctrl, level=m.group(2), n=int(m.group(3)), name=name, dir=os.path.join(base, name)))
    out.sort(key=lambda r: (r["level"], CTRLS.index(r["ctrl"]), r["n"]))
    return out


def analyse_all(repo, root):
    routes, goals, runs = {}, {}, find_runs(root)
    for lv in LEVELS:
        routes[lv] = sc.load_route(os.path.join(root, "compare", "routes", lv + ".csv"))
        goals[lv] = fs.cad(repo, lv)[1]
    cmd_dir = os.path.join(root, "compare", "tilt_cmd")
    out = []
    for r in runs:
        lv, ctrl = r["level"], r["ctrl"]
        d, summ, good, s, lat, lab, dt, ratio = sc._analyse(r["dir"], ctrl, routes[lv], goals[lv])
        path = os.path.join(cmd_dir, "%s_%s_%d.csv" % (ctrl, lv, r["n"]))
        cmd = sc.load_cmd(path) if os.path.exists(path) else None
        solve = sc.load_solve(r["dir"]) if ctrl == "mpc" else None
        out.append(dict(r, d=d, s=s, lat=lat, lab=lab, good=good, cmd=cmd, solve=solve, route=routes[lv], goal=goals[lv]))
    return out


def part1(R):
    runs, segs = [], []
    for r in R:
        row = sc.run_row(r["dir"], r["ctrl"], r["level"], r["route"], r["goal"])
        row = dict(ctrl=r["ctrl"], level=r["level"], n=r["n"], **{k: v for k, v in row.items() if k not in ("ctrl", "level")})
        runs.append(clean(row))
        for sg in sc.segment_rows(r["dir"], r["ctrl"], r["level"], r["route"], r["goal"]):
            segs.append(clean(dict(ctrl=r["ctrl"], level=r["level"], n=r["n"],
                                   **{k: v for k, v in sg.items() if k not in ("ctrl", "level")})))
    return runs, segs


def turn_rows(r):
    s = r["s"]; d = r["d"]
    turns = sc.turn_positions(r["route"])
    along = sc.along_speed(d, r["route"], s)
    return sc.turn_stats(d, s, turns, r["ctrl"], along=along)


def part2(R):
    gates, turns, runs = [], [], []
    for r in R:
        d, ctrl = r["d"], r["ctrl"]; ids = dict(ctrl=ctrl, level=r["level"], n=r["n"], run=r["name"])
        if r["cmd"] is not None:
            g = sc.gate(d, r["cmd"], ctrl)
            gates.append(clean(dict(ids, **g)))
        tr = turn_rows(r)
        for t in tr:
            turns.append(clean(dict(ids, **t)))
        taken = set(ids); row = dict(ids)
        merge(row, sc.saturation_stats(d, ctrl), "sat", taken)
        merge(row, sc.wall_stats(d, r["solve"]), "wall", taken)
        # per-run turn summary: brake_dist is never averaged (0 = no braking, NaN = no usable straight)
        bd = np.array([t["brake_dist"] for t in tr], float)
        ov = np.array([t["overshoot"] for t in tr], float); vi = np.array([t["v_in_over_v_turn"] for t in tr], float)
        merge(row, dict(n_turns=len(tr),
                        brake_dist_median=float(np.nanmedian(bd)) if np.isfinite(bd).any() else np.nan,
                        brake_dist_zero_count=int(np.sum(bd == 0)), brake_dist_nan_count=int(np.sum(np.isnan(bd))),
                        v_in_over_v_turn_median=float(np.nanmedian(vi)) if np.isfinite(vi).any() else np.nan,
                        overshoot_median=float(np.nanmedian(ov)) if np.isfinite(ov).any() else np.nan,
                        overshoot_max=float(np.nanmax(ov)) if np.isfinite(ov).any() else np.nan,
                        turn_hits=int(sum(t["hits"] for t in tr))), "turn", taken)
        if r["cmd"] is not None:
            merge(row, sc.command_stats(sc.cut_to_run(r["cmd"], d)), "cmd", taken)
        lat = sc.lateral_stats(d, r["lat"], r["lab"])
        merge(row, {"lateral_" + k: v for k, v in lat.items()}, "lateral", taken)
        if r["solve"] is not None:
            merge(row, sc.solve_stats(sc.cut_to_run(r["solve"], d)), "solve", taken)
        runs.append(clean(row))
    return gates, turns, runs


def summary(tables):
    """Per level x controller x metric: min, median, max over runs and the number of runs, for every numeric column."""
    out = []
    for fname, rows in tables:
        cols = [k for k in dict.fromkeys(k for r in rows for k in r) if k not in ("ctrl", "level", "n", "run", "end")]
        for lv in LEVELS:
            for ctrl in CTRLS:
                sub = [r for r in rows if r["level"] == lv and r["ctrl"] == ctrl]
                for c in cols:
                    v = np.array([r[c] for r in sub if r.get(c) is not None], float)
                    if not len(v) or not len(sub):
                        continue
                    out.append(dict(level=lv, ctrl=ctrl, source=fname, metric=c, min=float(v.min()),
                                    median=float(np.median(v)), max=float(v.max()), n_runs=len(v), n_runs_total=len(sub)))
    return [clean(r) for r in out]


# ---------------------------------------------------------------- figures

def style():
    fs.setup()
    plt.rcParams.update({"font.size": 13, "axes.titlesize": 14, "legend.fontsize": 12})


def finish(fig, title, path, legend=None, top=0.88):
    fig.suptitle(title, x=0.01, y=0.985, ha="left", fontsize=17, fontweight="bold", color=fs.INK)
    if legend:
        fig.legend(handles=legend, loc="upper left", bbox_to_anchor=(0.005, 0.935), ncol=len(legend), fontsize=12,
                   frameon=False, handletextpad=0.5, columnspacing=1.6)
    fig.tight_layout(rect=(0, 0, 1, top))
    fig.savefig(path); plt.close(fig)


def ctrl_legend():
    return [plt.Line2D([], [], ls="", marker="o", ms=9, color=fs.CTRL[c], label=c.upper()) for c in CTRLS]


def dots(ax, x, ys, color, width=0.22, **kw):
    """Every value as a dot, spread sideways so none hide behind another."""
    ys = np.asarray(ys, float); n = len(ys)
    if n == 0:
        return
    xs = x + (np.linspace(-width, width, n) if n > 1 else np.zeros(1))
    ax.plot(xs, ys, ls="", marker=kw.pop("marker", "o"), ms=kw.pop("ms", 9), mfc=kw.pop("mfc", color), mec=kw.pop("mec", "white"),
            mew=kw.pop("mew", 1.0), color=color, **kw)


def med_tick(ax, x, ys, w=0.34):
    ys = np.asarray(ys, float); ys = ys[np.isfinite(ys)]
    if len(ys):
        ax.plot([x - w, x + w], [np.median(ys)] * 2, color=fs.INK, lw=1.6, zorder=1)


def cells(rows, key, level):
    return {c: np.array([r[key] if r.get(key) is not None else np.nan for r in rows if r["level"] == level and r["ctrl"] == c], float)
            for c in CTRLS}


def fig_settings(P1, out):
    S = sc.SETTINGS
    rows = [("v_ref", "reference speed, straights (m/s)", "%.2f"), ("v_turn", "reference speed, turns (m/s)", "%.2f"),
            ("a_ref", "reference acceleration (m/s²)", "%.2f"), ("max_rate", "tilt rate limit (rad/s)", "%.1f"),
            ("max_tilt", "tilt limit (rad)", "%.2f")]
    fig, ax = plt.subplots(figsize=FIG); ax.axis("off")
    cellText = [[fmt % S[c][k] for c in CTRLS] for k, _, fmt in rows]
    ax.set_xlim(0, 1); ax.set_ylim(0, 1)
    x0, xs = [0.02, 0.50, 0.67, 0.84], 0.12
    y = 0.92
    for x, h, col in zip(x0, ("setting", "PID", "LQR", "MPC"), (fs.INK,) + tuple(fs.CTRL[c] for c in CTRLS)):
        ax.text(x, y, h, fontsize=20, fontweight="bold", color=col, va="center")
    ax.plot([0.02, 0.98], [y - 0.06] * 2, color=fs.SUB, lw=1)
    for i, ((k, label, _), vals) in enumerate(zip(rows, cellText)):
        yy = y - 0.15 - i * 0.115
        differs = len(set(vals)) > 1
        ax.text(x0[0], yy, label, fontsize=17, va="center", color=fs.INK)
        for x, v in zip(x0[1:], vals):
            ax.text(x, yy, v, fontsize=20, va="center", color=fs.INK, fontweight="bold" if differs else "normal")
        if not differs:
            ax.text(0.95, yy, "same", fontsize=12, color=fs.SUB, va="center", ha="right")
    yy = y - 0.15 - len(rows) * 0.115 - 0.04
    ax.plot([0.02, 0.98], [yy + 0.05] * 2, color=fs.GRID, lw=1)
    ax.text(0.02, yy - 0.01, "Ideal time = time to drive the route to where the run stopped at the own reference speed "
            "profile (s, range over the runs):", fontsize=14, color=fs.SUB, va="center")
    for j, lv in enumerate(LEVELS):
        yj = yy - 0.085 - j * 0.085
        ax.text(x0[0], yj, "%s ideal time" % lv, fontsize=17, va="center", color=fs.INK)
        for x, c in zip(x0[1:], CTRLS):
            v = cells(P1, "ideal_time", lv)[c]; lo, hi = "%.1f" % np.nanmin(v), "%.1f" % np.nanmax(v)
            ax.text(x, yj, (lo if lo == hi else "%s–%s" % (lo, hi)) + " s", fontsize=20, va="center", color=fs.INK,
                    fontweight="bold")
    finish(fig, "Settings of the three controllers were not equal (2026-12-09 record runs)", os.path.join(OUT, "settings.png"), top=0.95)


def fig_time(P1, out):
    fig, axes = plt.subplots(2, 2, figsize=FIG, sharex="col")
    for j, lv in enumerate(LEVELS):
        for i, (key, yl) in enumerate((("time_to_goal", "time to goal (s)"), ("time_ratio", "time / ideal time"))):
            ax = axes[i, j]; v = cells(P1, key, lv)
            for x, c in enumerate(CTRLS):
                dots(ax, x, v[c], fs.CTRL[c]); med_tick(ax, x, v[c])
                if key == "time_to_goal":   # each run's own ideal time (to where it stopped), beside its dot
                    dots(ax, x, cells(P1, "ideal_time", lv)[c], fs.SUB, marker="_", ms=16, mew=2.5, mec=fs.SUB, zorder=3)
            if key == "time_ratio":
                ax.axhline(1.0, color=fs.SUB, lw=1, ls=(0, (3, 2)))
            ax.set_ylabel(yl); ax.set_xticks(range(3)); ax.set_xticklabels([c.upper() for c in CTRLS]); ax.set_xlim(-0.6, 2.6)
            ax.set_ylim(bottom=0); ax.grid(axis="y")
            if i == 0:
                ax.set_title(lv)
    leg = ctrl_legend() + [plt.Line2D([], [], color=fs.INK, lw=1.6, label="median of the runs"),
                           plt.Line2D([], [], ls="", marker="_", ms=16, mew=2.5, color=fs.SUB, label="the run's ideal time (top row)"),
                           plt.Line2D([], [], color=fs.SUB, lw=1, ls=(0, (3, 2)), label="1 (bottom row)")]
    finish(fig, "Time to the goal, one dot per run", os.path.join(OUT, "time_vs_ideal.png"), leg)


def fig_segments(P1, out):
    colors = {"straight": "#cfcfcf", "turn": "#8a8a8a", "held": "#2b2b2b"}
    fig, axes = plt.subplots(1, 2, figsize=FIG, sharey=True)
    for ax, lv in zip(axes, LEVELS):
        for x, c in enumerate(CTRLS):
            sub = [r for r in P1 if r["level"] == lv and r["ctrl"] == c]; bottom = 0.0; own = np.zeros(len(sub))
            for sg in sc.SEGMENTS:
                v = np.array([r["time_" + sg] for r in sub], float); m = float(np.median(v))
                ax.bar(x, m, bottom=bottom, width=0.6, color=colors[sg], edgecolor=fs.CTRL[c], lw=2.5, zorder=2)
                own = own + v   # each run's own band top
                dots(ax, x + 0.5, own, fs.CTRL[c], width=0.08, ms=7, zorder=4)
                ax.plot([x + 0.3, x + 0.62], [bottom + m] * 2, color=fs.SUB, lw=0.8, ls=":", zorder=1)
                bottom += m
        ax.set_title(lv); ax.set_xticks(range(3)); ax.set_xticklabels([c.upper() for c in CTRLS]); ax.set_xlim(-0.6, 2.9)
        ax.grid(axis="y")
    axes[0].set_ylabel("time in the segment type (s)")
    leg = [plt.Rectangle((0, 0), 1, 1, fc=colors[sg], ec=fs.INK, label=sg) for sg in sc.SEGMENTS]
    leg.append(plt.Line2D([], [], ls="", marker="o", ms=7, color=fs.INK, label="one run: dot at the top of its own band (dotted line = median band top)"))
    finish(fig, "Time per segment type: bar = median of the runs, dots = runs", os.path.join(OUT, "segments.png"), leg)


def fig_speed(R, out):
    fig, axes = plt.subplots(2, 1, figsize=FIG)
    for ax, lv in zip(axes, LEVELS):
        route = [r for r in R if r["level"] == lv][0]["route"]
        for tn in sc.turn_positions(route):
            ax.axvspan(tn - 20, tn + 20, color=fs.GRID, zorder=0)
        for c in CTRLS:
            for r in [r for r in R if r["level"] == lv and r["ctrl"] == c]:
                a = sc.along_speed(r["d"], route, r["s"]); m = r["good"] & np.isfinite(a) & np.isfinite(r["s"])
                ax.plot(r["s"][m], a[m], color=fs.CTRL[c], lw=0.8, alpha=0.45, zorder=2)
            rs, rv = sc.ref_speed(c, route)
            ax.plot(rs, rv, color=fs.CTRL[c], lw=3, ls=(0, (4, 2)), zorder=4, path_effects=None)
        ax.set_ylabel("speed along route (mm/s)"); ax.set_title(lv); ax.set_xlim(0, len(route)); ax.set_ylim(-50, 280); ax.grid(axis="y")
    axes[1].set_xlabel("arc length along the route (mm)")
    leg = ctrl_legend() + [plt.Line2D([], [], color=fs.SUB, lw=0.8, label="one run (thin)"),
                           plt.Line2D([], [], color=fs.SUB, lw=3, ls=(0, (4, 2)), label="own reference speed"),
                           plt.Rectangle((0, 0), 1, 1, fc=fs.GRID, label="turn (±20 mm)")]
    finish(fig, "Speed along the route against each controller's own reference speed", os.path.join(OUT, "speed_along_route.png"), leg)


def fig_turns(T, out):
    fig, axes = plt.subplots(1, 2, figsize=FIG)
    for ax, lv in zip(axes, LEVELS):
        for c in CTRLS:
            rr = [t for t in T if t["level"] == lv and t["ctrl"] == c and t["v_in_over_v_turn"] is not None and t["overshoot"] is not None]
            ax.plot([t["v_in_over_v_turn"] for t in rr], [t["overshoot"] for t in rr], ls="", marker="o", ms=8, color=fs.CTRL[c],
                    mec="white", mew=0.8, alpha=0.85)
        ax.axvline(1.0, color=fs.SUB, lw=1, ls=(0, (3, 2)))
        ax.set_title(lv); ax.set_xlabel("speed 20 mm before the turn / own turn speed"); ax.grid()
        ax.set_ylim(bottom=0)
    axes[0].set_ylabel("overshoot: largest cross-track in the next 100 mm (mm)")
    leg = ctrl_legend() + [plt.Line2D([], [], color=fs.SUB, lw=1, ls=(0, (3, 2)), label="= own turn speed")]
    finish(fig, "Turns: entry speed against overshoot, one dot per turn and run", os.path.join(OUT, "turns.png"), leg)


def fig_constraint(G, P2, out):
    fig, axes = plt.subplots(1, 3, figsize=FIG, gridspec_kw=dict(width_ratios=[1.2, 1.5, 0.9]))
    pos = lambda lv, k: LEVELS.index(lv) * 4 + k   # noqa: E731
    for lv in LEVELS:
        tv = cells(G, "tilt_limit_share", lv); rv = cells(G, "rate_limit_share", lv); sv = cells(G, "rate_limit_share_step", lv)
        for k, c in enumerate(CTRLS):
            dots(axes[0], pos(lv, k), tv[c], fs.CTRL[c], width=0.25)
            # per-message dt: filled, per-step change: hollow, same run linked
            n = len(rv[c]); xs = pos(lv, k) + (np.linspace(-0.25, 0.25, n) if n > 1 else np.zeros(1))
            for x, a, b in zip(xs, rv[c], sv[c]):
                axes[1].plot([x, x], [a, b], color=fs.CTRL[c], lw=1.2, alpha=0.6, zorder=1)
            axes[1].plot(xs, rv[c], ls="", marker="o", ms=9, color=fs.CTRL[c], mec="white", zorder=3)
            axes[1].plot(xs, sv[c], ls="", marker="D", ms=8, mfc="white", mec=fs.CTRL[c], mew=2, zorder=3)
    for ax in axes[:2]:
        ax.set_xticks([pos(lv, k) for lv in LEVELS for k in range(3)])
        ax.set_xticklabels(["%s\n%s" % (c.upper(), lv) for lv in LEVELS for c in CTRLS], fontsize=10)
        ax.set_xlim(-0.7, 7.7); ax.set_ylim(-0.02, 1.0); ax.grid(axis="y")
    axes[0].set_ylim(-0.01, 0.3)
    axes[0].set_title("tilt limit (either axis):\nshare of samples"); axes[1].set_title("rate limit (either axis):\nshare of command steps")
    axes[0].set_ylabel("share of samples"); axes[1].set_ylabel("share of command steps")
    ax = axes[2]
    for j, lv in enumerate(LEVELS):
        mp = [r for r in P2 if r["level"] == lv and r["ctrl"] == "mpc"]
        for k, (key, mk, mfc) in enumerate((("slack_over_0_share", "o", fs.CTRL["mpc"]), ("slack_over_5_share", "D", "white"))):
            dots(ax, j * 2.4 + k, [r[key] for r in mp if r.get(key) is not None], fs.CTRL["mpc"], width=0.18, marker=mk, mfc=mfc,
                 mec=fs.CTRL["mpc"] if mfc == "white" else "white", mew=2 if mfc == "white" else 1.0)
    for j in range(2):
        ax.text(j * 2.4, 0.03, "> 0", ha="center", fontsize=11, color=fs.SUB)
        ax.text(j * 2.4 + 1, 0.03, "> 5 mm", ha="center", fontsize=11, color=fs.SUB)
    ax.set_xticks([0.5, 2.9]); ax.set_xticklabels(["MPC\nL1", "MPC\nL2"]); ax.set_xlim(-0.8, 3.7); ax.set_ylim(-0.02, 1.05); ax.grid(axis="y")
    ax.set_title("MPC slack: share of solves\n(%s)" % SLACK_NOTE, fontsize=11)
    leg = ctrl_legend()[:0] + [
        plt.Line2D([], [], ls="", marker="o", ms=9, color=fs.SUB, label="rate, per message (|du| / dt)  |  slack > 0"),
        plt.Line2D([], [], ls="", marker="D", ms=8, mfc="white", mec=fs.SUB, mew=2, label="rate, per step (|du| ≥ limit / 60)  |  slack > 5 mm")]
    finish(fig, "Constraint activity: one dot per run (colour = controller, joined dots = same run)", os.path.join(OUT, "constraint_activity.png"), leg)


def fig_command(P2, out):
    fig, axes = plt.subplots(1, 2, figsize=FIG)
    pos = lambda lv, k: LEVELS.index(lv) * 4 + k   # noqa: E731
    for ax, key, yl in ((axes[0], None, "step RMS of the tilt command, both axes (deg)"),
                        (axes[1], "power_above_2hz", "share of the command power above 2 Hz")):
        for lv in LEVELS:
            for k, c in enumerate(CTRLS):
                sub = [r for r in P2 if r["level"] == lv and r["ctrl"] == c]
                if key is None:
                    v = [np.sqrt((r["step_rms_x_deg"] ** 2 + r["step_rms_y_deg"] ** 2) / 2) for r in sub
                         if r.get("step_rms_x_deg") is not None and r.get("step_rms_y_deg") is not None]
                else:
                    v = [r[key] for r in sub if r.get(key) is not None]
                dots(ax, pos(lv, k), v, fs.CTRL[c], width=0.25); med_tick(ax, pos(lv, k), v)
        ax.set_xticks([pos(lv, k) for lv in LEVELS for k in range(3)])
        ax.set_xticklabels(["%s\n%s" % (c.upper(), lv) for lv in LEVELS for c in CTRLS], fontsize=10)
        ax.set_xlim(-0.7, 7.7); ax.set_ylim(bottom=0); ax.grid(axis="y"); ax.set_ylabel(yl)
    leg = ctrl_legend() + [plt.Line2D([], [], color=fs.INK, lw=1.6, label="median of the runs")]
    finish(fig, "Tilt command: step size and high-frequency power, one dot per run", os.path.join(OUT, "command.png"), leg)


def fig_changes(changes_csv, params_yaml, out_png):
    """Part 3: per controller, changes by class (solid = in main, hatched = dropped) and parameters by kind.
    Shared rows and rows repeating another change are not counted (compare_history.class_counts)."""
    import yaml
    import compare_history as chh
    n = chh.class_counts(chh.read_rows(changes_csv))
    with open(params_yaml) as f:
        p = chh.param_counts(yaml.safe_load(f))
    fig, axes = plt.subplots(1, 2, figsize=FIG, gridspec_kw=dict(width_ratios=[1.25, 1]))
    ax = axes[0]; w = 0.26
    for i, c in enumerate(CTRLS):
        for j, k in enumerate(chh.COUNTED):
            x = i + (j - 1) * w; kept, dropped = n[c][k]["main"], n[c][k]["dropped"]
            ax.bar(x, kept, w * 0.9, color=fs.CTRL[c], edgecolor=fs.CTRL[c], lw=1.5)
            ax.bar(x, dropped, w * 0.9, bottom=kept, color="white", edgecolor=fs.CTRL[c], lw=1.5, hatch="///")
            ax.text(x, kept + dropped + 0.15, "%d" % kept + (" + %d" % dropped if dropped else ""), ha="center",
                    va="bottom", fontsize=12, color=fs.INK)
            ax.text(x, -0.25, k, ha="center", va="top", fontsize=10, color=fs.SUB)
    top = max(n[c][k]["main"] + n[c][k]["dropped"] for c in CTRLS for k in chh.COUNTED)
    ax.set_xticks(range(3)); ax.set_xticklabels([c.upper() for c in CTRLS], fontsize=15, fontweight="bold")
    ax.tick_params(axis="x", pad=26, length=0); ax.set_xlim(-0.55, 2.55); ax.set_ylim(0, top + 1.2)
    ax.set_ylabel("changes (rows of part3_changes.csv)"); ax.grid(axis="y")
    ax.set_title("Changes by class: in main + tried and dropped")
    ax = axes[1]; kinds = chh.KINDS; w = 0.27
    for i, c in enumerate(CTRLS):
        xs = np.arange(len(kinds)) + (i - 1) * w; v = [p[c][k] for k in kinds]
        ax.bar(xs, v, w * 0.9, color=fs.CTRL[c])
        for x, y in zip(xs, v):
            ax.text(x, y + 0.2, "%d" % y, ha="center", va="bottom", fontsize=11, color=fs.INK)
    ax.set_xticks(range(len(kinds))); ax.set_xticklabels(kinds, fontsize=12); ax.grid(axis="y")
    ax.set_ylabel("numeric parameters in the yaml (main)"); ax.set_title("Parameters by kind")
    leg = ctrl_legend() + [plt.Rectangle((0, 0), 1, 1, fc=fs.SUB, ec=fs.SUB, label="in main"),
                           plt.Rectangle((0, 0), 1, 1, fc="white", ec=fs.SUB, hatch="///", label="tried and dropped")]
    fig.text(0.01, 0.012, "Sources: git (all refs and unreachable commits), run folders and READMEs of 12-07 to 12-09. Not "
             "counted: changes outside the controllers (board, camera, planner)\nand rows that do not change that "
             "controller's command (logging, sim). A commit with parts of two classes is two rows.\nCounts per bar are "
             "small (at most %d): reclassifying one row can change the order." % top, fontsize=10, color=fs.SUB, va="bottom")
    fig.suptitle("What it took: controller changes from 2026-12-06 to 2026-12-09, by class", x=0.01, y=0.985, ha="left",
                 fontsize=17, fontweight="bold", color=fs.INK)
    fig.legend(handles=leg, loc="upper left", bbox_to_anchor=(0.005, 0.935), ncol=len(leg), fontsize=12, frameon=False,
               handletextpad=0.5, columnspacing=1.6)
    fig.tight_layout(rect=(0, 0.08, 1, 0.9))
    fig.savefig(out_png); plt.close(fig)


# ---------------------------------------------------------------- main

def main(repo, root, out):
    global ROOT, OUT
    ROOT, OUT = root, out
    os.makedirs(out, exist_ok=True)
    comp = os.path.join(root, "compare"); os.makedirs(comp, exist_ok=True)
    R = analyse_all(repo, root)
    P1, SEG = part1(R)
    G, T, P2 = part2(R)
    ids = ("ctrl", "level", "n", "run")
    write_csv(os.path.join(comp, "part1_runs.csv"), P1, ids)
    write_csv(os.path.join(comp, "part1_segments.csv"), SEG, ids)
    write_csv(os.path.join(comp, "part2_gate.csv"), G, ids)
    write_csv(os.path.join(comp, "part2_turns.csv"), T, ids)
    write_csv(os.path.join(comp, "part2_runs.csv"), P2, ids)
    write_csv(os.path.join(comp, "part_summary.csv"),
              summary([("part1_runs", P1), ("part2_gate", G), ("part2_runs", P2)]),
              ("level", "ctrl", "source", "metric"))
    style()
    fig_settings(P1, out); fig_time(P1, out); fig_segments(P1, out); fig_speed(R, out); fig_turns(T, out)
    if G:
        fig_constraint(G, P2, out); fig_command(P2, out)
    print("runs %d, ends %s, gate rows %d, turn rows %d" % (len(P1), sorted({r["end"] for r in P1}), len(G), len(T)))


if __name__ == "__main__":
    if sys.argv[1] == "changes":   # compare_1209.py changes <part3_changes.csv> <part3_params.yaml> <changes.png>
        style(); fig_changes(*sys.argv[2:5])
    else:
        main(*sys.argv[1:4])
