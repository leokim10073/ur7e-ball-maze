"""Shared look and definitions for the stage 5 figures (all levels, all controllers).
Spec: README.md in this folder. Use:

    sys.path.insert(0, THIS_FOLDER); import s5_figstyle as fs
    fs.setup(); walls, goal, start = fs.cad(REPO, "L1"); fs.board(ax, walls, goal, start)
"""
import os, re, sys
import numpy as np
import matplotlib.pyplot as plt

# One colour per controller, everywhere (single-controller figures too).
CTRL = {"pid": "#257de0", "lqr": "#f47230", "mpc": "#00b894"}
# Ordered steps of one hue, for ordered parts of one run (legs, phases): light -> dark.
STEPS = {"pid": ["#a9cbf3", "#257de0", "#0b2f5e"], "lqr": ["#fbc4a5", "#f47230", "#7a2c05"], "mpc": ["#9be3d2", "#00b894", "#005c4a"]}
# Runs overlaid on one axis (only where comparing the runs is the point): run 1, 2, 3 = light, mid, dark, plus a direct label.
RUN_STEPS = {"pid": ["#7fb2ee", "#257de0", "#0b2f5e"], "lqr": ["#f9a77a", "#f47230", "#7a2c05"], "mpc": ["#5fd3bb", "#00b894", "#005c4a"]}
INK, SUB, GRID, WALL, REST = "#191919", "#666666", "#e6e6e6", "#c9c9c9", "#9c9c9c"
GOAL_R = 17.0        # mm, run_report's goal radius
HIT_TOL = 0.5        # mm, run_report's contact_tol
PHANTOM_CLR = -5.0   # mm, a tracked sample this far inside a wall is not the ball


def setup():
    plt.rcParams.update({
        "font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": SUB, "xtick.color": SUB,
        "ytick.color": SUB, "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 11,
        "axes.titlecolor": INK, "axes.titleweight": "bold", "axes.titlelocation": "left",
        "figure.dpi": 150, "savefig.dpi": 150, "figure.facecolor": "white", "legend.frameon": False,
        "grid.color": GRID, "axes.axisbelow": True})


DATE = "2026-12-07"  # test day in the figure titles; a script for another day sets fs.DATE


def suptitle(fig, level, ctrl, finding, y=0.99):
    """Figure title: 'L1 PID, robot, 2026-12-07: <the finding, as a sentence>'."""
    fig.suptitle(f"{level} {ctrl.upper()}, robot, {DATE}: {finding}", x=0.01, y=y, ha="left",
                 fontsize=12, fontweight="bold", color=INK)


def cad(repo, level):
    """CAD walls [(x, y, w, h) mm, board frame], goal (x, y) mm, start (x, y) mm."""
    sys.path.insert(0, os.path.join(repo, "maze_CAD", "scripts"))
    import maze_params as mp, levels as lv
    L = lv.LEVELS[level]; half = mp.P["base"] / 2
    walls = [(x - half, y - half, w, h) for x, y, w, h in mp.wall_rects(L)]
    gx, gy = mp.cell_center(L, L["goal"]); sx, sy = mp.cell_center(L, L["start"])
    return walls, (gx - half, gy - half), (sx - half, sy - half)


def board(ax, walls, goal, start, labels=True, seams=()):
    """Walls, goal ring (r 17 mm), nominal start. seams: [('x', 0), ('y', -30)] to draw tile seams."""
    for x, y, w, h in walls:
        ax.add_patch(plt.Rectangle((x, y), w, h, fc=WALL, ec="none"))
    ax.add_patch(plt.Circle(goal, GOAL_R, fc="none", ec=SUB, lw=1.2, ls="--"))
    ax.text(goal[0], goal[1], "goal", ha="center", va="center", fontsize=7, color=SUB)
    ax.plot(*start, marker="s", ms=6, mfc="none", mec=SUB)
    for axis, v in seams:
        (ax.axvline if axis == "x" else ax.axhline)(v, color=SUB, lw=0.8, ls=(0, (4, 3)))
    ax.set_aspect("equal"); ax.set_xlim(-150, 150); ax.set_ylim(-150, 150)
    if labels:
        ax.set_xlabel("board x (mm)"); ax.set_ylabel("board y (mm)")
    else:
        ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)


def load(run_dir):
    """states.csv -> dict of arrays in s, mm, mm/s. 'good' drops lost frames and phantom samples."""
    a = np.genfromtxt(os.path.join(run_dir, "states.csv"), delimiter=",", names=True)
    d = dict(T=a["t"], t=a["t"] - a["t"][0], x=a["x"] * 1e3, y=a["y"] * 1e3, vx=a["vx"] * 1e3, vy=a["vy"] * 1e3,
             ok=a["tracking_ok"] > 0.5, xt=a["cross_track"] * 1e3, clr=a["wall_clearance"] * 1e3)
    if "tilt_cmd_x" in a.dtype.names:   # logs since #91: tilt command and measured tilt [rad]
        d.update(tcx=a["tilt_cmd_x"], tcy=a["tilt_cmd_y"], tsx=a["tilt_state_x"], tsy=a["tilt_state_y"])
    d["speed"] = np.hypot(d["vx"], d["vy"])
    d["good"] = d["ok"] & ~(d["clr"] < PHANTOM_CLR)
    return d


def stalls(d, dmax=10.0, tmin=2.0):
    """[(t0, t1, x, y)]: the ball stays within dmax mm of where the span began for >= tmin s.
    Only 'good' samples count, so a single lost frame does not split a stall."""
    g = d["good"]; t, x, y = d["t"][g], d["x"][g], d["y"][g]
    out, i, n = [], 0, len(t)
    while i < n:
        j = i
        while j + 1 < n and t[j + 1] - t[j] < 0.5 and np.hypot(x[j + 1] - x[i], y[j + 1] - y[i]) < dmax:
            j += 1
        if t[j] - t[i] >= tmin:
            out.append((t[i], t[j], float(np.median(x[i:j + 1])), float(np.median(y[i:j + 1])))); i = j + 1
        else:
            i += 1
    return out


def wall_hits(d):
    """[(i, j, k)] spans with clearance < 0.5 mm over the good samples, k = deepest sample; indices are into
    the full arrays. Lost frames (clearance NaN) do not split a contact and phantom samples add none, so the
    count can be below summary.yaml's wall_hits where the run has those (L2); on L1 it is equal."""
    idx = np.flatnonzero(d["good"]); touch = d["clr"][idx] < HIT_TOL; out, i = [], 0
    while i < len(idx):
        if touch[i]:
            j = i
            while j + 1 < len(idx) and touch[j + 1]:
                j += 1
            out.append((idx[i], idx[j], idx[i + int(np.argmin(d["clr"][idx[i:j + 1]]))])); i = j + 1
        else:
            i += 1
    return out


def replans(d, node_log, node="maze_pid_controller"):
    """Sample index of each replan: every 'new path' in the controller's log after the first. Pass the log
    that belongs to the run (logs are named by launch time, not run id). In a late-start run this is one
    more than summary.yaml's replans, which miss plan 2."""
    ts = [float(m) for m in re.findall(r"\[(\d+\.\d+)\] \[%s\]: new path" % node, open(node_log).read())][1:]
    return np.array([np.searchsorted(d["T"], z) for z in ts if z <= d["T"][-1]], dtype=int)


def mark_stalls(ax, st, ctrl, label_min=4.0):
    """Stalls: dots in the controller's dark step, area grows with duration, seconds next to stalls >= label_min s."""
    for t0, t1, x, y in st:
        dur = t1 - t0
        ax.add_patch(plt.Circle((x, y), 3 + 1.4 * dur ** 0.5, fc=STEPS[ctrl][2], ec="white", lw=1.5, alpha=0.9, zorder=6))
        if dur >= label_min:
            right = x > 60
            ax.annotate(f"{dur:.0f} s", (x, y), xytext=(-14 if right else 12, 0), textcoords="offset points",
                        ha="right" if right else "left", va="center", fontsize=9, color=INK, fontweight="bold",
                        zorder=7, bbox=dict(fc="white", ec="none", pad=1, alpha=0.85))


def mark_hits(ax, d, hits):
    ax.plot([d["x"][k] for _, _, k in hits], [d["y"][k] for _, _, k in hits], ls="", marker="x", ms=5, mew=1.0,
            color=INK, zorder=7)


def mark_replans(ax, d, idx):
    """Off the map by default (they hide the path when there are many); call this where they are few."""
    ax.plot(d["x"][idx], d["y"][idx], ls="", marker="o", ms=5, mfc="white", mec=INK, mew=1.0, zorder=5)


def legend_row(fig, handles, y=0.945):
    """Every figure's legend: one row at the top left, under the suptitle."""
    fig.legend(handles=list(handles), loc="upper left", bbox_to_anchor=(0.005, y), ncol=len(handles), fontsize=8.5,
               handletextpad=0.5, columnspacing=1.4)


def h_path(ctrl, label="ball path (tracked)", color=None):
    return plt.Line2D([], [], color=color or CTRL[ctrl], lw=1.6, label=label)


def h_stall(ctrl):
    return plt.Line2D([], [], ls="", marker="o", ms=9, mfc=STEPS[ctrl][2], mec="white", label="stall ≥ 2 s within 10 mm (size = duration)")


def h_hit():
    return plt.Line2D([], [], ls="", marker="x", ms=5, mew=1.0, color=INK, label="wall hit (clearance < 0.5 mm)")


def h_replan():
    return plt.Line2D([], [], ls="", marker="o", ms=5, mfc="white", mec=INK, mew=1.0, label="replan")


def h_board():
    return [plt.Line2D([], [], ls="", marker="s", ms=6, mfc="none", mec=SUB, label="nominal start"),
            plt.Line2D([], [], ls="--", color=SUB, lw=1.2, label="goal, r 17 mm")]


def event_legend(fig, ctrl, y=0.945, extra=()):
    """fig1's legend row: path, stall, wall hit, start, goal, then the level's own marks (extra)."""
    legend_row(fig, [h_path(ctrl), h_stall(ctrl), h_hit()] + h_board() + list(extra), y)


def timeline(ax, row, d, st, hits, ctrl, replan_idx=None, t_offset=0.0, h=0.5):
    """One run on the fig2 timeline: moving = light grey, stall = controller's dark step with seconds,
    wall hits = ink ticks above the bar, replans = grey ticks below. t_offset: run time before the first state sample, run time minus the log length (hatched)."""
    end = d["t"][-1] + t_offset
    if t_offset:
        ax.barh(row, t_offset, left=0, height=h, color="white", edgecolor=SUB, lw=0.6, hatch="////")
    ax.barh(row, end - t_offset, left=t_offset, height=h, color=GRID, edgecolor="none")
    for t0, t1, _, _ in st:
        ax.barh(row, t1 - t0, left=t0 + t_offset, height=h, color=STEPS[ctrl][2], edgecolor="white", lw=1.5)
        if t1 - t0 >= 4:
            ax.text((t0 + t1) / 2 + t_offset, row, f"{t1 - t0:.0f} s", ha="center", va="center", color="white", fontsize=9, fontweight="bold")
    ax.plot([d["t"][k] + t_offset for _, _, k in hits], [row - h / 2 - 0.1] * len(hits), ls="", marker="|", ms=6, mew=1.2, color=INK)
    if replan_idx is not None and len(replan_idx):
        ax.plot(d["t"][replan_idx] + t_offset, [row + h / 2 + 0.1] * len(replan_idx), ls="", marker="|", ms=6, mew=1.2, color=REST)
    return end


def timeline_legend(fig, ctrl, replans=True, late=False, y=0.945, extra=()):
    """fig2's legend row."""
    L = plt.Line2D; P = plt.Rectangle
    h = [P((0, 0), 1, 1, color=GRID, label="moving"), P((0, 0), 1, 1, color=STEPS[ctrl][2], label="stall ≥ 2 s within 10 mm"),
         L([], [], ls="", marker="|", ms=7, mew=1.2, color=INK, label="wall hit (clearance < 0.5 mm)")]
    if replans:
        h.append(L([], [], ls="", marker="|", ms=7, mew=1.2, color=REST, label="replan"))
    if late:
        h.append(P((0, 0), 1, 1, fc="white", ec=SUB, lw=0.6, hatch="////", label="no state samples yet (late start or ball not tracked)"))
    legend_row(fig, h + list(extra), y)


def run_label(name, outcome):
    """Timeline row label, two lines: 'Run 2' / '(goal, assisted?)'."""
    return f"{name}\n({outcome})"
