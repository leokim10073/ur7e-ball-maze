"""Ball paths of the sim and the robot side by side, on the maze map: one figure per level, the sim runs in
the top row and the robot runs in the bottom row, one column per controller (PID, LQR, MPC), runs overlaid.

    python3 sim_vs_robot_paths.py <repo> <sim root> <robot root> <out dir>

<sim root> holds batch_sim output per level (L1/<ctrl>/<run>/, L2/...), <robot root> the robot's run_report
folders (<ctrl>_record/*_robot_<ctrl>_record_<level>_<n>/). Each run folder needs states.csv and summary.yaml.
SIM_DATE and ROBOT_DATE (environment) are the dates in the title. Style: s5_figstyle (README.md here).
"""
import glob, os, sys
import numpy as np, yaml
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s5_figstyle as fs, s5_figset as S

REPO, SIM, ROBOT, OUT = sys.argv[1:5]
SIM_DATE = os.environ.get("SIM_DATE", "2026-12-10")
ROBOT_DATE = os.environ.get("ROBOT_DATE", "2026-12-09")
CTRLS = ("pid", "lqr", "mpc")


def runs(pattern):
    out = []
    for r in sorted(glob.glob(pattern)):
        s = yaml.safe_load(open(os.path.join(r, "summary.yaml")))
        out.append((fs.load(r), bool(s["success"]), s["time_to_goal_s"]))
    return out


fs.setup()
os.makedirs(OUT, exist_ok=True)
for level in ("L1", "L2"):
    walls, goal, start = fs.cad(REPO, level)
    rows = (("sim", lambda c: f"{SIM}/{level}/{c}/*/"),
            ("robot", lambda c: f"{ROBOT}/{c}_record/*_robot_{c}_record_{level}_*/"))
    fig, axs = plt.subplots(2, 3, figsize=(16.5, 12.6))
    for i, (where, pattern) in enumerate(rows):
        for k, c in enumerate(CTRLS):
            ax = axs[i, k]
            fs.board(ax, walls, goal, start)
            rs = runs(pattern(c))
            for d, _, _ in rs:
                x, y = S.Analysis.px(d)
                ax.plot(x, y, color=fs.CTRL[c], lw=1.0, alpha=.55, zorder=3)
            times = [t for _, ok, t in rs if ok]
            head = f"{c.upper()}, {where}: {len(times)}/{len(rs)} goal"
            ax.set_title(head + (f", median {np.median(times):.1f} s" if times else ""))
            if k: ax.set_ylabel("")
            if i == 0: ax.set_xlabel("")
    fig.suptitle(f"{level}, the same code in the sim ({SIM_DATE}, top) and on the robot ({ROBOT_DATE}, bottom): "
                 "ball paths, runs overlaid", x=0.01, y=0.995, ha="left", fontsize=12, fontweight="bold")
    fs.legend_row(fig, [plt.Line2D([], [], color=fs.CTRL[c], lw=1.5, label=f"{c.upper()} ball paths (tracked)")
                        for c in CTRLS] + fs.h_board(), y=.968)
    fig.tight_layout(rect=(0, .005, 1, .95))
    name = f"{OUT}/sim-vs-robot-{level.lower()}-paths.png"
    fig.savefig(name); plt.close(fig); print("wrote", name)
