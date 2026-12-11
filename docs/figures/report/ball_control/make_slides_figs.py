"""Two figures for the ball_control slides.

slide1_l2_iterations.png: L2 goal rate per controller version on the robot (from ../iterations/data/runs.csv).
slide2_sim_vs_robot.png: same code (main ee70941 = a7ca002 under src/), sim 2026-12-10 (ideal floor, n=5)
  vs robot 2026-12-09 *_record (n=3-4): median time to goal and median wall contacts (perception).
  Sim numbers from origin/data/sim-main-2026-12-10 docs/data/sim_2026-12-10_main/{L1,L2}/<ctrl>/*/summary.yaml.

    python3 docs/figures/report/ball_control/make_slides_figs.py
"""
import csv
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
RUNS = HERE.parent / 'iterations/data/runs.csv'
COL = {'pid': '#1f77b4', 'lqr': '#ff7f0e', 'mpc': '#2ca02c'}
plt.rcParams.update({'font.size': 12})

# ---- slide 1: L2 goal rate along each controller's versions -------------------------------
STEPS = {  # (step, label under the bar, board filter) : the L2 versions that tell the story
    'pid': [('P1', 'stall int.\n(board B0)', 'B0'), ('P2', 'unstick\n(B0)', 'B0'),
            ('P3', 'speed mode\n(B2)', 'B2'), ('P3*', 'on main\n(B2)', 'B2')],
    'lqr': [('L0', 'integral off\n(B0)', 'B0'), ('L1', 'integral on\n(B1)', 'B1'),
            ('L2', 'stalled\nonly (B1)', 'B1'), ('L3', 'speed-\ngated (B2)', 'B2'), ('L3*', 'on main\n(B2)', 'B2')],
    'mpc': [('M0', 'baseline\n(B0)', 'B0'), ('M1', 'corridor +2\n(B1)', 'B1'), ('M2', 'bias integral\n(B1)', 'B1'),
            ('M3b', '+ stall rule\n(B2)', 'B2'), ('M4*', 'on main\n(B2)', 'B2')],
}
NOTE = {'pid': 'unstick: same trap every time\n→ a step in the board',
        'lqr': 'integral on: goals, but 48–55 mm overshoot\nstalled-only: no overshoot, stuck at step',
        'mpc': 'bias kept while moving:\nwanders up to 92 mm off the path'}

rows = list(csv.DictReader(open(RUNS)))
fig, axs = plt.subplots(1, 3, figsize=(15, 4.8), sharey=True)
for ax, (ctrl, steps) in zip(axs, STEPS.items()):
    for i, (sid, lab, board) in enumerate(steps):
        R = [r for r in rows if r['controller'] == ctrl and r['step'] == sid and r['level'] == 'L2' and r['board'] == board]
        n, g = len(R), sum(r['goal'] == 'True' for r in R)
        rate = 100 * g / n if n else 0
        ax.bar(i, rate, 0.65, color=COL[ctrl], alpha=0.35 + 0.65 * (rate / 100))
        ax.text(i, rate + 3, f'{g}/{n}', ha='center', fontsize=11, fontweight='bold')
        med = np.median([float(r['duration_s']) for r in R if r['goal'] == 'True']) if g else None
        if med:
            ax.text(i, 6, f'{med:.0f} s', ha='center', fontsize=10, color='white' if rate > 50 else 'k')
    ax.set_xticks(range(len(steps)))
    ax.set_xticklabels([s[1] for s in steps], fontsize=9)
    ax.set_title(ctrl.upper(), fontweight='bold', color=COL[ctrl])
    ax.text(0.02, 0.97, NOTE[ctrl], transform=ax.transAxes, va='top', fontsize=8.5, color='#444')
    ax.set_ylim(0, 140)
    ax.set_yticks(range(0, 101, 20))
    ax.spines[['top', 'right']].set_visible(False)
axs[0].set_ylabel('L2 goal rate on the robot [%]')
fig.suptitle('L2 on the robot: from stuck to 100 % (label: goals/runs, median time to goal; B0/B1/B2 = board state)', fontsize=12)
fig.tight_layout()
fig.savefig(HERE / 'slide1_l2_iterations.png', dpi=200)

# ---- slide 2: sim vs robot, same code ----------------------------------------------------
# medians: (sim, robot)
TIME = {('L1', 'pid'): (8.2, 8.6), ('L1', 'lqr'): (8.0, 10.4), ('L1', 'mpc'): (7.5, 11.2),
        ('L2', 'pid'): (14.9, 13.6), ('L2', 'lqr'): (12.7, 20.1), ('L2', 'mpc'): (11.7, 15.9)}
HITS = {('L1', 'pid'): (4, 9), ('L1', 'lqr'): (1, 8), ('L1', 'mpc'): (0, 12),
        ('L2', 'pid'): (17, 39), ('L2', 'lqr'): (4, 38), ('L2', 'mpc'): (1, 34)}
keys = [(l, c) for l in ('L1', 'L2') for c in ('pid', 'lqr', 'mpc')]
x = np.arange(len(keys)) + np.array([0, 0, 0, 0.6, 0.6, 0.6])
fig, axs = plt.subplots(1, 2, figsize=(14, 4.8))
for ax, data, ylab, title in [(axs[0], TIME, 'median time to goal [s]', 'Time'),
                              (axs[1], HITS, 'median wall contacts / run', 'Wall contacts')]:
    for xi, k in zip(x, keys):
        s, r = data[k]
        c = COL[k[1]]
        ax.bar(xi - 0.19, s, 0.36, color='white', edgecolor=c, hatch='///', lw=1.5)
        ax.bar(xi + 0.19, r, 0.36, color=c, edgecolor=c)
        lab = f'×{r / s:.1f}' if s >= 2 else f'{s}→{r}'
        ax.text(xi, max(s, r) * 1.04 + 0.3, lab, ha='center', fontsize=10, fontweight='bold')
    ax.set_ylim(0, max(max(v) for v in data.values()) * 1.18)
    ax.set_xticks(x)
    ax.set_xticklabels([f'{c.upper()}\n{l}' for l, c in keys])
    ax.set_ylabel(ylab)
    ax.set_title(title, fontweight='bold')
    ax.spines[['top', 'right']].set_visible(False)
from matplotlib.patches import Patch  # noqa: E402
axs[0].legend(handles=[Patch(facecolor='white', edgecolor='k', hatch='///', label='sim (ideal floor, n=5)'),
                       Patch(color='#555', label='robot (n=3–4)')], loc='upper left', fontsize=10)
fig.suptitle('Same code, sim vs robot: the model-based controllers (LQR, MPC) lose the most', fontsize=13)
fig.tight_layout()
fig.savefig(HERE / 'slide2_sim_vs_robot.png', dpi=200)
print('wrote', HERE)
