#!/usr/bin/env python3
"""Figures of the C231A report, drawn from docs/c231a/results/*.csv and a few replayed runs.

Run in the maze-sim distrobox (the MuJoCo figure needs mujoco), casadi from the host's
user packages:

    distrobox enter maze-sim -- bash -lc 'cd src/maze_control && \\
        PYTHONPATH=$HOME/.local/lib/python3.10/site-packages \\
        python3 ../../docs/c231a/report/figures.py'

The trajectories are replayed once and cached in build/traces.npz (git-ignored);
--replay forces a new replay. Figures are written to figures/*.pdf at their printed size
(column 3.42 in, page 7.1 in), so the font sizes below are the printed ones.

fig_mazes     the three mazes with their walls, the corridor boxes given to the MPC and
              one disturbed run (seed 0) of the soft MPC, the offset-free MPC and the
              tuned LQR on the study plant (no walls)
fig_terminal  exp1: starts that converge, by horizon and terminal design
fig_offset    exp3: steady-state error and settling time against board bias
fig_paired    exp6 / exp9: paired differences to the soft MPC on 50 matched seeds
fig_mujoco    exp10: nominal runs in the MuJoCo plant with a 60 ms delay, wall hits marked
"""
import argparse
import csv
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / 'src' / 'maze_control' / 'scripts' / 'study'))
import study_io  # noqa: E402,F401  (selects the Agg backend, puts maze_control on the path)
import exp6_mazes as e6  # noqa: E402
import exp9_baselines as e9  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.runner import maze_corridors, run_maze  # noqa: E402

fs = e6.fs
RES = REPO / 'docs' / 'c231a' / 'results'
OUT = HERE / 'figures'
CACHE = HERE / 'build' / 'traces.npz'
COL, PAGE = 3.42, 7.1                       # printed widths [in]
INK, SUB, GRID = '#191919', '#555555', '#dddddd'
# one colour per law in every figure (validated: categorical, light surface)
COLOR = {'mpc_soft': '#2a78d6', 'tube_soft': '#d9822b', 'offset_free': '#0a9d8a',
         'mpc_cost': '#7b4fc9', 'lqr_106': '#c23b6b'}
NAME = {'mpc_soft': 'Soft MPC', 'mpc_cost': 'With terminal cost', 'offset_free': 'Offset-free',
        'tube_soft': 'Soft tube', 'lqr_106': 'Tuned LQR'}
MARK = {'mpc_cost': 'D', 'offset_free': 's', 'tube_soft': '^', 'lqr_106': 'o'}
TERMINAL = {'none': ('Free endpoint', '#9a9893'), 'cost': ('Terminal cost', '#2a78d6'),
            'set': ('Cost and set', '#0a9d8a')}
SEED = 0                                    # the disturbed run drawn in fig_mazes
DELAY = 0.06                                # the delay drawn in fig_mujoco [s]
MAZE_LAWS = ('lqr_106', 'mpc_soft', 'offset_free')
MJ_LAWS = ('mpc_soft', 'offset_free', 'tube_soft')


def setup():
    plt.rcParams.update({
        'font.family': 'serif', 'font.serif': ['Nimbus Roman', 'Times New Roman', 'DejaVu Serif'],
        'mathtext.fontset': 'stix', 'font.size': 8, 'axes.labelsize': 8, 'axes.titlesize': 8,
        'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5, 'legend.fontsize': 7.5,
        'axes.edgecolor': '#888888', 'axes.labelcolor': INK, 'xtick.color': SUB,
        'ytick.color': SUB, 'axes.spines.top': False, 'axes.spines.right': False,
        'axes.titlecolor': INK, 'axes.titlelocation': 'left', 'axes.linewidth': 0.6,
        'xtick.major.width': 0.6, 'ytick.major.width': 0.6, 'legend.frameon': False,
        'grid.color': GRID, 'grid.linewidth': 0.5, 'axes.axisbelow': True,
        'figure.facecolor': 'white', 'pdf.fonttype': 42})


def rows(name):
    with open(RES / f'{name}.csv') as f:
        return list(csv.DictReader(f))


def cut(log):
    """Positions [mm] up to the moment the goal is reached."""
    k = len(log['t'])
    if np.isfinite(log['reached_at']):
        k = int(np.searchsorted(log['t'], log['reached_at'] + 1e-9, side='right'))
    return np.asarray(log['pos'][:k]) * 1e3


def replay():
    """Replay the drawn runs: {key: positions [mm]} and {key: hit points [mm]}."""
    import exp10_mujoco as e10
    p, tr = StudyParams(), {}
    for mname, maze in MAZES.items():
        for name in MAZE_LAWS:
            law = e9.make_law(name, p, maze)
            tr[f'study/{mname}/{name}'] = cut(run_maze(law, e6.disturbed_plant(maze, SEED), maze, p))
    for mname in ('M2', 'M3'):
        for name in MJ_LAWS:
            _, log, hits = e10.run(mname, name, DELAY, -1)
            if log is None:                             # the design refuses the maze
                continue
            tr[f'mujoco/{mname}/{name}'] = cut(log)
            tr[f'hits/{mname}/{name}'] = np.asarray(hits).reshape(-1, 2) * 1e3
    CACHE.parent.mkdir(exist_ok=True)
    np.savez(CACHE, **tr)
    return tr


def walls_of(mname):
    level = e6.LEVELS.get(mname)
    if level:
        return fs.cad(str(REPO), level)
    maze = MAZES[mname]
    return e6.serpentine_walls(maze), maze.goal * 1e3, maze.start * 1e3


def board(ax, mname, title, scale=False):
    """Walls, the corridor boxes of the MPC, the route, start and goal; no ticks."""
    maze = MAZES[mname]
    walls, goal, start = walls_of(mname)
    for c in np.asarray(maze_corridors(maze)[1]) * 1e3:
        ax.add_patch(plt.Rectangle((c[0], c[2]), c[1] - c[0], c[3] - c[2], fc='#9fc5f0',
                                   ec='none', alpha=0.38, zorder=0))
    for x, y, w, h in walls:
        ax.add_patch(plt.Rectangle((x, y), w, h, fc='#bdbdbd', ec='none', zorder=1))
    ax.plot(*maze.path.T * 1e3, c=INK, lw=0.4, ls=(0, (1, 2)), zorder=2)
    ax.add_patch(plt.Circle(goal, fs.GOAL_R, fc='none', ec=SUB, lw=0.7, ls='--', zorder=2))
    ax.plot(*start, marker='s', ms=3.5, mfc='white', mec=INK, mew=0.7, zorder=6)
    if scale:
        ax.plot([-150, -100], [-160, -160], c=INK, lw=0.9, clip_on=False)
        ax.text(-94, -160, '50 mm', ha='left', va='center', fontsize=6.5, color=SUB)
    ax.set_aspect('equal')
    ax.set_xlim(-150, 150)
    ax.set_ylim(-150, 150)
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_title(title, pad=3)


def board_handles():
    return [plt.Rectangle((0, 0), 1, 1, fc='#bdbdbd', ec='none', label='Wall'),
            plt.Rectangle((0, 0), 1, 1, fc='#9fc5f0', ec='none', alpha=0.38,
                          label='Corridor boxes'),
            plt.Line2D([], [], c=INK, lw=0.4, ls=(0, (1, 2)), label='Route')]


def fig_mazes(tr):
    fig, axs = plt.subplots(1, 3, figsize=(PAGE, 2.72))
    for ax, mname in zip(axs, MAZES):
        hw = MAZES[mname].half_width * 1e3
        board(ax, mname, f'{mname}: half-width {hw:.0f} mm', scale=mname == 'M1')
        for name in MAZE_LAWS:
            ax.plot(*tr[f'study/{mname}/{name}'].T, c=COLOR[name], lw=0.9, zorder=4)
    handles = [plt.Line2D([], [], c=COLOR[n], lw=1.2, label=NAME[n]) for n in MAZE_LAWS]
    fig.legend(handles=handles + board_handles(), loc='lower center', ncol=6,
               handlelength=1.6, columnspacing=1.4, bbox_to_anchor=(0.58, -0.012))
    fig.subplots_adjust(left=0.005, right=0.995, top=0.94, bottom=0.1, wspace=0.03)
    fig.savefig(OUT / 'fig_mazes.pdf')
    plt.close(fig)


def fig_terminal():
    data = {(int(r['N']), r['terminal']): round(float(r['converged']) * 441)
            for r in rows('exp1_terminal')}
    ns = sorted({n for n, _ in data})
    fig, ax = plt.subplots(figsize=(COL, 1.55))
    w = 0.26
    for j, (key, (label, color)) in enumerate(TERMINAL.items()):
        x = np.arange(len(ns)) + (j - 1) * (w + 0.02)
        y = [data[(n, key)] for n in ns]
        ax.bar(x, y, w, color=color, label=label)
        for xi, yi in zip(x, y):
            ax.text(xi, yi + 3, str(yi), ha='center', va='bottom', fontsize=6.5, color=INK)
    ax.set_xticks(np.arange(len(ns)), [f'$N={n}$' for n in ns])
    ax.tick_params(axis='x', length=0)
    ax.set_ylim(0, 215)
    ax.set_yticks([0, 50, 100, 150])
    ax.set_ylabel('Converged starts (of 441)')
    ax.grid(axis='y')
    ax.legend(loc='upper center', ncol=3, bbox_to_anchor=(0.5, 1.04), handlelength=1.0,
              columnspacing=1.2)
    fig.subplots_adjust(left=0.125, right=0.995, top=0.97, bottom=0.13)
    fig.savefig(OUT / 'fig_terminal.pdf')
    plt.close(fig)


def fig_offset():
    hold = [r for r in rows('exp3_offset_free') if r['task'] == 'hold']
    flat = [r for r in hold if not float(r['c'])]
    drag = next(r for r in hold if float(r['c']) and r['law'] == 'offset_free')
    fig, (a, b) = plt.subplots(1, 2, figsize=(COL, 1.5))
    for law, color, label, mk in (('nominal', COLOR['mpc_soft'], 'No estimate', 'o'),
                                  ('offset_free', COLOR['offset_free'], 'Offset-free', 's')):
        pts = sorted((float(r['bias']) * 1e3, float(r['ss_err_mm'])) for r in flat if r['law'] == law)
        a.plot(*zip(*pts), c=color, lw=1.1, marker=mk, ms=3.5, label=label)
    a.text(11.5, 11.2, 'No estimate', color=INK, fontsize=7, ha='right')
    a.text(12, 1.3, 'Offset-free', color=INK, fontsize=7)
    a.set_ylabel('Steady-state error (mm)')
    a.set_ylim(-0.6, 17)
    pts = sorted((float(r['bias']) * 1e3, float(r['settle_s'])) for r in flat
                 if r['law'] == 'offset_free')
    b.plot(*zip(*pts), c=COLOR['offset_free'], lw=1.1, marker='s', ms=3.5)
    b.plot(float(drag['bias']) * 1e3, float(drag['settle_s']), c=COLOR['tube_soft'], ls='none',
           marker='D', ms=4)
    b.text(float(drag['bias']) * 1e3, float(drag['settle_s']) - 0.09, 'with rolling loss',
           fontsize=7, va='center', ha='center', color=INK)
    b.set_ylabel('Settling time (s)')
    b.set_ylim(0.6, 1.4)
    for ax in (a, b):
        ax.set_xlabel('Board bias (mrad)')
        ax.set_xticks([0, 5, 10, 20])
        ax.grid(axis='y')
    fig.subplots_adjust(left=0.115, right=0.995, top=0.96, bottom=0.235, wspace=0.42)
    fig.savefig(OUT / 'fig_offset.pdf')
    plt.close(fig)


def fig_paired():
    diff = {}
    for name in ('exp6_paired_diff', 'exp9_paired_diff'):
        for r in rows(name):
            if r['n_seeds'] == '50' and r['ref'] == 'mpc_soft' and r['law'] in MARK:
                if int(r['n_pairs']):
                    diff[(r['maze'], r['law'], r['metric'])] = [float(r[k]) for k in
                                                                ('diff_mean', 'ci_lo', 'ci_hi')]
    laws = ('offset_free', 'tube_soft', 'lqr_106')
    fig, axs = plt.subplots(1, 2, figsize=(COL, 2.05), sharey=True)
    for ax, (metric, label) in zip(axs, (('t_reach', 'Change in time to goal (s)'),
                                         ('contacts', 'Change in exits per run'))):
        ax.axvline(0, c='#888888', lw=0.6)
        for i, mname in enumerate(MAZES):
            if i:
                ax.axhline(i - 0.5, c=GRID, lw=0.5)
            for j, name in enumerate(laws):
                if (mname, name, metric) not in diff:
                    continue
                m, lo, hi = diff[(mname, name, metric)]
                y = i + (j - 1) * 0.24
                ax.plot([lo, hi], [y, y], c=COLOR[name], lw=1.0)
                ax.plot(m, y, c=COLOR[name], marker=MARK[name], ms=3.6, ls='none', mec='white',
                        mew=0.4)
        ax.set_xlabel(label)
        ax.grid(axis='x')
        ax.tick_params(axis='y', length=0)
    axs[0].set_yticks(range(3), list(MAZES))
    axs[0].set_ylim(2.5, -0.5)
    handles = [plt.Line2D([], [], c=COLOR[n], marker=MARK[n], ms=3.6, lw=1.0, label=NAME[n])
               for n in laws]
    fig.legend(handles=handles, loc='upper center', ncol=3, handlelength=1.6, columnspacing=1.4,
               bbox_to_anchor=(0.5, 1.005))
    fig.subplots_adjust(left=0.085, right=0.99, top=0.89, bottom=0.185, wspace=0.08)
    fig.savefig(OUT / 'fig_paired.pdf')
    plt.close(fig)


def fig_mujoco(tr):
    fig, axs = plt.subplots(1, 2, figsize=(COL, 2.16))
    for ax, mname in zip(axs, ('M2', 'M3')):
        board(ax, mname, f'{mname}, 60 ms delay', scale=mname == 'M2')
        for name in MJ_LAWS:
            if f'mujoco/{mname}/{name}' not in tr:
                continue
            ax.plot(*tr[f'mujoco/{mname}/{name}'].T, c=COLOR[name], lw=0.8, zorder=4)
            hits = tr[f'hits/{mname}/{name}']
            if len(hits):
                ax.plot(*hits.T, ls='none', marker='x', ms=4, mew=1.0, c=COLOR[name], zorder=5)
    handles = [plt.Line2D([], [], c=COLOR[n], lw=1.2, label=NAME[n]) for n in MJ_LAWS]
    handles.append(plt.Line2D([], [], c=INK, ls='none', marker='x', ms=4, mew=1.0,
                              label='Wall hit'))
    fig.legend(handles=handles, loc='lower center', ncol=4, handlelength=1.4, columnspacing=0.9,
               bbox_to_anchor=(0.5, -0.015))
    fig.subplots_adjust(left=0.005, right=0.995, top=0.925, bottom=0.175, wspace=0.03)
    fig.savefig(OUT / 'fig_mujoco.pdf')
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--replay', action='store_true', help='replay the runs, ignore the cache')
    args = ap.parse_args(argv)
    setup()
    OUT.mkdir(exist_ok=True)
    tr = replay() if args.replay or not CACHE.exists() else dict(np.load(CACHE))
    fig_mazes(tr)
    fig_terminal()
    fig_offset()
    fig_paired()
    fig_mujoco(tr)
    print('figures in', os.path.relpath(OUT))


if __name__ == '__main__':
    main()
