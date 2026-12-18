#!/usr/bin/env python3
"""The project's original MPC against the study's MPC variants on L1 and L2.

'original' is maze_control.mpc.mpc_law.MPCController with config/mpc.yaml
(maze_control.study.original.OriginalMpcLaw lists what had to change to run it
on the study plant). The study laws are those of exp6: mpc_soft, mpc_cost
(terminal cost) and offset_free. L1 and L2 are the study's M1 and M2 (the route
fixtures of the two maze levels, half-widths 10 and 6 mm).

Every law gets the study's corridor boxes. The original controller's reference
moves at the profile speed (ramp off, as in its own node); the study laws'
starts from the ball's speed. Plants, seeds and columns are exp6's.

Figures in the style of the stage 5 set (maze_bringup/scripts/stage5_figs):
exp7_maps.png, one panel per law and level on the CAD walls, the nominal run and
the disturbed runs overlaid, 'x' where the 25 mm ball would touch a wall (centre
within 12.5 + 0.5 mm of one; the study plant has no walls, so the ball is not
stopped there); exp7_speed.png, the speed along the route against the profile
speed, with the turns shaded.

    python3 scripts/study/exp7_original.py [--quick] [--out DIR]
"""
import multiprocessing as mp
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
import exp6_mazes as e6  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(study_io.REPO / 'src' / 'maze_bringup' / 'scripts' / 'stage5_figs'))
import s5_figstyle as fs  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.original import OriginalMpcLaw  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import Route, metrics, run_maze  # noqa: E402

LAWS = ('original', 'mpc_soft', 'mpc_cost', 'offset_free')
LEVELS = {'M1': 'L1', 'M2': 'L2'}
e6.COLORS['original'] = '#0b0b0b'
NAN = float('nan')
BALL_R = 12.5        # ball radius [mm] (maze_CAD maze_params ball_d / 2)
NAMES = {'original': 'original MPC', 'mpc_soft': 'study MPC, soft', 'mpc_cost':
         'study MPC, terminal cost', 'offset_free': 'study MPC, offset-free'}
MAP_COLORS = {'original': '#f47230', 'mpc_soft': '#257de0', 'mpc_cost': '#7b4fc9',
              'offset_free': '#00b894'}


def trace(log, maze, p):
    """Run up to the goal: pos (n, 2) [mm], arc-length progress s [mm] and speed along
    the route [mm/s]."""
    n = len(log['t'])
    if np.isfinite(log['reached_at']):
        n = int(np.searchsorted(log['t'], log['reached_at'] + 1e-9, side='right'))
    route = Route(maze, p)
    s, v = np.empty(n), np.empty(n)
    for i in range(n):
        route.update(log['pos'][i])
        s[i] = route.tracker.progress
        v[i] = log['vel'][i] @ route.tracker.tangent_at(s[i])
    return {'pos': log['pos'][:n] * 1e3, 's': s * 1e3, 'v': v * 1e3,
            't': float(log['reached_at'])}


def clearance(pos, walls):
    """Gap between the ball's surface and the nearest wall [mm] (negative: inside)."""
    w = np.asarray(walls, float)
    dx = np.maximum(np.maximum(w[:, 0] - pos[:, :1], pos[:, :1] - w[:, 0] - w[:, 2]), 0.0)
    dy = np.maximum(np.maximum(w[:, 1] - pos[:, 1:], pos[:, 1:] - w[:, 1] - w[:, 3]), 0.0)
    return np.hypot(dx, dy).min(axis=1) - BALL_R


def touches(clr):
    """Indices of the deepest sample of each span with clearance < fs.HIT_TOL."""
    t = clr < fs.HIT_TOL
    starts = np.flatnonzero(t & ~np.r_[False, t[:-1]])
    ends = np.flatnonzero(t & ~np.r_[t[1:], False])
    return [a + int(np.argmin(clr[a:b + 1])) for a, b in zip(starts, ends)]


def make_law(name, p):
    return OriginalMpcLaw(p) if name == 'original' else e6.make_law(name, p)


def _disturbed_run(args):
    mname, name, s = args
    p, maze = StudyParams(), MAZES[mname]
    log = run_maze(make_law(name, p), e6.disturbed_plant(maze, s), maze, p)
    return metrics(log, maze, p), trace(log, maze, p)


def main(argv=None):
    args = study_io.parser(__doc__).parse_args(argv)
    out = study_io.out_dir(args)
    p = StudyParams()
    t0 = time.time()
    mazes = ('M1',) if args.quick else ('M1', 'M2')
    laws = ('original', 'mpc_soft') if args.quick else LAWS
    seeds = 2 if args.quick else e6.SEEDS
    rows, logs, jobs = [], {}, []
    for mname in mazes:
        maze = MAZES[mname]
        for name in laws:
            log = run_maze(make_law(name, p), StudyPlant(pos0=maze.start), maze, p)
            m = metrics(log, maze, p)
            logs[(mname, name)] = log
            rows.append(dict({'maze': mname, 'level': LEVELS[mname], 'law': name,
                              'plant': 'nominal', 'feasible_design': True},
                             **e6.aggregate([m]), solve_med_ms=m['solve_med_ms'],
                             solve_p99_ms=m['solve_p99_ms'],
                             solve_max_ms=float(log['t_solve'].max() * 1e3),
                             over_budget=m['over_budget']))
            print(rows[-1], flush=True)
            rows.append({'maze': mname, 'level': LEVELS[mname], 'law': name,
                         'plant': 'disturbed', 'feasible_design': True})
            jobs += [(mname, name, s) for s in range(seeds)]
    if args.quick:
        results = [_disturbed_run(j) for j in jobs]
    else:
        with mp.get_context('spawn').Pool(initializer=e6._quiet_worker) as pool:
            results = pool.map(_disturbed_run, jobs)
    by_case, traces = {}, {}
    for (mname, name, _), (m, tr) in zip(jobs, results):
        by_case.setdefault((mname, name), []).append(m)
        traces.setdefault((mname, name), []).append(tr)
    nominal = {k: trace(log, MAZES[k[0]], p) for k, log in logs.items()}
    for row in rows:
        if row['plant'] == 'disturbed':
            row.update(e6.aggregate(by_case[(row['maze'], row['law'])]),
                       solve_med_ms=NAN, solve_p99_ms=NAN, solve_max_ms=NAN, over_budget=NAN)
            print(row, flush=True)
    study_io.write_csv(out / 'exp7_original.csv', rows)
    e6.plot_summary(rows, mazes, laws, out / 'exp7_original.png')
    e6.plot_trajectories(logs, mazes, laws, out / 'exp7_trajectories.png')
    plot_maps(nominal, traces, mazes, laws, out / 'exp7_maps.png')
    plot_speed(nominal, traces, mazes, laws, p, out / 'exp7_speed.png')
    print(f'{time.time() - t0:.0f}s')
    return rows


def plot_maps(nominal, traces, mazes, laws, path):
    fs.setup()
    fig, axs = plt.subplots(len(mazes), len(laws), figsize=(4.3 * len(laws), 4.6 * len(mazes) + 0.9),
                            squeeze=False)
    for i, mname in enumerate(mazes):
        walls, goal, start = fs.cad(str(study_io.REPO), LEVELS[mname])
        for j, name in enumerate(laws):
            ax, col = axs[i][j], MAP_COLORS[name]
            fs.board(ax, walls, goal, start, labels=(j == 0))
            if i < len(mazes) - 1:
                ax.set_xlabel('')
            runs = traces[(mname, name)]
            n_touch = 0
            for tr in runs:
                ax.plot(*tr['pos'].T, color=col, lw=0.8, alpha=0.45)
                k = touches(clearance(tr['pos'], walls))
                n_touch += len(k)
                ax.plot(*tr['pos'][k].T, ls='', marker='x', ms=4, mew=1.0, color=fs.INK)
            nom = nominal[(mname, name)]
            ax.plot(*nom['pos'].T, color=fs.INK, lw=1.0)
            t = np.array([tr['t'] for tr in runs])
            ok = np.isfinite(t)
            med = f'median {np.median(t[ok]):.1f} s' if ok.any() else 'no goal'
            ax.set_title(f'{LEVELS[mname]}, {NAMES[name]}\n{ok.sum()}/{len(runs)} goal, {med}; '
                         f'nominal {nom["t"]:.1f} s', fontsize=9)
            ax.text(0.03, 0.02, f'{n_touch} wall touches in {len(runs)} runs',
                    transform=ax.transAxes, fontsize=8, color=fs.SUB)
    fig.suptitle('Study plant (no walls, no dead time): the original MPC and the study MPC '
                 'variants on the maze maps', x=0.01, ha='left', fontsize=12, fontweight='bold',
                 color=fs.INK)
    fs.legend_row(fig, [plt.Line2D([], [], color=fs.SUB, lw=0.8, alpha=0.6,
                                   label='disturbed runs (one colour per law)'),
                        plt.Line2D([], [], color=fs.INK, lw=1.0, label='nominal run'),
                        plt.Line2D([], [], ls='', marker='x', color=fs.INK,
                                   label='ball would touch a wall (clearance < 0.5 mm)'),
                        *fs.h_board()], y=0.955)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(path)
    plt.close(fig)


def plot_speed(nominal, traces, mazes, laws, p, path):
    fs.setup()
    fig, axs = plt.subplots(len(mazes), 1, figsize=(13, 3.4 * len(mazes) + 1.0), squeeze=False)
    for ax, mname in zip(axs[:, 0], mazes):
        route = Route(MAZES[mname], p)
        s = np.linspace(0.0, route.tracker.length, 600)
        d = np.diff(MAZES[mname].path, axis=0)
        ang = np.abs(np.arctan2(d[:-1, 0] * d[1:, 1] - d[:-1, 1] * d[1:, 0],
                                (d[:-1] * d[1:]).sum(axis=1)))
        for a in route.arc[1:-1][ang > np.radians(45)] * 1e3:
            ax.axvspan(a - 20, a + 20, color=fs.GRID, lw=0)
        ax.plot(s * 1e3, [route._speed(x) * 1e3 for x in s], color=fs.SUB, lw=2.2, ls='--')
        for name in laws:
            for tr in traces[(mname, name)][:3]:
                ax.plot(tr['s'], tr['v'], color=MAP_COLORS[name], lw=0.7, alpha=0.4)
            nom = nominal[(mname, name)]
            ax.plot(nom['s'], nom['v'], color=MAP_COLORS[name], lw=1.6)
        ax.set_title(LEVELS[mname])
        ax.set_ylabel('speed along route (mm/s)')
        ax.set_xlim(0, route.tracker.length * 1e3)
        ax.grid(axis='y')
    axs[-1, 0].set_xlabel('arc length along the route (mm)')
    fig.suptitle('Speed along the route against the reference profile speed (study plant)',
                 x=0.01, ha='left', fontsize=12, fontweight='bold', color=fs.INK)
    fs.legend_row(fig, [*[plt.Line2D([], [], color=MAP_COLORS[n], lw=1.6, label=NAMES[n])
                          for n in laws],
                        plt.Line2D([], [], color=fs.SUB, lw=0.7, label='disturbed run (thin, 3 seeds)'),
                        plt.Line2D([], [], color=fs.SUB, lw=2.2, ls='--', label='profile speed'),
                        plt.Rectangle((0, 0), 1, 1, color=fs.GRID, label='turn (±20 mm)')], y=0.94)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(path)
    plt.close(fig)


if __name__ == '__main__':
    main()
