#!/usr/bin/env python3
"""Maze comparison: the PD and LQR baselines against the MPC variants on M1-M3.

Laws: pd, lqr (neither sees the corridors), mpc_soft, mpc_cost (soft, terminal
cost), offset_free (soft) and tube_soft (soft tightened corridor, delta_max =
0.10; refused, with NaN run columns, where check_maze refuses the maze). Every
MPC law retries an unconverged solve on the exact solver (retry_exact).

Plants: 'nominal' (one run), and 'disturbed': 20 seeds s, each drawing from
default_rng(1000 + s) in this order k_scale in [0.9, 1.1] (the draw of exp2),
the bias in +-0.005 rad per axis and the rolling loss c in [0, 0.8] 1/s, with
noise_pos = 3e-4 m, noise_vel = 3e-3 m/s.

Row per (maze, law, plant): success = share of runs that reach the goal with the
route kept (max_out <= half-width), reached = share that reach the goal at all,
t_goal = mean over the successful runs, t_reach = mean time to the goal over the
runs that reach it (route kept or not); contacts, max_out_mm, n_infeasible,
n_solver_fail and n_retried (steps planned by the exact-solver retry) are means over
the runs. The solve-time columns (wall time of the law's whole solve, an
exact-solver retry included: median, 99th percentile, maximum, and over_budget =
share of solves longer than dt) are taken from the nominal run, done in the main
process; NaN on the disturbed rows, whose seeds may run in a multiprocessing pool,
and on the PD / LQR rows, which solve no QP.

    python3 scripts/study/exp6_mazes.py [--quick] [--out DIR]
"""
import multiprocessing as mp
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(study_io.REPO / 'src' / 'maze_bringup' / 'scripts' / 'stage5_figs'))
import s5_figstyle as fs  # noqa: E402

from maze_control.study.baselines import LqrLaw, PdLaw  # noqa: E402
from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.mpc import StudyMPC  # noqa: E402
from maze_control.study.offset_free import OffsetFreeMPC  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import maze_corridors, metrics, run_maze  # noqa: E402
from maze_control.study.tube import TubeMPC  # noqa: E402

LAWS = ('pd', 'lqr', 'mpc_soft', 'mpc_cost', 'offset_free', 'tube_soft')
COLORS = {'pd': '#9a9893', 'lqr': '#d9822b', 'mpc_soft': '#2a78d6', 'mpc_cost': '#7b4fc9',
          'offset_free': '#c23b6b', 'tube_soft': '#2f9e6e'}
LEVELS = {'M1': 'L1', 'M2': 'L2'}     # CAD level of a maze's map (M3 has none)
CORRIDOR = '#9fc5f0'
BALL_R = 12.5        # ball radius [mm] (maze_CAD maze_params ball_d / 2)
TUBE_DELTA = 0.10
SEEDS = 20
NAN = float('nan')
RUN_KEYS = ('success', 'reached', 't_goal', 't_reach', 'contacts', 'max_out_mm',
            'n_infeasible', 'n_solver_fail', 'n_retried', 'solve_med_ms', 'solve_p99_ms',
            'solve_max_ms', 'over_budget')
BASELINES = ('pd', 'lqr')


def make_law(name, p):
    if name == 'pd':
        return PdLaw(p)
    if name == 'lqr':
        return LqrLaw(p)
    if name == 'mpc_soft':
        return StudyMPC(p, corridor='soft', retry_exact=True)
    if name == 'mpc_cost':
        return StudyMPC(p, corridor='soft', terminal='cost', retry_exact=True)
    if name == 'offset_free':
        return OffsetFreeMPC(p, corridor='soft', retry_exact=True)
    if name == 'tube_soft':
        return TubeMPC(p, TUBE_DELTA, corridor='soft')       # retry_exact inside
    raise ValueError(f'unknown law {name!r}')


def disturbance(s):
    """The plant mismatch of seed s: gain scale, tilt bias [rad] per axis, rolling loss [1/s]."""
    rng = np.random.default_rng(1000 + s)
    ks = rng.uniform(0.9, 1.1)
    bias = rng.uniform(-0.005, 0.005, 2)
    c = rng.uniform(0.0, 0.8)
    return {'k_scale': ks, 'bias_x': bias[0], 'bias_y': bias[1], 'c': c}


def disturbed_plant(maze, s):
    d = disturbance(s)
    return StudyPlant(k_scale=d['k_scale'], c=d['c'], bias=np.array([d['bias_x'], d['bias_y']]),
                      noise_pos=3e-4, noise_vel=3e-3, seed=s, pos0=maze.start)


def _quiet_worker():
    """Pool initializer: the C solvers' banners (qpOASES) of the workers go to /dev/null."""
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 1)


def _disturbed_run(args):
    """One disturbed seed (pool worker): metrics of a fresh law."""
    mname, name, s = args
    p, maze = StudyParams(), MAZES[mname]
    return metrics(run_maze(make_law(name, p), disturbed_plant(maze, s), maze, p), maze, p)


def aggregate(ms):
    reached = np.array([m['success'] for m in ms])
    ok = np.array([m['success'] and m['route_kept'] for m in ms])
    tg = np.array([m['t_goal'] for m in ms])
    return {'success': float(ok.mean()),
            'reached': float(reached.mean()),
            't_goal': float(tg[ok].mean()) if ok.any() else NAN,
            't_reach': float(tg[reached].mean()) if reached.any() else NAN,
            'contacts': float(np.mean([m['contacts'] for m in ms])),
            'max_out_mm': float(np.mean([m['max_out'] for m in ms]) * 1e3),
            'n_infeasible': float(np.mean([m['n_infeasible'] for m in ms])),
            'n_solver_fail': float(np.mean([m['n_solver_fail'] for m in ms])),
            'n_retried': float(np.mean([m['n_retried'] for m in ms]))}


def main(argv=None):
    args = study_io.parser(__doc__).parse_args(argv)
    out = study_io.out_dir(args)
    p = StudyParams()
    t0 = time.time()
    mazes = ('M1',) if args.quick else ('M1', 'M2', 'M3')
    laws = ('lqr', 'mpc_soft') if args.quick else LAWS
    seeds = 2 if args.quick else SEEDS
    rows, logs, jobs = [], {}, []
    for mname in mazes:
        maze = MAZES[mname]
        for name in laws:
            law = make_law(name, p)
            if name == 'tube_soft':
                try:
                    law.check_maze(maze)
                except ValueError as e:
                    print(e, flush=True)
                    for kind in ('nominal', 'disturbed'):
                        rows.append(dict({'maze': mname, 'law': name, 'plant': kind,
                                          'feasible_design': False},
                                         **{k: NAN for k in RUN_KEYS}))
                    continue
            log = run_maze(law, StudyPlant(pos0=maze.start), maze, p)
            m = metrics(log, maze, p)
            logs[(mname, name)] = log
            qp = name not in BASELINES                       # PD / LQR solve no QP
            rows.append(dict({'maze': mname, 'law': name, 'plant': 'nominal',
                              'feasible_design': True}, **aggregate([m]),
                             solve_med_ms=m['solve_med_ms'] if qp else NAN,
                             solve_p99_ms=m['solve_p99_ms'] if qp else NAN,
                             solve_max_ms=float(log['t_solve'].max() * 1e3) if qp else NAN,
                             over_budget=m['over_budget'] if qp else NAN))
            print(rows[-1], flush=True)
            rows.append({'maze': mname, 'law': name, 'plant': 'disturbed',
                         'feasible_design': True})            # filled below
            jobs += [(mname, name, s) for s in range(seeds)]
    if args.quick:
        results = [_disturbed_run(j) for j in jobs]
    else:
        with mp.get_context('spawn').Pool(initializer=_quiet_worker) as pool:
            results = pool.map(_disturbed_run, jobs)
    by_case = {}
    for (mname, name, _), m in zip(jobs, results):
        by_case.setdefault((mname, name), []).append(m)
    for row in rows:
        if row['plant'] == 'disturbed' and row['feasible_design']:
            row.update(aggregate(by_case[(row['maze'], row['law'])]),
                       solve_med_ms=NAN, solve_p99_ms=NAN, solve_max_ms=NAN,
                       over_budget=NAN)
            print(row, flush=True)
    study_io.write_csv(out / 'exp6_mazes.csv', rows)
    plot_summary(rows, mazes, laws, out / 'exp6_mazes.png')
    plot_trajectories(logs, mazes, laws, out / 'exp6_trajectories.png')
    print(f'{time.time() - t0:.0f}s')
    return rows


def plot_summary(rows, mazes, laws, path):
    """Bars per law: solid nominal, hatched disturbed; 'x' marks a refused design.
    Time panel: filled bar = t_goal (successful runs); an outlined bar = t_reach of a
    law with no successful run (goal reached, route not kept)."""
    study_io.style()
    keys = (('success', 'success (goal, route kept)'), ('contacts', 'contacts (mean)'),
            ('t_goal', 'time to goal [s]'))
    fig, axs = plt.subplots(len(keys), len(mazes), figsize=(3.6 * len(mazes), 7.0),
                            squeeze=False, sharex=True)
    by = {(r['maze'], r['law'], r['plant']): r for r in rows}
    x = np.arange(len(laws))
    for j, mname in enumerate(mazes):
        for i, (key, label) in enumerate(keys):
            ax = axs[i][j]
            for off, kind, hatch in ((-0.2, 'nominal', None), (0.2, 'disturbed', '///')):
                vals = [by[(mname, n, kind)][key] for n in laws]
                ax.bar(x + off, np.nan_to_num(vals), 0.4, hatch=hatch,
                       color=[COLORS[n] for n in laws], edgecolor='white', lw=0)
                if key == 't_goal':
                    reach = [by[(mname, n, kind)]['t_reach']
                             if not np.isfinite(by[(mname, n, kind)]['t_goal']) else NAN
                             for n in laws]
                    m = np.isfinite(reach)
                    ax.bar((x + off)[m], np.asarray(reach)[m], 0.4, hatch=hatch, fill=False,
                           edgecolor=[COLORS[n] for n, k in zip(laws, m) if k], lw=1.2)
            for li, n in enumerate(laws):
                if not by[(mname, n, 'nominal')]['feasible_design']:
                    ax.plot([li], [0.02], 'x', c=study_io.INK2, ms=7,
                            transform=ax.get_xaxis_transform(), clip_on=False)
            if j == 0:
                ax.set_ylabel(label)
            if key == 'success':
                ax.set_ylim(0, 1.05)
        axs[0][j].set_title(mname)
        axs[-1][j].set_xticks(x, laws, rotation=45, ha='right', fontsize=7)
    handles = [plt.Rectangle((0, 0), 1, 1, color=study_io.INK2),
               plt.Rectangle((0, 0), 1, 1, fc='white', ec=study_io.INK2, hatch='///'),
               plt.Rectangle((0, 0), 1, 1, fill=False, ec=study_io.INK2, lw=1.2),
               plt.Line2D([], [], ls='', marker='x', c=study_io.INK2)]
    fig.legend(handles, ['nominal plant', 'disturbed plant (mean of seeds)',
                         'time to reach the goal, route not kept (no success)',
                         'design refused (no run)'],
               loc='lower center', ncol=2, frameon=False, fontsize=8)
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def serpentine_walls(maze, wall_t=6.0):
    """Walls of the serpentine maze M3 as CAD-style rectangles [(x, y, w, h) mm, board
    frame], the format of s5_figstyle.cad. M3 is not a maze_CAD level (its 40 mm row
    pitch and 4 mm half-width do not fit the CAD grid), so the walls are built from its
    own dimensions: the channel is 2 * (half-width + ball radius) wide, a divider fills
    the rest of the row pitch and leaves one channel width open at the turn, and an
    outer frame of the CAD wall thickness closes the board."""
    pts = maze.path * 1e3
    c = maze.half_width * 1e3 + BALL_R                  # channel half-width
    rows = pts[::2, 1]                                  # y of each row, top to bottom
    x0, x1 = pts[:, 0].min() - c, pts[:, 0].max() + c   # inner faces of the frame
    y0, y1 = rows.min() - c, rows.max() + c
    t = wall_t
    walls = [(x0 - t, y1, x1 - x0 + 2 * t, t), (x0 - t, y0 - t, x1 - x0 + 2 * t, t),
             (x0 - t, y0, t, y1 - y0), (x1, y0, t, y1 - y0)]
    for i in range(len(rows) - 1):
        lo, hi = rows[i + 1] + c, rows[i] - c           # the divider between two rows
        turn = pts[2 * i + 1, 0]                        # x of the turn at the end of row i
        if turn > 0:
            walls.append((x0, lo, turn - c - x0, hi - lo))
        else:
            walls.append((turn + c, lo, x1 - (turn + c), hi - lo))
    return walls


def plot_trajectories(logs, mazes, laws, path):
    """Nominal-plant trajectories up to the goal, drawn on the maze map [mm]: one row
    per maze, the baselines left and the MPC laws right. M1 and M2 are on the CAD walls
    of L1 and L2 (stage 5 figure style); M3 is synthetic and has no CAD level, so its
    walls are built from its own dimensions (serpentine_walls). The corridor the MPC is
    given is tinted in every panel."""
    fs.setup()
    groups = [g for g in ([n for n in laws if n in BASELINES],
                          [n for n in laws if n not in BASELINES]) if g]
    names = ['baselines (no preview, no corridor)', 'MPC laws']
    names = [names[0 if g[0] in BASELINES else 1] for g in groups]
    flat = len(groups) == 1                 # one group of laws: the mazes side by side
    nr, nc = (1, len(mazes)) if flat else (len(mazes), len(groups))
    fig, axs = plt.subplots(nr, nc, figsize=(5.0 * max(nc, 2), 5.0 * nr + 1.3),
                            squeeze=False)
    for i, mname in enumerate(mazes):
        maze = MAZES[mname]
        _, corr, _ = maze_corridors(maze)
        level = LEVELS.get(mname)
        for j, group in enumerate(groups):
            ax = axs[0][i] if flat else axs[i][j]
            for c in np.asarray(corr) * 1e3:
                ax.add_patch(plt.Rectangle((c[0], c[2]), c[1] - c[0], c[3] - c[2],
                                           fc=CORRIDOR, ec='none', alpha=0.35, zorder=0))
            if level:
                walls, goal, start = fs.cad(str(study_io.REPO), level)
            else:
                walls, goal, start = serpentine_walls(maze), maze.goal * 1e3, maze.start * 1e3
            fs.board(ax, walls, goal, start)
            ax.plot(*maze.path.T * 1e3, c=fs.INK, lw=0.6, ls=':')
            for n in group:
                log = logs.get((mname, n))
                if log is None:
                    continue
                k = len(log['t'])
                if np.isfinite(log['reached_at']):
                    k = int(np.searchsorted(log['t'], log['reached_at'] + 1e-9, side='right'))
                ax.plot(*log['pos'][:k].T * 1e3, c=COLORS[n], lw=1.3)
            where = (f'CAD walls of {level}' if level else
                     'walls from M3\'s own dimensions (not a CAD level)')
            ax.set_title(f'{mname} (half-width {maze.half_width * 1e3:.0f} mm), {names[j]}\n'
                         f'{where}', fontsize=9)
    fig.suptitle('Nominal study plant (no walls): trajectories on the maze maps', x=0.01,
                 ha='left', fontsize=12, fontweight='bold', color=fs.INK)
    handles = [plt.Line2D([], [], color=COLORS[n], lw=1.3, label=n) for n in laws]
    handles += [plt.Rectangle((0, 0), 1, 1, fc=fs.WALL, ec='none', label='wall'),
                plt.Rectangle((0, 0), 1, 1, fc=CORRIDOR, ec='none', alpha=0.35,
                              label='corridor given to the MPC'),
                plt.Line2D([], [], color=fs.INK, lw=0.6, ls=':', label='route')]
    fig.legend(handles=handles, loc='lower center', ncol=min(len(handles), 5), fontsize=8.5)
    fig.tight_layout(rect=(0, 0.3 / (5.0 * nr + 1.3) + 0.03, 1, 0.97))
    fig.savefig(path)
    plt.close(fig)


if __name__ == '__main__':
    main()
