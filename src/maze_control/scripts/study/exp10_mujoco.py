#!/usr/bin/env python3
"""Experiment 10: the study MPC laws in MuJoCo, with walls and dead time.

Run in the maze-sim distrobox (it has mujoco), casadi from the host's user packages:

    distrobox enter maze-sim -- bash -lc 'cd src/maze_control && \\
        PYTHONPATH=$HOME/.local/lib/python3.10/site-packages python3 scripts/study/exp10_mujoco.py'

Every other experiment of the study runs on StudyPlant: no walls (a ball outside the
corridor rolls on) and no delay. Here the same laws run on MujocoPlant
(maze_control/study/mujoco_plant.py): a sphere rolling by contact physics between the
maze's walls, tilted by rotating gravity, with the command optionally arriving
`delay` late. It is a minimal model, not the project's full scene (no arm, camera or
perception; docs/c3_results.md has that for the project's own controllers), and M3's
walls are exp6_mazes.serpentine_walls, not a CAD level.

Cases: M2 and M3; mpc_soft, mpc_cost, offset_free, and tube_soft where its design
accepts the maze; delay 0 and 0.06 s (model.delay of config/mpc.yaml; the laws do not
model it); a nominal run (seed -1) and seeds 0-4 with the tilt bias of exp6's
disturbance(s) and measurement noise 0.3 mm / 3 mm/s. The gain mismatch and rolling
loss of exp6 are not applied: the contact model supplies the rolling physics.

exp10_mujoco.csv  one row per run: status ('ran', or 'refused' = the design rejected
                  the maze, no run: the tube on M3), reached, success (goal and route kept), t_reach,
                  contacts (corridor exits, of the ball centre, as in every experiment),
                  max_out_mm, wall_hits (physical: the ball's surface within 0.5 mm of
                  a wall, counted as maze_bringup's wall_hits_truth), retries, failures.
exp10_mujoco.png  nominal runs on the maze maps, one row per maze, one column per
                  delay; an x where a wall hit began.
"""
import multiprocessing as mp
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402
import exp6_mazes as e6  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.runner import maze_corridors, metrics, run_maze  # noqa: E402

fs = e6.fs
LAWS = ('mpc_soft', 'mpc_cost', 'offset_free', 'tube_soft')
DELAYS = (0.0, 0.06)
SEEDS = 5
NAN = float('nan')
RUN_KEYS = ('reached', 'success', 't_reach', 'contacts', 'max_out_mm', 'wall_hits',
            'n_retried', 'n_infeasible', 'n_solver_fail')


def walls_of(mname):
    """(walls [(x, y, w, h) mm], goal mm, start mm) of a maze's map."""
    level = e6.LEVELS.get(mname)
    if level:
        return fs.cad(str(study_io.REPO), level)
    maze = MAZES[mname]
    return e6.serpentine_walls(maze), maze.goal * 1e3, maze.start * 1e3


def run(mname, name, delay, s):
    """One run; s = -1 is the nominal plant. Returns (row, log, hit points [m])."""
    from maze_control.study.mujoco_plant import MujocoPlant
    p, maze = StudyParams(), MAZES[mname]
    law = e6.make_law(name, p)
    if hasattr(law, 'check_maze'):
        try:
            law.check_maze(maze)
        except ValueError:                      # the design refuses the maze: no run
            return dict({'maze': mname, 'law': name, 'delay': delay, 'seed': s,
                         'status': 'refused'}, **{k: NAN for k in RUN_KEYS}), None, None
    kw = {}
    if s >= 0:
        d = e6.disturbance(s)
        kw = dict(bias=(d['bias_x'], d['bias_y']), noise_pos=3e-4, noise_vel=3e-3, seed=s)
    plant = MujocoPlant(walls_of(mname)[0], pos0=maze.start, delay=delay, **kw)
    log = run_maze(law, plant, maze, p)
    m = metrics(log, maze, p)
    row = {'maze': mname, 'law': name, 'delay': delay, 'seed': s, 'status': 'ran',
           'reached': int(m['success']), 'success': int(m['success'] and m['route_kept']),
           't_reach': m['t_goal'], 'contacts': m['contacts'],
           'max_out_mm': m['max_out'] * 1e3, 'wall_hits': plant.wall_hits,
           'n_retried': m['n_retried'], 'n_infeasible': m['n_infeasible'],
           'n_solver_fail': m['n_solver_fail']}
    return row, log, np.array(plant.hit_points).reshape(-1, 2)


def _job(args):
    row, log, hits = run(*args)
    keep = args[3] < 0 and log is not None          # only nominal runs are drawn
    return row, ({'pos': log['pos'], 't': log['t'], 'reached_at': log['reached_at']}
                 if keep else None), hits


def plot(logs, mazes, laws, path):
    fs.setup()
    fig, axs = plt.subplots(len(mazes), len(DELAYS),
                            figsize=(5.0 * len(DELAYS), 5.0 * len(mazes) + 1.3), squeeze=False)
    for i, mname in enumerate(mazes):
        maze = MAZES[mname]
        _, corr, _ = maze_corridors(maze)
        walls, goal, start = walls_of(mname)
        for j, delay in enumerate(DELAYS):
            ax = axs[i][j]
            for c in np.asarray(corr) * 1e3:
                ax.add_patch(plt.Rectangle((c[0], c[2]), c[1] - c[0], c[3] - c[2],
                                           fc=e6.CORRIDOR, ec='none', alpha=0.35, zorder=0))
            fs.board(ax, walls, goal, start)
            ax.plot(*maze.path.T * 1e3, c=fs.INK, lw=0.6, ls=':')
            for n in laws:
                if (mname, n, delay) not in logs:
                    continue
                log, hits = logs[(mname, n, delay)]
                k = len(log['t'])
                if np.isfinite(log['reached_at']):
                    k = int(np.searchsorted(log['t'], log['reached_at'] + 1e-9, side='right'))
                ax.plot(*log['pos'][:k].T * 1e3, c=e6.COLORS[n], lw=1.3)
                if len(hits):
                    ax.plot(*hits.T * 1e3, ls='none', marker='x', ms=6, mew=1.4,
                            c=e6.COLORS[n], zorder=5)
            ax.set_title(f'{mname} (half-width {maze.half_width * 1e3:.0f} mm), '
                         f'delay {delay * 1e3:.0f} ms', fontsize=9)
    fig.suptitle('MuJoCo plant (walls, contact rolling): nominal runs on the maze maps',
                 x=0.01, ha='left', fontsize=12, fontweight='bold', color=fs.INK)
    handles = [plt.Line2D([], [], color=e6.COLORS[n], lw=1.3, label=n) for n in laws]
    handles += [plt.Line2D([], [], color=fs.INK, ls='none', marker='x', ms=6, mew=1.4,
                           label='wall hit begins'),
                plt.Rectangle((0, 0), 1, 1, fc=fs.WALL, ec='none', label='wall'),
                plt.Rectangle((0, 0), 1, 1, fc=e6.CORRIDOR, ec='none', alpha=0.35,
                              label='corridor given to the MPC'),
                plt.Line2D([], [], color=fs.INK, lw=0.6, ls=':', label='route')]
    fig.legend(handles=handles, loc='lower center', ncol=4, fontsize=8.5)
    nr = len(mazes)
    fig.tight_layout(rect=(0, 0.3 / (5.0 * nr + 1.3) + 0.03, 1, 0.97))
    fig.savefig(path)
    plt.close(fig)


def main(argv=None):
    args = study_io.parser(__doc__).parse_args(argv)
    try:
        import mujoco  # noqa: F401
    except ImportError:
        raise SystemExit('exp10 needs the mujoco package: run it in the maze-sim distrobox '
                         '(see this script\'s docstring)') from None
    out = study_io.out_dir(args)
    t0 = time.time()
    mazes = ('M2',) if args.quick else ('M2', 'M3')
    laws = ('mpc_soft',) if args.quick else LAWS
    seeds = (-1,) if args.quick else (-1,) + tuple(range(SEEDS))
    jobs = [(m, n, d, s) for m in mazes for n in laws for d in DELAYS for s in seeds]
    if args.quick:
        results = [_job(j) for j in jobs]
    else:
        with mp.get_context('spawn').Pool(initializer=e6._quiet_worker) as pool:
            results = pool.map(_job, jobs)
    rows, logs = [], {}
    for (m, n, d, s), res in zip(jobs, results):
        rows.append(res[0])
        if res[1] is not None:
            logs[(m, n, d)] = (res[1], res[2])
    study_io.write_csv(out / 'exp10_mujoco.csv', rows)
    plot(logs, mazes, laws, out / 'exp10_mujoco.png')
    print(f'{time.time() - t0:.0f}s')
    return rows


if __name__ == '__main__':
    main()
