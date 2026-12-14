#!/usr/bin/env python3
"""Design question 4: tube MPC against a mismatch in k = (5/7) g.

Task: M1-M3 on plants with k scaled by 1 - delta, 1, 1 + delta (no noise), for the
nominal hard MPC, the soft MPC and the tube MPC (hard and soft tightened corridor) designed for delta_max = delta.
A (maze, delta_max) whose corridor is not wider than the tube is refused.

    python3 scripts/study/exp4_tube.py [--quick] [--out DIR]
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
import matplotlib.pyplot as plt  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.mpc import StudyMPC  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import metrics, run_maze  # noqa: E402
from maze_control.study.tube import TubeMPC  # noqa: E402

LAWS = ('hard', 'soft', 'tube', 'tube_soft')
COLORS = {'hard': '#d9822b', 'soft': '#8a8984', 'tube': '#2a78d6', 'tube_soft': '#2f9e6e'}
NAN = float('nan')


def make_law(name, p, delta_max):
    if name.startswith('tube'):
        return TubeMPC(p, delta_max, corridor='soft' if name == 'tube_soft' else 'hard')
    return StudyMPC(p, corridor=name, retry_exact=True)


def main(argv=None):
    args = study_io.parser(__doc__).parse_args(argv)
    out = study_io.out_dir(args)
    p = StudyParams()
    t0 = time.time()
    mazes = ('M1',) if args.quick else ('M1', 'M2', 'M3')
    deltas = (0.05,) if args.quick else (0.05, 0.10, 0.20)
    rows = []
    for mname in mazes:
        maze = MAZES[mname]
        for delta in deltas:
            for ks in (1 - delta, 1.0, 1 + delta):
                for name in LAWS:
                    law = make_law(name, p, delta)
                    row = {'maze': mname, 'delta_max': delta, 'k_scale': round(ks, 10),
                           'law': name, 'feasible_design': True,
                           'margin_p_mm': (law.margins['p'] * 1e3 if name.startswith('tube')
                                           else NAN)}
                    try:
                        if name.startswith('tube'):
                            law.check_maze(maze)
                    except ValueError as e:
                        row.update(feasible_design=False, success=NAN, t_goal=NAN,
                                   max_out_mm=NAN, contacts=NAN, n_infeasible=NAN,
                                   n_solver_fail=NAN)
                        print(row, e, flush=True)
                        rows.append(row)
                        continue
                    plant = StudyPlant(k_scale=ks, pos0=maze.start)
                    m = metrics(run_maze(law, plant, maze, p), maze, p)
                    ok = bool(m['success'] and m['route_kept'])  # goal reached, route kept
                    row.update(success=ok, t_goal=m['t_goal'] if ok else NAN,
                               max_out_mm=m['max_out'] * 1e3, contacts=m['contacts'],
                               n_infeasible=m['n_infeasible'],
                               n_solver_fail=m['n_solver_fail'])
                    rows.append(row)
                    print(row, flush=True)
    study_io.write_csv(out / 'exp4_tube.csv', rows)
    plot(rows, mazes, deltas, out / 'exp4_tube.png')
    print(f'{time.time() - t0:.0f}s')
    return rows


def plot(rows, mazes, deltas, path):
    """Worst case over the three plants per (maze, law, delta_max). Markers on the
    bottom edge: 'x' a refused design (no run), 'v' an accepted design with a
    failed run (goal not reached or route not kept); the failed run's line point
    is omitted."""
    study_io.style()
    fig, axs = plt.subplots(2, len(mazes), figsize=(3.2 * len(mazes), 5.6),
                            sharex=True, squeeze=False)
    for j, mname in enumerate(mazes):
        for li, name in enumerate(LAWS):
            xs, cs, ts = [], [], []
            for delta in deltas:
                sel = [r for r in rows if r['maze'] == mname and r['law'] == name
                       and r['delta_max'] == delta]
                refused = [r for r in sel if not r['feasible_design']]
                ran = [r for r in sel if r['feasible_design']]
                y = 0.03 + 0.045 * li
                for ax in axs[:, j]:
                    if refused:
                        ax.plot([delta], [y], 'x', c=COLORS[name], ms=7,
                                transform=ax.get_xaxis_transform(), clip_on=False)
                    elif any(not r['success'] for r in ran):
                        ax.plot([delta], [y], 'v', c=COLORS[name], ms=7,
                                transform=ax.get_xaxis_transform(), clip_on=False)
                if not ran:
                    continue
                xs.append(delta)
                cs.append(max(r['contacts'] for r in ran))
                ts.append(NAN if any(not r['success'] for r in ran)
                          else max(r['t_goal'] for r in ran))
            axs[0][j].plot(xs, cs, 'o-', c=COLORS[name], label=name)
            axs[1][j].plot(xs, ts, 'o-', c=COLORS[name], label=name)
        axs[0][j].set_title(mname)
        axs[1][j].set_xlabel(r'$\delta_{max}$')
    axs[0][0].set_ylabel('contacts (worst plant)')
    axs[1][0].set_ylabel('time to goal [s] (worst plant)')
    handles, labels = axs[0][0].get_legend_handles_labels()
    handles += [plt.Line2D([], [], ls='', marker='x', c=study_io.INK2),
                plt.Line2D([], [], ls='', marker='v', c=study_io.INK2)]
    labels += ['design refused (no run)', 'run failed (goal not reached or route not kept)']
    fig.legend(handles, labels, loc='lower center', ncol=3, frameon=False, fontsize=8)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    main()
