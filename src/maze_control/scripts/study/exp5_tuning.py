#!/usr/bin/env python3
"""Design question 5: tuning. One factor at a time around StudyParams(), soft MPC
with a terminal cost, on M2 with the disturbed plant of exp2 (5 seeds): the
horizon N, the sample time dt (N * dt = 0.4 s) and the weight ratio q_pos / r.
Solve times are the wall time of the whole ``solve`` call (bounds, parameter
vector, the OSQP call, the state roll-out; no retry in this experiment,
retry_exact False), sequential in one process, and pooled over the seeds of a
setting; nothing is discarded (the first solve of a law may carry one-time solver
setup). ``success`` is the share of runs that reach the goal with the route kept,
``reached`` the share that reach the goal (route kept or not).

    python3 scripts/study/exp5_tuning.py [--quick] [--out DIR]
"""
import os
import sys
import time
from dataclasses import replace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.mpc import StudyMPC  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import metrics, run_maze  # noqa: E402

HORIZON = 0.4           # s, held by the dt sweep
NS = (5, 10, 20, 30, 40)
DTS = (1 / 30, 1 / 50, 1 / 60)
QS = (250.0, 2500.0, 25000.0)
BLUE, ORANGE, GREY = '#2a78d6', '#d9822b', '#9a9893'


def variants(p0, quick):
    """(factor, value, terminal, StudyParams) of the one-factor-at-a-time sweep.
    The N sweep runs with and without the terminal cost, the others with it."""
    out = [('N', n, term, replace(p0, N=n)) for n in ((5, 20) if quick else NS)
           for term in ('cost', 'none')]
    out += [('dt', dt, 'cost', replace(p0, dt=dt, N=int(round(HORIZON / dt))))
            for dt in ((1 / 50,) if quick else DTS)]
    out += [('q_pos', q, 'cost', replace(p0, q_pos=q))
            for q in ((2500.0,) if quick else QS)]
    return out


def plants(maze, seeds):
    """The disturbed plant of exp2 (same seeds, same k_scale draw)."""
    out = []
    for s in range(seeds):
        ks = np.random.default_rng(1000 + s).uniform(0.9, 1.1)
        out.append(StudyPlant(k_scale=ks, noise_pos=3e-4, noise_vel=3e-3, seed=s,
                              pos0=maze.start))
    return out


def run_setting(factor, value, terminal, p, maze, seeds):
    law = StudyMPC(p, corridor='soft', terminal=terminal, retry_exact=False)
    ms, ts, oks = [], [], []
    for pl in plants(maze, seeds):
        log = run_maze(law, pl, maze, p)
        ms.append(metrics(log, maze, p))
        ts.append(log['t_solve'])
        oks.append(log['ok'])
    ts, oks = np.concatenate(ts), np.concatenate(oks)
    ok = np.array([m['success'] and m['route_kept'] for m in ms])
    tg = np.array([m['t_goal'] for m in ms])[ok]
    return {'factor': factor, 'value': value, 'terminal': terminal, 'N': p.N,
            'dt': p.dt,
            'success': float(ok.mean()),
            'reached': float(np.mean([m['success'] for m in ms])),
            't_goal': float(tg.mean()) if len(tg) else float('nan'),
            'contacts': float(np.mean([m['contacts'] for m in ms])),
            'n_solver_fail': float(np.mean([m['n_solver_fail'] for m in ms])),
            'solve_med_ms': float(np.median(ts) * 1e3),
            'solve_p99_ms': float(np.percentile(ts, 99) * 1e3),
            'solve_p99_ok_ms': float(np.percentile(ts[oks], 99) * 1e3) if oks.any()
            else float('nan'),
            'over_budget': float((ts > p.dt).mean()),
            'dt_ms': p.dt * 1e3}


def main(argv=None):
    ap = study_io.parser(__doc__)
    args = ap.parse_args(argv)
    out = study_io.out_dir(args)
    maze = MAZES['M1' if args.quick else 'M2']
    seeds = 1 if args.quick else 5
    t0 = time.time()
    rows = []
    for factor, value, term, p in variants(StudyParams(), args.quick):
        rows.append(run_setting(factor, value, term, p, maze, seeds))
        print(rows[-1], flush=True)
    study_io.write_csv(out / 'exp5_tuning.csv', rows)
    plot(rows, out / 'exp5_tuning.png')
    print(f'{time.time() - t0:.0f}s')
    return rows


def plot(rows, path):
    study_io.style()
    fig, axs = plt.subplots(1, 3, figsize=(12.5, 4.0))
    titles = {'N': 'Horizon N (dt = 20 ms)', 'dt': 'Sample time dt (N dt = 0.4 s)',
              'q_pos': r'Position weight $q_{pos}$ ($r = 10$)'}
    for ax, factor in zip(axs, ('N', 'dt', 'q_pos')):
        fr = [r for r in rows if r['factor'] == factor]
        terms = ('cost', 'none') if factor == 'N' else ('cost',)
        vals = sorted({r['value'] for r in fr})
        x = np.arange(len(vals))
        w = 0.8 / len(terms)
        t = ax.twinx()
        t.spines['right'].set_visible(True)
        for j, term in enumerate(terms):
            rs = [next(r for r in fr if r['value'] == v and r['terminal'] == term)
                  for v in vals]
            xs = x + (j - (len(terms) - 1) / 2) * w
            col = BLUE if term == 'cost' else GREY
            ax.bar(xs, [r['success'] for r in rs], w * 0.9, color=col, alpha=0.35)
            for xi, r in zip(xs, rs):       # time to goal written on the bar
                ax.text(xi, 0.5 if term == 'cost' else 0.35,
                        'no goal' if np.isnan(r['t_goal']) else f"{r['t_goal']:.1f} s",
                        ha='center', fontsize=7, color=study_io.INK)
            if factor == 'q_pos':
                continue
            t.plot(xs, [r['solve_p99_ms'] for r in rs], 's--', c=ORANGE if term == 'cost'
                   else '#7a4a12', label=f'p99 solve [ms], terminal {term}')
        ax.set_ylim(0, 1.05)
        ax.set_ylabel('success (route kept)')
        ax.set_xticks(x, [f'{v:.3g}' if factor != 'dt' else f'1/{1 / v:.0f}' for v in vals])
        ax.set_title(titles[factor])
        if factor == 'q_pos':
            t.set_axis_off()
            continue
        dts = [next(r for r in fr if r['value'] == v)['dt'] * 1e3 for v in vals]
        t.plot(x, dts, '-', c=study_io.INK2, lw=1.2, label='dt (budget) [ms]')
        t.set_yscale('log')
        t.set_ylabel('ms')
        t.legend(frameon=False, fontsize=7, loc='lower right')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    main()
