#!/usr/bin/env python3
"""Experiment 8: hard vs. soft corridor with and without the terminal cost, on the mazes.

Experiment 2 compares the corridors with terminal='none' only; this one repeats its
closed loops with terminal='none' and terminal='cost' (V_f = x'Px, P from the DARE).

Part A, per terminal setting: states of the nominal M3 closed loop of the hard MPC
with that terminal setting where a corridor constraint is active (every 5th step, as
in exp2); lam_max is the largest corridor multiplier of the fresh hard solves there,
n_states the number of states it is taken over. max_slack_2 / max_du_2 are the
largest slack and the largest change of the first input of the l1-penalised soft QP
(rho_quad = 0) re-solved on those states at rho_lin = 2 lam_max. A terminal setting
with no active state has lam_max = NaN and its soft variants are not run (NaN rows).

Part B: closed loops on M1-M3, nominal and disturbed plant (the plants of exp2: 10
seeds, k_scale in [0.9, 1.1], noise_pos = 3e-4 m, noise_vel = 3e-3 m/s), of hard,
soft_2 (rho_lin = 2 lam_max of that terminal setting, rho_quad = 0) and soft_0.1,
each with terminal 'none' and 'cost'. Columns as exp2_closed_loop.csv (means over
the runs) plus `terminal`; the terminal='none' rows repeat exp2's Part B.

    python3 scripts/study/exp8_corridor_terminal.py [--quick] [--out DIR]
"""
import os
import sys
import time
from dataclasses import replace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import exp2_soft_hard as exp2  # noqa: E402  (Recorder, plants, VARIANTS, LAM_TOL)
from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.mpc import StudyMPC  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import metrics, run_maze  # noqa: E402

TERMINALS = ('none', 'cost')
COLORS = {'none': '#2a78d6', 'cost': '#7b4fc9'}
KEYS = ('success', 't_goal', 'contacts', 'max_out', 'n_infeasible', 'n_solver_fail')
NAN = float('nan')


def make_law(p, terminal, factor, lam_max):
    if factor is None:
        return StudyMPC(p, corridor='hard', terminal=terminal, retry_exact=True)
    return StudyMPC(replace(p, rho_lin=factor * lam_max, rho_quad=0.0), corridor='soft',
                    terminal=terminal, retry_exact=True)


def measure_lam(p, terminal, maze_name='M3'):
    """lam_max over the active-corridor states of the nominal hard closed loop."""
    maze = MAZES[maze_name]
    rec = exp2.Recorder(make_law(p, terminal, None, None))
    run_maze(rec, StudyPlant(pos0=maze.start), maze, p)
    hard = make_law(p, terminal, None, None)
    sols = [(x0, ref, hard.solve(x0, ref)) for x0, ref in rec.states]
    sols = [s for s in sols if s[2].ok and s[2].lam.max() > exp2.LAM_TOL]
    row = {'terminal': terminal, 'maze': maze_name, 'lam_max': NAN, 'n_states': len(sols),
           'max_slack_2': NAN, 'max_du_2': NAN}
    if sols:
        lam_max = float(max(s[2].lam.max() for s in sols))
        soft = make_law(p, terminal, 2.0, lam_max)
        slack, du = 0.0, 0.0
        for x0, ref, ph in sols:
            ps = soft.solve(x0, ref)
            if not ps.ok:
                raise RuntimeError(f'soft re-solve failed ({terminal}): {ps.status!r}')
            slack = max(slack, float(ps.S.max()))
            du = max(du, float(np.abs(ps.U[:, 0] - ph.U[:, 0]).max()))
        row.update(lam_max=lam_max, max_slack_2=slack, max_du_2=du)
    return row


def closed_loop(p, lam, mazes, seeds):
    rows = []
    for name in mazes:
        maze = MAZES[name]
        for terminal in TERMINALS:
            for variant, factor in exp2.VARIANTS:
                row0 = {'maze': name, 'terminal': terminal, 'variant': variant}
                if factor is not None and not np.isfinite(lam[terminal]):
                    for pname in ('nominal', 'disturbed'):
                        rows.append(dict(row0, plant=pname, **{k: NAN for k in KEYS}))
                    continue
                law = make_law(p, terminal, factor, lam[terminal])
                for pname, pls in exp2.plants(maze, seeds):
                    ms = [metrics(run_maze(law, pl, maze, p), maze, p) for pl in pls]
                    row = dict(row0, plant=pname)
                    for key in KEYS:
                        v = np.array([m[key] for m in ms], float)
                        v = v[np.isfinite(v)]
                        row[key] = float(v.mean()) if len(v) else NAN
                    rows.append(row)
                    print(row, flush=True)
    return rows


def main(argv=None):
    args = study_io.parser(__doc__).parse_args(argv)
    out = study_io.out_dir(args)
    p = StudyParams()
    t0 = time.time()
    lam_rows = [measure_lam(p, t) for t in TERMINALS]
    for r in lam_rows:
        print(r, flush=True)
    lam = {r['terminal']: r['lam_max'] for r in lam_rows}
    # --quick: M3 on the nominal plant carries the finding; one disturbed seed
    cl = closed_loop(p, lam, ('M3',) if args.quick else ('M1', 'M2', 'M3'),
                     1 if args.quick else 10)
    study_io.write_csv(out / 'exp8_lam_max.csv', lam_rows)
    study_io.write_csv(out / 'exp8_corridor_terminal.csv', cl)
    plot(cl, out / 'exp8_corridor_terminal.png')
    print(f'{time.time() - t0:.0f}s')
    return {'lam': lam_rows, 'closed_loop': cl}


def plot(cl, path):
    """Rows: infeasible steps, contacts; columns: nominal, disturbed plant. One pair of
    bars (terminal none / cost) per maze and variant."""
    study_io.style()
    by = {(r['maze'], r['variant'], r['terminal'], r['plant']): r for r in cl}
    groups = list(dict.fromkeys((r['maze'], r['variant']) for r in cl))
    x = np.arange(len(groups))
    fig, axs = plt.subplots(2, 2, figsize=(10.5, 5.6), sharex=True, squeeze=False)
    for i, (key, label) in enumerate((('n_infeasible', 'infeasible steps (mean per run)'),
                                      ('contacts', 'wall contacts (mean per run)'))):
        for j, pname in enumerate(('nominal', 'disturbed')):
            ax = axs[i][j]
            for off, terminal in ((-0.2, 'none'), (0.2, 'cost')):
                vals = np.array([by[(m, v, terminal, pname)][key] for m, v in groups])
                ax.bar(x + off, np.nan_to_num(vals), 0.4, color=COLORS[terminal],
                       label=f"terminal = '{terminal}'")
                for xi in x[~np.isfinite(vals)]:
                    ax.plot([xi + off], [0.02], 'x', c=study_io.INK2, ms=6,
                            transform=ax.get_xaxis_transform(), clip_on=False)
            ax.set_ylim(0, max(1.0, ax.get_ylim()[1]))      # an all-zero panel keeps 0..1
            if j == 0:
                ax.set_ylabel(label)
            if i == 0:
                ax.set_title(f'{pname.capitalize()} plant')
    for ax in axs[1]:
        ax.set_xticks(x, [f'{m}\n{v}' for m, v in groups], fontsize=7)
    axs[0][0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    main()
