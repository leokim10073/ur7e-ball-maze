#!/usr/bin/env python3
"""Design question 2: soft vs. hard corridors and the exact penalty.

Part A: states from the hard MPC's own closed loops on M1-M3 (nominal plant) where a
corridor constraint is active; the largest multiplier lam_max of the hard QP
there is the threshold above which an l1-penalised soft QP (rho_quad = 0)
reproduces the hard QP. The same states are re-solved soft for rho_lin = f *
lam_max; exp2_penalty.csv carries n_states, the number of states lam_max is
taken over (states collected from the closed loops whose fresh hard solve is
feasible with an active corridor constraint). Part B: closed loops of hard,
soft (2 lam_max) and soft (0.1 lam_max) on the three mazes, nominal and
disturbed plant.

    python3 scripts/study/exp2_soft_hard.py [--quick] [--out DIR]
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

FS = (0.1, 0.3, 0.6, 0.9, 1.1, 2.0, 10.0)
VARIANTS = (('hard', None), ('soft_2', 2.0), ('soft_0.1', 0.1))
COLORS = {'contacts': '#2a78d6', 'n_infeasible': '#d9822b', 'n_solver_fail': '#9a9893'}
LABELS = {'contacts': 'wall contacts', 'n_infeasible': 'infeasible steps',
          'n_solver_fail': 'solver failures (not infeasible)'}
EVERY = 5               # Part A keeps every 5th closed-loop step
LAM_TOL = 1e-6          # a corridor constraint is active above this multiplier


class Recorder:
    """Law wrapper: runs the hard MPC and keeps (state, ref) of every EVERY-th
    step whose plan is feasible with an active corridor constraint."""

    def __init__(self, mpc):
        self.mpc, self.N, self.i, self.states = mpc, mpc.N, 0, []

    @property
    def last(self):
        return self.mpc.last

    def reset(self):
        self.mpc.reset()
        self.i, self.states = 0, []

    def step(self, ref, pos, vel, theta):
        u = self.mpc.step(ref, pos, vel, theta)
        if self.i % EVERY == 0 and self.mpc.last['ok'] and self.mpc._plan.lam.max() > LAM_TOL:
            self.states.append((np.array([pos[0], vel[0], theta[0],
                                          pos[1], vel[1], theta[1]]), ref))
        self.i += 1
        return u


def collect_states(p, mazes):
    states = []
    for name in mazes:
        maze = MAZES[name]
        rec = Recorder(StudyMPC(p, corridor='hard', retry_exact=True))
        run_maze(rec, StudyPlant(pos0=maze.start), maze, p)
        print(f'{name}: {len(rec.states)} active states')
        states += rec.states
    return states


def penalty_scan(p, states, fs):
    """Hard solves of the states (fresh, no warm start) and their soft re-solves."""
    hard = StudyMPC(p, corridor='hard', retry_exact=True)
    sols = [(x0, ref, hard.solve(x0, ref)) for x0, ref in states]
    sols = [s for s in sols if s[2].ok and s[2].lam.max() > LAM_TOL]
    if not sols:
        raise RuntimeError(f'Part A has no state with an active corridor constraint '
                           f'({len(states)} collected from the hard closed loop)')
    lam_max = max(s[2].lam.max() for s in sols)
    rows = []
    for f in fs:
        soft = StudyMPC(replace(p, rho_lin=f * lam_max, rho_quad=0.0), corridor='soft',
                        retry_exact=True)
        slack, du = 0.0, 0.0
        for x0, ref, ph in sols:
            ps = soft.solve(x0, ref)
            if not ps.ok:
                raise RuntimeError(f'soft re-solve failed at f = {f}: {ps.status!r}')
            slack = max(slack, float(ps.S.max()))
            du = max(du, float(np.abs(ps.U[:, 0] - ph.U[:, 0]).max()))
        rows.append({'f': f, 'rho_lin': f * lam_max, 'max_slack': slack, 'max_du': du,
                     'n_states': len(sols)})
    return float(lam_max), rows, len(sols)


def make_law(p, variant, factor, lam_max):
    if factor is None:
        return StudyMPC(p, corridor='hard', retry_exact=True)
    return StudyMPC(replace(p, rho_lin=factor * lam_max, rho_quad=0.0), corridor='soft',
                    retry_exact=True)


def plants(maze, seeds):
    yield 'nominal', [StudyPlant(pos0=maze.start)]
    out = []
    for s in range(seeds):
        ks = np.random.default_rng(1000 + s).uniform(0.9, 1.1)
        out.append(StudyPlant(k_scale=ks, noise_pos=3e-4, noise_vel=3e-3, seed=s,
                              pos0=maze.start))
    yield 'disturbed', out


def closed_loop(p, lam_max, mazes, seeds):
    rows = []
    for name in mazes:
        maze = MAZES[name]
        for variant, factor in VARIANTS:
            law = make_law(p, variant, factor, lam_max)
            for pname, pls in plants(maze, seeds):
                ms = [metrics(run_maze(law, pl, maze, p), maze, p) for pl in pls]
                row = {'maze': name, 'variant': variant, 'plant': pname}
                for key in ('success', 't_goal', 'contacts', 'max_out', 'n_infeasible',
                            'n_solver_fail'):
                    v = np.array([m[key] for m in ms], float)
                    v = v[np.isfinite(v)]
                    row[key] = float(v.mean()) if len(v) else float('nan')
                rows.append(row)
                print(row, flush=True)
    return rows


def main(argv=None):
    ap = study_io.parser(__doc__)
    args = ap.parse_args(argv)
    out = study_io.out_dir(args)
    p = StudyParams()
    t0 = time.time()
    # M1 and M2 never activate a corridor constraint under the hard MPC; --quick keeps M3 only
    states = collect_states(p, ('M3',) if args.quick else ('M1', 'M2', 'M3'))
    fs = (0.3, 1.1, 10.0) if args.quick else FS
    lam_max, penalty, n_states = penalty_scan(p, states, fs)
    print(f'{n_states} active states, lam_max = {lam_max:.4g}, {time.time() - t0:.0f}s')
    for r in penalty:
        print(r, flush=True)
    cl = closed_loop(p, lam_max, ('M1',) if args.quick else ('M1', 'M2', 'M3'),
                     2 if args.quick else 10)
    study_io.write_csv(out / 'exp2_penalty.csv', penalty)
    study_io.write_csv(out / 'exp2_closed_loop.csv', cl)
    plot(penalty, cl, out / 'exp2_soft_hard.png')
    print(f'{time.time() - t0:.0f}s')
    return {'lam_max': lam_max, 'penalty': penalty, 'closed_loop': cl}


def plot(penalty, cl, path):
    study_io.style()
    fig, (a, b) = plt.subplots(1, 2, figsize=(10.5, 3.9), gridspec_kw={'width_ratios': [1, 1.5]})
    f = [r['f'] for r in penalty]
    a.semilogx(f, [r['max_slack'] * 1e3 for r in penalty], 'o-', c=COLORS['contacts'])
    a.axvline(1.0, c=study_io.INK2, lw=1, ls='--')
    a.set_xlabel(r'$\rho_{lin}\,/\,\lambda_{max}$')
    a.set_ylabel('largest slack [mm]')
    a.set_title('Exact penalty')
    dist = [r for r in cl if r['plant'] == 'disturbed']
    labels = [f"{r['maze']}\n{r['variant']}" for r in dist]
    x = np.arange(len(dist))
    for off, key in ((-0.27, 'contacts'), (0.0, 'n_infeasible'), (0.27, 'n_solver_fail')):
        b.bar(x + off, [r[key] for r in dist], 0.27, color=COLORS[key], label=LABELS[key])
    b.set_xticks(x, labels, fontsize=7)
    b.set_ylabel('mean per run')
    b.set_title('Disturbed plant')
    b.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    main()
