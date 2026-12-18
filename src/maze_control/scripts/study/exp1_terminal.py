#!/usr/bin/env python3
"""Design question 1: terminal ingredients, recursive feasibility and convergence.

Regulation to the origin inside the box |p| <= 10 mm, one axis moving (y at
rest), hard corridor, nominal plant. A grid of initial states (p0, v0, theta0
= 0) is scanned for terminal = none / cost / set and horizons N; every start
runs for T_SIM seconds or until a solve fails.

A run has converged when, over the whole last second of the run, |p| < 1 mm,
|v| < 5 mm/s and |theta| < 2e-3 rad on the moving axis (judged over the last
second only; a run is never stopped early). CSV columns per (N, terminal): feasible0 (share
of the grid feasible at t = 0), converged (share of the grid converged within
T_SIM), stays_feasible (share of the grid whose every step was feasible to the
end of its run), lost_feasibility (count: feasible at t = 0, a later step
failed), slow (count: feasible throughout but not converged within T_SIM),
solver_retries (plans from the exact-solver retry), unexplained (failed steps
not certified infeasible).

    python3 scripts/study/exp1_terminal.py [--quick] [--out DIR]
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
from study_io import INK  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from maze_control.mpc.mpc_law import HorizonRef  # noqa: E402
from maze_control.study.invariant import terminal_set  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.mpc import StudyMPC, _certified_infeasible  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402

HALF = 0.010
T_SIM = 20.0
T_HOLD = 1.0                 # convergence must hold over this last stretch
P_TOL, V_TOL, TH_TOL = 1e-3, 5e-3, 2e-3
VARIANTS = ('none', 'cost', 'set')
COLORS = {'none': '#c9c8c3', 'cost': '#2a78d6', 'set': '#1baf7a'}


def run_cell(law, p, p0, v0, n_steps, counts):
    """Closed loop from (p0, v0): returns (feasible0, converged, lost, slow,
    status of the failed solve). ``counts`` = [retried plans, failures not
    explained by infeasibility]; the law retries unconverged solves with the
    exact solver. The run goes to the end of ``n_steps`` unless a solve fails;
    it has converged when the tolerance test holds on every sample of its last
    T_HOLD seconds (the final state included)."""
    N = p.N
    ref = HorizonRef(np.zeros((2, N)), np.zeros((2, N)),
                     np.full((2, N), -HALF), np.full((2, N), HALF))
    plant = StudyPlant(pos0=(p0, 0.0), vel0=(v0, 0.0))
    law.reset()
    n_hold = int(round(T_HOLD / p.dt)) + 1     # samples spanning T_HOLD seconds
    held, feasible0 = 0, False

    def inside():
        return (abs(plant.pos[0]) < P_TOL and abs(plant.vel[0]) < V_TOL
                and abs(plant.theta[0]) < TH_TOL)

    for i in range(n_steps):
        held = held + 1 if inside() else 0
        x0 = np.array([plant.pos[0], plant.vel[0], plant.theta[0],
                       plant.pos[1], plant.vel[1], plant.theta[1]])
        plan = law.solve(x0, ref)
        counts[0] += plan.retried
        if i == 0:
            feasible0 = plan.ok
        if not plan.ok:
            counts[1] += not _certified_infeasible(plan.status)
            return feasible0, False, feasible0, False, plan.status
        plant.step(plan.U[:, 0], p.dt)
    held = held + 1 if inside() else 0
    conv = held >= n_hold
    return feasible0, conv, False, not conv, ''


def main(argv=None):
    ap = study_io.parser(__doc__)
    args = ap.parse_args(argv)
    out = study_io.out_dir(args)
    n_grid = 7 if args.quick else 21
    Ns = (3, 10) if args.quick else (3, 5, 10, 20)
    p0s = np.linspace(-HALF, HALF, n_grid)
    v0s = np.linspace(-0.15, 0.15, n_grid)
    rows, maps = [], {}
    t_start = time.time()
    for N in Ns:
        p = StudyParams(N=N)
        tset = terminal_set(p, HALF)
        for term in VARIANTS:
            cfg = dict(corridor='hard', terminal=term,
                       terminal_set=tset if term == 'set' else None)
            law = StudyMPC(p, retry_exact=True, **cfg)
            counts = [0, 0]
            feas = np.zeros((n_grid, n_grid), bool)
            conv = np.zeros_like(feas)
            lost = np.zeros_like(feas)
            slow = np.zeros_like(feas)
            first_status = ''
            for i, p0 in enumerate(p0s):
                for j, v0 in enumerate(v0s):
                    f0, c, l, sl, st = run_cell(law, p, p0, v0, int(round(T_SIM / p.dt)),
                                                counts)
                    feas[i, j], conv[i, j], lost[i, j], slow[i, j] = f0, c, l, sl
                    if l and not first_status:
                        first_status = st
            maps[(N, term)] = (feas, conv, slow)
            rows.append({'N': N, 'terminal': term,
                         'feasible0': float(feas.mean()),
                         'converged': float(conv.mean()),
                         'stays_feasible': float((feas & ~lost).mean()),
                         'lost_feasibility': int(lost.sum()),
                         'slow': int(slow.sum()),
                         'solver_retries': counts[0], 'unexplained': counts[1]})
            print(rows[-1], first_status, f'{time.time() - t_start:.0f}s', flush=True)
    study_io.write_csv(out / 'exp1_terminal.csv', rows)
    plot(maps, Ns, p0s, v0s, out / 'exp1_terminal.png')
    return rows


def plot(maps, Ns, p0s, v0s, path):
    study_io.style()
    fig, axes = plt.subplots(1, len(Ns), figsize=(3.6 * len(Ns), 4.2), squeeze=False,
                             sharey=True)
    P0, V0 = np.meshgrid(p0s * 1e3, v0s * 1e3, indexing='ij')
    size = {'none': 90, 'cost': 45, 'set': 16}
    for ax, N in zip(axes[0], Ns):
        feas0, _, _ = maps[(N, 'none')]
        ax.scatter(P0[~feas0], V0[~feas0], marker='x', c='#9a9893', s=12,
                   label='infeasible at t = 0, terminal none')
        for term in VARIANTS:
            _, conv, _ = maps[(N, term)]
            ax.scatter(P0[conv], V0[conv], marker='s', s=size[term], c=COLORS[term],
                       label=f'converged within {T_SIM:.0f} s, terminal {term}')
        _, _, slow = maps[(N, 'none')]
        ax.scatter(P0[slow], V0[slow], marker='o', facecolors='none', edgecolors=INK,
                   s=40, label=f'feasible throughout, not converged in {T_SIM:.0f} s, '
                   'terminal none')
        ax.set_title(f'N = {N}')
        ax.set_xlabel('p0 [mm]')
    axes[0, 0].set_ylabel('v0 [mm/s]')
    h, l = axes[0, 0].get_legend_handles_labels()
    fig.legend(h, l, fontsize=8, loc='lower center', ncol=3, frameon=False)
    fig.suptitle(f'Starts converged within {T_SIM:.0f} s, hard corridor |p| <= 10 mm',
                 x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0.12, 1, 1))
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    main()
