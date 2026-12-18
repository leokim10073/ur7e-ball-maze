#!/usr/bin/env python3
"""Design question 3: offset-free MPC against a board tilt bias.

Task: hold the point (0, 0) for 8 s from (-0.03, 0) in a corridor of +-0.05, on
plants with a board bias b (rad) and, once, viscous loss c, for the nominal MPC
and the offset-free MPC. Plus M2 with b = 0.01, where both laws retry an
unconverged OSQP solve on the exact solver (retry_exact) and the rows carry
max_out_mm, n_infeasible and n_solver_fail (nan in the hold rows). In the M2 rows
t_goal is the time the goal is reached (route kept or not; see max_out_mm).

    python3 scripts/study/exp3_offset_free.py [--quick] [--out DIR]
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402  (also puts the package on sys.path)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from maze_control.study.mazes import MAZES, Maze  # noqa: E402
from maze_control.study.model import K_BALL, StudyParams  # noqa: E402
from maze_control.study.mpc import StudyMPC  # noqa: E402
from maze_control.study.offset_free import OffsetFreeMPC  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import Route, metrics, run_maze  # noqa: E402

T_HOLD = 8.0
START = (-0.03, 0.0)
HOLD = Maze('hold', np.zeros((1, 2)), 0.05, T_HOLD)
LAWS = (('nominal', StudyMPC), ('offset_free', OffsetFreeMPC))
COLORS = {'nominal': '#d9822b', 'offset_free': '#2a78d6'}
NAN = float('nan')


def hold_run(law, plant, p):
    """Own closed loop (no goal stop): measure, horizon reference, law, clip, step."""
    route = Route(HOLD, p)
    law.reset()
    t, px, dh = [], [], []
    for _ in range(int(round(T_HOLD / p.dt))):
        pos, vel, th = plant.measure()
        route.update(pos, vel)
        omega = np.asarray(law.step(route.horizon_ref(law.N, p.dt), pos, vel, th), float)
        lo = np.maximum(-p.omega_max, (-p.theta_max - plant.theta) / p.dt)
        hi = np.minimum(p.omega_max, (p.theta_max - plant.theta) / p.dt)
        omega = np.minimum(np.maximum(omega, lo), hi)
        t.append(plant.t)
        px.append(plant.pos[0])
        dh.append(law.last['d_hat'][0] if 'd_hat' in law.last else NAN)
        plant.step(omega, p.dt)
    return np.array(t), np.array(px), np.array(dh)


def settle_time(t, px, tol=1e-3):
    """First time after which |p_x| stays below tol (nan if it never does)."""
    bad = np.flatnonzero(np.abs(px) >= tol)
    if len(bad) == 0:
        return 0.0
    return float(t[bad[-1] + 1]) if bad[-1] + 1 < len(t) else NAN


def main(argv=None):
    args = study_io.parser(__doc__).parse_args(argv)
    out = study_io.out_dir(args)
    p = StudyParams()
    t0 = time.time()
    cases = [(b, 0.0) for b in ((0.0, 0.01) if args.quick else (0.0, 0.005, 0.01, 0.02))]
    if not args.quick:
        cases.append((0.01, 0.8))
    rows, traces = [], {}
    for b, c in cases:
        for name, cls in LAWS:
            plant = StudyPlant(c=c, bias=(b, 0.0), pos0=START)
            t, px, dh = hold_run(cls(p), plant, p)
            last = t > t[-1] - 1.0
            row = {'task': 'hold', 'bias': b, 'c': c, 'law': name,
                   'ss_err_mm': float(np.abs(px[last]).mean() * 1e3),
                   'd_hat': float(dh[-1]), 'd_true': float(K_BALL * np.sin(b)),
                   'settle_s': settle_time(t, px), 't_goal': NAN, 'contacts': NAN,
                   'max_out_mm': NAN, 'n_infeasible': NAN, 'n_solver_fail': NAN}
            rows.append(row)
            traces[(b, c, name)] = (t, px)
            print(row, flush=True)
    if not args.quick:
        maze = MAZES['M2']
        for name, cls in LAWS:
            plant = StudyPlant(bias=(0.01, 0.0), pos0=maze.start)
            m = metrics(run_maze(cls(p, retry_exact=True), plant, maze, p), maze, p)
            row = {'task': 'M2', 'bias': 0.01, 'c': 0.0, 'law': name, 'ss_err_mm': NAN,
                   'd_hat': NAN, 'd_true': float(K_BALL * np.sin(0.01)), 'settle_s': NAN,
                   't_goal': m['t_goal'], 'contacts': m['contacts'],
                   'max_out_mm': m['max_out'] * 1e3, 'n_infeasible': m['n_infeasible'],
                   'n_solver_fail': m['n_solver_fail']}
            rows.append(row)
            print(row, flush=True)
    study_io.write_csv(out / 'exp3_offset_free.csv', rows)
    plot(cases, traces, out / 'exp3_offset_free.png')
    print(f'{time.time() - t0:.0f}s')
    return rows


def plot(cases, traces, path):
    study_io.style()
    fig, axs = plt.subplots(1, len(cases), figsize=(2.9 * len(cases), 3.2),
                            sharey=True, squeeze=False)
    for ax, (b, c) in zip(axs[0], cases):
        for name, _ in LAWS:
            t, px = traces[(b, c, name)]
            ax.plot(t, px * 1e3, c=COLORS[name], label=name)
        ax.axhline(0, c=study_io.INK2, lw=0.8, ls='--')
        ax.set_title(f'b = {b} rad' + (f', c = {c}' if c else ''))
        ax.set_xlabel('t [s]')
    axs[0][0].set_ylabel('$p_x$ [mm]')
    axs[0][0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    main()
