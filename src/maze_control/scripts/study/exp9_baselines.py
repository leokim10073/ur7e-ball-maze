#!/usr/bin/env python3
"""Experiment 9: the project's tuned PID and LQR on the study mazes.

    python3 scripts/study/exp9_baselines.py [--seeds 50] [--quick] [--out DIR]

Experiment 6's baselines (pd, lqr) are the study's simplified laws: one gain on a
one-point reference, never tuned. The project has tuned ones: PidPathController with
config/pid.yaml (3 cm look-ahead, speed mode) and LqrPathController with
config/lqr.yaml (a moving reference on the speed-profile module the project's MPC
uses), both tuned on the robot and in the full MuJoCo chain (docs/c3_results.md).
Here they run on M1-M3 through maze_control/study/original.py (pid_106, lqr_106),
which changes only what the study plant requires (see its docstring), against the
soft MPC and the offset-free MPC, on the disturbed plant and seeds of exp6_trials.py.
Both project controllers compensate a constant disturbance (stall and cross-track
integrators, a rolling-loss feedforward), as the offset-free MPC does and the soft MPC
does not, and they keep their yaml's reference speeds (lower than the study's), so
time to goal is not a like-for-like outcome.

They were not retuned for the study plant or for M3's 4 mm corridor, and they do not
see the corridor: a route kept is a property of their path tracking.

exp9_trials.csv, exp9_trial_summary.csv, exp9_paired_diff.csv: as exp6_trials.py's
(paired differences are law minus mpc_soft and law minus offset_free). exp9_trajectories.png: nominal runs on
the maze maps, the simplified and the tuned baselines left, the soft MPC right.
"""
import csv
import multiprocessing as mp
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402
import exp6_mazes as e6  # noqa: E402
import exp6_trials as e6t  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.original import OriginalLqrLaw, OriginalPidLaw  # noqa: E402
from maze_control.study.plant import StudyPlant  # noqa: E402
from maze_control.study.runner import run_maze  # noqa: E402

LAWS = ('pid_106', 'lqr_106', 'mpc_soft', 'offset_free')
REFS = ('mpc_soft', 'offset_free')     # the MPC without and with disturbance estimation
e6.COLORS.update(pid_106='#0b0b0b', lqr_106='#c23b6b')
e6.BASELINES = e6.BASELINES + ('pid_106', 'lqr_106')


def make_law(name, p, maze):
    if name == 'pid_106':
        return OriginalPidLaw(p, maze)
    if name == 'lqr_106':
        return OriginalLqrLaw(p, maze)
    return e6.make_law(name, p)


def _trial_job(args):
    return e6t.trial(*args, make=make_law)


def check_mpc_soft(trials, path):
    """The mpc_soft rows against exp6_trials.csv (same seeds, same law)."""
    if not path.exists():
        return None
    with open(path) as f:
        old = {(r['maze'], int(r['seed'])): r for r in csv.DictReader(f)
               if r['law'] == 'mpc_soft'}
    keys = ('reached', 'success', 't_reach', 'contacts', 'max_out_mm')
    return [(r['maze'], r['seed']) for r in trials if r['law'] == 'mpc_soft'
            and (r['maze'], r['seed']) in old
            and any(abs(float(old[(r['maze'], r['seed'])][k]) - r[k]) > 1e-9 for k in keys)]


def main(argv=None):
    ap = study_io.parser(__doc__)
    ap.add_argument('--seeds', type=int, default=50)
    args = ap.parse_args(argv)
    out = study_io.out_dir(args)
    p, t0 = StudyParams(), time.time()
    mazes = ('M1',) if args.quick else ('M1', 'M2', 'M3')
    seeds = 2 if args.quick else args.seeds
    logs = {}
    for mname in mazes:
        maze = MAZES[mname]
        for name in ('pd', 'lqr') + LAWS:
            logs[(mname, name)] = run_maze(make_law(name, p, maze),
                                           StudyPlant(pos0=maze.start), maze, p)
    jobs = [(m, n, s) for m in mazes for n in LAWS for s in range(seeds)]
    if args.quick:
        trials = [_trial_job(j) for j in jobs]
    else:
        with mp.get_context('spawn').Pool(initializer=e6._quiet_worker) as pool:
            trials = pool.map(_trial_job, jobs)
    sizes = sorted({min(e6t.ARCHIVED, seeds), seeds})
    study_io.write_csv(out / 'exp9_trials.csv', trials)
    study_io.write_csv(out / 'exp9_trial_summary.csv',
                       [r for n in sizes for r in e6t.summarize(trials, n)])
    study_io.write_csv(out / 'exp9_paired_diff.csv',
                       [r for n in sizes for ref in REFS
                        for r in e6t.paired_diff(trials, n, ref=ref) if r['law'] not in REFS])
    e6.plot_trajectories(logs, mazes, ('pd', 'lqr') + LAWS, out / 'exp9_trajectories.png')
    if not args.quick:
        bad = check_mpc_soft(trials, study_io.REPO / 'docs/c231a/results/exp6_trials.csv')
        if bad:
            print('mpc_soft rows differ from exp6_trials:', bad)
        elif bad is not None:
            print('mpc_soft rows match exp6_trials')
    print(f'{time.time() - t0:.0f}s')
    return trials


if __name__ == '__main__':
    main()
