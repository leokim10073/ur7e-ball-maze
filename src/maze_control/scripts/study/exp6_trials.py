#!/usr/bin/env python3
"""Experiment 6, one row per trial: spread and paired differences on matched seeds.

    python3 scripts/study/exp6_trials.py [--seeds 50] [--timing-seeds 20] [--quick] [--out DIR]

The laws, mazes and disturbed plant of exp6_mazes.py; seed s is the same plant
(gain scale, tilt bias, rolling loss, noise) for every law, seeds 0-19 are the ones
behind exp6_mazes.csv. Nothing of exp6_mazes.py's output is rewritten.

exp6_trials.csv         one row per (maze, law, seed): the seed's disturbance, status
                        ('ran', or 'refused' = the design was rejected before any run:
                        the tube on M3), reached (goal), success (goal and route kept),
                        t_reach [s], contacts (corridor exits), max_out_mm, retries and
                        failures. A run that never reaches the goal keeps its row.
exp6_trial_summary.csv  per (maze, law), for the first 20 seeds and for all of them:
                        counts, mean and standard deviation (ddof 1).
exp6_paired_diff.csv    law minus mpc_soft on the same seeds: mean difference and a
                        95 % interval from a bootstrap over seeds (10000 resamples);
                        only seeds where both laws have a value are paired (n_pairs).
exp6_solve_times.csv    solve times on the disturbed plant from a serial run in this
                        process (the trials above run in a pool, where timings are not
                        comparable), exact-solver retries included, the exact
                        solver built before the run: median, p99, maximum and the
                        share of solves longer than the 20 ms period.
"""
import csv
import multiprocessing as mp
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_io  # noqa: E402
import exp6_mazes as e6  # noqa: E402
import numpy as np  # noqa: E402

from maze_control.study.mazes import MAZES  # noqa: E402
from maze_control.study.model import StudyParams  # noqa: E402
from maze_control.study.mpc import EXACT_SOLVER, StudyMPC  # noqa: E402
from maze_control.study.runner import metrics, run_maze  # noqa: E402

NAN = float('nan')
TRIAL_KEYS = ('maze', 'law', 'seed', 'k_scale', 'bias_x', 'bias_y', 'c', 'status', 'reached',
              'success', 't_reach', 'contacts', 'max_out_mm', 'n_retried', 'n_infeasible',
              'n_solver_fail')
METRICS = ('t_reach', 'contacts', 'max_out_mm')
ARCHIVED = 20          # seeds 0-19: the sample of exp6_mazes.csv


def _law(name, p, maze, make):
    """The law, or None when its design refuses the maze (the tube's check)."""
    law = e6.make_law(name, p) if make is None else make(name, p, maze)
    if hasattr(law, 'check_maze'):
        try:
            law.check_maze(maze)
        except ValueError:
            return None
    return law


def trial(mname, name, s, make=None, T=None):
    """One disturbed run as a row of TRIAL_KEYS. make: (name, p, maze) -> law."""
    p, maze = StudyParams(), MAZES[mname]
    row = dict(maze=mname, law=name, seed=s, **e6.disturbance(s))
    law = _law(name, p, maze, make)
    if law is None:
        return dict(row, status='refused', **{k: NAN for k in TRIAL_KEYS[TRIAL_KEYS.index('reached'):]})
    m = metrics(run_maze(law, e6.disturbed_plant(maze, s), maze, p, T=T), maze, p)
    return dict(row, status='ran', reached=int(m['success']),
                success=int(m['success'] and m['route_kept']), t_reach=m['t_goal'],
                contacts=m['contacts'], max_out_mm=m['max_out'] * 1e3,
                n_retried=m['n_retried'], n_infeasible=m['n_infeasible'],
                n_solver_fail=m['n_solver_fail'])


def _trial_job(args):
    return trial(*args)


def _cases(trials):
    return list(dict.fromkeys((r['maze'], r['law']) for r in trials))


def _ran(trials, maze, law, n_seeds):
    return [r for r in trials if (r['maze'], r['law']) == (maze, law)
            and r['seed'] < n_seeds and r['status'] == 'ran']


def _mean_std(v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return NAN, NAN
    return float(v.mean()), float(v.std(ddof=1)) if len(v) > 1 else NAN


def summarize(trials, n_seeds):
    """Per (maze, law) over the first n_seeds seeds; refused rows are not runs."""
    out = []
    for maze, law in _cases(trials):
        rs = _ran(trials, maze, law, n_seeds)
        row = {'maze': maze, 'law': law, 'n_seeds': n_seeds, 'n_ran': len(rs),
               'n_reached': int(sum(r['reached'] for r in rs)),
               'n_success': int(sum(r['success'] for r in rs))}
        for k in METRICS + ('n_retried',):
            row[f'{k}_mean'], row[f'{k}_std'] = _mean_std([r.get(k, NAN) for r in rs])
        out.append(row)
    return out


def paired_diff(trials, n_seeds, ref='mpc_soft', n_boot=10000, seed=0):
    """law - ref on matched seeds: mean and the 2.5 / 97.5 percentiles of the mean over
    seeds resampled with replacement."""
    rng = np.random.default_rng(seed)
    out = []
    for maze, law in _cases(trials):
        if law == ref:
            continue
        a = {r['seed']: r for r in _ran(trials, maze, law, n_seeds)}
        b = {r['seed']: r for r in _ran(trials, maze, ref, n_seeds)}
        for k in METRICS:
            d = np.array([a[s][k] - b[s][k] for s in sorted(set(a) & set(b))], float)
            d = d[np.isfinite(d)]
            row = {'maze': maze, 'law': law, 'ref': ref, 'n_seeds': n_seeds, 'metric': k,
                   'n_pairs': len(d), 'diff_mean': NAN, 'ci_lo': NAN, 'ci_hi': NAN}
            if len(d):
                means = d[rng.integers(0, len(d), (n_boot, len(d)))].mean(axis=1)
                lo, hi = np.percentile(means, [2.5, 97.5])
                row.update(diff_mean=float(d.mean()), ci_lo=float(lo), ci_hi=float(hi))
            out.append(row)
    return out


def prebuild_twin(law):
    """Build the exact-solver twin of every StudyMPC inside the law now, so its
    construction (about 40 ms, once per run, on the first retry) is not timed as a
    solve. Returns those StudyMPC objects."""
    mpcs = [m for m in (law, getattr(law, 'mpc', None))
            if isinstance(m, StudyMPC) and m.retry_exact]
    for m in mpcs:
        if m._twin is None:
            m._twin = StudyMPC(m.p, solver=EXACT_SOLVER, **m._twin_cfg)
    return mpcs


def _timed_law(name, p):
    """A law whose reset (run_maze calls it first; it drops the twin) rebuilds the twin."""
    law = e6.make_law(name, p)
    reset = law.reset

    def reset_and_prebuild():
        reset()
        prebuild_twin(law)
    law.reset = reset_and_prebuild
    return law


def solve_times(mazes, laws, seeds):
    """Serial disturbed runs: the solve times of every step of every seed, pooled (the
    0.5 s after the goal and each run's cold first solve included). The exact-solver
    twin is built before each run; a twin dropped after a failed exact solve is rebuilt
    inside the timed call, as in every other run."""
    p, out = StudyParams(), []
    for mname in mazes:
        maze = MAZES[mname]
        for name in laws:
            if name in e6.BASELINES or _law(name, p, maze, None) is None:
                continue
            ts, retried = [], 0
            for s in range(seeds):
                log = run_maze(_timed_law(name, p), e6.disturbed_plant(maze, s), maze, p)
                ts.append(np.asarray(log['t_solve'], float))
                retried += int(np.sum(log['retried']))
            t = np.concatenate(ts) * 1e3
            out.append({'maze': mname, 'law': name, 'seeds': seeds, 'n_solves': len(t),
                        'median_ms': float(np.median(t)), 'p99_ms': float(np.percentile(t, 99)),
                        'max_ms': float(t.max()), 'over_dt': float(np.mean(t > p.dt * 1e3)),
                        'n_retried': retried})
            print(out[-1], flush=True)
    return out


def check_archived(trials, path):
    """The 20-seed means against the disturbed rows of exp6_mazes.csv."""
    if not path.exists():
        return None
    with open(path) as f:
        old = {(r['maze'], r['law']): r for r in csv.DictReader(f) if r['plant'] == 'disturbed'}
    bad = []
    for maze, law in _cases(trials):
        rs, o = _ran(trials, maze, law, ARCHIVED), old.get((maze, law))
        if o is None or not rs or len(rs) < ARCHIVED:
            continue
        new = {'success': np.mean([r['success'] for r in rs]),
               'reached': np.mean([r['reached'] for r in rs]),
               't_reach': _mean_std([r['t_reach'] for r in rs])[0],
               'contacts': np.mean([r['contacts'] for r in rs]),
               'max_out_mm': np.mean([r['max_out_mm'] for r in rs]),
               'n_retried': np.mean([r['n_retried'] for r in rs])}
        for k, v in new.items():
            if not np.isclose(v, float(o[k]), rtol=0, atol=1e-9, equal_nan=True):
                bad.append((maze, law, k, float(o[k]), float(v)))
    return bad


def main(argv=None):
    ap = study_io.parser(__doc__)
    ap.add_argument('--seeds', type=int, default=50)
    ap.add_argument('--timing-seeds', type=int, default=20)
    args = ap.parse_args(argv)
    out = study_io.out_dir(args)
    t0 = time.time()
    mazes = ('M1',) if args.quick else ('M1', 'M2', 'M3')
    laws = ('lqr', 'mpc_soft') if args.quick else e6.LAWS
    seeds = 2 if args.quick else args.seeds
    jobs = [(m, n, s) for m in mazes for n in laws for s in range(seeds)]
    if args.quick:
        trials = [_trial_job(j) for j in jobs]
    else:
        with mp.get_context('spawn').Pool(initializer=e6._quiet_worker) as pool:
            trials = pool.map(_trial_job, jobs)
    sizes = sorted({min(ARCHIVED, seeds), seeds})
    study_io.write_csv(out / 'exp6_trials.csv', trials)
    study_io.write_csv(out / 'exp6_trial_summary.csv',
                       [r for n in sizes for r in summarize(trials, n)])
    study_io.write_csv(out / 'exp6_paired_diff.csv',
                       [r for n in sizes for r in paired_diff(trials, n)])
    print(f'trials {time.time() - t0:.0f}s', flush=True)
    study_io.write_csv(out / 'exp6_solve_times.csv',
                       solve_times(mazes, laws, 1 if args.quick else args.timing_seeds))
    if not args.quick:
        bad = check_archived(trials, study_io.REPO / 'docs/c231a/results/exp6_mazes.csv')
        if bad:
            print('archived exp6 NOT reproduced (maze, law, key, archived, now):')
            for b in bad:
                print(' ', b)
        elif bad is not None:
            print('archived exp6 reproduced')
    print(f'{time.time() - t0:.0f}s')
    return trials


if __name__ == '__main__':
    main()
