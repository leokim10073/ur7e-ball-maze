import math

import numpy as np
from study_helpers import load

e6t = load('exp6_trials')
e6 = e6t.e6


def test_disturbance_matches_the_archived_draw():
    rng = np.random.default_rng(1003)
    ks, bias, c = rng.uniform(0.9, 1.1), rng.uniform(-0.005, 0.005, 2), rng.uniform(0.0, 0.8)
    d = e6.disturbance(3)
    assert (d['k_scale'], d['bias_x'], d['bias_y'], d['c']) == (ks, bias[0], bias[1], c)


def test_trial_row_of_a_run():
    r = e6t.trial('M1', 'mpc_soft', 0)
    assert tuple(r) == e6t.TRIAL_KEYS
    assert r['status'] == 'ran' and r['reached'] == 1 and r['success'] == 1
    assert r['k_scale'] == e6.disturbance(0)['k_scale']


def test_failed_run_is_kept():                       # Review Focus 1
    r = e6t.trial('M1', 'mpc_soft', 0, T=1.0)        # 1 s is too short to reach the goal
    assert r['status'] == 'ran' and r['reached'] == 0 and r['success'] == 0
    assert math.isnan(r['t_reach']) and r['max_out_mm'] >= 0.0


def test_refused_design_is_marked():                 # Review Focus 2
    r = e6t.trial('M3', 'tube_soft', 0)
    assert r['status'] == 'refused' and math.isnan(r['reached']) and math.isnan(r['contacts'])
    s = e6t.summarize([r], 1)[0]
    assert s['n_ran'] == 0 and s['n_reached'] == 0


def _row(law, seed, t):
    return dict(maze='M1', law=law, seed=seed, status='ran', reached=float(not math.isnan(t)),
                success=1.0, t_reach=t, contacts=0.0, max_out_mm=0.0)


def test_paired_diff_pairs_on_seeds():               # Review Focus 4
    rows = [_row('mpc_soft', s, 8.0) for s in range(4)]
    rows += [_row('lqr', 0, 9.0), _row('lqr', 1, 9.0), _row('lqr', 2, math.nan), _row('lqr', 3, 9.0)]
    d = {r['metric']: r for r in e6t.paired_diff(rows, 4, n_boot=200)}
    assert d['t_reach']['n_pairs'] == 3
    assert d['t_reach']['diff_mean'] == 1.0 and d['t_reach']['ci_lo'] == 1.0 == d['t_reach']['ci_hi']


def test_paired_diff_with_no_pairs_is_nan():         # Review Focus 4
    rows = [_row('mpc_soft', 0, 8.0), _row('lqr', 0, math.nan)]
    d = {r['metric']: r for r in e6t.paired_diff(rows, 1, n_boot=50)}
    assert d['t_reach']['n_pairs'] == 0 and math.isnan(d['t_reach']['diff_mean'])


def test_quick_run_writes_the_four_files(tmp_path):
    e6t.main(['--quick', '--out', str(tmp_path)])
    for f in ('exp6_trials.csv', 'exp6_trial_summary.csv', 'exp6_paired_diff.csv',
              'exp6_solve_times.csv'):
        assert (tmp_path / f).exists()


def test_prebuild_twin_builds_the_exact_solver_before_the_run():   # final review, Important 1
    from maze_control.study.model import StudyParams
    for name in ('mpc_soft', 'offset_free', 'tube_soft'):
        law = e6.make_law(name, StudyParams())
        mpcs = e6t.prebuild_twin(law)
        assert mpcs and all(m._twin is not None for m in mpcs)


def test_std_of_a_single_value_is_nan():                           # final review, Minor 5
    assert math.isnan(e6t._mean_std([3.0])[1])
