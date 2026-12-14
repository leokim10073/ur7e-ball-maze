from study_helpers import load


def test_exp9_quick(tmp_path):
    e9 = load('exp9_baselines')
    rows = e9.main(['--quick', '--out', str(tmp_path)])
    for f in ('exp9_trials.csv', 'exp9_trial_summary.csv', 'exp9_paired_diff.csv',
              'exp9_trajectories.png'):
        assert (tmp_path / f).exists()
    assert {r['law'] for r in rows} == {'pid_106', 'lqr_106', 'mpc_soft', 'offset_free'}
    import csv
    with open(tmp_path / 'exp9_paired_diff.csv') as f:
        assert {r['ref'] for r in csv.DictReader(f)} == {'mpc_soft', 'offset_free'}
