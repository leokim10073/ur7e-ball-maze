from study_helpers import load


def test_exp7_quick(tmp_path):
    rows = load('exp7_original').main(['--quick', '--out', str(tmp_path)])
    for f in ('exp7_original.csv', 'exp7_original.png', 'exp7_trajectories.png'):
        assert (tmp_path / f).exists()
    by = {(r['maze'], r['law'], r['plant']): r for r in rows}
    assert by[('M1', 'original', 'nominal')]['reached'] == 1.0
    assert by[('M1', 'mpc_soft', 'nominal')]['success'] == 1.0
