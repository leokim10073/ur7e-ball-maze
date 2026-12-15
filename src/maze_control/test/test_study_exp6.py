from study_helpers import load


def test_exp6_quick(tmp_path):
    rows = load('exp6_mazes').main(['--quick', '--out', str(tmp_path)])
    for f in ('exp6_mazes.csv', 'exp6_mazes.png', 'exp6_trajectories.png'):
        assert (tmp_path / f).exists()
    by = {(r['maze'], r['law'], r['plant']): r for r in rows}
    assert by[('M1', 'mpc_soft', 'nominal')]['success'] == 1.0
    # the baselines do not see the corridors: they may not leave them less than the MPC
    assert by[('M1', 'lqr', 'nominal')]['max_out_mm'] >= by[('M1', 'mpc_soft', 'nominal')]['max_out_mm']
