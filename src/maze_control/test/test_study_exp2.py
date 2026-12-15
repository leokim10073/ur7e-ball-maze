from study_helpers import load


def test_exp2_quick(tmp_path):
    out = load('exp2_soft_hard').main(['--quick', '--out', str(tmp_path)])
    for f in ('exp2_penalty.csv', 'exp2_closed_loop.csv', 'exp2_soft_hard.png'):
        assert (tmp_path / f).exists()
    assert out['lam_max'] > 0.0
    pen = {r['f']: r for r in out['penalty']}
    # finding: exact penalty. Above the largest multiplier the soft QP is the hard QP.
    assert pen[1.1]['max_slack'] < 1e-5 and pen[10.0]['max_slack'] < 1e-5
    assert pen[1.1]['max_du'] < 1e-3
    assert pen[0.3]['max_slack'] > 1e-5            # below it the slack is used
    cl = {(r['maze'], r['variant'], r['plant']): r for r in out['closed_loop']}
    assert cl[('M1', 'soft_2', 'nominal')]['n_infeasible'] == 0
    assert set(r['variant'] for r in out['closed_loop']) == {'hard', 'soft_2', 'soft_0.1'}
    assert all(r['n_infeasible'] == 0 for r in out['closed_loop'] if r['variant'] != 'hard')
