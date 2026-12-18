import numpy as np

from study_helpers import load


def test_exp8_quick(tmp_path):
    out = load('exp8_corridor_terminal').main(['--quick', '--out', str(tmp_path)])
    for f in ('exp8_lam_max.csv', 'exp8_corridor_terminal.csv', 'exp8_corridor_terminal.png'):
        assert (tmp_path / f).exists()
    lam = {r['terminal']: r for r in out['lam']}
    assert set(lam) == {'none', 'cost'}
    # the terminal='none' multiplier is exp2's (about 1844); with the terminal cost
    # it is several times larger
    assert np.isclose(lam['none']['lam_max'], 1843.95, rtol=1e-3)
    assert lam['cost']['lam_max'] > 3.0 * lam['none']['lam_max']
    for r in out['lam']:
        assert r['n_states'] > 0
        assert r['max_slack_2'] < 1e-5 and r['max_du_2'] < 1e-3     # exact at 2 lam_max
    cl = {(r['maze'], r['terminal'], r['variant'], r['plant']): r for r in out['closed_loop']}
    assert set(k[1] for k in cl) == {'none', 'cost'}
    assert set(k[2] for k in cl) == {'hard', 'soft_2', 'soft_0.1'}
    # finding: the terminal cost does not remove the hard corridor's infeasible
    # steps on nominal M3 (22 without it, more with it)
    none = cl[('M3', 'none', 'hard', 'nominal')]['n_infeasible']
    cost = cl[('M3', 'cost', 'hard', 'nominal')]['n_infeasible']
    assert none == 22
    assert cost > none
    # the soft corridor has no infeasible step with either terminal setting
    assert all(r['n_infeasible'] == 0 for r in out['closed_loop'] if r['variant'] != 'hard')
    assert all(r['success'] == 1.0 for r in out['closed_loop'])
