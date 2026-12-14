from study_helpers import load


def test_exp3_quick(tmp_path):
    rows = load('exp3_offset_free').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp3_offset_free.csv').exists()
    by = {(r['bias'], r['law']): r for r in rows}
    assert by[(0.0, 'nominal')]['ss_err_mm'] < 0.2 and by[(0.0, 'offset_free')]['ss_err_mm'] < 0.2
    # finding: a modeled bias leaves a steady-state error that the offset-free design removes
    assert by[(0.01, 'nominal')]['ss_err_mm'] > 1.0
    assert by[(0.01, 'offset_free')]['ss_err_mm'] < 0.2
    assert abs(by[(0.01, 'offset_free')]['d_hat'] / by[(0.01, 'offset_free')]['d_true'] - 1) < 0.05
