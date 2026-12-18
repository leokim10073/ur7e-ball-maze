from study_helpers import load


def test_exp5_quick(tmp_path):
    rows = load('exp5_tuning').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp5_tuning.csv').exists() and (tmp_path / 'exp5_tuning.png').exists()
    by = {(r['factor'], r['value']): r for r in rows if r['terminal'] == 'cost'}
    assert {('N', 5), ('N', 20)} <= set(by)
    assert {r['terminal'] for r in rows if r['factor'] == 'N'} == {'cost', 'none'}
    for r in rows:
        assert 0.0 <= r['success'] <= 1.0 and 0.0 <= r['over_budget'] <= 1.0
        assert r['solve_p99_ms'] >= r['solve_med_ms'] > 0.0
    assert by[('N', 20)]['solve_med_ms'] > by[('N', 5)]['solve_med_ms']   # a larger QP costs more
