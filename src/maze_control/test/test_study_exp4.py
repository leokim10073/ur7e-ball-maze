from study_helpers import load


def test_exp4_quick(tmp_path):
    rows = load('exp4_tube').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp4_tube.csv').exists()
    tube = [r for r in rows if r['law'] == 'tube']
    assert {r['k_scale'] for r in tube} == {0.95, 1.0, 1.05}
    # finding: inside the modeled mismatch, and while the tightened nominal problem is
    # feasible, the tube MPC never touches a wall or goes infeasible
    for r in tube:
        assert r['feasible_design'] and r['success']
        assert r['contacts'] == 0 and r['n_infeasible'] == 0
    soft_tube = [r for r in rows if r['law'] == 'tube_soft']
    assert len(soft_tube) == 3
    # a soft tightened corridor always has a solution
    assert all(r['feasible_design'] and r['n_infeasible'] == 0 for r in soft_tube)
    nominal = {r['k_scale']: r for r in rows if r['law'] == 'hard'}
    # conservatism: the tube is not faster than the nominal design on the nominal plant
    assert [r for r in tube if r['k_scale'] == 1.0][0]['t_goal'] >= nominal[1.0]['t_goal'] - 0.1
