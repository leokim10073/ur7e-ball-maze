from study_helpers import load


def test_exp1_quick(tmp_path):
    rows = load('exp1_terminal').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp1_terminal.csv').exists() and (tmp_path / 'exp1_terminal.png').exists()
    by = {(r['N'], r['terminal']): r for r in rows}
    assert set(by) == {(n, t) for n in (3, 10) for t in ('none', 'cost', 'set')}
    for r in rows:                                  # Review Focus 3: every cell is scored
        assert 0.0 <= r['converged'] <= r['stays_feasible'] <= r['feasible0'] <= 1.0
        # every feasible start either loses feasibility, stays slow, or converges
        n = 49                                      # 7 x 7 quick grid
        assert round(r['feasible0'] * n) == (round(r['converged'] * n) + r['slow']
                                             + r['lost_feasibility'])
    # finding: the terminal set gives recursive feasibility on the nominal plant
    assert by[(3, 'set')]['lost_feasibility'] == 0 and by[(10, 'set')]['lost_feasibility'] == 0
    # finding: with it, every initially feasible state converges
    assert by[(10, 'set')]['converged'] == by[(10, 'set')]['feasible0']
    assert all(r['unexplained'] == 0 for r in rows)


def test_exp1_cell_n3_none_loses_feasibility_late():
    """A start near the origin that meets the tolerances early is not counted as
    converged when the N = 3 loop without terminal ingredients later fails."""
    mod = load('exp1_terminal')
    from maze_control.study.model import StudyParams
    from maze_control.study.mpc import StudyMPC
    p = StudyParams(N=3)
    law = StudyMPC(p, corridor='hard', terminal='none', retry_exact=True)
    counts = [0, 0]
    f0, conv, lost, slow, status = mod.run_cell(law, p, 0.001, 0.0,
                                                int(round(mod.T_SIM / p.dt)), counts)
    # finding: feasible at t = 0, loses feasibility within 20 s, so not converged
    assert f0 and lost and not conv and not slow
    assert counts[1] == 0                           # the failure is certified infeasible
