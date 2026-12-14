import pytest
from study_helpers import load


def test_exp10_quick(tmp_path):
    pytest.importorskip('mujoco')
    rows = load('exp10_mujoco').main(['--quick', '--out', str(tmp_path)])
    assert (tmp_path / 'exp10_mujoco.csv').exists() and (tmp_path / 'exp10_mujoco.png').exists()
    assert {'wall_hits', 'contacts', 'delay', 'reached'} <= set(rows[0])


def test_exp10_names_the_missing_package(monkeypatch, tmp_path):      # Review Focus 5
    import builtins
    real = builtins.__import__

    def fake(name, *a, **k):
        if name == 'mujoco':
            raise ImportError(name)
        return real(name, *a, **k)
    mod = load('exp10_mujoco')
    monkeypatch.setattr(builtins, '__import__', fake)
    with pytest.raises(SystemExit) as e:
        mod.main(['--quick', '--out', str(tmp_path)])
    assert 'mujoco' in str(e.value)
