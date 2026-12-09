"""A level's own controller values: config/<controller>.<level>.yaml holds only
the keys that differ from <controller>.yaml and is loaded on top of it."""

import glob
import os

import pytest
import yaml

from maze_control.common.config import CONFIG_DIR, level_config, load_params, merge
from maze_control.lqr.controller import LqrPathController
from maze_control.mpc.controller import MpcPathController
from maze_control.pid.controller import PidPathController

CONTROLLERS = {'pid': PidPathController, 'lqr': LqrPathController, 'mpc': MpcPathController}
LEVEL_FILES = sorted(os.path.basename(p) for c in CONTROLLERS
                     for p in glob.glob(os.path.join(CONFIG_DIR, f'{c}.*.yaml')))


def leaves(d, prefix=''):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from leaves(v, f'{prefix}{k}.')
        else:
            yield f'{prefix}{k}'


def test_level_config_is_the_levels_file_or_nothing(tmp_path):
    (tmp_path / 'lqr.L2.yaml').write_text('')
    assert level_config('lqr', 'L2', str(tmp_path)) == str(tmp_path / 'lqr.L2.yaml')
    assert level_config('lqr', 'L1', str(tmp_path)) == ''
    assert level_config('pid', 'L2', str(tmp_path)) == ''
    assert level_config('lqr', '', str(tmp_path)) == ''


def test_merge_changes_only_the_keys_given():
    base = {'a': {'b': 1, 'c': 2}, 'd': 3}
    assert merge(base, {'a': {'c': 5}}) == {'a': {'b': 1, 'c': 5}, 'd': 3}


def test_l1_runs_the_controllers_own_files():
    """L1 has no file of its own: the values checked on L1 stay what runs there."""
    for c in CONTROLLERS:
        assert level_config(c, 'L1') == ''
        assert load_params(f'{c}.yaml', level='L1') == load_params(f'{c}.yaml')


def test_lqr_on_l2_has_the_integral_on():
    base, l2 = load_params('lqr.yaml'), load_params('lqr.yaml', level='L2')
    assert base['lqr']['q_int'] == 0.0
    assert l2['lqr']['q_int'] == 10000.0 and l2['lqr']['i_zone'] == 0.03
    assert l2['lqr']['i_max'] == pytest.approx(0.0523599)
    changed = {k for k in leaves(base) if _get(base, k) != _get(l2, k)}
    assert changed == {'lqr.q_int', 'lqr.i_zone', 'lqr.i_max'}


def _get(d, dotted):
    for k in dotted.split('.'):
        d = d[k]
    return d


@pytest.mark.parametrize('name', LEVEL_FILES)
def test_level_file_only_changes_keys_the_controller_has(name):
    """A key that <controller>.yaml does not have would be a typo: the node
    declares parameters from the files, so it would be accepted and ignored."""
    controller, level, _ = name.split('.')
    with open(os.path.join(CONFIG_DIR, f'{controller}.yaml')) as f:
        base = yaml.safe_load(f)
    with open(os.path.join(CONFIG_DIR, name)) as f:
        over = yaml.safe_load(f)
    assert list(over) == list(base), 'same node name as the base file'
    node = next(iter(base))
    extra = set(leaves(over[node]['ros__parameters'])) - set(leaves(base[node]['ros__parameters']))
    assert not extra, f'{name}: not in {controller}.yaml: {sorted(extra)}'
    CONTROLLERS[controller].from_params(load_params(f'{controller}.yaml', level=level))
