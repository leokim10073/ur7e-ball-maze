"""Load the ROS-style parameter YAML files without ROS."""

import os

import yaml

# Source tree only: <pkg>/maze_control/common/config.py -> <pkg>/config
PKG_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CONFIG_DIR = os.path.join(PKG_DIR, 'config')


def level_config(controller, level, config_dir=CONFIG_DIR):
    """Path of a level's own values for a controller, ``<controller>.<level>.yaml``
    in ``config_dir`` (lqr.L2.yaml), or '' when the level has none. The file holds
    only the keys that differ from ``<controller>.yaml`` and is loaded after it."""
    if not level:
        return ''
    path = os.path.join(config_dir, f'{controller}.{level}.yaml')
    return path if os.path.isfile(path) else ''


def merge(base, over):
    """``base`` with the values of ``over`` (nested dicts, in place)."""
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            merge(base[k], v)
        else:
            base[k] = v
    return base


def load_params(filename, node_name=None, level=None):
    """Return the ``ros__parameters`` dict of the first (or named) node, with
    the level's own values on top when ``level`` has a file (level_config)."""
    path = filename if os.path.isabs(filename) else \
        os.path.join(CONFIG_DIR, filename)
    with open(path) as f:
        data = yaml.safe_load(f)
    key = node_name or next(iter(data))
    params = data[key]['ros__parameters']
    over = level_config(os.path.basename(path)[:-len('.yaml')], level, os.path.dirname(path))
    if over:
        with open(over) as f:
            merge(params, yaml.safe_load(f)[key]['ros__parameters'])
    return params


def unflatten(flat):
    """{'a.b': 1} -> {'a': {'b': 1}} (ROS 2 reports nested params dotted)."""
    out = {}
    for k, v in flat.items():
        d = out
        *head, last = k.split('.')
        for h in head:
            d = d.setdefault(h, {})
        d[last] = v
    return out
