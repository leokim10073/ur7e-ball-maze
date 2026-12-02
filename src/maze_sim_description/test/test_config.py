import json
import re
from pathlib import Path

import pytest
import yaml

from maze_sim_description.config import ConfigError, load_sim_config

PKG = Path(__file__).resolve().parents[1]
DEFAULT = PKG / "config" / "sim.yaml"


def write(tmp_path, d):
    p = tmp_path / "sim.yaml"
    p.write_text(yaml.safe_dump(d))
    return p


def test_default_file_loads():
    cfg = load_sim_config(DEFAULT)
    assert cfg.physics.timestep == 0.002
    assert cfg.camera.resolution == (1280, 720) and cfg.camera.fps == 60
    assert cfg.robot.ur_type == "ur7e" and len(cfg.robot.initial_joints) == 6


@pytest.mark.parametrize(
    "mutate,key",
    [
        (lambda d: d["camera"].pop("position"), "camera.position"),
        (lambda d: d["camera"].update(fps="sixty"), "camera.fps"),
        (lambda d: d["camera"].update(look_at=d["camera"]["position"]), "camera.look_at"),
        (lambda d: d["camera"].update(up=[0, 0, 1], position=[0, 0, 2], look_at=[0, 0, 0]), "camera.up"),
        (lambda d: d["robot"].update(initial_joints=[0.0] * 5), "robot.initial_joints"),
        (lambda d: d["board"].update(units="inch"), "board.units"),
        (lambda d: d["ball"].update(radius=-0.01), "ball.radius"),
        (lambda d: d["physics"].update(timestep=0), "physics.timestep"),
        (lambda d: d["levels"]["L2"]["goal_hole"].update(radius=-1), "levels.L2.goal_hole.radius"),
    ],
)
def test_bad_values_name_the_key(tmp_path, mutate, key):
    d = yaml.safe_load(DEFAULT.read_text())
    mutate(d)
    with pytest.raises(ConfigError, match=f"^{re.escape(key)}"):
        load_sim_config(write(tmp_path, d))


def test_unknown_key_rejected(tmp_path):
    d = yaml.safe_load(DEFAULT.read_text())
    d["camera"]["postion"] = [0, 0, 1]
    with pytest.raises(ConfigError, match=r"^camera\.postion"):
        load_sim_config(write(tmp_path, d))


def test_resolve_mesh_dir_package_uri():
    from maze_sim_description.config import resolve_path

    lookup = {"maze_sim_description": "/opt/share/maze_sim_description"}.__getitem__
    got = resolve_path("package://maze_sim_description/meshes/board", Path("/cfg"), lookup)
    assert got == Path("/opt/share/maze_sim_description/meshes/board")


def test_resolve_mesh_dir_relative_to_config_file():
    from maze_sim_description.config import resolve_path

    assert resolve_path("boards/v2", Path("/home/me/cfg")) == Path("/home/me/cfg/boards/v2")
    assert resolve_path("/abs/board", Path("/home/me/cfg")) == Path("/abs/board")


def test_resolve_mesh_dir_unknown_package():
    from maze_sim_description.config import resolve_path

    def lookup(name):
        raise LookupError(name)

    with pytest.raises(ConfigError, match="board.mesh_dir"):
        resolve_path("package://nope/meshes", Path("/cfg"), lookup)


def test_level_selects_values():
    report = json.loads((PKG.parents[1] / "maze_CAD/levels/L2/sim/parts_report.json").read_text())
    cfg = load_sim_config(DEFAULT, "L2")
    assert cfg.level == "L2" and cfg.board.mesh_dir.endswith("board_L2")
    assert cfg.board.goal_hole.center == pytest.approx(report["goal_hole"]["center_m"], abs=1e-4)
    assert cfg.ball.start == pytest.approx(report["ball_start_m"], abs=1e-4)
    l1 = load_sim_config(DEFAULT)
    assert l1.level == "L1" and l1.board.mesh_dir.endswith("meshes/board")
    assert l1.board.goal_hole.center == (0.12, -0.072) and l1.ball.start == (-0.12, 0.12)


def test_unknown_level_names_known():
    with pytest.raises(ConfigError, match=r"^level 'L3'.*L1, L2"):
        load_sim_config(DEFAULT, "L3")


def test_old_layout_says_where_keys_moved(tmp_path):
    d = yaml.safe_load(DEFAULT.read_text())
    d["board"]["mesh_dir"] = "package://x/y"
    with pytest.raises(ConfigError, match=r"^board\.mesh_dir: moved to levels\."):
        load_sim_config(write(tmp_path, d))


@pytest.mark.parametrize("section,key,new", [("board", "goal_hole", "goal_hole"), ("ball", "start", "ball_start")])
def test_moved_keys_say_where(tmp_path, section, key, new):
    d = yaml.safe_load(DEFAULT.read_text())
    d[section][key] = [0.0, 0.0]
    with pytest.raises(ConfigError, match=rf"^{section}\.{key}: moved to levels\."):
        load_sim_config(write(tmp_path, d))


@pytest.mark.parametrize("levels", ["missing", "empty"])
def test_levels_block_required(tmp_path, levels):
    d = yaml.safe_load(DEFAULT.read_text())
    if levels == "missing":
        del d["levels"]
    else:
        d["levels"] = {}
    with pytest.raises(ConfigError, match="levels"):
        load_sim_config(write(tmp_path, d))
