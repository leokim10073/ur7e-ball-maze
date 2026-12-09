"""The floor field (floor_field.py, mirrored by FloorFieldPlugin): config, field shape, force law,
and its effect on the ball in the MuJoCo scene."""

from dataclasses import replace

import mujoco
import numpy as np
import pytest
import yaml

from conftest import PKG
from maze_sim_description import floor_field
from maze_sim_description.config import ConfigError, FloorConfig, load_sim_config
from maze_sim_description.scene_builder import GRASP_WELD, build_scene, grasp_weld_engaged

FLOOR = FloorConfig(coulomb_mps2=0.085, stiction_deg=1.5, stick_speed=0.005, slope_bias_deg=(0.0, 0.0),
                    field_rms_deg=0.8, field_wavelength_mm=(30.0, 120.0), waves=8, seed=0)
FLOOR_YAML = {"coulomb_mps2": 0.085, "stiction_deg": 1.5, "stick_speed": 0.005, "slope_bias_deg": [0.5, 0.0],
              "field_rms_deg": 0.8, "field_wavelength_mm": [30, 120], "waves": 8, "seed": 0}


def _with_floor(tmp_path, floor):
    d = yaml.safe_load((PKG / "config" / "sim.yaml").read_text())
    d["floor"] = floor
    p = tmp_path / "sim.yaml"
    p.write_text(yaml.safe_dump(d))
    return p


def test_floor_is_optional(cfg):
    assert cfg.floor is None


def test_floor_section_loads(tmp_path):
    f = load_sim_config(_with_floor(tmp_path, FLOOR_YAML)).floor
    assert f.slope_bias_deg == (0.5, 0.0) and f.field_wavelength_mm == (30.0, 120.0) and f.waves == 8


@pytest.mark.parametrize("key,value", [("stiction_deg", -1), ("field_wavelength_mm", [120, 30]), ("waves", 1.5)])
def test_floor_bad_value(tmp_path, key, value):
    with pytest.raises(ConfigError, match=f"floor.{key}"):
        load_sim_config(_with_floor(tmp_path, {**FLOOR_YAML, key: value}))


def test_field_slope_rms_and_seed():
    params = floor_field.field_params(FLOOR)
    xs = np.linspace(-0.2, 0.2, 81)
    a = np.array([floor_field.slope_accel(params, (x, y)) for x in xs for y in xs])
    rms_deg = np.degrees(np.arcsin(np.sqrt((a ** 2).sum(axis=1).mean()) / floor_field.G))
    assert 0.5 < rms_deg < 1.1  # 0.8 deg asked; 81 x 81 samples of 8 random waves
    assert floor_field.field_params(FLOOR) == params
    assert floor_field.field_params(replace(FLOOR, seed=1)) != params


def test_field_is_a_gradient():
    """No curl: a ball driven round a closed loop by the slope force gains no energy."""
    params = floor_field.field_params(FLOOR)
    t = np.linspace(0, 2 * np.pi, 2001)
    loop = np.stack([0.05 * np.cos(t), 0.05 * np.sin(t)], axis=1)
    a = np.array([floor_field.slope_accel(params, p) for p in loop])
    work = np.sum(0.5 * (a[1:] + a[:-1]) * np.diff(loop, axis=0))
    assert abs(work) < 1e-6


def test_force_law():
    flat = floor_field.field_params(replace(FLOOR, field_rms_deg=0.0))
    g1 = floor_field.G * np.sin(np.radians(1.0))
    g2 = floor_field.G * np.sin(np.radians(2.0))
    # at rest under the stiction angle: cancels gravity's pull
    assert np.allclose(floor_field.floor_force(flat, (0, 0), (0, 0), (g1, 0)), (-g1, 0))
    # at rest past it, or moving: rolling loss against the motion, 7/5 the measured deceleration
    assert np.allclose(floor_field.floor_force(flat, (0, 0), (0, 0), (g2, 0)), (0, 0))
    assert np.allclose(floor_field.floor_force(flat, (0, 0), (0.05, 0), (g1, 0)), (-1.4 * 0.085, 0))
    # a bias slope is a constant pull
    bias = floor_field.field_params(replace(FLOOR, field_rms_deg=0.0, slope_bias_deg=(0.0, 1.0)))
    assert np.allclose(floor_field.floor_force(bias, (0, 0), (0.05, 0), (0, 0)), (-1.4 * 0.085, g1))


def test_scene_numeric_only_with_floor(cfg, model):
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_NUMERIC, floor_field.NUMERIC) == -1
    m = mujoco.MjModel.from_xml_string(build_scene(replace(cfg, floor=FLOOR), PKG / "meshes" / "board"))
    n = m.numeric(floor_field.NUMERIC)
    assert list(n.data) == pytest.approx(floor_field.field_params(FLOOR), rel=1e-5)  # the XML keeps 6 digits


# The plugin's pre_step, in Python: the ball in the board frame, its velocity by finite difference,
# the force on the floor only.
def _floor_step(model, data, params, last):
    ball, board = model.body("ball").id, model.body("board").id
    data.xfrc_applied[ball] = 0
    R = data.xmat[board].reshape(3, 3)
    p = R.T @ (data.xpos[ball] - data.xpos[board])
    v = None if last[0] is None else (p[:2] - last[0]) / model.opt.timestep
    last[0] = p[:2].copy()
    geom = model.geom("ball").id
    on_floor = any(
        model.geom_bodyid[c.geom2 if c.geom1 == geom else c.geom1] == board and abs(c.frame[:3] @ R[:, 2]) > 0.9
        for c in data.contact[: data.ncon] if geom in (c.geom1, c.geom2)
    )
    if v is None or not on_floor:
        return
    a = floor_field.floor_force(params, p[:2], v, (R.T @ model.opt.gravity)[:2])
    data.xfrc_applied[ball, :3] = model.body_subtreemass[ball] * (R[:, :2] @ a)


def _roll(cfg, floor, tilt_y_deg, seconds):
    """Board held level by a weld, gravity tilted about board x by tilt_y_deg (+y downhill); the ball
    at the start, in free floor. Returns the ball's board-y travel, m."""
    m = mujoco.MjModel.from_xml_string(build_scene(replace(cfg, floor=floor), PKG / "meshes" / "board"))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("start").id)
    mujoco.mj_forward(m, d)
    a = np.radians(tilt_y_deg)  # board axes are world axes at the start keyframe
    m.opt.gravity[:] = [0, 9.81 * np.sin(a), -9.81 * np.cos(a)]
    ball_dof = m.joint("ball_free").dofadr[0]
    params = list(m.numeric(floor_field.NUMERIC).data)
    weld = m.equality(GRASP_WELD).id
    last = [None]
    y0 = d.body("ball").xpos[1]
    for _ in range(int(round(seconds / m.opt.timestep))):
        d.eq_active[weld] = grasp_weld_engaged(m, d, bool(d.eq_active[weld]))
        held = np.ones(m.nv, bool)
        held[ball_dof : ball_dof + 6] = False
        d.qvel[held] = 0  # the arm and the board held still: only the ball moves
        _floor_step(m, d, params, last)
        mujoco.mj_step(m, d)
    return d.body("ball").xpos[1] - y0


@pytest.mark.parametrize("tilt,moves", [(1.0, False), (2.5, True)])
def test_stiction_in_the_scene(cfg, tilt, moves):
    travel = _roll(cfg, replace(FLOOR, field_rms_deg=0.0), tilt, 0.5)
    assert (abs(travel) > 0.005) == moves, f"travel {travel * 1000:.1f} mm at {tilt} deg"
