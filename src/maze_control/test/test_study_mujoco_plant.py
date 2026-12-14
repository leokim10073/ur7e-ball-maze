import numpy as np
import pytest

pytest.importorskip('mujoco')                         # Review Focus 5
from maze_control.study.model import K_BALL           # noqa: E402
from maze_control.study.mujoco_plant import MujocoPlant  # noqa: E402

DT = 0.02


def _tilt_then_hold(plant, th, seconds):
    plant.step(np.array([th / DT, 0.0]), DT)          # reach th in one period
    for _ in range(int(round(seconds / DT))):
        plant.step(np.zeros(2), DT)


def test_rolls_like_the_study_model_on_an_open_board():
    pl = MujocoPlant(walls_mm=[])
    _tilt_then_hold(pl, 0.05, 0.5)
    expected = 0.5 * K_BALL * np.sin(0.05) * 0.5 ** 2
    assert pl.pos[0] == pytest.approx(expected, rel=0.08) and abs(pl.pos[1]) < 1e-4
    assert pl.wall_hits == 0


def test_a_wall_stops_the_ball_and_is_counted_once():
    pl = MujocoPlant(walls_mm=[(50.0, -100.0, 6.0, 200.0)])     # face at x = 50 mm
    _tilt_then_hold(pl, 0.08, 2.0)
    assert pl.pos[0] <= 0.050 - 0.0125 + 0.001
    assert pl.wall_hits == 1


def test_delay_postpones_the_tilt():
    now, late = MujocoPlant(walls_mm=[]), MujocoPlant(walls_mm=[], delay=0.06)
    for pl in (now, late):
        pl.step(np.array([0.3, 0.0]), DT)
    assert now.theta[0] == pytest.approx(0.006) and late.theta[0] == 0.0
    for _ in range(3):
        late.step(np.zeros(2), DT)
    assert late.theta[0] == pytest.approx(0.006)


def test_rolling_resistance_of_sim_yaml_acts():                 # final review, Important 3
    pl = MujocoPlant(walls_mm=[])
    pl.data.qvel[0] = 0.2                                        # rolling: omega_y = v / r
    pl.data.qvel[4] = 0.2 / pl.ball_r
    for _ in range(50):
        pl.step(np.zeros(2), DT)                                 # 1 s on the level floor
    assert (pl.model.geom_condim == 6).all()
    bound = 5.0 / 7.0 * 1e-4 * 9.81 / pl.ball_r                  # (5/7) mu_r g / r [m/s^2]
    assert 0.001 < 0.2 - pl.vel[0] < bound                       # measured: 0.0048 m/s in 1 s
