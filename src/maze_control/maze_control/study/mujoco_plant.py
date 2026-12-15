"""A ball between walls in MuJoCo, on the study plant's interface (StudyPlant).

A minimal model, not the project's scene (maze_sim_description): a sphere on a flat
floor between box walls. The board does not move; tilting it is modelled by rotating
gravity (as maze_sim_description/test/test_physics.py _tilt_gravity does), so a
positive theta[0] accelerates the ball in +x and a positive theta[1] in +y. No arm,
no camera, no perception. The ball and the surface friction are sim.yaml's, with
condim 6 as in the project scene, so the torsional and rolling friction act. The
rolling loss this gives is small: a ball rolling at 0.2 m/s on the level floor loses
0.005 m/s in 1 s (measured; equivalent to a tilt of 0.7 mrad), a tenth of the rigid
bound (5/7) mu_r g / r = 0.056 m/s^2.

Against StudyPlant it adds what the study plant leaves out: rolling from contact
physics instead of a = k sin(theta) - c v, walls the ball collides with, and an
optional dead time between the commanded tilt rate and the board (a queue, as
common/ball_sim.py BallSim). Wall hits are counted by maze_bringup's ContactCounter
on the true ball position, with the tolerance and release run_report uses for
wall_hits_truth, so the two numbers mean the same thing.
"""
import collections
import os
import sys

import numpy as np

from maze_control.study.model import StudyParams

_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SIM_YAML = os.path.join(_SRC, 'maze_sim_description', 'config', 'sim.yaml')
G = 9.81
CONTACT_TOL, TRUTH_RELEASE = 0.0005, 0.0005     # maze_bringup.metrics.RunRecorder's


def _sim_ball():
    """(radius, mass, ball friction, surface friction) of sim.yaml."""
    import yaml
    with open(SIM_YAML) as f:
        raw = yaml.safe_load(f)
    b = raw['ball']
    return b['radius'], b['mass'], b['friction'], raw['board']['surface_friction']


def _contact_counter(walls_m, radius):
    path = os.path.join(_SRC, 'maze_bringup')
    if path not in sys.path:
        sys.path.insert(0, path)
    from maze_bringup.metrics import ContactCounter
    return ContactCounter(walls_m, radius, CONTACT_TOL, TRUTH_RELEASE)


class MujocoPlant:
    def __init__(self, walls_mm, pos0=(0.0, 0.0), delay=0.0, bias=(0.0, 0.0),
                 noise_pos=0.0, noise_vel=0.0, seed=0, ball_r=None, wall_h=0.022,
                 dt_phys=0.001):
        import mujoco
        self._mj = mujoco
        r, mass, fb, fs = _sim_ball()
        self.ball_r = r if ball_r is None else float(ball_r)
        self.delay, self.bias = float(delay), np.asarray(bias, float)
        self.noise_pos, self.noise_vel = float(noise_pos), float(noise_vel)
        self.rng = np.random.default_rng(seed)
        self.theta_max = StudyParams().theta_max
        fr = lambda v: ' '.join(str(x) for x in v)      # noqa: E731
        geoms = []
        for i, (x, y, w, h) in enumerate(walls_mm):
            cx, cy, hx, hy = (x + w / 2) * 1e-3, (y + h / 2) * 1e-3, w / 2e3, h / 2e3
            geoms.append(f'<geom name="wall{i}" type="box" pos="{cx} {cy} {wall_h / 2}" '
                         f'size="{hx} {hy} {wall_h / 2}" condim="6" friction="{fr(fs)}"/>')
        xml = f'''<mujoco>
  <option timestep="{dt_phys}" gravity="0 0 -{G}"/>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 0.1" condim="6" friction="{fr(fs)}"/>
    {" ".join(geoms)}
    <body name="ball" pos="{pos0[0]} {pos0[1]} {self.ball_r}">
      <freejoint name="ball_free"/>
      <geom name="ball" type="sphere" size="{self.ball_r}" mass="{mass}" condim="6" friction="{fr(fb)}"/>
    </body>
  </worldbody>
</mujoco>'''
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.dt_phys = float(dt_phys)
        self.t = 0.0
        self.theta = np.zeros(2)
        self._queue = collections.deque()       # (t_cmd, omega)
        self._active = np.zeros(2)
        walls_m = [(x * 1e-3, (x + w) * 1e-3, y * 1e-3, (y + h) * 1e-3)
                   for x, y, w, h in walls_mm]
        self._counter = _contact_counter(walls_m, self.ball_r)
        self.hit_points = []

    @property
    def pos(self):
        return self.data.qpos[:2].copy()

    @property
    def vel(self):
        return self.data.qvel[:2].copy()

    @property
    def wall_hits(self):
        return self._counter.count

    def step(self, omega, dt):
        """The tilt rate omega is commanded now and acts ``delay`` later."""
        self._queue.append((self.t, np.asarray(omega, float).copy()))
        t_end = self.t + dt
        for _ in range(int(round(dt / self.dt_phys))):
            while self._queue and self._queue[0][0] <= self.t - self.delay + 1e-9:
                self._active = self._queue.popleft()[1]
            self.theta = np.clip(self.theta + self._active * self.dt_phys,
                                 -self.theta_max, self.theta_max)
            s = np.sin(self.theta + self.bias)
            self.model.opt.gravity[:] = G * np.array([s[0], s[1], -np.sqrt(1.0 - s @ s)])
            self._mj.mj_step(self.model, self.data)
            self.t += self.dt_phys
            n = self._counter.count
            self._counter.update(self.data.qpos[:2])
            if self._counter.count > n:
                self.hit_points.append(self.data.qpos[:2].copy())
        self.t = t_end

    def measure(self):
        pos = self.pos + self.rng.normal(0.0, self.noise_pos, 2)
        vel = self.vel + self.rng.normal(0.0, self.noise_vel, 2)
        return pos, vel, self.theta.copy()
