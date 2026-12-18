"""The "true" ball used by the study: model mismatch, bias, friction, noise."""
import numpy as np

from maze_control.study.model import K_BALL


class StudyPlant:
    """a = k_scale * k * sin(theta + bias) - c * vel, theta' = omega.

    Semi-implicit Euler at ``dt_phys``. Positive tilt accelerates the ball in
    +x / +y on both axes. ``measure`` adds Gaussian noise to pos and vel only.
    """

    def __init__(self, k_scale=1.0, c=0.0, bias=(0.0, 0.0), noise_pos=0.0,
                 noise_vel=0.0, seed=0, pos0=(0, 0), vel0=(0, 0),
                 dt_phys=0.001, k=K_BALL):
        self.k_scale = k_scale
        self.c = c
        self.bias = np.asarray(bias, float)
        self.noise_pos = noise_pos
        self.noise_vel = noise_vel
        self.rng = np.random.default_rng(seed)
        self.pos = np.array(pos0, float)
        self.vel = np.array(vel0, float)
        self.theta = np.zeros(2)
        self.t = 0.0
        self.dt_phys = dt_phys
        self.k = k

    def step(self, omega, dt):
        omega = np.asarray(omega, float)
        n = max(1, int(np.ceil(dt / self.dt_phys - 1e-9)))
        h = dt / n
        for _ in range(n):
            self.theta = self.theta + omega * h
            acc = (self.k_scale * self.k * np.sin(self.theta + self.bias)
                   - self.c * self.vel)
            self.vel = self.vel + acc * h
            self.pos = self.pos + self.vel * h
        self.t += dt

    def measure(self):
        pos = self.pos + self.rng.normal(0.0, self.noise_pos, 2)
        vel = self.vel + self.rng.normal(0.0, self.noise_vel, 2)
        return pos, vel, self.theta.copy()
