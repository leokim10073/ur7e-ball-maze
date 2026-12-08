"""Two-axis PID tilt controller (pure numpy, no ROS).

Per axis i in {x, y}:

    u_i = kp * e_i  -  kd * v_i  +  ki * integral(e_i)

* e = target - position. The D term uses the velocity from the Kalman
  filter (derivative on measurement), never a finite difference of position.
* u_i is the tilt that accelerates the ball towards +i, which is exactly
  ``tilt_x`` / ``tilt_y`` of maze_interfaces/BoardTilt (docs/interfaces.md,
  contract 4), so the output needs no sign or axis conversion. It is clipped
  to +-max_tilt first and then rate limited to +-max_rate.
* Stall integrator: the integral only builds up while the ball is stalled,
  speed |v| < v_stall, both axes together. While tracking, e is the
  look-ahead lead (about L = 3 cm), and integrating that lead winds the
  integral up to its cap on every run (38 mm off the path offline). Stalled,
  the lead is what the P term cannot overcome: the push is capped at kp * L,
  under the 2.5 deg a rough floor or a bump needs (lab 2026-12-06). The
  integral adds to it over time, up to i_max. Moving slowly (v_stall to
  v_hold: climbing) it is held, since a slope needs the push all the way up;
  moving faster (over the bump, rolling freely) it fades with time constant
  i_decay instead of dropping at once, which would stall the ball again. At
  the goal the ball is stalled too, so the integral still removes a
  steady-state offset there.
* Anti-windup: the integral term is clipped to +-i_max, and an axis is frozen
  whenever its output is limited and integrating would push further into
  the limit.
"""

import numpy as np


class PIDController:
    def __init__(self, kp, ki, kd, i_max, v_stall, v_hold, i_decay, max_tilt,
                 max_rate):
        self.kp, self.ki, self.kd = float(kp), float(ki), float(kd)
        self.i_max = float(i_max)
        self.v_stall = float(v_stall)
        self.v_hold = max(float(v_hold), self.v_stall)
        self.i_decay = float(i_decay)
        self.max_tilt = float(max_tilt)
        self.max_rate = float(max_rate)
        self.integral = np.zeros(2)
        self.u = np.zeros(2)          # last output (tilt_x, tilt_y)

    def reset(self):
        """Clear the integrator (the output keeps ramping from where it is)."""
        self.integral[:] = 0.0

    def _limit(self, u_des, dt):
        u_sat = np.clip(u_des, -self.max_tilt, self.max_tilt)
        step = self.max_rate * max(dt, 0.0)
        return self.u + np.clip(u_sat - self.u, -step, step)

    def step(self, target, pos, vel, dt):
        """One control step. Returns np.array([tilt_x, tilt_y]) in rad."""
        e = np.asarray(target, float) - np.asarray(pos, float)
        v = np.asarray(vel, float)

        speed = np.linalg.norm(v)
        stalled = speed < self.v_stall
        if stalled:
            integral_new = self.integral + e * dt
        elif speed < self.v_hold:
            integral_new = self.integral.copy()
        elif self.i_decay > 0.0:
            integral_new = self.integral * np.exp(-max(dt, 0.0) / self.i_decay)
        else:
            integral_new = np.zeros(2)
        if self.ki > 0.0:
            lim = self.i_max / self.ki
            integral_new = np.clip(integral_new, -lim, lim)

        u_des = self.kp * e - self.kd * v + self.ki * integral_new
        u_out = self._limit(u_des, dt)

        # Conditional integration: freeze an axis whose output is limited
        # when the error would drive it further into the limit.
        limited = np.abs(u_des - u_out) > 1e-12
        winding = limited & (np.sign(e) == np.sign(u_des - u_out))
        self.integral = np.where(winding & stalled, self.integral,
                                 integral_new)

        self.u = u_out
        return u_out.copy()

    def step_open(self, u_des, dt):
        """Ramp the tilt to ``u_des`` (clipped and rate limited like every
        output) without the PID terms, and clear the integrator."""
        self.reset()
        self.u = self._limit(np.asarray(u_des, float), dt)
        return self.u.copy()

    def step_zero(self, dt):
        """Ramp the tilt back to zero (rate limited) and clear the integrator."""
        self.reset()
        self.u = self._limit(np.zeros(2), dt)
        return self.u.copy()
