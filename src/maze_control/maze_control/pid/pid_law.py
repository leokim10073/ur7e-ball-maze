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

Speed mode (``step(..., along=...)``, the controller's ``reference``): the
error is split along the path's direction t and across it.

    u = kp * e_n - kd * v_n + ki_n * int(xt)               (across)
      + w * (kv * (v_ref - v_t) + u_loss)                   (along, far from the goal)
      + (1 - w) * (kp * e_t - kd * v_t)                     (along, near it)
      + ki * int(e_t)  (the stall integrator, along only)

* Along the path the ball follows the speed profile v_ref instead of chasing
  the look-ahead point: the look-ahead law caps the speed where kd * v meets
  kp * L (about 90 mm/s) and the ball reached the L2 step on the outer right
  wall at 20-40 mm/s, where 120 mm/s gets over it (stage 5 2026-12-08, the
  MPC). u_loss is the tilt that cancels the rolling loss. w ramps from 1 to
  0 over the last slow_dist to the goal, where the look-ahead law stops the
  ball as before.
* Across the path a second integral, of the ball's cross-track offset xt,
  always runs (moving or not), capped at i_n_max: it learns the floor's
  slope (lab: 0.8-1.5 deg toward +x). Without it the ball rode the outer
  right wall of L2 from y = +60 mm down: kp times the 6 mm the camera can
  see of the offset there gave 0.7 deg, under the slope. It is in board
  axes (the slope is the board's), so it carries through turns and replans;
  reset() leaves it, reset_cross() clears it.
* Stuck (speed mode, from the controller): the stall integrator also builds
  up while the ball rocks in place. Stage 5 2026-12-08, L2 lower-left wall
  tip: the ball rocked at 18 mm/s mean for 63 s, so |v| < v_stall almost
  never held and the integral stayed near 0.
"""

import numpy as np


class PIDController:
    def __init__(self, kp, ki, kd, i_max, v_stall, v_hold, i_decay, max_tilt,
                 max_rate, kv=0.0, u_loss=0.0, ki_n=0.0, i_n_max=0.0):
        """kv, u_loss, ki_n, i_n_max: speed mode only (see the module
        docstring); the look-ahead law does not use them."""
        self.kp, self.ki, self.kd = float(kp), float(ki), float(kd)
        self.kv, self.u_loss = float(kv), float(u_loss)
        self.ki_n, self.i_n_max = float(ki_n), float(i_n_max)
        self.integral_n = np.zeros(2)  # cross-track integral (board axes) [m s]
        self.i_max = float(i_max)
        self.v_stall = float(v_stall)
        self.v_hold = max(float(v_hold), self.v_stall)
        self.i_decay = float(i_decay)
        self.max_tilt = float(max_tilt)
        self.max_rate = float(max_rate)
        self.integral = np.zeros(2)
        self.u = np.zeros(2)          # last output (tilt_x, tilt_y)

    def reset(self):
        """Clear the stall integrator (the output keeps ramping from where it
        is). The cross-track integral is the floor's slope and stays."""
        self.integral[:] = 0.0

    def reset_cross(self):
        """Clear the cross-track integral."""
        self.integral_n[:] = 0.0

    def _limit(self, u_des, dt):
        u_sat = np.clip(u_des, -self.max_tilt, self.max_tilt)
        step = self.max_rate * max(dt, 0.0)
        return self.u + np.clip(u_sat - self.u, -step, step)

    def step(self, target, pos, vel, dt, along=None, xt=None, stuck=False):
        """One control step. Returns np.array([tilt_x, tilt_y]) in rad.

        ``along`` (speed mode): (t, v_ref, w), the path's unit direction, the
        reference speed along it and the weight of the speed law (1 far from
        the goal, 0 at it). ``xt``: the ball's cross-track offset, path point
        minus ball [m], for the cross-track integral. None: the look-ahead
        law. ``stuck``: the caller saw the ball stay in one place (rocking
        in it counts): the stall integrator builds up whatever its speed."""
        e = np.asarray(target, float) - np.asarray(pos, float)
        v = np.asarray(vel, float)
        e_int = e
        if along is not None:
            t_hat, v_ref, w = along
            t_hat = np.asarray(t_hat, float)
            e_t = float(e @ t_hat)
            v_t = float(v @ t_hat)
            e_n, v_n = e - e_t * t_hat, v - v_t * t_hat
            u_t = w * (self.kv * (v_ref - v_t) + self.u_loss) \
                + (1.0 - w) * (self.kp * e_t - self.kd * v_t)
            u_pd = self.kp * e_n - self.kd * v_n + u_t * t_hat
            e_int = e_t * t_hat           # the stall integrator pushes along only
            if xt is not None and self.ki_n > 0.0:
                lim_n = self.i_n_max / self.ki_n
                self.integral_n = np.clip(self.integral_n + np.asarray(xt, float) * max(dt, 0.0),
                                          -lim_n, lim_n)
            u_pd = u_pd + self.ki_n * self.integral_n
        else:
            u_pd = self.kp * e - self.kd * v

        speed = np.linalg.norm(v)
        stalled = speed < self.v_stall or bool(stuck)
        if stalled:
            integral_new = self.integral + e_int * dt
        elif speed < self.v_hold:
            integral_new = self.integral.copy()
        elif self.i_decay > 0.0:
            integral_new = self.integral * np.exp(-max(dt, 0.0) / self.i_decay)
        else:
            integral_new = np.zeros(2)
        if self.ki > 0.0:
            lim = self.i_max / self.ki
            integral_new = np.clip(integral_new, -lim, lim)

        u_des = u_pd + self.ki * integral_new
        u_out = self._limit(u_des, dt)

        # Conditional integration: freeze an axis whose output is limited
        # when the error would drive it further into the limit.
        limited = np.abs(u_des - u_out) > 1e-12
        winding = limited & (np.sign(e_int) == np.sign(u_des - u_out))
        self.integral = np.where(winding & stalled, self.integral,
                                 integral_new)

        self.u = u_out
        return u_out.copy()

    def step_zero(self, dt):
        """Ramp the tilt back to zero (rate limited) and clear the integrator."""
        self.reset()
        self.u = self._limit(np.zeros(2), dt)
        return self.u.copy()
