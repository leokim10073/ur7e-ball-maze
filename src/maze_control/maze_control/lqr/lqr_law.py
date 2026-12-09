"""Two-axis discrete LQR tilt controller (pure numpy, no ROS).

Plant model per axis (the axes are decoupled; docs/interfaces.md contract 4
defines tilt_x / tilt_y by their effect on the ball, so both axes are the same
model with a positive sign):

    p' = v
    v' = k * theta - c * v              k = (5/7) g  (rolling solid sphere,
                                                     sin(theta) ~ theta)
    theta' = (u_delayed - theta) / tau  first-order arm lag
    u_delayed(t) = u(t - delay)         camera + filter + arm dead time

State x = [p - p_ref, v - v_ref, theta - u_ref] (+ the integral of p - p_ref
when ``q_int > 0``), input u = commanded tilt. The gain K comes from the
discrete algebraic Riccati equation for the model discretized at the control
period (zero-order hold), and u = u_ref - K x. v_ref is the reference velocity
(0 for a fixed target) and u_ref = c v_ref / k the tilt that holds it against
the rolling loss.

* Command smoothing (``r_du > 0``): the cost gets r_du (u_k - u_{k-1})^2 as
  the MPC's (mpc_law.py). The design then augments the state with the last
  command, w = u_{k-1} - u_ref, and the input is the step du = u_k - u_{k-1}:
  cost r (w + du)^2 + r_du du^2, u_k = u_{k-1} - K [x; w].

* theta is not measured: it is estimated by running the lag model on the
  commands this controller sent (open-loop observer).
* State age (state_now): the control timer and the camera are not
  synchronized, so the latest ball state is 0 to one period old when a step
  runs. The path controller moves it to the step's time by the model with the
  tilt held, before the tracker and step use it (#58).
* Dead time: the commands already sent but not yet acting are known, so the
  state is predicted ``delay`` ahead through the model before applying K
  (a Smith-predictor style prediction). ``delay = 0`` turns this off.
* The output goes through the same limits as the PID: clipped to
  +-max_tilt, then rate limited to +-max_rate. The applied (limited)
  command is what the observer and the predictor see.
* Integral: optional, with the PID's anti-windup rules (only within
  ``i_zone`` of the target, frozen while the output is limited, capped).
* Stall integrator (``v_stall > 0``), the PID's rule (pid_law.py): with the
  moving reference the target stays ``lookahead`` ahead of the ball, so the
  error never goes to zero and a plain integral winds up on every free
  straight (offline line path: 270 mm/s at v_ref 100, 55 mm past the end).
  So the integral builds up only while the ball is stalled, |v| < v_stall;
  it is held up to v_hold (climbing) and fades with time constant i_decay
  when the ball moves faster.
* ``int_decoupled``: q_int > 0 also raises the position and velocity gains.
  With this on, K keeps the q_int = 0 gains and only the integral gain is
  added, so a moving ball is controlled exactly as with q_int = 0.
* ``i_cap_steady``: with r_du > 0 the command is u_{k-1} + du, so the
  integral's steady push is K3 z / K_last, about 4 times K3 z. This caps
  that push at i_max; without it the cap is i_max / K_last.
"""

import collections

import numpy as np

G = 9.81


# ------------------------------------------------------------------ linear algebra
def expm(M):
    """Matrix exponential (scaling and squaring with a Taylor series).
    Exact enough for the small, well-scaled matrices used here."""
    M = np.asarray(M, float)
    norm = np.linalg.norm(M, np.inf)
    s = max(0, int(np.ceil(np.log2(norm))) + 1) if norm > 0 else 0
    A = M / (2 ** s)
    E, term = np.eye(len(M)), np.eye(len(M))
    for k in range(1, 20):
        term = term @ A / k
        E = E + term
    for _ in range(s):
        E = E @ E
    return E


def c2d(A, B, dt):
    """Zero-order-hold discretization of x' = A x + B u."""
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A, B
    E = expm(M * dt)
    return E[:n, :n], E[:n, n:]


def dlqr(Ad, Bd, Q, R, N=None, tol=1e-12, max_iter=100000):
    """Infinite-horizon discrete LQR gain K (u = -K x) and the Riccati
    solution P for the cost x'Qx + u'Ru + 2 x'Nu, by iterating the Riccati
    recursion to convergence."""
    N = np.zeros(Bd.shape) if N is None else np.asarray(N, float)
    P = np.array(Q, float)
    for _ in range(max_iter):
        BtP = Bd.T @ P
        K = np.linalg.solve(R + BtP @ Bd, BtP @ Ad + N.T)
        P_new = Q + Ad.T @ P @ Ad - (Ad.T @ P @ Bd + N) @ K
        if np.max(np.abs(P_new - P)) <= tol * max(1.0, np.max(np.abs(P))):
            P = P_new
            break
        P = P_new
    else:
        raise RuntimeError('discrete Riccati iteration did not converge')
    BtP = Bd.T @ P
    K = np.linalg.solve(R + BtP @ Bd, BtP @ Ad + N.T)
    return K, P


# ------------------------------------------------------------------ model
def ball_model(c, tau, g=G):
    """Continuous (A, B) of one axis with state [p, v, theta]."""
    k = 5.0 / 7.0 * g
    A = np.array([[0.0, 1.0, 0.0],
                  [0.0, -c, k],
                  [0.0, 0.0, -1.0 / tau]])
    B = np.array([[0.0], [0.0], [1.0 / tau]])
    return A, B


def design_gain(c, tau, dt, q_pos, q_vel, q_tilt, r, q_int=0.0, g=G, r_du=0.0):
    """LQR gain for one axis.

    Returns (K, Ad, Bd): K has 3 entries [pos, vel, tilt], then the integral
    gain when q_int > 0, then the last-command gain when r_du > 0; Ad, Bd are
    the 3-state model used by the observer and the predictor."""
    A, B = ball_model(c, tau, g)
    Ad, Bd = c2d(A, B, dt)
    n = 3 + (q_int > 0.0) + (r_du > 0.0)
    Aa, Ba = np.zeros((n, n)), np.zeros((n, 1))
    Aa[:3, :3], Ba[:3] = Ad, Bd
    q = [q_pos, q_vel, q_tilt]
    if q_int > 0.0:
        # integral state z_{k+1} = z_k + dt * p_k (forward Euler)
        Aa[3, 0], Aa[3, 3] = dt, 1.0
        q.append(q_int)
    N = np.zeros((n, 1))
    if r_du > 0.0:
        # last command w: x_{k+1} = Ad x + Bd (w + du), w_{k+1} = w + du
        Aa[:3, -1:], Aa[-1, -1], Ba[-1] = Bd, 1.0, 1.0
        q.append(r)                  # r (w + du)^2 = r w^2 + 2 r w du + r du^2
        N[-1, 0] = r
        R = np.array([[r + r_du]])
    else:
        R = np.array([[r]])
    K, _ = dlqr(Aa, Ba, np.diag(q), R, N)
    return K.ravel(), Ad, Bd


def age_state(pos, vel, theta, age, k, c):
    """Ball position and velocity ``age`` seconds after they were measured,
    by the model with the tilt held at theta: a = k theta - c v. Meant for an
    age of up to a few control periods (the path controller caps it)."""
    pos, vel = np.asarray(pos, float), np.asarray(vel, float)
    if age <= 0.0:
        return pos, vel
    a = k * np.asarray(theta, float) - c * vel
    return pos + vel * age + 0.5 * a * age * age, vel + a * age


# ------------------------------------------------------------------ controller
class LQRController:
    """Same interface as pid_law.PIDController: step / step_zero / reset."""

    def __init__(self, K, Ad, Bd, dt, delay, max_tilt, max_rate,
                 i_zone=0.02, i_max=0.0, du=False, k_ball=5.0 / 7.0 * G, c=0.0,
                 v_stall=0.0, v_hold=0.0, i_decay=0.0, i_cap_steady=False):
        """``du``: K ends with the last-command gain (design with r_du > 0).
        ``k_ball``, ``c``: the model's (5/7) g and rolling loss, for the tilt
        that holds a reference speed.
        ``v_stall`` > 0: stall integrator (see the module docstring), with
        ``v_hold`` and ``i_decay``; 0 keeps the plain integral.
        ``i_cap_steady``: with du, cap the integral's steady push
        K3 z / K_last at i_max (not K3 z)."""
        self.K = np.asarray(K, float).ravel()
        self.has_du = bool(du)
        self.k_ball, self.c = float(k_ball), float(c)
        self.Ad, self.Bd = np.asarray(Ad, float), np.asarray(Bd, float)
        self.dt = float(dt)
        self.n_delay = int(round(float(delay) / self.dt))
        self.max_tilt, self.max_rate = float(max_tilt), float(max_rate)
        self.i_zone, self.i_max = float(i_zone), float(i_max)
        self.has_int = len(self.K) - self.has_du == 4
        self.v_stall = float(v_stall)
        self.v_hold = max(float(v_hold), self.v_stall)
        self.i_decay = float(i_decay)
        self.i_cap_steady = bool(i_cap_steady)
        self.integral = np.zeros(2)
        self.u = np.zeros(2)          # last output (tilt_x, tilt_y)
        self.theta = np.zeros(2)      # estimated actual tilt per axis
        # commands sent but not yet acting on the board, oldest first
        self._pending = collections.deque([np.zeros(2)] * self.n_delay)
        # lag pole of the model, for the observer
        self._lag = float(self.Ad[2, 2])

    @classmethod
    def from_params(cls, model, weights, limits, rate_hz, g=G):
        dt = 1.0 / float(rate_hz)
        r_du = float(weights.get('r_du', 0.0))
        K, Ad, Bd = design_gain(model['c'], model['tau'], dt,
                                weights['q_pos'], weights['q_vel'],
                                weights['q_tilt'], weights['r'],
                                q_int=weights['q_int'], g=g, r_du=r_du)
        if weights.get('int_decoupled', False) and weights['q_int'] > 0.0:
            # gains of the q_int = 0 design; only the integral's steady push is added
            K0, _, _ = design_gain(model['c'], model['tau'], dt,
                                   weights['q_pos'], weights['q_vel'],
                                   weights['q_tilt'], weights['r'],
                                   q_int=0.0, g=g, r_du=r_du)
            ki = float(weights.get('ki', K[3] / (K[-1] if r_du > 0.0 else 1.0)))
            k3 = ki * (K0[-1] if r_du > 0.0 else 1.0)
            K = np.concatenate([K0[:3], [k3], K0[3:]])
        return cls(K, Ad, Bd, dt, model['delay'], limits['max_tilt'],
                   limits['max_rate'], i_zone=weights['i_zone'],
                   i_max=weights['i_max'], du=r_du > 0.0,
                   k_ball=5.0 / 7.0 * g, c=model['c'],
                   v_stall=weights.get('v_stall', 0.0), v_hold=weights.get('v_hold', 0.0),
                   i_decay=weights.get('i_decay', 0.0),
                   i_cap_steady=weights.get('i_cap_steady', False))

    def reset(self):
        """Clear the integrator (the output and the observer keep going)."""
        self.integral[:] = 0.0

    # -------------------------------------------------------------- internals
    def _limit(self, u_des, dt):
        u_sat = np.clip(u_des, -self.max_tilt, self.max_tilt)
        step = self.max_rate * max(dt, 0.0)
        return self.u + np.clip(u_sat - self.u, -step, step)

    def _advance(self, u_out):
        """Send u_out: the command that has waited out the delay starts acting,
        and the observed tilt follows it for one period."""
        if self.n_delay > 0:
            self._pending.append(u_out.copy())
            acting = self._pending.popleft()
        else:
            acting = u_out
        self.theta = self._lag * self.theta + (1.0 - self._lag) * acting
        self.u = u_out

    def _predict(self, e, v):
        """State [e, v, theta] per axis, predicted n_delay steps ahead with the
        commands already in flight. Returns a 3 x 2 array (rows: state)."""
        x = np.vstack([e, v, self.theta])
        for u in self._pending:
            x = self.Ad @ x + self.Bd @ u.reshape(1, 2)
        return x

    # -------------------------------------------------------------- interface
    def state_now(self, pos, vel, age):
        """(pos, vel) of a ball state ``age`` seconds old, moved to now."""
        return age_state(pos, vel, self.theta, age, self.k_ball, self.c)

    def steady_tilt(self, v_ref):
        """Tilt that holds the ball at v_ref against the model's rolling loss."""
        return self.c * np.asarray(v_ref, float) / self.k_ball

    def step(self, target, pos, vel, dt, v_ref=None):
        """One control step. Returns np.array([tilt_x, tilt_y]) in rad.

        ``target`` and ``v_ref`` are the reference for the predicted state,
        i.e. ``delay`` ahead (v_ref None: a fixed target)."""
        e = np.asarray(pos, float) - np.asarray(target, float)
        v = np.asarray(vel, float)
        x = self._predict(e, v)
        u_ref = np.zeros(2)
        if v_ref is not None:
            u_ref = self.steady_tilt(v_ref)
            x[1] -= np.asarray(v_ref, float)
            x[2] -= u_ref

        in_zone = np.abs(e) < self.i_zone
        if self.has_du:
            # u_k = u_{k-1} + du, du = -K [x; z; u_{k-1} - u_ref]
            u_des = self.u - self.K[:3] @ x - self.K[-1] * (self.u - u_ref)
        else:
            u_des = u_ref - self.K[:3] @ x
        if self.has_int:
            if self.v_stall > 0.0:
                # stall integrator, as the PID's: build up only while the ball is stalled
                speed = np.linalg.norm(v)
                stalled = speed < self.v_stall
                if stalled:
                    integral_new = np.where(in_zone, self.integral + e * dt, self.integral)
                elif speed < self.v_hold:
                    integral_new = self.integral.copy()
                elif self.i_decay > 0.0:
                    integral_new = self.integral * np.exp(-max(dt, 0.0) / self.i_decay)
                else:
                    integral_new = np.zeros(2)
            else:
                stalled = True
                integral_new = np.where(in_zone, self.integral + e * dt, 0.0)
            if self.i_max > 0.0 and abs(self.K[3]) > 0.0:
                lim = self.i_max / abs(self.K[3])
                if self.i_cap_steady and self.has_du:
                    lim *= abs(self.K[-1])   # steady push is K3 z / K_last
                integral_new = np.clip(integral_new, -lim, lim)
            u_des = u_des - self.K[3] * integral_new

        u_out = self._limit(u_des, dt)

        if self.has_int:
            # freeze an axis whose output is limited when integrating would
            # drive it further into the limit (same rule as the PID)
            limited = np.abs(u_des - u_out) > 1e-12
            drive = -self.K[3] * e                  # sign of the integral's push
            winding = limited & (np.sign(drive) == np.sign(u_des - u_out))
            self.integral = np.where(winding & in_zone & stalled, self.integral,
                                     integral_new)

        self._advance(u_out)
        return u_out.copy()

    def step_zero(self, dt):
        """Ramp the tilt back to zero (rate limited) and clear the integrator."""
        self.reset()
        u_out = self._limit(np.zeros(2), dt)
        self._advance(u_out)
        return u_out.copy()
