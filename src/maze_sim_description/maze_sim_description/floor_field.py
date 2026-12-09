"""The real board's floor, as an extra force on the ball (FloorFieldPlugin in maze_sim_nodes).

The printed floor of the real board is not flat and not smooth (docs/real_robot_test_plan.md,
stages 3 and 4): local slopes of 0.5-1.3 deg that change from spot to spot, a Coulomb-like
rolling loss of 0.085 m/s^2, and a ball that does not start rolling below 1-2.5 deg of tilt.
MuJoCo's board is flat and its rolling friction is a small viscous-like loss, so the sim ball
never stalls. The plugin adds, on every physics step while the ball touches the floor:

- a slope force: m * g * (bias + the slope of a smooth random height field at the ball), in the
  board plane. The field is the sum of `waves` cosines of random direction, wavelength and phase,
  scaled so its slope has `field_rms_deg` rms; it is the gradient of a height, so a closed loop
  gains no energy. Fixed by `seed`: one floor for a whole batch, like the real board.
- a rolling loss of `coulomb_mps2` against the ball's velocity on the board (ramped in below
  V_SMOOTH so it does not chatter at rest).
- stiction: with the ball slower than `stick_speed` and the driving acceleration (gravity in the
  board plane plus the slope force) below g * sin(stiction_deg), a force that cancels the drive,
  so the ball stays put until the board tilts past the stiction angle. The force is minus
  gravity's board-plane pull, with no slope force on top: net zero.

Forces act at the ball's centre. A force F at the centre of a rolling ball gives 5/7 F/m, the same
as gravity, so a slope of s deg acts exactly like s deg of board tilt. The measured loss is an
acceleration of the rolling ball, so its force is 7/5 m * coulomb_mps2.

The plugin reads the numbers from the model's <numeric> "floor_field" (field_params below);
floor_force mirrors its force law so the tests can check it in Python.
"""

import numpy as np

NUMERIC = "floor_field"
G = 9.81
V_SMOOTH = 0.002  # m/s: the rolling loss ramps in linearly below this speed
HEADER = 6  # coulomb force/m, stiction accel, stick speed, bias ax, bias ay, waves


def field_params(floor):
    """The <numeric> "floor_field" data for a FloorConfig: [7/5 coulomb, g sin(stiction),
    stick_speed, g sin(bias_x), g sin(bias_y), K, then K x (kx, ky, amp, phase)]. Height
    h(p) = sum amp cos(k . p + phase), p in the board frame (m)."""
    rng = np.random.default_rng(floor.seed)
    lo, hi = (w / 1000.0 for w in floor.field_wavelength_mm)
    waves = []
    if floor.field_rms_deg > 0 and floor.waves > 0:
        # equal slope share per wave: E|grad h|^2 = sum amp^2 |k|^2 / 2
        share = np.tan(np.radians(floor.field_rms_deg)) * np.sqrt(2.0 / floor.waves)
        for _ in range(floor.waves):
            lam = rng.uniform(lo, hi)
            a = rng.uniform(0.0, 2.0 * np.pi)
            k = 2.0 * np.pi / lam
            waves += [k * np.cos(a), k * np.sin(a), share / k, rng.uniform(0.0, 2.0 * np.pi)]
    bx, by = floor.slope_bias_deg
    header = [1.4 * floor.coulomb_mps2, G * np.sin(np.radians(floor.stiction_deg)), floor.stick_speed,
              G * np.sin(np.radians(bx)), G * np.sin(np.radians(by)), len(waves) // 4]
    return [float(x) for x in header + waves]


def slope_accel(params, p):
    """Slope force per unit mass (m/s^2, board x, y) at board position p (m): bias - g grad h."""
    ax, ay = params[3], params[4]
    w = np.asarray(params[HEADER:]).reshape(-1, 4)
    for kx, ky, amp, ph in w:
        s = amp * np.sin(kx * p[0] + ky * p[1] + ph)  # grad h = -s k
        ax += G * s * kx
        ay += G * s * ky
    return np.array([ax, ay])


def floor_force(params, p, v, g_plane):
    """Force per unit mass (board x, y) on a ball touching the floor at board position p (m),
    moving at v (m/s, relative to the board), with gravity's board-plane component g_plane (m/s^2)."""
    a_slope = slope_accel(params, p)
    drive = np.asarray(g_plane, float) + a_slope
    speed = float(np.hypot(*v))
    if speed < params[2] and np.hypot(*drive) < params[1]:
        return -np.asarray(g_plane, float)  # cancel gravity's pull and add no slope: the ball stays
    if speed <= 0.0:
        return a_slope
    return a_slope - params[0] * min(1.0, speed / V_SMOOTH) * np.asarray(v, float) / speed
