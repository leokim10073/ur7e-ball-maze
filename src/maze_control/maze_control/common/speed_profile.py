"""Reference speed along a path (pure numpy, no ROS), shared by the MPC and
the LQR: v_ref on straights, v_turn at a 90 deg turn, at most a_ref of speed
change along the arc, and a linear ramp to 0 over the last slow_dist."""

import numpy as np

PROFILE_DS = 1e-3         # arc-length grid of the profile [m]


def check_positive(prefix, **vals):
    """Raise ValueError for a given value that is not > 0 (None is skipped)."""
    for name, val in vals.items():
        if val is not None and not float(val) > 0.0:
            raise ValueError(f'{prefix}.{name} must be > 0, got {val}')


def build_profile(tracker, v_ref, v_turn, a_ref=np.inf, corner_window=0.02,
                  ds=PROFILE_DS):
    """Reference speed over arc length of the tracker's path, as (s, v) arrays
    (None without a path); the goal ramp is applied later by ``speed_at``.

    The turn at s is the angle phi between the chords [s - 2w, s - w] and
    [s + w, s + 2w] (w = corner_window): they skip the corner itself, so a
    90 deg bend straightened into two 45 deg bends (a diagonal shorter than
    2w) still reads as 90 deg, and a 5 mm staircase averages out. The cap
    keeps the velocity change of the turn, 2 v sin(phi / 2), at that of
    v_turn through 90 deg: v_cap = v_turn sqrt(2) / (2 sin(phi / 2)). Then the
    speed changes by at most a_ref along the arc, so the reference brakes
    before a corner and speeds up after it."""
    if not tracker.has_path:
        return None
    L = tracker.length
    n = max(int(np.ceil(L / ds)) + 1, 2)
    s = np.linspace(0.0, L, n)
    if v_turn >= v_ref or L == 0.0:
        return s, np.full(n, float(v_ref))

    def at(q):
        q = np.clip(q, 0.0, L)
        return np.stack([np.interp(q, tracker._s, tracker.points[:, k]) for k in (0, 1)], 1)

    w = corner_window
    back = at(s - w) - at(s - 2 * w)
    fwd = at(s + 2 * w) - at(s + w)
    nb, nf = np.linalg.norm(back, axis=1), np.linalg.norm(fwd, axis=1)
    ok = (nb > 1e-9) & (nf > 1e-9)
    cos_phi = np.ones(n)
    cos_phi[ok] = np.einsum('ij,ij->i', back[ok], fwd[ok]) / (nb[ok] * nf[ok])
    sin_half = np.sqrt(np.clip((1.0 - cos_phi) / 2.0, 0.0, 1.0))
    with np.errstate(divide='ignore'):
        v = np.minimum(v_ref, v_turn * np.sqrt(2.0) / (2.0 * sin_half))
    if np.isfinite(a_ref):
        dv2 = 2.0 * a_ref * (s[1] - s[0])
        vl = v.tolist()
        for i in range(n - 2, -1, -1):           # brake before corners
            vl[i] = min(vl[i], (vl[i + 1] ** 2 + dv2) ** 0.5)
        for i in range(1, n):                    # speed up after them
            vl[i] = min(vl[i], (vl[i - 1] ** 2 + dv2) ** 0.5)
        v = np.array(vl)
    return s, v


def speed_at(profile, s, length, v_ref, slow_dist):
    """Reference speed at arc length s: the profile (v_ref without one),
    ramped down linearly to 0 over the last slow_dist of the path."""
    ramp = float(np.clip((length - s) / max(slow_dist, 1e-9), 0.0, 1.0))
    if profile is None:
        return v_ref * ramp
    grid, v = profile
    return float(np.interp(s, grid, v)) * ramp
