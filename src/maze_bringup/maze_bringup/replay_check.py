"""replay_check <original bag> <replay bag>: does a replayed tilt_control's output match what the arm did?

The original bag has the measured joint velocities (/joint_states); the replay bag has the velocity
commands tilt_control computed from the same inputs (/forward_velocity_controller/commands, from
replay_tilt_control.sh). Per joint: the correlation at the best lag, the lag (measured after command,
ms) and the RMS difference (rad/s). The UR follows a velocity command within a few ms, so on the
joints that move, corr > 0.9 and a lag of 0-20 ms mean the rebuilt commands are what was sent.
Both are put on one clock by the first /board/tilt_cmd each bag has (the replay records it too); without
one, by each bag's first message.
"""
import argparse
import json

import numpy as np

from maze_bringup.bag_vibration import VEL_CMD, read_bag

FS = 500.0
MAX_LAG = 0.1  # s


def replay_check(orig, replay):
    o = read_bag(orig, ["/joint_states", "/board/tilt_cmd"])
    rep = read_bag(replay, [VEL_CMD, "/board/tilt_cmd"])
    js, cmd = o.get("/joint_states"), rep.get(VEL_CMD)
    if not js or not cmd:
        raise ValueError(f"need /joint_states in {orig} and {VEL_CMD} in {replay}")
    # /joint_states times are header stamps, tilt_cmd receive times: a constant offset of a few ms, which
    # shows up in lag_ms
    t0o = o["/board/tilt_cmd"]["t"][0] if "/board/tilt_cmd" in o else js["t"][0]
    t0r = rep["/board/tilt_cmd"]["t"][0] if "/board/tilt_cmd" in rep else cmd["t"][0]
    tj, qd = js["t"] - t0o, js["qd"]
    tc, u = cmd["t"] - t0r, cmd["data"]
    grid = np.arange(max(tj[0], tc[0]) + MAX_LAG, min(tj[-1], tc[-1]) - MAX_LAG, 1 / FS)
    lags = np.arange(-int(MAX_LAG * FS), int(MAX_LAG * FS) + 1)
    corr, rms, best = [], [], []
    for j in range(min(qd.shape[1], u.shape[1])):
        a = np.interp(grid, tc, u[:, j])          # command
        b = np.interp(grid, tj, qd[:, j])          # measured
        if np.std(a) < 1e-9 or np.std(b) < 1e-9:
            corr.append(float("nan")), rms.append(float(np.sqrt(np.mean((a - b) ** 2)))), best.append(np.nan)
            continue
        cs = []
        for k in lags:                             # measured at t + k/FS vs command at t
            x, y = (a[:len(a) - k], b[k:]) if k >= 0 else (a[-k:], b[:len(b) + k])
            cs.append(np.corrcoef(x, y)[0, 1])
        i = int(np.nanargmax(cs))
        corr.append(float(cs[i]))
        best.append(lags[i] / FS * 1e3)
        rms.append(float(np.sqrt(np.mean((a - b) ** 2))))
    w = [np.std(np.interp(grid, tj, qd[:, j])) for j in range(len(corr))]
    moving = [j for j in range(len(corr)) if np.isfinite(best[j]) and w[j] > 0.1 * max(w)]
    lag = float(np.median([best[j] for j in moving])) if moving else float("nan")
    return {"corr": corr, "lag_ms": lag, "lag_ms_per_joint": best, "rms_err": rms, "moving_joints": moving}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("orig")
    ap.add_argument("replay")
    args = ap.parse_args(argv)
    r = replay_check(args.orig, args.replay)
    print(json.dumps(r, indent=1, default=float))


if __name__ == "__main__":
    main()
