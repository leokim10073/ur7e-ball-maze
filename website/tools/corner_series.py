"""Align runs of the three controllers by how far along the route the ball is."""
import glob
import json
import os
import sys

import numpy as np


def progress_along(route, xy):
    """Path progress s (m) and signed cross-track (m, left of travel positive) of each point in xy."""
    route = np.asarray(route, float)
    xy = np.atleast_2d(np.asarray(xy, float))
    a, b = route[:-1], route[1:]
    seg = b - a
    L = np.linalg.norm(seg, axis=1)
    s0 = np.concatenate([[0.0], np.cumsum(L)])[:-1]
    d = xy[:, None, :] - a[None]
    u = np.clip((d * seg[None]).sum(2) / np.maximum(L, 1e-12) ** 2, 0, 1)
    foot = a[None] + u[..., None] * seg[None]
    dist = np.linalg.norm(xy[:, None] - foot, axis=2)
    k = dist.argmin(1)
    i = np.arange(len(xy))
    s = s0[k] + u[i, k] * L[k]
    t = seg[k] / L[k, None]
    r = xy - foot[i, k]
    cross = t[:, 0] * r[:, 1] - t[:, 1] * r[:, 0]
    return s, cross


def first_pass(s):
    """Indices where s reaches a new maximum: the ball's first pass through each point of the route."""
    s = np.asarray(s, float)
    run_max = np.maximum.accumulate(s)
    keep = np.concatenate([[True], s[1:] > run_max[:-1]])
    return np.flatnonzero(keep)


def resample_on_progress(s, signals, grid_s):
    """Each signal sampled on grid_s using the first pass; past either end it holds the end value."""
    k = first_pass(s)
    return {name: np.interp(grid_s, np.asarray(s)[k], np.asarray(v, float)[k]) for name, v in signals.items()}


def route_tangent(route, s):
    """Unit tangent of the route at progress s (N x 2)."""
    route = np.asarray(route, float)
    seg = np.diff(route, axis=0)
    L = np.linalg.norm(seg, axis=1)
    edges = np.concatenate([[0.0], np.cumsum(L)])
    k = np.clip(np.searchsorted(edges, np.atleast_1d(s), side="right") - 1, 0, len(seg) - 1)
    return seg[k] / L[k, None]


def split_along_across(tangent, vec):
    """Components of vec along the tangent and across it (left of travel positive)."""
    along = (tangent * vec).sum(1)
    across = tangent[:, 0] * vec[:, 1] - tangent[:, 1] * vec[:, 0]
    return along, across


def track(d, route, grid_s, video_t=None):
    """One run's signals on grid_s: the ball's first pass through the corner window."""
    xy = np.c_[d["x"], d["y"]]
    s, cross = progress_along(route, xy)
    tan = route_tangent(route, s)
    cmd = np.nan_to_num(np.c_[d["tilt_cmd_x"], d["tilt_cmd_y"]])
    st = np.c_[d["tilt_state_x"], d["tilt_state_y"]]
    ca, cx = split_along_across(tan, cmd)
    sa, sx = split_along_across(tan, st)
    sig = {"t": d["stamp"] - d["stamp"][0], "x": d["x"] * 1000, "y": d["y"] * 1000, "cross_mm": cross * 1000,
           "speed": np.hypot(d["vx"], d["vy"]),
           "cmd_along_deg": np.degrees(ca), "cmd_across_deg": np.degrees(cx),
           "state_along_deg": np.degrees(sa), "state_across_deg": np.degrees(sx)}
    if video_t is not None:
        sig["video_t"] = video_t
    out = resample_on_progress(s, sig, grid_s)
    return {k: np.round(v, 4).tolist() for k, v in out.items()}


def video_times(bag, stamps, fps):
    """Video time of the bag image nearest each stamp (video frame i is bag image i)."""
    sys.path.insert(0, os.path.dirname(__file__))
    import bagread
    ts = np.array([bagread.parse_compressed_image(m)[0] for _, m in
                   bagread.read_topic(bag, "/camera/image_raw/compressed")])
    idx = np.clip(np.searchsorted(ts, stamps), 1, len(ts) - 1)
    idx -= (stamps - ts[idx - 1]) < (ts[idx] - stamps)
    return idx / fps


# Notes shown under the chapter 05 plots. Each is pinned to a point of the corner (mm from its start) and
# says only what the plotted runs show; the numbers come from series.json.
NOTES = {
    "robot": [
        {"mm": 172, "text": "PID takes these 250 mm in 2.2 s, against 3.6 s for LQR and 3.5 s for MPC, "
                            "and its worst miss is the smallest of the three: 14 mm, here on the diagonal."},
        {"mm": 180, "text": "The MPC run is pushed to the right of the route on the diagonal, 24 mm at most, "
                            "and needs the rest of the corner to come back."},
        {"mm": 224, "text": "LQR and MPC both slow almost to a stop near the end of the diagonal "
                            "(0.03 and 0.01 m/s) while they pull the ball back toward the route."},
    ],
    "sim": [
        {"mm": 116, "text": "In MuJoCo, PID and LQR swing 5 to 6 mm to the left of the route as they pass under "
                            "the end of the wall."},
        {"mm": 132, "text": "MPC stays within 2.2 mm of the route through the whole corner."},
        {"mm": 0, "text": "All three take about 2.5 s here in MuJoCo. On the robot the same code misses by 14 to "
                          "24 mm; the chapter on putting it together looks at why."},
    ],
}


def main(out_path=None):
    sys.path.insert(0, os.path.dirname(__file__))
    import cv2
    import pick_corner as pc
    out_path = out_path or os.path.join(pc.OUT, "corner", "series.json")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    route = pc.l2_route()
    grid = np.round(np.arange(pc.CORNER_S[0], pc.CORNER_S[1] + 1e-9, 0.002), 4)
    bag_root = os.path.expanduser("~/Downloads/20261209")
    out = {"window": list(pc.CORNER_S), "grid_s": grid.tolist(), "robot": {}, "sim": {},
           "sources": {"robot": "12/09 record runs (docs/data/stage5_2026-12-09)",
                       "sim": "MuJoCo batch of 12/10 (docs/data/sim_2026-12-10_main/L2)"},
           "notes": NOTES}
    for c in ("pid", "lqr", "mpc"):
        d = pc.load_states(os.path.join(pc.REPO, "docs/data/stage5_2026-12-09", f"{c}_record", pc.RUNS[c]))
        bag = glob.glob(os.path.join(bag_root, pc.BAGS[c], "*.db3"))[0]
        fps = cv2.VideoCapture(os.path.join(bag_root, pc.BAGS[c] + ".mp4")).get(cv2.CAP_PROP_FPS)
        out["robot"][c] = {"run": pc.RUNS[c], "fps": fps,
                           **track(d, route, grid, video_times(bag, d["stamp"], fps))}
        ds = pc.load_states(os.path.join(pc.REPO, "docs/data/sim_2026-12-10_main/L2", c, pc.SIM_RUNS[c]))
        out["sim"][c] = {"run": pc.SIM_RUNS[c], **track(ds, route, grid)}
    json.dump(out, open(out_path, "w"))
    return out


if __name__ == "__main__":
    main()
