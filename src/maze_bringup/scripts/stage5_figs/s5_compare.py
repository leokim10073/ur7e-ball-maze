"""Per-run numbers of the controller comparison (stage 5 record runs, 2026-12-09).

Units as s5_figstyle.load gives them: s, mm, mm/s, tilt in rad. A run is analysed over all of its states.csv,
which ends at the controller's own done check: trim_at_goal would cut a goal run at the first sample within 12 mm of
the goal, but no goal run of 2026-12-07 to 12-09 used here (record or Part 3) gets that close (closest 13.9 mm,
record runs 14.6-17.0 mm), so it cuts nothing. Time to goal is the span of states.csv, which can start later than
summary.yaml's count (PID L2 run 3 of the record set: 12.0 s against 12.6 s). Lost frames and phantom samples
('good' False) are left out.
"""
import os
import sys

import numpy as np
import yaml
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "maze_control"))
import s5_figstyle as fs  # noqa: E402
from maze_control.common.path_tracker import PathTracker  # noqa: E402
from maze_control.common.speed_profile import build_profile, speed_at  # noqa: E402
from maze_bringup.metrics import MPC_MODES, MPC_SOLVE_COLUMNS  # noqa: E402,F401

CONFIG = os.path.join(HERE, "..", "..", "..", "maze_control", "config")
MIN_REF_SPEED = 20.0   # mm/s, floor of the reference speed (the goal ramp goes to 0)
MAX_DT = 0.1           # s, longest step counted as time (a lost-frame gap is not)
SEGMENTS = ("straight", "turn", "held")
ON_LIMIT = 0.99        # a sample is on a limit at >= this share of it
BUDGET_MS = 12.0       # MPC solve budget
CMD_RATE = 60.0        # Hz, the command is resampled to this for the spectrum


def _settings(ctrl):
    with open(os.path.join(CONFIG, ctrl + ".yaml")) as f:
        p = yaml.safe_load(f)["maze_%s_controller" % ctrl]["ros__parameters"]
    ref = p["mpc"] if ctrl == "mpc" else p["reference"]   # PID / LQR: reference block; MPC: mpc block
    out = {k: ref[k] for k in ("v_ref", "v_turn", "a_ref", "corner_window", "slow_dist")}
    out.update(max_tilt=p["limits"]["max_tilt"], max_rate=p["limits"]["max_rate"])
    return out


SETTINGS = {c: _settings(c) for c in ("pid", "lqr", "mpc")}


def resample(points, ds=1.0):
    """The polyline at ds mm spacing along its length (the end point is kept)."""
    pts = np.asarray(points, float)
    arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    q = np.r_[np.arange(0.0, arc[-1], ds), arc[-1]]
    return np.stack([np.interp(q, arc, pts[:, k]) for k in (0, 1)], 1)


def load_route(path):
    """Route CSV (x,y in m) -> (N, 2) mm at 1 mm spacing."""
    return resample(np.genfromtxt(path, delimiter=",", names=True).view(float).reshape(-1, 2) * 1e3)


def _arc(route):
    return np.r_[0.0, np.cumsum(np.hypot(*np.diff(route, axis=0).T))]


def turn_positions(route, min_angle_deg=45.0, window=20.0):
    """Arc length of each turn: heading over `window` after minus before differs by >= min_angle_deg."""
    arc = _arc(route); n = len(route)
    ds = arc[-1] / max(n - 1, 1); k = max(int(round(window / ds)), 1)
    idx = np.arange(k, n - k)
    back = route[idx] - route[idx - k]; fwd = route[idx + k] - route[idx]
    ang = np.degrees(np.abs(np.arctan2(back[:, 0] * fwd[:, 1] - back[:, 1] * fwd[:, 0],
                                       np.einsum("ij,ij->i", back, fwd))))
    hit = np.flatnonzero(ang >= min_angle_deg)
    if len(hit) == 0:
        return np.zeros(0)
    groups = np.split(hit, np.flatnonzero(np.diff(hit) > 1) + 1)
    return np.array([np.interp(idx[g].mean(), np.arange(n), arc) for g in groups])


def project(route, x, y, ahead=150.0, back=20.0):
    """(s, lateral) per sample: arc length and signed offset (left of travel > 0) of the nearest route point.
    Each sample is searched from `back` behind to `ahead` in front of the furthest arc length so far; a NaN
    sample gives NaN and leaves that progress alone."""
    arc = _arc(route); seg = np.diff(route, axis=0); sl = np.hypot(*seg.T)
    x = np.asarray(x, float); y = np.asarray(y, float)
    s_out = np.full(len(x), np.nan); lat = np.full(len(x), np.nan); prog = 0.0
    for n in range(len(x)):
        if not (np.isfinite(x[n]) and np.isfinite(y[n])):
            continue
        i0 = max(int(np.searchsorted(arc, prog - back, side="right")) - 1, 0)
        i1 = min(int(np.searchsorted(arc, prog + ahead, side="left")), len(seg))
        if i1 <= i0:
            i0, i1 = max(len(seg) - 1, 0), len(seg)
        a = route[i0:i1]; v = seg[i0:i1]; L = sl[i0:i1]
        p = np.array([x[n], y[n]]) - a
        r = np.clip(np.einsum("ij,ij->i", p, v) / L ** 2, 0.0, 1.0)
        # a segment is searched only within the window, as the controller's tracker clips to it
        s_seg = np.clip(arc[i0:i1] + r * L, prog - back, prog + ahead)
        r = (s_seg - arc[i0:i1]) / L
        foot = a + r[:, None] * v
        dist = np.hypot(*(np.array([x[n], y[n]]) - foot).T)
        k = int(np.argmin(dist))
        s_out[n] = s_seg[k]
        tan = v[k] / L[k]; off = np.array([x[n], y[n]]) - foot[k]
        lat[n] = dist[k] * (1.0 if tan[0] * off[1] - tan[1] * off[0] >= 0 else -1.0)
        prog = max(prog, s_out[n])
    return s_out, lat


def trim_at_goal(d, goal, radius=12.0):
    """Every array of d cut after the first sample within `radius` mm of the goal (all kept if never). A guard only:
    the runs end at the controller's own done check before this (see the module docstring), so it cuts nothing."""
    n = len(d["t"])
    near = np.flatnonzero(np.hypot(d["x"] - goal[0], d["y"] - goal[1]) < radius)
    m = int(near[0]) + 1 if len(near) else n
    return {k: (v[:m] if isinstance(v, np.ndarray) and len(v) == n else v) for k, v in d.items()}


def label_segments(d, s, turns, window=20.0, tmin=0.5):
    """'held' inside any fs.stalls(d, 10, tmin) span, else 'turn' within `window` mm (arc) of a turn, else 'straight'."""
    t = d["t"]; lab = np.full(len(t), "straight", dtype="<U8")
    s = np.asarray(s, float)
    for tn in turns:
        lab[np.abs(s - tn) <= window] = "turn"
    for t0, t1, _, _ in fs.stalls(d, 10.0, tmin):
        lab[(t >= t0) & (t <= t1)] = "held"
    return lab


def ref_speed(ctrl, route):
    """(s mm, v mm/s): the controller's speed profile along the route with the goal ramp, floored at 20 mm/s."""
    c = SETTINGS[ctrl]; tr = PathTracker(); tr.set_path(np.asarray(route, float) / 1e3)
    prof = build_profile(tr, c["v_ref"], c["v_turn"], c["a_ref"], c["corner_window"])
    v = np.array([speed_at(prof, q, tr.length, c["v_ref"], c["slow_dist"]) for q in prof[0]])
    return prof[0] * 1e3, np.maximum(v * 1e3, MIN_REF_SPEED)


def ideal_time(ctrl, route, s_end=None):
    """Time to drive the route from its start to arc length s_end (mm; default the route's end) at the controller's
    reference speed (ref_speed, with the goal ramp floored at 20 mm/s): integral of ds / v. A run stops about 10-17 mm
    before the route's end, on the floored ramp, so its ideal time is taken to its own last arc length (run_row)."""
    s, v = ref_speed(ctrl, route)
    cum = np.r_[0.0, np.cumsum(np.diff(s) * 0.5 * (1 / v[1:] + 1 / v[:-1]))]
    return float(cum[-1]) if s_end is None else float(np.interp(s_end, s, cum))


def along_speed(d, route, s):
    """Velocity along the route's tangent at arc length s, mm/s."""
    arc = _arc(route); seg = np.diff(route, axis=0)
    s = np.asarray(s, float); ok = np.isfinite(s)
    i = np.clip(np.searchsorted(arc, np.where(ok, s, 0.0), side="right") - 1, 0, len(seg) - 1)
    tan = seg[i] / np.hypot(*seg[i].T)[:, None]
    out = d["vx"] * tan[:, 0] + d["vy"] * tan[:, 1]
    return np.where(ok, out, np.nan)


def limit_share(u, limit, tol=0.01):
    """Share of the finite samples with |u| >= (1 - tol) * limit; NaN if none are finite."""
    u = np.asarray(u, float); u = u[np.isfinite(u)]
    return float(np.mean(np.abs(u) >= (1 - tol) * limit)) if len(u) else float("nan")


def _analyse(run_dir, ctrl, route, goal):
    with open(os.path.join(run_dir, "summary.yaml")) as f:
        summ = yaml.safe_load(f)
    d = fs.load(run_dir)
    end = summ.get("end")
    if end == "goal":
        d = trim_at_goal(d, goal)
    good = d["good"]
    s, lat = project(route, np.where(good, d["x"], np.nan), np.where(good, d["y"], np.nan))
    lab = label_segments(d, s, turn_positions(route))
    dt = np.minimum(np.r_[np.diff(d["t"]), np.nan], MAX_DT)
    dt[-1] = np.nanmedian(dt[:-1]) if len(dt) > 1 else 0.0
    rs, rv = ref_speed(ctrl, route)
    ratio = along_speed(d, route, s) / np.interp(s, rs, rv)
    return d, summ, good, s, lat, lab, dt, ratio


def _xt(xt):
    """Cross-track mean / p95 / max from the controller's own cross_track (to its current path, as summary.yaml)."""
    a = np.abs(xt[np.isfinite(xt)])
    if len(a) == 0:
        return dict(xt_mean=np.nan, xt_p95=np.nan, xt_max=np.nan)
    return dict(xt_mean=float(a.mean()), xt_p95=float(np.percentile(a, 95)), xt_max=float(a.max()))


def segment_rows(run_dir, ctrl, level, route, goal):
    """One dict per segment type: time, share of the time, median along / reference speed, cross-track, wall contacts
    and time in contact. A contact is one span of fs.wall_hits (as in run_row and wall_stats). wall_contacts counts
    each contact once, in the segment of its deepest sample; contact_time splits a contact's time (t[j] - t[i]) over
    the segments it passes through, each step between two good samples going to the segment of the first. So the
    three segments add up to the run's wall_contacts and contact_time."""
    d, summ, good, s, lat, lab, dt, ratio = _analyse(run_dir, ctrl, route, goal)
    total = float(dt[good].sum()); rows = []; t = d["t"]
    count = {seg: 0 for seg in SEGMENTS}; ctime = {seg: 0.0 for seg in SEGMENTS}
    for i, j, k in fs.wall_hits(d):
        count[str(lab[k])] += 1
        g = i + np.flatnonzero(good[i:j + 1])
        for a, b in zip(g[:-1], g[1:]):
            ctime[str(lab[a])] += float(t[b] - t[a])
    for seg in SEGMENTS:
        m = good & (lab == seg); r = ratio[m & np.isfinite(ratio)]
        rows.append(dict(run=os.path.basename(run_dir), ctrl=ctrl, level=level, segment=seg,
                         time_s=float(dt[m].sum()), share=float(dt[m].sum() / total) if total else np.nan,
                         speed_ratio=float(np.median(r)) if len(r) else np.nan, **_xt(d["xt"][m]),
                         wall_contacts=count[seg], contact_time=ctime[seg]))
    return rows


def run_row(run_dir, ctrl, level, route, goal):
    """The Part 1 numbers of one run as a dict (times s, lengths mm). s_end: the route arc length of the run's last
    tracked sample; ideal_time: the time to drive the route to s_end at the reference speed (ideal_time).
    Two held times: held_time is the sum of the held spans (first to last sample of each fs.stalls span, 10 mm,
    0.5 s; compare_history uses it); time_held is the sum of the sample steps of the samples labelled 'held', on
    the same basis as time_straight and time_turn, so the three add up to the run's time. time_held also counts the
    step after each span's last sample and leaves out the steps of lost frames inside a span, so the two differ by
    about one sample step per span."""
    d, summ, good, s, lat, lab, dt, ratio = _analyse(run_dir, ctrl, route, goal)
    total = float(dt[good].sum()); t = d["t"]
    r = ratio[good & np.isfinite(ratio)]
    hits = fs.wall_hits(d); held = fs.stalls(d, 10.0, 0.5)
    fin = s[np.isfinite(s)]; s_end = float(fin[-1]) if len(fin) else np.nan
    ideal = ideal_time(ctrl, route, s_end) if np.isfinite(s_end) else np.nan; end = summ.get("end")
    ttg = float(t[-1] - t[0]) if end == "goal" else np.nan
    lim = SETTINGS[ctrl]["max_tilt"]
    tilt = _either_share(d["tcx"], d["tcy"], lim) if "tcx" in d else np.nan   # same as gate: either axis on the limit
    row = dict(run=os.path.basename(run_dir), ctrl=ctrl, level=level, end=end,
               duration=float(t[-1] - t[0]), time_to_goal=ttg, s_end=s_end, ideal_time=ideal,
               time_ratio=ttg / ideal if end == "goal" else np.nan, replans=summ.get("replans"),
               speed_ratio=float(np.median(r)) if len(r) else np.nan,
               wall_contacts=len(hits), contact_time=float(sum(t[j] - t[i] for i, j, _ in hits)),
               held_spots=len(held), held_time=float(sum(b - a for a, b, _, _ in held)),
               stalls_2s=len(fs.stalls(d, 10.0, 2.0)), tilt_limit_share=tilt, **_xt(d["xt"][good]))
    for seg in SEGMENTS:
        m = good & (lab == seg)
        row["time_" + seg] = float(dt[m].sum()); row["share_" + seg] = float(dt[m].sum() / total) if total else np.nan
    return row


# ---- claim metrics T1-T7 and the constraint gate; each returns plain floats / ints for a CSV row ----

NAN = float("nan")


def load_cmd(path):
    """tilt_cmd CSV (t epoch s, tilt_x, tilt_y rad) -> dict t, x, y."""
    a = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    return dict(t=a["t"], x=a["tilt_x"], y=a["tilt_y"])


def load_solve(run_dir):
    """mpc_solve.csv of a run as a dict of columns (mode a string array), or None if the run has none."""
    path = os.path.join(run_dir, "mpc_solve.csv")
    if not os.path.exists(path):
        return None
    a = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8"))
    return {k: a[k] for k in a.dtype.names}


def cut_to_run(rec, d):
    """The samples of rec (dict of arrays with epoch time 't') inside the run's analysed span d['T']."""
    m = (rec["t"] >= d["T"][0]) & (rec["t"] <= d["T"][-1])
    return {k: np.asarray(v)[m] for k, v in rec.items()}


def _either_share(a, b, limit):
    """Share of the samples with both finite where |a| or |b| is on the limit; NaN if none."""
    a = np.asarray(a, float); b = np.asarray(b, float); ok = np.isfinite(a) & np.isfinite(b)
    on = (np.abs(a) >= ON_LIMIT * limit) | (np.abs(b) >= ON_LIMIT * limit)
    return float(np.mean(on[ok])) if ok.any() else NAN


def gate(d, cmd, ctrl):
    """Binding constraints: share of samples with either tilt axis on max_tilt (states.csv) and of command steps
    with either axis on max_rate (the bag command, cut to the run). rate_limit_share: |du| / dt between
    consecutive messages. rate_limit_share_step: |du| >= 0.99 * max_rate / 60 per message (the per-step limit of
    a 60 Hz controller), independent of the receive-time jitter."""
    c = SETTINGS[ctrl]; cmd = cut_to_run(cmd, d)
    tilt = _either_share(d["tcx"], d["tcy"], c["max_tilt"]) if "tcx" in d else NAN
    dt = np.diff(cmd["t"]); ok = dt > 0; dx = np.diff(cmd["x"]); dy = np.diff(cmd["y"])
    rate = _either_share(dx[ok] / dt[ok], dy[ok] / dt[ok], c["max_rate"])
    step = _either_share(dx, dy, c["max_rate"] / CMD_RATE)
    return dict(tilt_limit_share=tilt, rate_limit_share=rate, rate_limit_share_step=step, n_cmd=int(len(cmd["t"])))


def turn_stats(d, s, turns, ctrl, along=None, window=20.0, reach=100.0):
    """T1, one dict per turn (arc length in `turns`, ascending). along: along-route speed per sample, mm/s
    (default d['speed']). v_in: along speed `window` mm before the turn. brake_dist: how far before the turn
    the along speed first falls below 90 % of its median over the straight leading to it (0 if it never does,
    NaN if it never gets up to 90 %: 0 means no braking before the turn, NaN means no usable straight). overshoot: max cross-track in the `reach` mm after. hits: wall contacts
    from `window` before to `reach` after."""
    a = np.asarray(d["speed"] if along is None else along, float); s = np.asarray(s, float)
    ok = d["good"] & np.isfinite(s) & np.isfinite(a); xt = np.abs(d["xt"])
    hit_s = np.array([s[k] for _, _, k in fs.wall_hits(d)])
    v_turn = SETTINGS[ctrl]["v_turn"] * 1e3; rows = []
    for n, tn in enumerate(turns):
        near = np.flatnonzero(ok & (s >= tn - window) & (s <= tn))
        v_in = float(a[near[0]]) if len(near) else NAN
        leg = np.flatnonzero(ok & (s >= (0.0 if n == 0 else turns[n - 1] + window)) & (s <= tn))
        brake = NAN
        if len(leg):
            thr = 0.9 * np.median(a[leg]); up = np.flatnonzero(a[leg] >= thr)
            if len(up):
                after = leg[up[0]:]; below = np.flatnonzero(a[after] < thr)
                brake = float(tn - s[after[below[0]]]) if len(below) else 0.0
        out = np.isfinite(xt) & d["good"] & (s >= tn) & (s <= tn + reach)
        rows.append(dict(turn=n, turn_s=float(tn), v_in=v_in, v_in_over_v_turn=v_in / v_turn, brake_dist=brake,
                         overshoot=float(xt[out].max()) if out.any() else NAN,
                         hits=int(np.sum((hit_s >= tn - window) & (hit_s <= tn + reach)))))
    return rows


def saturation_stats(d, ctrl, off_path=10.0, after=1.0):
    """T2. off_path_given_on_limit: of the samples on the tilt limit (either axis), the share with cross-track
    > off_path mm; off_path_on_limit_share: the same count over ALL finite samples (on the limit and off the
    path). after_held_overshoot_*: max cross-track in the `after` s following each held spot (median and
    max over the spots)."""
    lim = ON_LIMIT * SETTINGS[ctrl]["max_tilt"]; given = share = NAN
    if "tcx" in d:
        on = (np.abs(d["tcx"]) >= lim) | (np.abs(d["tcy"]) >= lim)
        use = on & np.isfinite(d["tcx"]) & np.isfinite(d["tcy"]) & np.isfinite(d["xt"])
        fin = np.isfinite(d["tcx"]) & np.isfinite(d["tcy"]) & np.isfinite(d["xt"])
        if fin.any():
            share = float(np.sum(use & (np.abs(d["xt"]) > off_path)) / fin.sum())
        if use.any():
            given = float(np.mean(np.abs(d["xt"][use]) > off_path))
    peaks = []
    for _, t1, _, _ in fs.stalls(d, 10.0, 0.5):
        m = (d["t"] > t1) & (d["t"] <= t1 + after) & np.isfinite(d["xt"])
        if m.any():
            peaks.append(float(np.abs(d["xt"][m]).max()))
    return dict(off_path_on_limit_share=share, off_path_given_on_limit=given, held_spots=len(fs.stalls(d, 10.0, 0.5)),
                after_held_overshoot_median=float(np.median(peaks)) if peaks else NAN,
                after_held_overshoot_max=max(peaks) if peaks else NAN)


def wall_stats(d, solve=None):
    """T3: wall clearance median / 5th percentile (good samples), contacts and contact time. With the MPC solve
    log also the share of solves with slack > 0 and > 5 mm, and the median clearance (at the state sample nearest
    each solve) while slack <= 5 and while > 5. Slack is reported here, it is not a tilt/rate limit."""
    g = d["good"]; clr = d["clr"][g]; clr = clr[np.isfinite(clr)]; hits = fs.wall_hits(d); t = d["t"]
    out = dict(clr_median=float(np.median(clr)) if len(clr) else NAN,
               clr_p5=float(np.percentile(clr, 5)) if len(clr) else NAN,
               contacts=len(hits), contact_time=float(sum(t[j] - t[i] for i, j, _ in hits)))
    if solve is None:
        return out
    sv = cut_to_run(solve, d); slack = np.asarray(sv["slack_max_mm"], float)
    i = np.clip(np.searchsorted(d["T"], sv["t"]), 1, len(d["T"]) - 1) if len(d["T"]) > 1 else np.zeros(len(slack), int)
    i = np.where(np.abs(d["T"][i - 1] - sv["t"]) < np.abs(d["T"][i] - sv["t"]), i - 1, i) if len(d["T"]) > 1 else i
    c = np.where(g[i], d["clr"][i], np.nan) if len(slack) else np.zeros(0)
    fin = np.isfinite(slack)

    def med(m):
        m = m & np.isfinite(c)
        return float(np.median(c[m])) if m.any() else NAN
    out.update(slack_over_0_share=float(np.mean(slack[fin] > 0)) if fin.any() else NAN,
               slack_over_5_share=float(np.mean(slack[fin] > 5)) if fin.any() else NAN,
               clr_median_slack_le_5=med(fin & (slack <= 5)), clr_median_slack_gt_5=med(fin & (slack > 5)))
    return out


def command_stats(cmd):
    """T4 on a command already cut to the run: step-to-step RMS per axis (deg), share of the power above 2 Hz
    (Welch, 2 s segments, command resampled to 60 Hz, both axes added), reversals of du/dt per second per axis."""
    t = np.asarray(cmd["t"], float); out = {}; psd = 0.0; f = None
    span = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    for ax in ("x", "y"):
        u = np.asarray(cmd[ax], float); du = np.diff(u); du = du[np.isfinite(du)]
        out["step_rms_%s_deg" % ax] = float(np.degrees(np.sqrt(np.mean(du ** 2)))) if len(du) else NAN
        sg = np.sign(du[du != 0])
        out["reversals_per_s_%s" % ax] = float(np.sum(sg[1:] != sg[:-1]) / span) if span > 0 else NAN
        ok = np.isfinite(u)
        if ok.sum() >= 2 and span > 0:
            n = int(span * CMD_RATE) + 1
            if n >= 2 * CMD_RATE:
                f, p = signal.welch(np.interp(t[0] + np.arange(n) / CMD_RATE, t[ok], u[ok]), fs=CMD_RATE,
                                    nperseg=int(2 * CMD_RATE))
                psd = psd + p
    out["power_above_2hz"] = float(np.sum(psd[f > 2.0]) / np.sum(psd)) if f is not None and np.sum(psd) > 0 else NAN
    return out


def lateral_stats(d, lateral, labels, min_len=1.0):
    """T5, on the 'straight' samples only: RMS of the lateral offset after removing its mean per straight (a
    run of consecutive straight samples), and the frequency (Hz, 0.2-5) of the largest summed Lomb-Scargle
    peak over the straights at least `min_len` s long."""
    lat = np.asarray(lateral, float); m = (np.asarray(labels) == "straight") & np.isfinite(lat)
    cuts = np.flatnonzero(np.diff(np.r_[0, m.astype(int), 0]))
    freqs = np.arange(0.2, 5.0 + 1e-9, 0.05); power = np.zeros(len(freqs)); res = []
    for a, b in zip(cuts[::2], cuts[1::2]):
        r = lat[a:b] - lat[a:b].mean(); res.append(r)
        if b - a > 2 and d["t"][b - 1] - d["t"][a] >= min_len:
            power += signal.lombscargle(d["t"][a:b], r, 2 * np.pi * freqs)
    if not res:
        return dict(rms=NAN, freq=NAN)
    return dict(rms=float(np.sqrt(np.mean(np.concatenate(res) ** 2))),
                freq=float(freqs[np.argmax(power)]) if power.any() else NAN)


def solve_stats(solve):
    """T7: solve time median / p95 / max (ms), share over the 12 ms budget, count per mode, max n_fail."""
    ms = np.asarray(solve["solve_ms"], float); ms = ms[np.isfinite(ms)]; mode = np.asarray(solve["mode"])
    nf = np.asarray(solve["n_fail"], float); nf = nf[np.isfinite(nf)]
    out = dict(solve_ms_median=float(np.median(ms)) if len(ms) else NAN,
               solve_ms_p95=float(np.percentile(ms, 95)) if len(ms) else NAN,
               solve_ms_max=float(ms.max()) if len(ms) else NAN,
               over_budget_share=float(np.mean(ms > BUDGET_MS)) if len(ms) else NAN)
    out.update({"n_" + m: int(np.sum(mode == m)) for m in MPC_MODES})
    out["max_n_fail"] = int(nf.max()) if len(nf) else NAN
    return out
