"""Offline metrics for the 2026-12-09 afternoon robot bags (read only; nothing written to the repo).

Uses the repo's own RunRecorder (maze_bringup/metrics.py) so the numbers match run_report:
run start = first /maze/path, goal = ball centre inside the goal pocket, wall contact = ball
surface within 0.5 mm of a CAD wall (from /ball/state).
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

REPO = Path(__file__).resolve().parents[5]  # repo root
DATA = Path(sys.argv[1])
OUT = Path(sys.argv[2])


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


metrics = load(REPO / 'src/maze_bringup/maze_bringup/metrics.py', 'metrics')
cad = load(REPO / 'src/maze_cad_map/maze_cad_map/cad_map.py', 'cad_map')
params, levels = cad.load_cad(REPO / 'maze_CAD/scripts')
half = params.P['base'] / 2
WALLS = {lv: [((x - half) / 1000, (x + w - half) / 1000, (y - half) / 1000, (y + h - half) / 1000)
              for x, y, w, h in params.wall_rects(levels.LEVELS[lv])] for lv in ('L1', 'L2')}

ts = get_typestore(Stores.ROS2_HUMBLE)
add = {}
for f in (REPO / 'src/maze_interfaces/msg').glob('*.msg'):
    add.update(get_types_from_msg(f.read_text(), f'maze_interfaces/msg/{f.stem}'))
ts.register(add)

TOPICS = ('/maze/map', '/maze/path', '/ball/state', '/board/tilt_cmd', '/board/tilt_state')
rows, traces = [], {}
for bag in sorted(p for p in DATA.glob('*_record/*') if p.is_dir()):
    ctrl = bag.parent.name.split('_')[0]
    level, run = bag.name.split('_')[0], bag.name.split('_')[1]
    rec = None
    ball, cmd, tilt = [], [], []
    with Reader(bag) as r:
        t0 = r.start_time
        dur = (r.end_time - r.start_time) / 1e9
        conns = [c for c in r.connections if c.topic in TOPICS]
        for c, t, raw in r.messages(connections=conns):
            m = ts.deserialize_cdr(raw, c.msgtype)
            tt = (t - t0) / 1e9
            if c.topic == '/maze/map' and rec is None:
                rec = metrics.RunRecorder(goal=(m.goal.x, m.goal.y), goal_radius=m.goal.radius,
                                          ball_radius=0.0125, walls=WALLS[level])
            elif rec is None:
                continue
            elif c.topic == '/maze/path':
                pts = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])
                if len(pts):
                    rec.on_route(tt, pts)
            elif c.topic == '/ball/state':
                stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                rec.on_state(tt, stamp, m.x, m.y, m.vx, m.vy, bool(m.tracking_ok))
                ball.append((tt, m.x, m.y, m.vx, m.vy, int(m.tracking_ok)))
            elif c.topic == '/board/tilt_cmd':
                rec.on_tilt_cmd(m.tilt_x, m.tilt_y)
                cmd.append((tt, m.tilt_x, m.tilt_y))
            elif c.topic == '/board/tilt_state':
                rec.on_tilt_state(m.tilt_x, m.tilt_y)
                tilt.append((tt, m.tilt_x, m.tilt_y))
    s = rec.summary() if rec else {}
    b = np.array(ball)
    t_start = rec.start_time if rec else np.nan
    t_end = rec.goal_time if (rec and rec.goal_time) else b[-1, 0]
    seg = b[(b[:, 0] >= t_start) & (b[:, 0] <= t_end)]
    sp = np.hypot(seg[:, 3], seg[:, 4])
    dt = np.diff(seg[:, 0], append=seg[-1, 0])
    still = sp < 0.01
    # stalls: runs of |v| < 1 cm/s longer than 0.5 s (after the first move)
    moved = np.argmax(sp > 0.03) if np.any(sp > 0.03) else len(sp)
    stalls, i = [], moved
    while i < len(sp):
        if still[i]:
            j = i
            while j < len(sp) and still[j]:
                j += 1
            d = seg[j - 1, 0] - seg[i, 0]
            if d > 0.5:
                stalls.append((round(float(d), 2), round(float(seg[i, 1]) * 1e3), round(float(seg[i, 2]) * 1e3)))
            i = j
        else:
            i += 1
    c = np.array(cmd)
    ti = np.array(tilt)
    if len(c) and len(ti):
        cx = np.interp(ti[:, 0], c[:, 0], c[:, 1])
        cy = np.interp(ti[:, 0], c[:, 0], c[:, 2])
        msk = (ti[:, 0] >= t_start) & (ti[:, 0] <= t_end)
        trk = float(np.degrees(np.sqrt(np.mean((cx[msk] - ti[msk, 1]) ** 2 + (cy[msk] - ti[msk, 2]) ** 2))))
        sat = float(100 * np.mean(np.maximum(np.abs(cx[msk]), np.abs(cy[msk])) > np.radians(4.5)))
    else:
        trk = sat = float('nan')
    path_len = float(np.sum(np.hypot(np.diff(seg[:, 1]), np.diff(seg[:, 2]))))
    row = dict(controller=ctrl, level=level, run=run, bag_s=round(dur, 1),
               success=bool(s.get('success')), time_s=round(s.get('time_to_goal_s', np.nan), 2),
               wall_hits=s.get('wall_hits'), replans=s.get('replans'),
               xt_mean_mm=round(s.get('cross_track_mean_mm', np.nan), 1),
               xt_max_mm=round(s.get('cross_track_max_mm', np.nan), 1),
               min_clear_mm=round(s.get('min_wall_clearance_mm', np.nan), 1),
               max_cmd_deg=round(s.get('max_tilt_cmd_deg', np.nan), 2),
               tilt_track_rms_deg=round(trk, 2), at_limit_pct=round(sat, 1),
               mean_speed_mm_s=round(1e3 * path_len / (t_end - t_start), 0) if t_end > t_start else np.nan,
               peak_speed_mm_s=round(1e3 * float(sp.max()), 0) if len(sp) else np.nan,
               stall_s=round(float(sum(d for d, _, _ in stalls)), 2), stalls=stalls,
               tracking_ok_pct=round(s.get('tracking_ok_pct', np.nan), 1),
               state_rate_hz=round(s.get('state_rate_hz', np.nan), 1),
               latency_ms=round(s.get('latency_median_ms', np.nan), 1))
    rows.append(row)
    traces[f'{ctrl}_{level}_{run}'] = dict(ball=seg[:, :3].tolist(), t0=t_start,
                                           cmd=[x for x in cmd if t_start <= x[0] <= t_end])
    print(json.dumps(row))
OUT.mkdir(parents=True, exist_ok=True)
(OUT / 'runs.json').write_text(json.dumps(rows, indent=1))
(OUT / 'traces.json').write_text(json.dumps(traces))
(OUT / 'walls.json').write_text(json.dumps(WALLS))
