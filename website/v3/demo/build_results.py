#!/usr/bin/env python3
"""Rebuild the Results chapter of website/v3/index.html (the five rows and their figures).

Numbers: robot = the 20 record runs of 2026-12-09 (docs/data/stage5_2026-12-09/COMPARISON.md and
compare/part1_runs.csv); sim = the 30 MuJoCo runs of 2026-12-10 on the same code
(docs/data/sim_2026-12-10_main, vs_robot_2026-12-09.md). Ranges are min, median, max over the runs.
Run from website/v3:  python3 -I demo/build_results.py
"""
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
import importlib.util
_sp = importlib.util.spec_from_file_location('gap_chart', HERE / 'gap_chart.py')
gap_chart = importlib.util.module_from_spec(_sp)
_sp.loader.exec_module(gap_chart)
PAGE = HERE.parent / "index.html"
C = {"PID": "#2A7AD5", "LQR": "#EE6F2D", "MPC": "#0FA985"}
INK, MUTE, RULE = "#10233F", "#506079", "#C3CEDB"
CT = ["PID", "LQR", "MPC"]
CORNER = [""]

# medians: sim (5 runs each, 2026-12-10) then robot (3-4 record runs each, 2026-12-09)
GAP = {
    "Time to goal (s)": {"L1": {"PID": (8.16, 8.61), "LQR": (8.05, 10.4), "MPC": (7.51, 11.2)},
                         "L2": {"PID": (14.9, 13.6), "LQR": (12.7, 20.1), "MPC": (11.7, 15.9)}},
    "Distance from the path (mm)": {"L1": {"PID": (2.43, 5.84), "LQR": (2.22, 7.32), "MPC": (1.23, 7.36)},
                                    "L2": {"PID": (2.33, 4.84), "LQR": (1.50, 4.32), "MPC": (1.24, 6.21)}},
    "Wall hits per run": {"L1": {"PID": (4, 9), "LQR": (1, 7.5), "MPC": (0, 12)},
                          "L2": {"PID": (17, 39), "LQR": (4, 38), "MPC": (1, 34.5)}},
}
# robot record runs: (min, median, max)
ROBOT = [
    ("Time / time asked for", "1 = as fast as asked", {
        "L1": {"PID": (1.12, 1.16, 1.40), "LQR": (0.911, 0.932, 0.954), "MPC": (1.91, 1.95, 2.06)},
        "L2": {"PID": (1.02, 1.17, 1.18), "LQR": (0.964, 1.16, 1.26), "MPC": (1.45, 1.75, 2.20)}}, 1.0),
    ("Distance from the path", "mm, mean", {
        "L1": {"PID": (4.31, 5.84, 6.89), "LQR": (5.81, 7.32, 8.42), "MPC": (5.79, 7.36, 9.44)},
        "L2": {"PID": (4.29, 4.84, 5.00), "LQR": (4.02, 4.32, 4.88), "MPC": (5.04, 6.21, 7.96)}}, None),
    ("Time touching a wall", "s per run", {
        "L1": {"PID": (0.181, 0.453, 0.779), "LQR": (0.342, 0.556, 0.716), "MPC": (0.514, 0.783, 0.918)},
        "L2": {"PID": (4.10, 4.14, 4.27), "LQR": (6.48, 7.73, 12.1), "MPC": (3.91, 4.62, 5.99)}}, None),
    ("Size of each command step", "degrees, x axis", {
        "L1": {"PID": (0.266, 0.271, 0.287), "LQR": (0.145, 0.155, 0.166), "MPC": (0.175, 0.177, 0.185)},
        "L2": {"PID": (0.287, 0.305, 0.317), "LQR": (0.150, 0.175, 0.181), "MPC": (0.190, 0.197, 0.215)}}, None),
    ("Fast wiggle in the command", "% of power above 2 Hz", {
        "L1": {"PID": (4.28, 4.77, 4.80), "LQR": (2.90, 3.20, 4.02), "MPC": (1.84, 1.88, 2.19)},
        "L2": {"PID": (7.38, 8.63, 8.82), "LQR": (6.34, 7.83, 7.92), "MPC": (4.30, 5.06, 5.99)}}, None),
]
# L1 time to goal (s), two sessions on 2026-12-09: (min, max)
SESS = {"Earlier session": {"PID": (8.5, 10.8), "LQR": (6.83, 10.0), "MPC": (7.01, 7.67)},
        "Recorded session": {"PID": (8.26, 10.4), "LQR": (10.1, 10.8), "MPC": (11.0, 11.9)}}


def fmt(v):
    return f"{v:.0f}" if float(v).is_integer() else (f"{v:.1f}" if v >= 3 else f"{v:.2f}")


def fmt1(v):
    return f"{v:.0f}" if float(v).is_integer() else f"{v:.1f}"


def gap_svg():
    """Six panels (three measures, two mazes): each controller's median in MuJoCo and on the robot."""
    pw, ph, gx, gy, top, left = 300, 230, 34, 40, 46, 44
    W = left + 3 * pw + 2 * gx + 6
    H = top + 2 * ph + gy + 10
    o = [f'<svg class="rsfig" viewBox="0 0 {W} {H}" role="img" aria-label="Medians in MuJoCo and on the robot for each '
         f'controller: time to goal, distance from the path and wall hits, on both mazes. All three get worse on the '
         f'robot; MPC and LQR by more than PID.">']
    for mi, (name, lv) in enumerate(GAP.items()):
        x0 = left + mi * (pw + gx)
        o.append(f'<text x="{x0 + pw / 2}" y="20" class="ttl" text-anchor="middle">{name}</text>')
        for li, level in enumerate(("L1", "L2")):
            y0 = top + li * (ph + gy)
            vals = lv[level]
            hi = max(max(v) for v in vals.values()) * 1.12
            xs, xr = x0 + 78, x0 + pw - 78
            y = lambda v: y0 + ph - 26 - v / hi * (ph - 52)
            o.append(f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="#fff" stroke="{RULE}"/>')
            if mi == 0:
                o.append(f'<text x="{left - 14}" y="{y0 + ph / 2}" class="lvl" text-anchor="middle" '
                         f'transform="rotate(-90 {left - 14} {y0 + ph / 2})">Maze {level}</text>')
            o.append(f'<text x="{xs}" y="{y0 + ph - 8}" class="ax" text-anchor="middle">MuJoCo</text>'
                     f'<text x="{xr}" y="{y0 + ph - 8}" class="ax" text-anchor="middle">Robot</text>')
            # spread labels so they do not sit on each other
            def spread(pts):
                pts = sorted(pts, key=lambda p: p[1])
                for i in range(1, len(pts)):
                    if pts[i][1] - pts[i - 1][1] < 15:
                        pts[i] = (pts[i][0], pts[i - 1][1] + 15)
                return dict(pts)
            ls = spread([(c, y(vals[c][0])) for c in CT])
            lr = spread([(c, y(vals[c][1])) for c in CT])
            for c in CT:
                a, b = vals[c]
                o.append(f'<line x1="{xs}" y1="{y(a):.1f}" x2="{xr}" y2="{y(b):.1f}" stroke="{C[c]}" stroke-width="3.5"/>'
                         f'<circle cx="{xs}" cy="{y(a):.1f}" r="5.5" fill="{C[c]}"/><circle cx="{xr}" cy="{y(b):.1f}" r="5.5" fill="{C[c]}"/>'
                         f'<text x="{xs - 12}" y="{ls[c] + 5:.1f}" class="v" fill="{C[c]}" text-anchor="end">{c} {fmt1(a)}</text>'
                         f'<text x="{xr + 12}" y="{lr[c] + 5:.1f}" class="v" fill="{C[c]}">{fmt1(b)}</text>')
    o.append("</svg>")
    return "".join(o)


def robot_svg():
    """Five measures by two mazes: each controller's range over the record runs, median marked."""
    pw, ph, gx, gy, top, left = 208, 118, 14, 30, 62, 44
    W = left + 5 * pw + 4 * gx + 4
    H = top + 2 * ph + gy + 6
    o = [f'<svg class="rsfig" viewBox="0 0 {W} {H}" role="img" aria-label="Five measures from the 20 recorded robot '
         f'runs, per controller and maze, as ranges with the median marked. No controller is best on all five.">']
    for mi, (name, unit, lv, ref) in enumerate(ROBOT):
        x0 = left + mi * (pw + gx)
        o.append(f'<text x="{x0 + pw / 2}" y="18" class="ttl" text-anchor="middle">{name}</text>'
                 f'<text x="{x0 + pw / 2}" y="38" class="ax" text-anchor="middle">{unit}</text>')
        for li, level in enumerate(("L1", "L2")):
            y0 = top + li * (ph + gy)
            vals = lv[level]
            hi = max(v[2] for v in vals.values()) * 1.08
            xa, xb = x0 + 46, x0 + pw - 44
            x = lambda v: xa + v / hi * (xb - xa)
            o.append(f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="#fff" stroke="{RULE}"/>')
            if mi == 0:
                o.append(f'<text x="{left - 14}" y="{y0 + ph / 2}" class="lvl" text-anchor="middle" '
                         f'transform="rotate(-90 {left - 14} {y0 + ph / 2})">Maze {level}</text>')
            if ref:
                o.append(f'<line x1="{x(ref):.1f}" x2="{x(ref):.1f}" y1="{y0 + 8}" y2="{y0 + ph - 8}" stroke="{MUTE}" '
                         f'stroke-width="1.2" stroke-dasharray="4 4"/>')
            for ci, c in enumerate(CT):
                lo, md, up = vals[c]
                yy = y0 + 26 + ci * 33
                o.append(f'<text x="{x0 + 8}" y="{yy + 5}" class="v" fill="{C[c]}">{c}</text>'
                         f'<line x1="{x(lo):.1f}" x2="{x(up):.1f}" y1="{yy}" y2="{yy}" stroke="{C[c]}" stroke-width="9" '
                         f'stroke-linecap="round" opacity=".38"/>'
                         f'<circle cx="{x(md):.1f}" cy="{yy}" r="6" fill="{C[c]}"/>'
                         f'<text x="{x0 + pw - 6}" y="{yy + 5}" class="v" fill="{INK}" text-anchor="end">{fmt(md)}</text>')
    o.append("</svg>")
    return "".join(o)


def metric_svg(i):
    """One measure from the recorded robot runs: range and median per controller, L1 above L2."""
    name, unit, lv, ref = ROBOT[i]
    W, ph, left, top, gy = 380, 112, 34, 6, 12
    H = top + 2 * ph + gy + 4
    o = [f'<svg class="rsfig" viewBox="0 0 {W} {H}" role="img" aria-label="{name}, {unit}: range and median per controller on both mazes">']
    for li, level in enumerate(("L1", "L2")):
        y0 = top + li * (ph + gy)
        vals = lv[level]
        hi = max(v[2] for v in vals.values()) * 1.08
        xa, xb = left + 52, W - 62
        x = lambda v: xa + v / hi * (xb - xa)
        o.append(f'<rect x="{left}" y="{y0}" width="{W - left - 2}" height="{ph}" fill="#fff" stroke="{RULE}"/>'
                 f'<text x="{left - 12}" y="{y0 + ph / 2}" class="lvl" text-anchor="middle" transform="rotate(-90 {left - 12} {y0 + ph / 2})">{level}</text>')
        if ref:
            o.append(f'<line x1="{x(ref):.1f}" x2="{x(ref):.1f}" y1="{y0 + 8}" y2="{y0 + ph - 8}" stroke="{MUTE}" stroke-width="1.2" stroke-dasharray="4 4"/>')
        for ci, c in enumerate(CT):
            lo, md, up = vals[c]
            yy = y0 + 24 + ci * 32
            o.append(f'<text x="{left + 10}" y="{yy + 5}" class="v" fill="{C[c]}">{c}</text>'
                     f'<line x1="{x(lo):.1f}" x2="{x(up):.1f}" y1="{yy}" y2="{yy}" stroke="{C[c]}" stroke-width="10" stroke-linecap="round" opacity=".38"/>'
                     f'<circle cx="{x(md):.1f}" cy="{yy}" r="6.5" fill="{C[c]}"/>'
                     f'<text x="{W - 10}" y="{yy + 5}" class="v" fill="{INK}" text-anchor="end">{fmt(md)}</text>')
    o.append("</svg>")
    return "".join(o)


def sess_svg():
    """Time to goal on L1 in two sessions of one day, drawn for a half-width column."""
    W, H, left, right = 600, 300, 64, 96
    lo, hi = 6, 13
    x = lambda v: left + (v - lo) / (hi - lo) * (W - left - right)
    o = [f'<svg class="rsfig" viewBox="0 0 {W} {H}" role="img" aria-label="Time to goal on maze L1 in two sessions of the '
         f'same day: MPC was the fastest in the earlier one, 7.0 to 7.7 seconds, and the slowest in the recorded one, '
         f'11.0 to 11.9 seconds.">']
    for si, (sname, vals) in enumerate(SESS.items()):
        y0 = 28 + si * 128
        o.append(f'<text x="{left}" y="{y0 - 8}" class="ttl">{sname}</text>'
                 f'<rect x="{left}" y="{y0}" width="{W - left - right}" height="96" fill="#fff" stroke="{RULE}"/>')
        for t in range(lo + 1, hi):
            o.append(f'<line x1="{x(t):.1f}" x2="{x(t):.1f}" y1="{y0}" y2="{y0 + 96}" stroke="{RULE}" stroke-dasharray="3 4"/>')
        for ci, c in enumerate(CT):
            a, b = vals[c]
            yy = y0 + 20 + ci * 28
            o.append(f'<line x1="{x(a):.1f}" x2="{x(b):.1f}" y1="{yy}" y2="{yy}" stroke="{C[c]}" stroke-width="14" stroke-linecap="round"/>'
                     f'<text x="{x(a) - 14:.1f}" y="{yy + 5}" class="v" fill="{C[c]}" text-anchor="end">{c}</text>'
                     f'<text x="{x(b) + 14:.1f}" y="{yy + 5}" class="v" fill="{INK}">{a:g}-{b:g} s</text>')
    for t in range(lo, hi + 1):
        o.append(f'<text x="{x(t):.1f}" y="{H - 6}" class="ax" text-anchor="middle">{t} s</text>')
    o.append("</svg>")
    return "".join(o)


def row(rid, dot, title, q, body):
    d = f'<span class="dot" aria-hidden="true">{dot}</span>' if dot else ""
    return (f'<div class="lstep" id="{rid}"><details><summary>{d}<span class="st"><b>{title}</b><span class="q">{q}</span>'
            f'</span><span class="plus" aria-hidden="true">+</span></summary>\n<div class="tgbody">{body}</div></details></div>\n')


SETTINGS = '''<div class="scroll"><table class="tgt">
<thead><tr><th></th><th class="n" style="color:#2A7AD5">PID</th><th class="n" style="color:#EE6F2D">LQR</th><th class="n" style="color:#0FA985">MPC</th></tr></thead>
<tbody>
<tr><td>Speed asked for on straights</td><td class="n">0.15 m/s</td><td class="n">0.10 m/s</td><td class="n">0.20 m/s</td></tr>
<tr><td>Speed asked for at a 90° turn</td><td class="n">0.06 m/s</td><td class="n">0.04 m/s</td><td class="n">0.08 m/s</td></tr>
<tr><td>Time the route takes at that speed, L1 / L2</td><td class="n">7.4 / 11.7 s</td><td class="n">11.1 / 17.4 s</td><td class="n">5.7 / 9.1 s</td></tr>
<tr><td>Cost on distance from the path</td><td class="n">gain k<sub>p</sub></td><td class="n">2500</td><td class="n">2500</td></tr>
<tr><td>Cost on changing the command</td><td class="n">none</td><td class="n">10 000</td><td class="n">20 000</td></tr>
<tr><td>Uses a model of the ball</td><td class="n">no</td><td class="n">yes</td><td class="n">yes</td></tr>
<tr><td>Knows the tilt limits and the walls</td><td class="n">no</td><td class="n">no</td><td class="n">yes</tr>
</tbody></table></div>'''


def build():
    def srow(c, v, turn, t, du, model, lim):
        sv = f'{v:.2f} m/s' if c == 'PID' else f'<mark>{v:.2f} m/s</mark>'
        return (f'<tr><td><b style="color:{C[c]}">{c}</b></td>'
                f'<td><span class="rsbar"><i style="width:{v / 0.20 * 100:.0f}%;background:{C[c]}"></i></span><span class="rsv">{sv}</span></td>'
                f'<td>{turn} m/s</td><td>{t}</td><td>{du}</td><td>{model}</td><td>{lim}</td></tr>')
    def line(c, expect, got, verdict, cls):
        return (f'<div class="rsl"><b style="color:{C[c]}">{c}</b><p>{expect}</p><p>{got}</p>'
                f'<span class="pill {cls}">{verdict}</span></div>')
    H = lambda x: f'<mark>{x}</mark>'
    r1 = ('<p>The three controllers were not set up to do the same thing, so <strong class="pkkey">time to goal partly measures the speed each one was asked for.</strong> We read each controller against its own target.</p>'
          '<div class="scroll"><table class="tgt rsset"><thead><tr><th></th><th>Target speed</th><th>At a turn</th>'
          '<th>Route time, L1 / L2</th><th>Cost on command change</th><th>Model</th><th>Limits and walls</th></tr></thead><tbody>'
          + srow("PID", 0.15, "0.06", "7.4 / 11.7 s", H("none"), "no", "no")
          + srow("LQR", 0.10, "0.04", "11.1 / 17.4 s", "10 000", "yes", "no")
          + srow("MPC", 0.20, "0.08", "5.7 / 9.1 s", H("20 000"), "yes", H("yes"))
          + '</tbody></table></div>'
          '<div class="rslines"><div class="rsl rslh"><span></span><span>Expected</span><span>On the robot</span><span></span></div>'
          + line("PID", "Quick, with a rough command.", f"1.16 and 1.17 times its target time. {H('The largest command steps')} in every run.", "as expected", "yes")
          + line("LQR", "Slow and steady, with a small command.", f"0.93 and 1.16 times its target time. {H('The smallest command steps')} in every run.", "as expected", "yes")
          + line("MPC", "The fastest, the smoothest, and clear of the walls.", f"{H('The least fast wiggle')} in every run, but {H('1.75-1.95 times its target time')} and as many wall hits as the others.", "partly", "no")
          + '</div>')
    r2 = ('<div class="cols even"><div><p>MuJoCo has the physics the controllers were designed for: a flat floor, a rigid board, the delay they expect. '
          'Five runs per controller and maze, each from a start moved by up to 3 mm.</p>'
          '<p><strong class="pkkey">Here the model-based controllers do what the theory says.</strong> MPC stays closest to the path '
          '(1.2 mm on both mazes) and almost never touches a wall. PID hits the most walls and missed the goal once on L2, where it timed out at 90 s.</p>'
          '<p class="note">Videos of two of these runs are in <a href="#sim2real">Integration</a>.</p></div>'
          '<div class="scroll"><table class="tgt">'
          '<thead><tr><th>MuJoCo, median of 5</th><th class="n">Reached</th><th class="n">Time (s)</th><th class="n">From the path (mm)</th><th class="n">Wall hits</th></tr></thead><tbody>'
          '<tr><td>L1 &nbsp;PID</td><td class="n">5 / 5</td><td class="n">8.2</td><td class="n">2.4</td><td class="n">4</td></tr>'
          '<tr><td>L1 &nbsp;LQR</td><td class="n">5 / 5</td><td class="n">8.1</td><td class="n">2.2</td><td class="n">1</td></tr>'
          '<tr class="hi"><td>L1 &nbsp;MPC</td><td class="n">5 / 5</td><td class="n">7.5</td><td class="n">1.2</td><td class="n">0</td></tr>'
          '<tr class="grp"><td>L2 &nbsp;PID</td><td class="n">4 / 5</td><td class="n">14.9</td><td class="n">2.3</td><td class="n">17</td></tr>'
          '<tr><td>L2 &nbsp;LQR</td><td class="n">5 / 5</td><td class="n">12.7</td><td class="n">1.5</td><td class="n">4</td></tr>'
          '<tr class="hi"><td>L2 &nbsp;MPC</td><td class="n">5 / 5</td><td class="n">11.7</td><td class="n">1.2</td><td class="n">1</td></tr>'
          '</tbody></table></div></div>')
    r3 = ('<p>The robot runs used the same commit as the MuJoCo runs above, so each arrow below is one controller moving from the simulator to the real board.</p>'
          f'<figure class="rswide">{gap_chart.var_c()}<figcaption>Medians, from the MuJoCo value (open dot) to the robot value (filled dot). In each panel the controller that changed most is on top, with its change in red. MuJoCo: 5 runs per controller and maze. Robot: the 20 recorded runs, 3 or 4 per controller and maze.</figcaption></figure>'
          '<p><strong class="pkkey">The controllers that did best in simulation lost the most on the robot.</strong> '
          'MPC went from 1.2 mm to 7.4 mm off the path on L1 and from 0 wall hits to 12. PID, the worst of the three in simulation, changed least: '
          'its time moved by +6% on L1 and −9% on L2, against +29% and +58% for LQR and +49% and +36% for MPC.</p>'
          '<div class="pk3 pk1"><div><p class="pkcf"><b class="cause">Likely cause</b>LQR and MPC steer through a model: a flat floor, a rigid board, one fixed delay. '
          'The printed board has seams and local slopes of 0.5-1.3°, the ball sticks until the tilt passes 1-2.5°, and the board resonates near 7.5 Hz. '
          'PID uses no model, so it has less to be wrong about. This is a reading of the data, not a test: the reference speeds also differ. '
          'See <a href="#sim2real">Sim to real</a>.</p></div></div>'
          '<h4 id="compare">The same corner in MuJoCo and on the robot</h4><span id="corner"></span>'
          '<p>The same corner at the end of L2, taken by all three. Switch between Robot and MuJoCo to see the gap on one stretch of the route. '
          'Each robot run shown is the middle one of its controller for this stretch, not the best.</p>' + CORNER[0])
    def met(i, title, unit, concl):
        return (f'<div class="rsm"><h5>{title}</h5><span class="rsu">{unit}</span>{metric_svg(i)}<p class="rscon">{concl}</p></div>')
    r4 = ('<p>All 20 recorded runs reached the goal. Three measures show how the controllers differ past that. '
          'Bar: range over the runs. Dot and number: median. Lower is better.</p>'
          '<div class="rs3 rsmets">'
          + met(0, "Time against the time asked for", "1 = exactly as fast as asked (dashed line)",
                '<b>PID and LQR ran near the speed they were asked for. MPC did not:</b> it took 1.5-2.2 times as long as its reference.')
          + met(3, "Size of each command step", "degrees, x axis",
                '<b>PID sends the roughest command in every run</b>, about 1.5 times the other two. LQR takes the smallest steps.')
          + met(4, "Fast wiggle in the command", "% of the command's power above 2 Hz",
                '<b>MPC sends the least fast wiggle in every run.</b> This is the one place where its larger cost on changing the command shows.')
          + '</div>'
          '<p><strong class="pkkey">Each controller delivered what its cost asks for.</strong> PID is quick and rough, LQR is slow and takes small steps, '
          'MPC is smooth but far from its target speed. None is better on all three.</p>'
          '<p class="note">Wall hits are not shown because the three overlap on both mazes: 4-13 per run on L1 and 27-47 on L2.</p>')
    r5 = ('<div class="lvA">'
          f'<figure style="margin:0">{sess_svg()}<figcaption>Time to goal on L1, two sessions on 9 December. Each bar spans the runs of one controller.</figcaption></figure>'
          '<div><p>Earlier on the same day, on the same L1 board, MPC took 7.0-7.7 s and beat PID in every run. '
          'In the recorded session later that day it took 11.0-11.9 s and was the slowest of the three in every run.</p>'
          '<div class="rs2 one">'
          '<p class="pkcf"><b class="cause">Cause: not known</b>The code and the settings were nearly the same in both sessions. '
          'A week later PID alone on L1 took 11.2-20.3 s, against 8.3-10.4 s here. <strong class="pkkey">The gap between sessions is as large as the gap between controllers</strong>, '
          'so this data cannot rank the three methods.</p>'
          '<p class="pkcf"><b class="fix">What would settle it</b>The same speeds and limits for all three, corridors that have real width, and more runs per case, first in MuJoCo. '
          'It is on our <a href="#next">list of next steps</a>.</p></div></div></div>')
    lad = ('<h3 class="lad" id="results-rows" style="margin-top:0">From what we asked for to what we got</h3>\n'
           '<p class="ladlead">Read in order: the settings, the simulator, the step to the robot, and the robot itself.</p>\n'
           '<div class="ladder">\n'
           + row("res-asked", 1, "What each controller was asked to do", "Different speeds and different costs, so the stopwatch alone cannot compare them.", r1)
           + row("res-sim", 2, "In simulation", "With the physics the controllers were designed for, MPC tracks closest and almost never touches a wall.", r2)
           + row("res-gap", 3, "Sim to real", "The same code on the robot. The controllers that did best in simulation lost the most.", r3)
           + row("res-robot", 4, "On the robot", "Each controller delivered what its cost asks for, and paid for it somewhere else.", r4)
           + row("res-stable", "", "Limitation: the ranking is not stable", "On the same day and board, MPC was the fastest on L1 in one session and the slowest in the next.", r5)
           + '</div>\n')
    return lad


def main():
    t = PAGE.read_text()
    a = t.index('<section id="results"')
    m = re.search(r'<div class="corner" id="corner-box">.*?</ul>\n</div>', t[a:], flags=re.S)
    CORNER[0] = m.group(0)
    s0 = t.index('<!--RESULTS-->')
    s1 = t.index('<!--/RESULTS-->') + len('<!--/RESULTS-->')
    vid = t.index('<h3 id="videos">', s1)
    t = t[:s0] + '<!--RESULTS-->' + build() + '<!--/RESULTS-->\n' + t[vid:]
    PAGE.write_text(t)


if __name__ == "__main__":
    main()
