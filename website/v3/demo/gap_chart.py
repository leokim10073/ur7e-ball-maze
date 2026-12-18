#!/usr/bin/env python3
"""Preview page: five ways to draw the sim-to-real comparison. Writes gap_variants.html next to this file.

Every number on the page comes from DATA below (medians) or is a difference of two of them.
"""
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

INK, MUTE, RULE = "#10233F", "#506079", "#C3CEDB"
C = {"PID": "#2A7AD5", "LQR": "#EE6F2D", "MPC": "#0FA985"}
CT = ("PID", "LQR", "MPC")
LV = ("L1", "L2")

# (MuJoCo, Robot) medians, written as given
DATA = {
    "dist": {"L1": {"PID": ("2.43", "5.84"), "LQR": ("2.22", "7.32"), "MPC": ("1.23", "7.36")},
             "L2": {"PID": ("2.33", "4.84"), "LQR": ("1.50", "4.32"), "MPC": ("1.24", "6.21")}},
    "hits": {"L1": {"PID": ("4", "9"), "LQR": ("1", "7.5"), "MPC": ("0", "12")},
             "L2": {"PID": ("17", "39"), "LQR": ("4", "38"), "MPC": ("1", "34.5")}},
    "time": {"L1": {"PID": ("8.16", "8.61"), "LQR": ("8.05", "10.4"), "MPC": ("7.51", "11.2")},
             "L2": {"PID": ("14.9", "13.6"), "LQR": ("12.7", "20.1"), "MPC": ("11.7", "15.9")}},
}
NAME = {"dist": "Distance from the path", "hits": "Wall hits per run", "time": "Time to goal"}
UNIT = {"dist": "mm", "hits": "", "time": "s"}
MEAS = ("dist", "hits", "time")


def head(m):
    return NAME[m] + (f" ({UNIT[m]})" if UNIT[m] else "")


def diff(m, a, b):
    d = Decimal(b) - Decimal(a)
    if m == "time":  # keep only the digits both values have
        e = max(Decimal(a).as_tuple().exponent, Decimal(b).as_tuple().exponent)
        d = d.quantize(Decimal(1).scaleb(e), rounding=ROUND_HALF_UP)
    return d


def sdiff(m, a, b, unit=False):
    d = diff(m, a, b)
    s = ("+" if d >= 0 else "−") + str(abs(d))
    return s + (f" {UNIT[m]}" if unit and UNIT[m] else "")


def spread(pts, lo, hi, gap=17):
    """pts: [(key, y)] -> {key: y} with at least `gap` between labels, kept inside lo..hi."""
    pts = sorted(pts, key=lambda p: p[1])
    ys = [p[1] for p in pts]
    for i in range(1, len(ys)):
        ys[i] = max(ys[i], ys[i - 1] + gap)
    if ys[-1] > hi:
        ys[-1] = hi
        for i in range(len(ys) - 2, -1, -1):
            ys[i] = min(ys[i], ys[i + 1] - gap)
    ys[0] = max(ys[0], lo) if len(ys) == 1 else ys[0]
    return {p[0]: y for p, y in zip(pts, ys)}


def svg(w, h, label, body):
    return f'<svg class="gv" viewBox="0 0 {w} {h}" role="img" aria-label="{label}">{"".join(body)}</svg>'


def grid(ph, top=46, left=34, pw=334, gx=32, gy=26):
    """3 measures across, 2 mazes down. Yields (measure, level, x0, y0); returns size via attributes."""
    cells = []
    for mi, m in enumerate(MEAS):
        for li, lv in enumerate(LV):
            cells.append((m, lv, left + mi * (pw + gx), top + li * (ph + gy)))
    return cells, left + 3 * pw + 2 * gx, top + 2 * ph + gy + 4


def grid_frame(o, cells, pw, ph, left=34):
    for m, lv, x0, y0 in cells:
        o.append(f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="#fff" stroke="{RULE}"/>')
        if lv == "L1":
            o.append(f'<text x="{x0 + pw / 2}" y="18" class="ttl" text-anchor="middle">{head(m)}</text>')
            if m == "time":
                o.append(f'<text x="{x0 + pw / 2}" y="36" class="ax" text-anchor="middle">target speeds differ, see row 1</text>')
        if m == MEAS[0]:
            cy = y0 + ph / 2
            o.append(f'<text x="{left - 14}" y="{cy}" class="lvl" text-anchor="middle" transform="rotate(-90 {left - 14} {cy})">Maze {lv}</text>')


# ---------- A. slope chart, trimmed ----------
def var_a():
    pw, ph, gx, top = 260, 262, 20, 62
    W, H = 4 * pw + 3 * gx, top + ph + 4
    o = []
    panels = [(m, lv) for m in ("dist", "hits") for lv in LV]
    for gi, m in enumerate(("dist", "hits")):
        xa = gi * 2 * (pw + gx)
        xb = xa + 2 * pw + gx
        o.append(f'<text x="{(xa + xb) / 2}" y="18" class="ttl" text-anchor="middle">{head(m)}</text>'
                 f'<line x1="{xa}" y1="28" x2="{xb}" y2="28" stroke="{INK}" stroke-width="1.5"/>')
    for pi, (m, lv) in enumerate(panels):
        x0, y0 = pi * (pw + gx), top
        vals = DATA[m][lv]
        hi = max(float(v) for p in vals.values() for v in p)
        xs, xr = x0 + 88, x0 + pw - 92
        yt, yb = y0 + 22, y0 + ph - 46
        y = lambda v: yb - float(v) / hi * (yb - yt)
        o.append(f'<text x="{x0 + pw / 2}" y="{y0 - 10}" class="lvl" text-anchor="middle">Maze {lv}</text>'
                 f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="#fff" stroke="{RULE}"/>'
                 f'<text x="{xs}" y="{y0 + ph - 10}" class="ax" text-anchor="middle">MuJoCo</text>'
                 f'<text x="{xr}" y="{y0 + ph - 10}" class="ax" text-anchor="middle">Robot</text>')
        ls = spread([(c, y(vals[c][0])) for c in CT], yt, yb + 8)
        lr = spread([(c, y(vals[c][1])) for c in CT], yt, yb + 8)
        for c in CT:
            a, b = vals[c]
            o.append(f'<line x1="{xs}" y1="{y(a):.1f}" x2="{xr}" y2="{y(b):.1f}" stroke="{C[c]}" stroke-width="3.5"/>'
                     f'<circle cx="{xs}" cy="{y(a):.1f}" r="5.5" fill="{C[c]}"/><circle cx="{xr}" cy="{y(b):.1f}" r="5.5" fill="{C[c]}"/>'
                     f'<text x="{xs - 12}" y="{ls[c] + 5:.1f}" class="v" fill="{C[c]}" text-anchor="end">{c} {a}</text>'
                     f'<text x="{xr + 12}" y="{lr[c] + 5:.1f}" class="v" fill="{C[c]}">{b} {c}</text>')
    return svg(W, H, "Slope chart of distance from the path and wall hits, MuJoCo to robot, both mazes.", o)


# ---------- B. paired bars ----------
def var_b():
    pw, ph = 334, 236
    cells, W, H = grid(ph)
    o = []
    grid_frame(o, cells, pw, ph)
    for m, lv, x0, y0 in cells:
        vals = DATA[m][lv]
        hi = max(float(v) for p in vals.values() for v in p)
        yb, yt = y0 + ph - 54, y0 + 34
        hgt = lambda v: float(v) / hi * (yb - yt)
        o.append(f'<line x1="{x0 + 12}" y1="{yb}" x2="{x0 + pw - 12}" y2="{yb}" stroke="{INK}" stroke-width="1.2"/>')
        for i, c in enumerate(CT):
            cx = x0 + pw * (i + 0.5) / 3
            a, b = vals[c]
            bw = 38
            for k, (v, op) in enumerate(((a, 0.32), (b, 1))):
                bx = cx - bw - 3 + k * (bw + 6)
                h = hgt(v)
                o.append(f'<rect x="{bx:.1f}" y="{yb - h:.1f}" width="{bw}" height="{h:.1f}" fill="{C[c]}" fill-opacity="{op}"/>'
                         f'<text x="{bx + bw / 2:.1f}" y="{yb - h - 6:.1f}" class="n" text-anchor="middle">{v}</text>')
            o.append(f'<text x="{cx:.1f}" y="{yb + 19}" class="v" fill="{C[c]}" text-anchor="middle">{c}</text>'
                     f'<text x="{cx:.1f}" y="{yb + 40}" class="chg" text-anchor="middle">{sdiff(m, a, b, True)}</text>')
    return svg(W, H, "Paired bars per controller, MuJoCo light and robot solid, with the change written below.", o)


# ---------- C. dumbbell / arrow ----------
def var_c():
    pw, rh = 334, 40
    ph = 34 + 3 * rh + 8
    cells, W, H = grid(ph)
    o = []
    grid_frame(o, cells, pw, ph)
    for m, lv, x0, y0 in cells:
        vals = DATA[m][lv]
        hi = max(float(v) for p in vals.values() for v in p)
        xa, xb = x0 + 96, x0 + pw - 110
        x = lambda v: xa + float(v) / hi * (xb - xa)
        o.append(f'<text x="{x0 + pw - 10}" y="{y0 + 21}" class="ax" text-anchor="end">change</text>'
                 f'<text x="{x0 + 10}" y="{y0 + 21}" class="ax">MuJoCo ○ → ● Robot</text>')
        order = sorted(CT, key=lambda c: -abs(diff(m, *vals[c])))
        for i, c in enumerate(order):
            a, b = vals[c]
            cy = y0 + 34 + rh * (i + 0.5)
            x1, x2 = x(a), x(b)
            s = 1 if x2 >= x1 else -1
            o.append(f'<text x="{x0 + 10}" y="{cy + 5}" class="v" fill="{C[c]}">{c}</text>'
                     f'<line x1="{x1:.1f}" y1="{cy}" x2="{x2:.1f}" y2="{cy}" stroke="{C[c]}" stroke-width="3.5"/>')
            if abs(x2 - x1) > 26:
                t = x2 - s * 8
                o.append(f'<path d="M{t - s * 10:.1f},{cy - 7}L{t:.1f},{cy}L{t - s * 10:.1f},{cy + 7}" fill="none" stroke="{C[c]}" stroke-width="3" stroke-linejoin="miter"/>')
            o.append(f'<circle cx="{x1:.1f}" cy="{cy}" r="5.5" fill="#fff" stroke="{C[c]}" stroke-width="2.5"/>'
                     f'<circle cx="{x2:.1f}" cy="{cy}" r="6" fill="{C[c]}"/>'
                     f'<text x="{x1 - s * 11:.1f}" y="{cy + 5}" class="n" text-anchor="{"end" if s > 0 else "start"}">{a}</text>'
                     f'<text x="{x2 + s * 11:.1f}" y="{cy + 5}" class="n b" text-anchor="{"start" if s > 0 else "end"}">{b}</text>'
                     f'<text x="{x0 + pw - 10}" y="{cy + 5}" class="chg{" top" if i == 0 else ""}" text-anchor="end">{sdiff(m, a, b)}</text>')
    return svg(W, H, "Arrow chart: one row per controller from the MuJoCo value to the robot value, rows sorted by the size of the change.", o)


# ---------- D. rank flip ----------
def var_d():
    pw, rh = 334, 40
    ph = 34 + 3 * rh + 8
    cells, W, H = grid(ph)
    o = []
    grid_frame(o, cells, pw, ph)
    for m, lv, x0, y0 in cells:
        vals = DATA[m][lv]
        xl, xr = x0 + 116, x0 + pw - 116
        ry = lambda r: y0 + 34 + rh * (r + 0.5)
        rk = [sorted(CT, key=lambda c: float(vals[c][k])) for k in (0, 1)]
        o.append(f'<text x="{xl}" y="{y0 + 21}" class="ax" text-anchor="middle">MuJoCo</text>'
                 f'<text x="{xr}" y="{y0 + 21}" class="ax" text-anchor="middle">Robot</text>')
        for c in CT:
            o.append(f'<line x1="{xl}" y1="{ry(rk[0].index(c))}" x2="{xr}" y2="{ry(rk[1].index(c))}" stroke="{C[c]}" stroke-width="4"/>')
        for c in CT:
            a, b = vals[c]
            r0, r1 = rk[0].index(c), rk[1].index(c)
            o.append(f'<circle cx="{xl}" cy="{ry(r0)}" r="12" fill="{C[c]}"/><text x="{xl}" y="{ry(r0) + 5}" class="rk" text-anchor="middle">{r0 + 1}</text>'
                     f'<circle cx="{xr}" cy="{ry(r1)}" r="12" fill="{C[c]}"/><text x="{xr}" y="{ry(r1) + 5}" class="rk" text-anchor="middle">{r1 + 1}</text>'
                     f'<text x="{xl - 20}" y="{ry(r0) + 5}" class="v" fill="{C[c]}" text-anchor="end">{c} {a}</text>'
                     f'<text x="{xr + 20}" y="{ry(r1) + 5}" class="v" fill="{C[c]}">{b} {c}</text>')
    return svg(W, H, "Rank of each controller in MuJoCo and on the robot, 1 is the lowest value; lines cross where the order changes.", o)


# ---------- E. gap table ----------
def var_e():
    mx = {m: max(abs(diff(m, *DATA[m][lv][c])) for lv in LV for c in CT) for m in MEAS}
    h = ['<table class="gt"><thead><tr><th></th>']
    for m in MEAS:
        h.append(f'<th>{NAME[m]}{"<span> reference speeds differ</span>" if m == "time" else ""}</th>')
    h.append("</tr></thead><tbody>")
    for lv in LV:
        h.append(f'<tr class="mz"><th colspan="4">Maze {lv}</th></tr>')
        for c in CT:
            h.append(f'<tr><th style="color:{C[c]}">{c}</th>')
            for m in MEAS:
                a, b = DATA[m][lv][c]
                d = diff(m, a, b)
                w = float(abs(d)) / float(mx[m]) * 100
                u = f" {UNIT[m]}" if UNIT[m] else ""
                bar = (f'<i style="width:{w:.1f}%;background:{C[c]}"></i>' if d >= 0 else
                       f'<i class="neg" style="width:{w:.1f}%;border-color:{C[c]}"></i>')
                h.append(f'<td><span class="pair">{a} → <b>{b}</b>{u}</span>'
                         f'<span class="bar"><span class="trk">{bar}</span><em>{sdiff(m, a, b)}</em></span></td>')
            h.append("</tr>")
    h.append("</tbody></table>")
    return "".join(h)


VARS = [
    ("A", "Slope chart, two measures", "Shows best which lines climb steepest, so the reader sees at once that the order in MuJoCo is not the order on the robot.",
     var_a, ""),
    ("B", "Paired bars", "Shows best how large each robot value is next to its MuJoCo value, with the change printed under every pair.",
     var_b, '<p class="key"><span class="sw lt"></span>MuJoCo <span class="sw"></span>Robot. Under each pair: Robot minus MuJoCo.</p>'),
    ("C", "Arrow chart, sorted by change", "Shows best who moved the most: the longest arrow sits in the top row of every panel.",
     var_c, '<p class="key">Rows are sorted by the size of the change, largest first. The right column is Robot minus MuJoCo; the largest change in each panel is in <b style="color:#C8372B">red</b>.</p>'),
    ("D", "Rank flip", "Shows best where the order turns over: MPC is 1 in MuJoCo in all six panels and 3 on the robot in four of them.",
     var_d, '<p class="key">1 is the lowest value, which is the best on all three measures. The size of the change is not drawn.</p>'),
    ("E", "Gap table", "Shows best the exact numbers in one compact block, with a bar for the increase in every cell.",
     var_e, '<p class="key">Bar length is Robot minus MuJoCo, on one scale per column. An outlined bar is a decrease.</p>'),
]

CSS = """
body{background:#fff;color:#1C2A3D;margin:0;padding:36px 24px 80px}
main{max-width:1100px;margin:0 auto}
h1{font-size:44px;font-stretch:78%;line-height:1;margin:0 0 14px}
.lead{font-size:18px;line-height:1.5;max-width:none;margin:0 0 10px}
.src,.cav,.key{font-family:var(--head);font-size:14.5px;line-height:1.45;color:#506079;margin:0 0 8px;max-width:none}
.cav{color:#10233F;border-left:4px solid #E9B93A;background:rgba(233,185,58,.12);padding:8px 14px;margin:12px 0 0}
.leg{font-family:var(--head);font-size:15px;font-weight:700;margin:14px 0 0;display:flex;gap:22px}
.leg span::before{content:"";display:inline-block;width:22px;height:4px;vertical-align:middle;margin-right:7px;background:currentColor}
main section{border-top:2px solid #10233F;margin:44px 0 0;padding:14px 0 0}
.vh{display:flex;align-items:baseline;gap:16px;margin:0 0 4px}
.vh b{font-family:var(--head);font-weight:800;font-size:44px;line-height:1;color:#10233F;font-stretch:80%}
.vh h2{font-size:26px;font-stretch:85%;line-height:1.1;margin:0}
.best{font-size:17px;line-height:1.5;margin:0 0 12px;max-width:none}
.key{margin:0 0 12px}
.sw{display:inline-block;width:16px;height:12px;background:#506079;vertical-align:-1px;margin:0 5px 0 0}
.sw.lt{opacity:.32}.sw:not(.lt){margin-left:14px}
svg.gv{display:block;width:100%;height:auto}
svg.gv text{font-family:var(--head)}
.gv .ttl{font-size:16px;font-weight:700;fill:#10233F}
.gv .ax{font-size:13px;font-weight:500;fill:#506079}
.gv .lvl{font-size:14px;font-weight:700;fill:#10233F}
.gv .v{font-size:14px;font-weight:700}
.gv .n{font-size:13.5px;font-weight:500;fill:#506079;font-variant-numeric:tabular-nums}
.gv .n.b{font-weight:700;fill:#10233F}
.gv .chg{font-size:14.5px;font-weight:800;fill:#10233F;font-variant-numeric:tabular-nums}
.gv .chg.top{fill:#C8372B}
.gv .rk{font-size:13.5px;font-weight:800;fill:#fff}
table.gt{border-collapse:collapse;width:100%;font-family:var(--head);font-size:15px;margin:0;background:#fff;table-layout:fixed}
.gt th,.gt td{padding:7px 14px;border:0;border-bottom:1px solid #C3CEDB;text-align:left;vertical-align:middle;background:#fff}
.gt thead th{font-size:16px;font-weight:700;color:#10233F;border-bottom:2px solid #10233F}
.gt thead th span{font-size:13px;font-weight:500;color:#506079}
.gt th:first-child{width:76px;font-weight:800;font-size:15px}
.gt tr.mz th{font-size:14px;font-weight:700;color:#10233F;background:#EEF2F6;padding:4px 14px;width:auto}
.gt td{font-variant-numeric:tabular-nums}
.gt .pair{display:block;color:#506079;white-space:nowrap}
.gt .pair b{color:#10233F}
.gt .bar{display:flex;align-items:center;gap:8px;margin-top:3px}
.gt .trk{flex:1;height:10px;display:block}
.gt .trk i{display:block;height:10px;min-width:2px}
.gt .trk i.neg{background:#fff;border:2px solid;box-sizing:border-box}
.gt em{font-style:normal;font-weight:800;color:#10233F;width:46px;text-align:right;font-size:14.5px}
"""


def main():
    secs = []
    for letter, title, best, fn, key in VARS:
        secs.append(f'<section id="{letter}"><div class="vh"><b>{letter}</b><h2>{title}</h2></div>'
                    f'<p class="best">{best}</p>{key}{fn()}</section>')
    leg = "".join(f'<span style="color:{C[c]}">{c}</span>' for c in CT)
    html = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Sim to real: five ways to draw it</title>
<link href="https://fonts.googleapis.com/css2?family=Archivo:wdth,wght@62..125,400..900&family=Source+Serif+4:ital,opsz,wght@0,8..60,400..700;1,8..60,400..600&display=swap" rel="stylesheet">
<link rel="stylesheet" href="../css/site.css">
<style>{CSS}</style></head><body><main>
<h1>Sim to real: five ways to draw it</h1>
<p class="lead">The same code ran in MuJoCo and on the robot. The controllers that did best in simulation, MPC and then LQR, lost the most on the robot. PID changed least.</p>
<p class="src">All values are medians. MuJoCo: 5 runs per controller and maze, 2026-12-10. Robot: the 20 recorded runs of 2026-12-09, 3 or 4 per controller and maze. Same commit.</p>
<div class="leg">{leg}</div>
<p class="cav">The three controllers ran at different reference speeds (PID 0.15, LQR 0.10, MPC 0.20 m/s), so time to goal is the weakest of the three measures.</p>
{"".join(secs)}
</main></body></html>
"""
    out = Path(__file__).with_name("gap_variants.html")
    out.write_text(html, encoding="utf-8")
    print(out, len(html))


if __name__ == "__main__":
    main()
