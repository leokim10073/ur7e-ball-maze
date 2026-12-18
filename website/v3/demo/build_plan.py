#!/usr/bin/env python3
"""Draw the Path planning chapter's pictures from the planner's own output and write them into
index.html between the <!--PLAN:name--> markers.

The JSON in demo/assets/plan_*.json comes from demo/plan_dump.cpp, which calls the real planner
(src/maze_planning) on its test fixtures. To regenerate it, from the repo root:

    P=src/maze_planning
    g++ -std=c++17 -O2 -I$P/include -I$P/src website/v3/demo/plan_dump.cpp \
        $P/src/{grid,clearance,blocked,grid_planner,shortcut,corridors,route}.cpp -o /tmp/plan_dump
    # fixture YAML -> plain text: width height resolution origin, data, holes, start, goal
    /tmp/plan_dump L1.txt > website/v3/demo/assets/plan_L1.json      # L2 the same
    /tmp/plan_dump L1.txt 0 > website/v3/demo/assets/plan_L1_w0.json  # clearance_weight = 0

Then: python3 website/v3/demo/build_plan.py
"""
import json
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
U = 10  # svg units per 5 mm cell
FLOOR, WALL, BAND, RAW, ROUTE, BOX, PINK = "#F6E7B4", "#10233F", "#8C97A6", "#E0483B", "#0B6E7D", "#2FC9D6", "#F2A79E"


def load(name):
    return json.loads((HERE / "assets" / f"plan_{name}.json").read_text())


class Fig:
    def __init__(self, d, view=None):
        self.d, self.w, self.h = d, d["w"], d["h"]
        self.view = view or (0, 0, self.w * U, self.h * U)
        self.mark_zero = False
        self.out = [f'<path d="M0 0H{self.w*U}V{self.h*U}H0Z" fill="{FLOOR}"/>']

    def cy(self, r):  # top of row r in svg
        return (self.h - 1 - r) * U

    def cell_c(self, r, c):
        return (c * U + U / 2, self.cy(r) + U / 2)

    def xy(self, x, y):  # board metres -> svg
        d = self.d
        return ((x - d["ox"]) / d["res"] * U, (self.h - (y - d["oy"]) / d["res"]) * U)

    def cells(self, keep, fill, opacity=1.0):
        p = []
        for r in range(self.h):
            c = 0
            while c < self.w:
                if keep(r, c):
                    c0 = c
                    while c < self.w and keep(r, c):
                        c += 1
                    p.append(f"M{c0*U} {self.cy(r)}h{(c-c0)*U}v{U}h{-(c-c0)*U}z")
                else:
                    c += 1
        self.out.append(f'<path d="{"".join(p)}" fill="{fill}" fill-opacity="{opacity}"/>')
        return self

    def walls(self):
        d = self.d
        return self.cells(lambda r, c: d["wall"][r * self.w + c] == 1, WALL)

    def band(self):
        d = self.d
        return self.cells(lambda r, c: d["blocked"][r * self.w + c] == 1 and d["wall"][r * self.w + c] == 0, BAND, 0.55)

    def grid(self):
        p = "".join(f"M{i*U} 0V{self.h*U}M0 {i*U}H{self.w*U}" for i in range(self.w + 1))
        self.out.append(f'<path d="{p}" fill="none" stroke="#10233F" stroke-opacity=".13" stroke-width=".6"/>')
        return self

    def line(self, pts, color, width, extra=""):
        p = "M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in pts)
        self.out.append(f'<path d="{p}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round" {extra}/>')
        return self

    def dot(self, x, y, r, fill, stroke="none", sw=0):
        self.out.append(f'<path d="M{x-r:.1f} {y:.1f}a{r} {r} 0 1 0 {2*r} 0a{r} {r} 0 1 0 {-2*r} 0z" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')
        return self

    def ends(self, ball=True):
        d = self.d
        gx, gy = self.xy(d["goal"][0], d["goal"][1])
        self.dot(gx, gy, d["goal"][2] / d["res"] * U, "none", "#1E8E4A", 4)
        sx, sy = self.xy(*d["start"])
        if ball:
            self.dot(sx, sy, 0.0125 / d["res"] * U, "#1B1B1B", "#FFF", 1.5)
        return self

    def path_cells(self, cells, color, width):
        return self.line([self.cell_c(r, c) for r, c in cells], color, width)

    def boxes(self, ks=None, fills=None, op=0.3):
        d = self.d
        for i, k in enumerate(d["corridors"] if ks is None else ks):
            x0, y1 = self.xy(k[0], k[2])
            x1, y0 = self.xy(k[1], k[3])
            fill, edge = fills[i] if fills else (BOX, ROUTE)
            if fills is None and min(k[1] - k[0], k[3] - k[2]) < 0.0015 and self.mark_zero:
                fill, edge = RAW, RAW
            self.out.append(f'<path d="M{x0:.1f} {y0:.1f}H{x1:.1f}V{y1:.1f}H{x0:.1f}Z" fill="{fill}" fill-opacity="{op}" stroke="{edge}" stroke-width="{4 if edge == RAW else 2.5}" stroke-linejoin="round"/>')
        return self

    def svg(self, label):
        v = " ".join(str(x) for x in self.view)
        return f'<svg viewBox="{v}" role="img" aria-label="{label}">{"".join(self.out)}</svg>'


def build():
    L1, L2, L1w0 = load("L1"), load("L2"), load("L1_w0")
    w = L1["w"]
    figs = {}
    route = lambda f, d: f.line([f.xy(*p) for p in d["points"]], ROUTE, 5)
    verts = lambda f, d: [f.dot(*f.cell_c(r, c), 5, "#FFF", ROUTE, 3) for r, c in d["verts"]]

    f = Fig(L1).walls().grid().ends()
    figs["s1a"] = f.svg("The L1 maze from CAD on a grid of 5 mm cells: walls, the ball at the start and the goal")
    f = Fig(L1).band().walls().grid().ends()
    figs["s1b"] = f.svg("The same map with every wall grown by the ball radius plus 3 mm; the ball's center may only be on the cells left over")

    view = (270, 30, 310, 310)
    charged = lambda d: (lambda r, c: d["blocked"][r * w + c] == 0 and d["clear_mm"][r * w + c] < 20)
    for key, d, col, lab in (("s2a", L1w0, RAW, "A* without the wall charge: the path runs along the edge of the blocked band"),
                             ("s2b", L1, ROUTE, "A* with the wall charge: the path sits one cell further from the blocked band")):
        f = Fig(d, view)
        if key == "s2b":
            f.cells(charged(d), PINK, 0.75)
        f.band().walls().grid().path_cells(d["cells"], col, 6)
        figs[key] = f.svg(lab)

    f = Fig(L1).band().walls().path_cells(L1["cells"], RAW, 5).ends()
    figs["s3a"] = f.svg("The A* path on L1, cell by cell: slanted stretches are staircases of 5 mm steps")
    f = Fig(L1).band().walls()
    route(f, L1); verts(f, L1); f.ends()
    figs["s3b"] = f.svg("The same path straightened into 23 lines between 24 corner points")

    f = Fig(L1).walls().boxes()
    route(f, L1); f.ends()
    figs["s4a"] = f.svg("The L1 route with its 28 boxes; the ball's center should stay inside them")
    f = Fig(L1, (270, 20, 310, 310)).band().walls().grid()
    ks = L1["corridors"]
    f.boxes([ks[4], ks[5], ks[8]], [(BOX, ROUTE), ("#E9B93A", "#9A7400"), ("#8A63D2", "#5B3BA3")], 0.45)
    route(f, L1)
    figs["s4b"] = f.svg("Close-up of three neighbouring boxes on L1 in three colours: each overlaps the next where the route passes from one to the other")

    f = Fig(L2).walls()
    f.mark_zero = True
    f.boxes()
    f.line([f.xy(*p) for p in L2["points"]], WALL, 1.5)
    f.ends()
    figs["lim_a"] = f.svg("The L2 route with its 27 boxes: in the 35 mm channels the boxes are lines with no width, drawn in red")
    # thumbnails
    f = Fig(L1).band().walls().ends(); figs["t1"] = f.svg("L1 map with the walls grown by the ball radius")
    f = Fig(L1).band().walls().path_cells(L1["cells"], RAW, 6).ends(); figs["t2"] = f.svg("A* path on L1")
    f = Fig(L1).band().walls(); route(f, L1); f.ends(); figs["t3"] = f.svg("Straightened route on L1")
    f = Fig(L1).walls().boxes(); route(f, L1); f.ends(); figs["t4"] = f.svg("Route and boxes on L1")
    return figs


def main():
    page = HERE.parent / "index.html"
    t = page.read_text()
    for name, svg in build().items():
        pat = re.compile(rf"(<!--PLAN:{name}-->).*?(<!--/PLAN:{name}-->)", re.S)
        t, n = pat.subn(lambda m: m.group(1) + svg + m.group(2), t)
        if n != 1:
            raise SystemExit(f"marker {name}: {n} matches")
    page.write_text(t)


if __name__ == "__main__":
    main()
