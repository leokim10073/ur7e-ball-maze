"""
Dovetail seams for the 4-tile print (levels with joint="dovetail").

The dovetail profile is cut only in the base plate (z 0 .. base_t). Above the floor the seams stay
straight vertical planes, as on L1. Tabs go only where a tab and its socket stay clear of walls and
other features, so no piece of wall prints over the other tile's base. Tiles assemble by sliding
one down onto the other.
Plate frame as in export_print.py. Needs shapely and cadquery (the maze-cad venv).
"""
import os
import sys

import cadquery as cq
from shapely.geometry import Point, Polygon, box as sbox
from shapely.ops import unary_union

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_print import SEAM_X, SEAM_Y, TILE_REGIONS  # noqa: E402
from maze_params import P, wall_rects, cell_center, tag_pads  # noqa: E402

# Tab shape. DEPTH is only 4 mm because L2's h_walls (4, 0, 4) runs 6.43 mm above SEAM_Y
# (y 126.43, x 3..214.7): a tab or socket plus WALL_CLEAR must stay below it, so the depth
# can be at most 4.43 mm along most of the y seam. HEAD = NECK + 2 * DEPTH * tan(14 deg).
NECK = 10.0        # tab width at the seam
HEAD = 12.0        # tab width at its far end (flank atan(1/4) ~ 14 deg)
DEPTH = 4.0        # how far a tab reaches past the seam
GAP = 0.1          # total clearance between tab and socket
PITCH = 30.0       # minimum spacing between tab centres along a seam half
SCAN_STEP = 0.5    # tab positions are scanned along each seam half in these steps
WALL_CLEAR = 2.0   # tab and socket stay this far from walls and other features
EDGE_CLEAR = 10.0  # tab head stays this far from a seam half's ends (plate edge, seam crossing)
MIN_TABS = 3

# seam half -> (seam axis, seam position, along-seam start, end, tile on the low side, tile on the high side)
SEAM_HALVES = {
    "x_lower": ("x", SEAM_X, 0.0, SEAM_Y, "C_bottom_left", "D_bottom_right"),
    "x_upper": ("x", SEAM_X, SEAM_Y, P["base"], "A_top_left", "B_top_right"),
    "y_left":  ("y", SEAM_Y, 0.0, SEAM_X, "C_bottom_left", "A_top_left"),
    "y_right": ("y", SEAM_Y, SEAM_X, P["base"], "D_bottom_right", "B_top_right"),
}


def tab_outline(axis, seam, s, sign, back=0.0):
    """trapezoid tab centred at s along the seam, neck on the seam, head toward sign (+1 / -1).
    back > 0 continues the flanks that far behind the seam (so an inset tab still joins its tile)."""
    k = (HEAD - NECK) / 2 / DEPTH   # flank widening per mm of depth
    w0 = NECK / 2 - k * back
    pts = [(-w0, -sign * back), (w0, -sign * back), (HEAD / 2, sign * DEPTH), (-HEAD / 2, sign * DEPTH)]
    if axis == "x":   # seam is the line x = seam; along = y, across = x
        return Polygon([(seam + d, s + a) for a, d in pts])
    return Polygon([(s + a, seam + d) for a, d in pts])


def keepouts(L):
    """plan-view regions a tab or its socket must not touch"""
    B, hl, hw, emb = P["base"], P["handle_l"], P["handle_w"], P["tab_embed"]
    shapes = [sbox(x, y, x + w, y + h) for (x, y, w, h) in wall_rects(L)]
    shapes.append(sbox(-hl, B / 2 - hw / 2, emb, B / 2 + hw / 2))                     # grip tab
    rw = P["pad_y"] / 2 + P["pad_chamfer"]
    shapes.append(sbox(-hl - 1.0, B / 2 - rw, -hl + P["pad_x"], B / 2 + rw))          # finger recesses
    shapes += [sbox(x, y, x + S, y + S) for (x, y, S, _) in tag_pads().values()]      # ArUco pads
    shapes.append(Point(*cell_center(L, L["goal"])).buffer(P["goal_d"] / 2))          # goal pocket
    shapes.append(Point(*cell_center(L, L["start"])).buffer(P["start_ring"][1]))      # start ring
    shapes += [Point(*cell_center(L, (r, c))).buffer(d / 2) for (r, c, d) in L["holes"]]   # trap holes
    return unary_union(shapes)


def place_tabs(L):
    """{seam half: [tab centres along the seam]}: scan each half from its start, take the first clear
    position, then the next clear one at least PITCH further on. A position is clear when the tab
    and its socket (the tab mirrored across the seam), grown by WALL_CLEAR, miss every keepout.
    Raises ValueError naming the seam half when fewer than MIN_TABS fit."""
    ko = keepouts(L)
    out = {}
    for half, (axis, seam, a, b, _, _) in SEAM_HALVES.items():
        centres, s = [], a + EDGE_CLEAR + HEAD / 2
        while s <= b - EDGE_CLEAR - HEAD / 2 + 1e-9:
            both = tab_outline(axis, seam, s, +1).union(tab_outline(axis, seam, s, -1))
            if both.buffer(WALL_CLEAR).intersects(ko):
                s += SCAN_STEP
            else:
                centres.append(s)
                s += PITCH
        if len(centres) < MIN_TABS:
            raise ValueError(f"seam half {half}: only {len(centres)} dovetail tabs fit clear of walls "
                             f"and features (need {MIN_TABS}): {centres}")
        out[half] = centres
    return out


def tile_profiles(L):
    """{tile: shapely polygon} of each tile's base outline: its rectangle, plus its own tabs inset
    by GAP / 2, minus the neighbour's tabs outset by GAP / 2. Tabs alternate along each seam half
    between protruding into the high-side and the low-side tile."""
    plus = {n: [] for n in TILE_REGIONS}
    minus = {n: [] for n in TILE_REGIONS}
    for half, centres in place_tabs(L).items():
        axis, seam, _, _, low, high = SEAM_HALVES[half]
        for i, s in enumerate(centres):
            sign = +1 if i % 2 == 0 else -1          # +1: the low tile's tab reaches into the high tile
            owner, other = (low, high) if sign > 0 else (high, low)
            tab = tab_outline(axis, seam, s, sign, back=1.0)
            plus[owner].append(tab.buffer(-GAP / 2, join_style=2))
            minus[other].append(tab.buffer(GAP / 2, join_style=2))
    out = {}
    for name, (x, y, dx, dy) in TILE_REGIONS.items():
        poly = unary_union([sbox(x, y, x + dx, y + dy)] + plus[name]).difference(unary_union(minus[name]))
        if poly.geom_type != "Polygon" or poly.interiors:
            raise ValueError(f"{name}: tile outline is not one simple polygon")
        out[name] = poly
    return out


def _prism(poly, z0, z1):
    pts = list(poly.exterior.coords)[:-1]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)


def split_tiles_dovetail(body, L):
    """the 4 tiles (same keys as export_print.split_tiles) with dovetailed base seams"""
    bt = P["base_t"]
    tiles = {}
    for name, poly in tile_profiles(L).items():
        x, y, dx, dy = TILE_REGIONS[name]
        cutter = _prism(poly, -50.0, bt).union(_prism(sbox(x, y, x + dx, y + dy), bt, 150.0))
        tiles[name] = body.intersect(cutter)
    return tiles
