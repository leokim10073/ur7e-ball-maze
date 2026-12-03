"""
UR-aMAZE-ing  —  printable CAD for a maze level.
Outputs STEP (for Autodesk Inventor) and STL (for slicing), one-piece and 4-tile.
Coordinate system: origin = bottom-left corner of base plate (top view),
x right, y up, z up; base bottom at z = 0.  All units mm.

Run:  python3 maze_CAD/scripts/export_print.py --level L1     # -> maze_CAD/levels/L1/print/
Change dimensions in maze_params.py, layouts in levels.py, and re-run.
Needs cadquery (not in the sim container; see the README).
"""
import argparse
import os
import sys

import cadquery as cq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from levels import LEVELS  # noqa: E402
from maze_params import P, wall_rects, cell_center, sticker_size, tag_pads  # noqa: E402

LEVELS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "levels")

# split (for printers smaller than 300x300) — seams chosen to avoid the grip tab
# and to avoid running along any wall
SEAM_X = 150.0
SEAM_Y = 120.0
DOWEL_D = 2.0        # holes for 1.75 mm filament dowels
DOWEL_DEPTH = 8.0    # each side of the seam
DOWEL_PITCH = 40.0

# Optional per-level keys in the levels.py dict; L1 (already printed) relies on these defaults.
PRINT_DEFAULTS = {"joint": "dowel", "goal_chamfer": 1.0, "splice_strips": True}


def level_setting(L, key):
    return L.get(key, PRINT_DEFAULTS[key])


def box(x, y, z, dx, dy, dz):
    return cq.Workplane("XY").box(dx, dy, dz, centered=False).translate((x, y, z))


def build_maze(L):
    B, bt, wh = P["base"], P["base_t"], P["wall_h"]
    body = box(0, 0, 0, B, B, bt)

    # walls
    for (x, y, w, h) in wall_rects(L):
        body = body.union(box(x, y, bt, w, h, wh))

    # grip tab on the left edge, bottom flush with base bottom
    hw, hl, ht, emb = P["handle_w"], P["handle_l"], P["handle_h"], P["tab_embed"]
    tab = box(-hl, B / 2 - hw / 2, 0, hl + emb, hw, ht)
    # round the outer vertical corners of the tab
    tab = tab.edges("|Z and <X").fillet(4)
    body = body.union(tab)

    # finger recesses on the top and bottom faces of the tab, open at the tab tip: the Hand-E
    # fingertip's grip face is one flat 40 mm strip that comes in over the tip, so a lip there
    # would hold it off the recess floor. The side walls (with a 45 deg lead-in chamfer) center
    # the finger; the inner end is the stop the board is pushed against before the gripper closes.
    body = body.cut(finger_recess(ht, -1)).cut(finger_recess(0.0, +1))

    # ArUco corner pads: top surface flush with maze floor (z = base_t)
    tsz = sticker_size() + 0.5   # +0.5 clearance for the sticker
    for k, (x, y, S, (cx, cy)) in tag_pads().items():
        pad = box(x, y, 0, S, S, bt)
        outer = "<Y" if y < 0 else ">Y"
        pad = pad.edges("|Z").edges(outer).fillet(4)
        body = body.union(pad)
        body = body.cut(box(cx - tsz / 2, cy - tsz / 2, bt - P["tag_recess"], tsz, tsz, P["tag_recess"] + 0.01))

    # goal pocket (with a small chamfer so the ball drops in smoothly)
    gx, gy = cell_center(L, L["goal"])
    pocket = (cq.Workplane("XY").workplane(offset=bt - P["goal_depth"])
              .center(gx, gy).circle(P["goal_d"] / 2).extrude(P["goal_depth"] + 0.01))
    body = body.cut(pocket)
    c = level_setting(L, "goal_chamfer")
    if c > 0:
        try:
            body = body.faces(">Z").edges(cq.selectors.NearestToPointSelector((gx + P["goal_d"] / 2, gy, bt))).chamfer(c)
        except Exception:
            pass

    # start marker: engraved ring (a ring, not a pocket, so the ball rolls off at a small tilt)
    sx, sy = cell_center(L, L["start"])
    r_in, r_out, ring_d = P["start_ring"]
    ring = (cq.Workplane("XY").workplane(offset=bt - ring_d).center(sx, sy)
            .circle(r_out).circle(r_in).extrude(ring_d + 0.01))
    body = body.cut(ring)
    return body


def finger_recess(z_face, into):
    """cutter for one finger recess in the tab face at z_face; into = -1 cuts down (top face),
    +1 cuts up (bottom face). Cross-section (y, z): floor pad_y wide, side walls rising to a
    pad_chamfer x 45 deg lead-in, extruded along x from 1 mm past the tab tip to pad_x in."""
    hl, B = P["handle_l"], P["base"]
    w, d, c = P["pad_y"] / 2, P["pad_depth"], P["pad_chamfer"]
    cy, e = B / 2, 0.01  # e: overshoot past the face so the cut leaves no skin
    zf = lambda dz: z_face + into * dz
    prof = [(cy - w - c - e, zf(-e)), (cy - w - c, zf(0)), (cy - w, zf(c)), (cy - w, zf(d)),
            (cy + w, zf(d)), (cy + w, zf(c)), (cy + w + c, zf(0)), (cy + w + c + e, zf(-e))]
    x0 = -hl - 1.0
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(prof).close().extrude(P["pad_x"] + 1.0)


def tab_coupon(body):
    """the grip tab alone (tip to 2 mm short of the plate edge, full width): a quick print to try
    the fingers' fit before printing tile A"""
    hl, hw, B = P["handle_l"], P["handle_w"], P["base"]
    return body.intersect(box(-hl - 1, B / 2 - hw / 2 - 1, -1, hl - 1, hw + 2, P["handle_h"] + 2))


def dowel_holes(body):
    """horizontal filament-dowel holes crossing both seams, at mid-thickness of the base"""
    B, bt = P["base"], P["base_t"]
    z = bt / 2
    L2 = 2 * DOWEL_DEPTH
    # holes across the vertical seam (x = SEAM_X), along y
    y = 20.0
    while y < B - 10:
        if abs(y - SEAM_Y) > 12:
            h = (cq.Workplane("YZ").workplane(offset=SEAM_X - DOWEL_DEPTH)
                 .center(y, z).circle(DOWEL_D / 2).extrude(L2))
            body = body.cut(h)
        y += DOWEL_PITCH
    # holes across the horizontal seam (y = SEAM_Y), along x
    x = 20.0
    while x < B - 10:
        if abs(x - SEAM_X) > 12:
            h = (cq.Workplane("XZ").workplane(offset=-(SEAM_Y + DOWEL_DEPTH))
                 .center(x, z).circle(DOWEL_D / 2).extrude(L2))
            body = body.cut(h)
        x += DOWEL_PITCH
    return body


# plan-view tile rectangles (x, y, dx, dy), split at the seams
_BIG = 1000
TILE_REGIONS = {
    "A_top_left":     (-200, SEAM_Y, SEAM_X + 200, _BIG),
    "B_top_right":    (SEAM_X, SEAM_Y, _BIG, _BIG),
    "C_bottom_left":  (-200, -_BIG, SEAM_X + 200, SEAM_Y + _BIG),  # includes bottom ArUco pads
    "D_bottom_right": (SEAM_X, -_BIG, _BIG, SEAM_Y + _BIG),
}
JOINTS = ("dowel", "dovetail")


def split_tiles(body):
    tiles = {}
    for name, (x, y, dx, dy) in TILE_REGIONS.items():
        cutter = box(x, y, -50, dx, dy, 200)
        tiles[name] = body.intersect(cutter)
    return tiles


def splice_strips():
    """thin strips glued under the seams for extra stiffness (optional)"""
    B = P["base"]; w, t = 30.0, 3.0
    strips = [
        (SEAM_X - w / 2, 8, w, SEAM_Y - 8 - 20),                 # vertical seam, lower
        (SEAM_X - w / 2, SEAM_Y + 20, w, B - 8 - SEAM_Y - 20),   # vertical seam, upper
        (8, SEAM_Y - w / 2, SEAM_X - 8 - 20, w),                 # horizontal seam, left
        (SEAM_X + 20, SEAM_Y - w / 2, B - 8 - SEAM_X - 20, w),   # horizontal seam, right
    ]
    return [box(x, y, -t, dx, dy, t).edges("|Z").fillet(3) for (x, y, dx, dy) in strips]


def bbox_str(wp):
    bb = wp.val().BoundingBox()
    return f"{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}"


def main():
    ap = argparse.ArgumentParser(description="Printable STEP/STL for a maze level.")
    ap.add_argument("--level", default="L1", choices=sorted(LEVELS))
    a = ap.parse_args()
    L, tag = LEVELS[a.level], a.level
    joint = level_setting(L, "joint")
    if joint not in JOINTS:
        sys.exit(f"level {tag}: unknown joint {joint!r} (valid: {', '.join(JOINTS)})")
    out = os.path.join(LEVELS_DIR, tag, "print")
    os.makedirs(out, exist_ok=True)
    maze = build_maze(L)

    # 1) one-piece version
    cq.exporters.export(maze, f"{out}/maze_{tag}_onepiece.step")
    cq.exporters.export(maze, f"{out}/maze_{tag}_onepiece.stl", tolerance=0.05, angularTolerance=0.1)
    print("one-piece:", bbox_str(maze), "volume cm3 =", round(maze.val().Volume() / 1000, 1))

    coupon = tab_coupon(maze)
    cq.exporters.export(coupon, f"{out}/maze_{tag}_tab_coupon.stl", tolerance=0.02, angularTolerance=0.1)
    print("tab coupon:", bbox_str(coupon))

    # 2) 4-tile version
    if joint == "dowel":
        tiles = split_tiles(dowel_holes(maze))
    else:
        import dovetail  # imported here: dovetail imports this module's seam constants
        tabs = dovetail.place_tabs(L)
        print("dovetail tabs per seam half:", {k: len(v) for k, v in tabs.items()})
        tiles = dovetail.split_tiles_dovetail(maze, L)
    asm = cq.Assembly(name=f"maze_{tag}_tiles")
    for name, t in tiles.items():
        cq.exporters.export(t, f"{out}/maze_{tag}_tile_{name}.stl", tolerance=0.05, angularTolerance=0.1)
        asm.add(t, name=f"tile_{name}")
        print(f"tile {name}:", bbox_str(t))
    if level_setting(L, "splice_strips"):
        for i, s in enumerate(splice_strips()):
            cq.exporters.export(s, f"{out}/maze_{tag}_splice_strip_{i+1}.stl")
            asm.add(s, name=f"splice_strip_{i+1}")
            print(f"strip {i+1}:", bbox_str(s))
    asm.save(f"{out}/maze_{tag}_tiles_assembly.step")
    print("done ->", out)


if __name__ == "__main__":
    main()
