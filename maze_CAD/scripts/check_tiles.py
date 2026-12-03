"""
Printability check for a level's 4 print tiles.

Run:  python3 maze_CAD/scripts/check_tiles.py <print dir> <onepiece.stl>
      e.g. maze_CAD/levels/L1/print maze_CAD/levels/L1/print/maze_L1_onepiece.stl
The level (and so its seam joint type) is the print dir's parent folder name (L1, L2, ...).
Prints a report per tile and exits non-zero when any check fails.
Needs trimesh, networkx and manifold3d (the maze-cad venv).
"""
import os
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from levels import LEVELS  # noqa: E402
from maze_params import P  # noqa: E402

BED = 256.0
MAX_SPAN = 22.0        # downward patches below the floor up to this span bridge fine (the tab's finger recess)
OVERLAP_TOL = 0.01     # mm3
DOWEL_HOLE = np.pi * 1.0 ** 2 * 16.0   # one Ø2 x 16 mm dowel hole, mm3
MAX_GAP_VOLUME = 1000.0                # dovetail levels: the 0.1 mm gaps remove less than 1 cm3
Z_TOL = 1e-3


def _patches(m, mask):
    """connected groups of the faces in mask, as (area, bounds) sorted largest first"""
    sub = m.submesh([np.where(mask)[0]], append=True)
    groups = sub.split(only_watertight=False)
    return sorted(((g.area, g.bounds) for g in groups), key=lambda p: -p[0])


def check_tile(name, m, report):
    fails = []
    lo, hi = m.bounds
    ext = hi - lo
    report(f"== tile {name}: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, volume {m.volume / 1000:.1f} cm3")
    if max(ext) > BED:
        fails.append(f"{name}: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm does not fit the {BED:.0f} mm bed")
    if not m.is_watertight:
        fails.append(f"{name}: not watertight")
    if not m.is_winding_consistent:
        fails.append(f"{name}: inconsistent winding")
    if not m.volume > 0:
        fails.append(f"{name}: volume {m.volume:.1f} mm3 is not positive")
    n_bodies = len(m.split(only_watertight=False))
    if n_bodies != 1:
        fails.append(f"{name}: {n_bodies} separate bodies")
    if abs(lo[2]) > Z_TOL:
        fails.append(f"{name}: bottom at z = {lo[2]:.3f}, not 0")

    n, c = m.face_normals, m.triangles_center
    bed = (n[:, 2] < -0.999) & (np.abs(c[:, 2] - lo[2]) < Z_TOL)
    down = (n[:, 2] < -np.cos(np.radians(45)) - 1e-6) & ~bed
    if down.any():
        for area, (gl, gh) in _patches(m, down):
            span = min(gh[0] - gl[0], gh[1] - gl[1])
            where = (f"{area:.1f} mm2 at x[{gl[0]:.1f},{gh[0]:.1f}] y[{gl[1]:.1f},{gh[1]:.1f}] "
                     f"z={gl[2]:.2f}..{gh[2]:.2f}, span {span:.1f} mm")
            if span > 2.0:
                report(f"  downward patch: {where}")
            if gh[2] > P["base_t"] - Z_TOL:
                fails.append(f"{name}: downward face at or above the floor (wall over air?): {where}")
            elif span > MAX_SPAN:
                fails.append(f"{name}: downward patch wider than {MAX_SPAN:.0f} mm: {where}")
    return fails


def check(print_dir: Path, onepiece: Path, report=print) -> list:
    """all failures for the tiles in print_dir against the one-piece STL; empty when all pass"""
    print_dir, onepiece = Path(print_dir), Path(onepiece)
    level = print_dir.resolve().parent.name
    if level not in LEVELS:
        return [f"{print_dir}: parent folder {level!r} is not a level in levels.py"]
    joint = LEVELS[level].get("joint", "dowel")
    files = sorted(print_dir.glob(f"maze_{level}_tile_*.stl"))
    if len(files) != 4:
        return [f"{print_dir}: found {len(files)} tile STLs, expected 4"]
    tiles = {f.stem.replace(f"maze_{level}_tile_", ""): trimesh.load(f) for f in files}

    fails = []
    for name, m in tiles.items():
        fails += check_tile(name, m, report)

    report("== assembly")
    names = list(tiles)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            try:
                with np.errstate(invalid="ignore", divide="ignore"):   # empty intersection: 0/0 mass centre
                    v = tiles[names[i]].intersection(tiles[names[j]]).volume
            except Exception as e:  # noqa: BLE001
                fails.append(f"overlap {names[i]} / {names[j]}: boolean failed ({e})")
                continue
            if abs(v) >= OVERLAP_TOL:
                fails.append(f"overlap {names[i]} / {names[j]}: {v:.3f} mm3")

    one = trimesh.load(onepiece)
    diff = one.volume - sum(t.volume for t in tiles.values())
    if joint == "dowel":
        k = diff / DOWEL_HOLE
        report(f"  one-piece minus tiles: {diff:.1f} mm3 = {k:.2f} dowel holes (Ø2 x 16 mm)")
        if k < 0.5 or abs(k - round(k)) > 0.05:
            fails.append(f"one-piece minus tiles = {k:.2f} dowel holes, not a whole number")
    elif joint == "dovetail":
        report(f"  one-piece minus tiles: {diff:.1f} mm3 (dovetail gaps)")
        if not 0 < diff < MAX_GAP_VOLUME:
            fails.append(f"one-piece minus tiles = {diff:.1f} mm3, expected between 0 and {MAX_GAP_VOLUME:.0f}")
    else:
        fails.append(f"unknown joint {joint!r} for level {level}")
    return fails


def main():
    if len(sys.argv) != 3:
        sys.exit(f"usage: {sys.argv[0]} <print dir> <onepiece.stl>")
    fails = check(Path(sys.argv[1]), Path(sys.argv[2]))
    print("== result")
    for f in fails:
        print("  FAIL", f)
    if fails:
        sys.exit(1)
    print("  all checks pass")


if __name__ == "__main__":
    main()
