"""
Maze level layouts. Add a level by adding a dict here and an entry in LEVELS;
every export script takes --level <key>. Board dimensions shared by all levels are in
maze_params.py.

Grid: n x n cells of size `cell` (mm). Rows are counted from the TOP, columns from the LEFT.
  h_walls: (grid line j counted from the top, first col, last col)
  v_walls: (grid line i counted from the left, first row, last row)
  holes:   (row, col, diameter) trap holes cut through the base
  start, goal: (row, col)
  path:    cells the intended route passes through, start to goal (drawn on the schematic)
Optional print settings read by export_print.py (defaults keep L1's printed output):
  joint:         "dowel" (default) cuts dowel holes at the tile seams
                 "dovetail" cuts dovetail tabs in the base at the seams (dovetail.py)
  goal_chamfer:  chamfer on the goal pocket rim in mm (default 1.0; 0.0 = none)
  splice_strips: export splice strips (default True)
"""

LEVEL1 = dict(
    name="Level 1 - Easy",
    n=6, cell=42.0,
    h_walls=[(2, 0, 4), (4, 1, 5)],
    v_walls=[(3, 0, 0), (3, 3, 3), (3, 4, 4)],
    holes=[],
    start=(0, 0), goal=(4, 5),
    path=[(0, 0), (0, 1), (1, 2), (1, 3), (0, 4), (1, 5), (2, 5), (2, 4), (2, 3), (2, 2),
          (2, 1), (3, 0), (4, 0), (5, 1), (5, 2), (5, 3), (5, 4), (4, 5)],
)

LEVEL2 = dict(
    name="Level 2 - Medium",
    n=7, cell=246 / 7,   # ≈ 35.14 mm: 7 cells + 8 walls of 6 mm fill L1's 294 mm inner frame
    h_walls=[(1, 1, 5), (3, 2, 2), (4, 0, 4), (5, 2, 5), (6, 2, 5)],
    v_walls=[(1, 1, 5), (2, 2, 2), (3, 2, 2), (6, 1, 5)],
    holes=[],
    start=(0, 0), goal=(2, 2),
    path=[(0, 0), (0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (0, 6), (1, 6), (2, 6), (3, 6), (4, 6),
          (5, 6), (6, 6), (6, 5), (6, 4), (6, 3), (6, 2), (6, 1), (5, 1), (4, 1), (4, 2), (4, 3),
          (4, 4), (4, 5), (3, 5), (2, 5), (1, 5), (1, 4), (1, 3), (1, 2), (2, 2)],
    joint="dovetail", goal_chamfer=0.0, splice_strips=False,
)

LEVELS = {"L1": LEVEL1, "L2": LEVEL2}
