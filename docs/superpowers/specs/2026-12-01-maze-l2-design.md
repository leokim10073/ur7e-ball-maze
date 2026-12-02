# Maze Level 2: layout, dovetail seams, and level selection in the sim

## Intent

L1 is printed and works. The team wants a second board that is **harder than L1 but easier than the long tree mazes** (those become Level 3 candidates). It uses the same ball, wall height, goal pocket, grip tab and Hand-E finger recesses as L1; only the maze is harder. It has to work in two places:

1. **On the printer**: four tiles on a Bambu Lab X1C (256 × 256 × 256 mm). The seams become **dovetail joints**, because L1's 1.75 mm filament dowels were too small to hold the tiles; the team glued L1 with superglue.
2. **In the MuJoCo sim and the software chain**: `level:=L2` selects L2 everywhere: CAD map, perception, planner, sim board, ball start and goal.

L1 stays exactly as printed. Re-running the L1 exports must not change L1's print files.

## Goals

- `levels.py` gets an `L2` entry with the M3 layout below.
- `maze_CAD/levels/L2/` holds:
  - the print files: one-piece STEP/STL, 4 dovetail tiles, the tiles assembly STEP, the tab coupon, and a new dovetail test coupon (no splice strips: the team doesn't want them)
  - the sim parts and `parts_report.json`
  - `schematic.png`
- The sim board meshes for L2 are in `src/maze_sim_description/meshes/board_L2/`.
- `sim.yaml` gets a per-level block (approach B, below). `sim.launch.py` takes `level` (default `L1`), and `full_chain.launch.py` passes its existing `level` to the sim.
- The tests that check L1's CAD against `sim.yaml` and the planner fixture run for L2 as well.
- `ros2 launch maze_bringup full_chain.launch.py level:=L2` in the sim spawns:
  - the L2 board
  - the ball at L2's start
  - `/maze/map` with source `cad:L2`, from which the planner plans a route to L2's goal

## Non-goals

- **Controller tuning on L2.** The controllers were tuned on L1. Running a controller on L2 is welcome, but it is not required to reach the goal.
- **Level 3.** Its candidates are recorded below, but nothing is built for L3.
- **Changing L1's printed design.** Its print files are not re-exported, and its seams keep dowels.

## Anti-goals

- **Any change to L1's outputs.** If an L1 export or sim behaviour changes as a side effect, this work has failed even if L2 works. L1's print STLs, sim STLs and `parts_report.json` must come out identical when re-exported, and the L1 sim must behave as before.
- **Duplicated shared sim settings.** Copying camera, robot, physics and other shared sim settings per level is ruled out; that was approach A.

## Constraints

- **Dimensions** are shared with L1, from `maze_params.py`: plate 300 × 300 × 6, walls 6 thick and 22 high, margin 3, Ø25 ball (glass marble, mass not measured), goal pocket Ø34 × 3 deep, start ring 11/13/0.6, handle 50 × 60 × 12, Hand-E recesses 22 × 38 × 1.5 with a 1 × 45° lead-in, ArUco pads and ids.
- **Grid.** L2 is 7 × 7 inside L1's frame: the plate is 300, the margin 3 and the walls 6. That leaves `cell = 246 / 7 ≈ 35.14 mm` (pitch ≈ 41.14 mm; 7 × 35.14 + 8 × 6 = 294 = 300 − 2 × 3). Write it in `levels.py` as `246 / 7` so the outer walls land exactly on L1's. The planner needs corridors ≥ 31 mm, which is 2 × (12.5 + 3); `export_sim.py` checks this as `MIN_CORRIDOR`. 35.14 mm passes, leaving the ball about 5 mm per side. (A first draft used 36 mm, which pushes the right and bottom outer walls 3 mm past the plate. The team chose to shrink the cell over dropping the margin or growing the plate.)
- **Goal pocket chamfer.** The printed goal pocket has a top chamfer (1.0 mm in `export_print.py` today). On L2 the goal cell has walls on three sides and is 35.14 mm wide, so the Ø34 pocket edge is only 0.57 mm from each wall. **L2's goal pocket has no chamfer** (a sharp edge; the ball still drops in). L1 keeps 1.0 mm, so the chamfer becomes a per-level setting.
- **Printer.** Every tile, including its dovetail tabs, must fit in 256 × 256 × 256 and print flat with no supports.
- **Fit.** The team says the X1C is accurate and they will sand a tight joint, so **dovetail fit uses a 0.1 mm gap between mating faces** (total, not per side).
- **Ownership.** `maze_sim_description/config.py`, `sim.yaml` and `sim.launch.py` belong to the sim owner (Leo), so the PR needs his review.

## L2 layout (chosen: "M3")

Around the outside, then into an open room, stopping in a goal pocket entered from above. Rows are counted from the top and columns from the left; the format is `levels.py`'s.

```python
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
)
```

```
+---+---+---+---+---+---+---+
| S   *   *   *   *   *   * |
+   +---+---+---+---+---+   +
|   |     *   *   *   * | * |
+   +   +   +   +   +   +   +
|   |   | G |         * | * |
+   +   +---+   +   +   +   +
|   |                 * | * |
+---+---+---+---+---+   +   +
|   | *   *   *   *   * | * |
+   +   +   +   +   +   +   +
|   | *                 | * |
+   +   +---+---+---+---+   +
|     *   *   *   *   *   * |
+---+---+---+---+---+---+---+
```

| | |
|---|---|
| Route | 31 cells, 7 turns, longest straight 7 cells |
| Dead ends | 3: the left column above row 4 (3 cells, off the start), the left column below row 3 (3 cells, past the room entrance), and the bottom inner row (4 cells) |
| Goal | (2, 2), a pocket open only from above |
| Ball start (board frame) | ≈ (−0.1234, 0.1234) m |
| Goal center (board frame) | ≈ (−0.0411, 0.0411) m |

`export_sim.py` computes both board-frame positions; take the values from L2's `parts_report.json`.

**Approaches considered for the layout.** All three were shown with route and metrics.

| Candidate | Route | Turns | Why |
|---|---|---|---|
| M1: lanes with many short walls | 31 cells | 15 | Too close to L3 |
| M2: long straight lanes with lane-end pockets | 29 cells | 8 | My recommendation |
| **M3: perimeter, then an open room** | 31 cells | 7 | **The team picked this one** |

M3 tests speed control on long straights, and a precise stop in an open area into a pocket entered from above.

**Level 3 candidates (recorded, not built).** Three 7 × 7 tree mazes on the same ≈ 35.14 mm cells as L2: A snake (43 cells), B sharp turns (40 cells) and C dead-end trap (38 cells). The old plan's 8 × 8 / 30 mm L3 is impossible for a Ø25 ball. The candidate walls are in `docs/figures/maze-l2/l3_candidates.json`.

## Approaches for the sim's level selection

- **A. One `sim_<level>.yaml` per level.** Simplest code, but every shared setting is duplicated. Rejected (anti-goal).
- **B. A per-level block in `sim.yaml`, chosen by a `level` argument. Picked.** Shared settings stay written once. Only the level-specific values move into the block.
- **C. Level data stored with the board meshes, in `board.json` from `parts_report.json`.** This gives a single source of truth, but it is the biggest change to the sim's config and the code that uses it. Rejected for now.

### B, as decided

The level-specific keys are `board.mesh_dir`, `board.goal_hole` and `ball.start`. They move into a top-level `levels:` mapping:

```yaml
levels:
  L1: {mesh_dir: package://maze_sim_description/meshes/board,    goal_hole: {center: [0.12, -0.072], radius: 0.017}, ball_start: [-0.12, 0.12]}
  L2: {mesh_dir: package://maze_sim_description/meshes/board_L2, goal_hole: {center: [...], radius: 0.017},          ball_start: [...]}
```

- **L1's meshes stay where they are** (`meshes/board`). They are not moved, so nothing else churns.
- **`load_sim_config(path, level="L1")` picks the level** and fills in `cfg.board.mesh_dir`, `cfg.board.goal_hole` and `cfg.ball.start` as today, so the code that reads `cfg` does not change. An unknown level raises `ConfigError` with the known levels in the message.
- **Every consumer of the config needs the level**, so each one gets the same `level` value:
  - `sim.launch.py` declares `level` (default `L1`) and uses it for the board directory.
  - Every node and plugin parameter file that reads `sim.yaml` (for example `sim_tools_node`, which reads `cfg.ball.start` for resets) gets the level as well.
- **`full_chain.launch.py`** passes `level` into `sim_args`.

## Dovetail seams (L2 only)

- **Where the joints go.** The seams stay at `SEAM_X = 150` and `SEAM_Y = 120` (plate frame). The tile layout and tile sizes are unchanged, apart from the tabs.
- **Profile only in the base.** The dovetail profile is cut only in the base plate (z 0–6, the full base thickness). Above the base the seam stays a straight vertical plane, so walls that cross a seam are cut straight as on L1.
- **Keep the tab region clear of walls.** No wall may sit over base that belongs to the other tile. Otherwise that piece of wall prints over air. So:
  - **Under walls:** a tab and its mating socket stay clear of any wall's footprint by ≥ 2 mm. Walls near the seams: L2's `h_walls (4, 0, 4)` sits about 6.4 mm above `SEAM_Y` (y ≈ 126.4–132.4), and the outer walls cross both seams.
  - **Other features:** tabs stay away from the grip tab and its finger recesses, the ArUco pads and sticker recesses, the goal pocket, the start ring, and the plate edges (≥ 10 mm).
  - **Where no tab fits:** if a seam stretch has no room for a tab clear of walls, that stretch stays straight.
- **Tab shape.** Classic dovetail, through the full base thickness, with the head wider than the neck. Depth, neck, head and pitch are left to the builder, with these limits:
  - at least 3 tabs per seam half
  - tabs no deeper than 10 mm, so tile A stays inside 256 mm with its tabs (today it is 200 × 238)
  - flank angle 10–15°
- **Fit.** The mating faces have a 0.1 mm total gap, made by offsetting the cutter. Tiles assemble by sliding one down onto the other (vertical insertion).
- **No dowels and no splice strips on L2.** L1's dowel holes run horizontally across the seam, so a dowel already in one tile would stop the other from being lowered onto the dovetails. The dovetails hold the tiles in plane. To get a flush maze floor, glue the tiles face-down on a flat surface. The team doesn't want splice strips.
- **Dovetail test coupon.** `maze_L2_dovetail_coupon_a.stl` and `_b.stl` are two small mating pieces, about 40 × 30 × 6 mm, with one tab at the production geometry and gap. The team prints these first to check the fit.
- **Per-level settings.** The seam joint type, the goal chamfer and whether splice strips are exported go in the level dict, for example `joint="dovetail"`, `goal_chamfer=0.0` and `splice_strips=False`. L1 defaults to `joint="dowel"`, `goal_chamfer=1.0` and `splice_strips=True`, which is today's geometry.

## Software chain for L2

| Package | Change |
|---|---|
| `maze_cad_map` | `build_map(CAD, "L2")` must work. Tests are parametrized over L1 and L2: goal against `parts_report.json` and `sim.yaml`'s `levels.<L>.goal_hole`, start against `ball_start`, and the walls. |
| `maze_planning` | `scripts/export_fixture.py --level L2` writes `test/data/L2.yaml`. Add `test_l2.cpp`, mirroring the level-independent checks in `test_l1.cpp`: a route is found from the start to the goal, the route stays in its corridors, and the cells have clearance. Leave out L1's hard-coded cell indices. |
| `maze_perception` | `test_config.py`'s level parametrize gains L2. Already parametrized, so no other change. |
| `maze_sim_description` | `build_board_assets maze_CAD/levels/L2/sim --units mm --out-dir src/maze_sim_description/meshes/board_L2`. Config tests cover the levels block and an unknown level. |
| `maze_sim_bringup` | `level` argument. A test that `level:=L2` spawns the ball at L2's start. |
| `maze_bringup` | Pass `level` to the sim. |
| `maze_arm`, `maze_arm_control` | Nothing. The handle is identical on every level, and these tests keep reading L1's `parts_report.json`. |

## Done when

- **L2 CAD**
  - `export_sim.py --level L2` passes all its checks.
  - `export_print.py --level L2` writes everything in Goals.
  - Every tile fits 256 mm, is watertight and a single body, and has no overhang steeper than 45° other than bridges ≤ 22 mm (the tab's underside finger recess).
  - Tiles don't overlap each other, and they join with the 0.1 mm gap.
- **L1 unchanged**
  - Re-exporting L1 gives the same print STLs, sim STLs and `parts_report.json`, checked by a hash or by a mesh comparison.
  - The L1 sim behaves as before.
- **Tests:** `colcon test` passes on `maze_cad_map`, `maze_planning`, `maze_perception`, `maze_sim_description`, `maze_sim_bringup` and `maze_bringup`. The known flaky tests are noted, not fixed.
- **Full chain:** `full_chain.launch.py level:=L2` in the sim spawns the L2 board and the ball at L2's start, and publishes an L2 map and a planned route to L2's goal.

## Left to the builder

- Dovetail dimensions within the limits above.
- The coupon's exact size.
- Test structure.
- How per-level settings are read in the export scripts.
- Schematic updates: the L2 schematic should show L2's numbers, and the three-level plan table should show L2 as built and L3 as "7 × 7 / ≈ 35 mm long routes".
