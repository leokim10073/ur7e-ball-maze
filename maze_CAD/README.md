# maze_CAD

CAD for the maze boards: one parametric source, three kinds of output per level (print, sim, schematic), plus the ArUco corner stickers shared by every level.

```
maze_CAD/
├── scripts/                 the source: edit these, then regenerate
│   ├── maze_params.py       board dimensions and ArUco ids, the same for every level
│   ├── levels.py            maze layouts (walls, holes, start, goal, path), one dict per level
│   ├── export_print.py      -> levels/<L>/print/   printable STEP + STL (one piece and 4 tiles)
│   ├── export_sim.py        -> levels/<L>/sim/     separate STL parts for the MuJoCo sim
│   ├── dovetail.py          dovetail seams for the L2 tiles
│   ├── check_tiles.py       printability check of a level's tiles
│   ├── draw_schematic.py    -> levels/<L>/schematic.png
│   └── aruco.py             -> aruco/              marker images + printable sticker sheet
├── aruco/                   ArUco stickers, the same four on every board
└── levels/
    ├── L1/                  one folder per level, all generated
    └── L2/
        ├── schematic.png
        ├── print/
        └── sim/
```

Everything under `levels/` and `aruco/` is generated. Change `scripts/`, rerun, and commit the outputs with the script change.

## Adding a level

1. Add a dict to `scripts/levels.py` (copy `LEVEL1`) and register it in `LEVELS`, e.g. `"L2": LEVEL2`. Per-level options: `joint` (`"dowel"` or `"dovetail"`), `goal_chamfer` (mm) and `splice_strips`.
2. Run the three exports with `--level L2` (see below). `export_sim.py` exits non-zero if a corridor is too narrow for the ball, or if the goal, start ring or a trap hole hits a wall.
3. Commit `scripts/levels.py` and `levels/L2/`.

## Level 2

7 × 7 grid inside L1's frame: cell 246/7 ≈ 35.14 mm (pitch ≈ 41.14 mm), so the outer walls sit where L1's do. The route is 31 cells (around the edge, then into the open room), 3 dead ends, no trap holes, goal at (row 2, col 2) with three walls around it. Same ball (Ø25 glass marble), wall height, goal pocket, grip tab and finger recesses as L1. The goal pocket has **no top chamfer** (`goal_chamfer=0.0`): the Ø34 edge is only 0.57 mm from the goal cell's walls. L1 keeps 1.0 mm.

Seams are dovetails, not dowels (L1's 1.75 mm dowels were too small). Tabs are 4 mm deep, head 12 mm, neck 10 mm, with a 0.1 mm gap between mating flanks; the seam halves have 3/5/4/4 tabs. There are no dowel holes and no splice strips. Tiles join by **lowering one tile straight down onto its neighbour** (vertical insertion), not by sliding in the plane. The largest tile with tabs is about 204 × 242 mm, within the X1C's 256 × 256 bed, and prints flat without supports.

For a flush floor, glue the tiles **face-down on a flat surface** (the maze side down on a flat table or glass), so the floor faces line up while the glue sets. Sand a tight joint if needed.

Check the tiles before printing (needs the cadquery venv; pass the print folder and the one-piece STL):

```bash
~/.venvs/maze-cad/bin/python maze_CAD/scripts/check_tiles.py maze_CAD/levels/L2/print maze_CAD/levels/L2/print/maze_L2_onepiece.stl
```

## Running the scripts

| Script | Where to run it | Needs |
|---|---|---|
| `export_sim.py` | inside `maze-sim` | trimesh, shapely, mapbox_earcut, opencv (all in the image) |
| `export_print.py` | a Python env with cadquery | cadquery (not in the `maze-sim` image) |
| `draw_schematic.py`, `aruco.py` | either | matplotlib, opencv with `cv2.aruco` |

Inside `maze-sim` (`distrobox enter maze-sim`, from the repo root):

```bash
python3 maze_CAD/scripts/export_sim.py --level L1
```

For the print files, a separate venv works (cadquery is large, so it stays out of the sim image):

```bash
uv venv ~/.venvs/maze-cad --python 3.12
VIRTUAL_ENV=~/.venvs/maze-cad uv pip install cadquery trimesh shapely mapbox_earcut matplotlib opencv-contrib-python-headless
~/.venvs/maze-cad/bin/python maze_CAD/scripts/export_print.py --level L1
~/.venvs/maze-cad/bin/python maze_CAD/scripts/draw_schematic.py --level L1
~/.venvs/maze-cad/bin/python maze_CAD/scripts/aruco.py
```

Use `distrobox enter`, not `podman exec`: files written through `podman exec` belong to a container uid, and your user cannot delete them afterwards.

## Gripper (`gripper/robotiq_hande/`)

Robotiq's own STEP files for the lab gripper, a Hand-E with V-groove fingertips, as downloaded from Robotiq:

| File | Robotiq name |
|---|---|
| `ROBOTIQ_HAND-E_Base.step` | `ROBOTIQ_HAND-E_DEFEATURE_NO_FINGERTIPS.STEP`: housing and finger carriers, no coupling |
| `HAND_E_FINGER_VGROOVE.step` | `D-017-DOIGT_VGROOVE.STEP`: one fingertip |

`scripts/export_hande.py` turns them into the sim's visual meshes (`src/maze_sim_description/meshes/hande/`); it needs OCP (`pip install cadquery-ocp`). The sim's collision shapes are boxes in `scene_builder.py`. The tab's finger recesses in the print were checked against these files (#53).

## Sim parts (`levels/<L>/sim/`)

Frame: origin at the center of the 300×300 plate, **z = 0 on the maze floor** (the plate's top face), z up, handle on the −x edge, units mm. This is the frame the sim's placeholder board uses; the sim places the ball at z = ball radius.

| File | What it is |
|---|---|
| `base.stl` | Plate and the four ArUco pads, with the start ring (0.6 mm), any trap holes, and a through hole for the goal |
| `handle.stl` | The grip tab outside the plate; bottom flush with the base bottom, as printed |
| `wall_<k>.stl` | One straight box per wall, outer frame included. **The last one is the goal pocket's floor**, a Ø34 × 3 mm disk under the goal hole. `parts_report.json` → `wall_names` says which is which |
| `aruco/aruco_<corner>.obj` + `.png` | One textured sticker per corner marker (see below) |
| `parts_report.json` | Bounding boxes, goal and start for `sim.yaml`, handle, ArUco poses, and the check results |

Convert for the sim (inside `maze-sim`, in the sim workspace):

```bash
python3 -m maze_sim_description.board_assets <repo>/maze_CAD/levels/L1/sim --units mm \
    --out-dir src/maze_sim_description/meshes/board
colcon build --symlink-install
```

For L2 the same command takes `levels/L2/sim` and `--out-dir src/maze_sim_description/meshes/board_L2`. A new `meshes/board_<L>` directory also needs a `data_files` entry in `src/maze_sim_description/setup.py`, or colcon will not install it.

`sim.yaml` values for each level come from `parts_report.json`: `goal_hole.center_m` and `radius_m` → `levels.<L>.goal_hole`, `ball_start_m` → `levels.<L>.ball_start`, in `src/maze_sim_description/config/sim.yaml`.

### Why the goal is a hole plus a disk

The sim splits `base.stl` into convex pieces with CoACD, and CoACD fills a 3 mm pocket back in (it is shallow next to a 416 mm plate), so the ball would roll over the goal. It does keep a through hole open, and it takes every `wall_*.stl` as its exact convex hull. So the base gets a Ø34 through hole and the floor disk closes it 3 mm down. Checked on L1 with the sim's own converter: the collision floor is at −3 mm across the hole out to a radius of about 15 mm (CoACD rounds the hole slightly smaller than 17 mm), so the Ø25 ball rests on the floor disk with about 5 mm to spare from the hole's edge.

The start is a 0.6 mm engraved ring, not a pocket: a ball of radius r in a pocket of depth d needs a tilt of acos((r − d)/r) to climb out, so even a 1.5 mm pocket would hold the Ø25 ball until 28°, far beyond the board's ±5°. The ring is filled in the collision geometry (too shallow for CoACD), so it is visual only.

### ArUco markers in the sim

The sim's `board_assets` reads only `base`, `handle` and `wall_*`, and draws every board mesh in one color, so the markers need their own geoms in the scene. Each `aruco_<corner>.obj` is a 50×50×0.1 mm slab (closed, so MuJoCo accepts it) whose top face carries `aruco_<corner>.png` through UV coordinates; it sits on the pad, with the image's top edge toward board +y. In MJCF, inside the board body (paths relative to the sim parts folder, scaled from mm):

```xml
<mesh name="aruco_TL" file="aruco/aruco_TL.obj" scale="0.001 0.001 0.001"/>
<texture name="aruco_TL" type="2d" file="aruco/aruco_TL.png"/>
<material name="aruco_TL" texture="aruco_TL"/>
<geom type="mesh" mesh="aruco_TL" material="aruco_TL" contype="0" conaffinity="0" group="1"/>
```

Checked by rendering the L1 board from above in MuJoCo: OpenCV 5's `ArucoDetector` finds all four ids with the right orientation, down to a 58 px marker. The older detector in the `maze-sim` image (OpenCV 4.5) missed one of the four on the same image.

## Print (`levels/<L>/print/`)

Frame: origin at the plate's bottom-left corner (top view), base bottom at z = 0, units mm. `maze_<L>_onepiece.step/.stl` is the whole 350×416 board; the four `tile_*` pieces (largest 200×238) and `splice_strip_*` are for printers smaller than that, joined with 1.75 mm filament dowels. The print has the goal pocket, the start ring, finger recesses on the tab, and 0.4 mm recesses for the stickers.

### Gripper fit (Robotiq Hand-E, V-groove fingertips)

The tab is 12 mm thick, with a recess top and bottom for each fingertip so that every grasp lands in the same place (`pad_x`, `pad_y`, `pad_depth`, `pad_chamfer` in `maze_params.py`):

- **22 mm wide, 1.5 mm deep, 1 mm × 45° chamfer on the side walls' top edge.** The fingertip (Robotiq `HAND_E_FINGER_VGROOVE`) is 21 mm wide, so there is 0.5 mm per side for print tolerance. A finger up to ~1.5 mm off center still lands inside the chamfer, which steers it back in as the gripper closes.
- **38 mm long, open at the tab tip.** The fingertip's grip face is one flat 40 mm strip that comes in over the tip, so there can't be a lip there. The inner end is the stop: push the board toward the gripper until the fingertips touch it, then close. Pushed in, the fingers' mounting face is 2 mm off the tab tip, the sim's `grasp_offset`.
- The grip faces end up 9 mm apart (Hand-E stroke 0–50 mm).

Checked with both STEP models on `maze_L1_onepiece.step`:
- The fingers touch the recess floor along their length on the tab: both lands of the V-groove, ~227 mm² per finger.
- They clear the side walls up to 0.5 mm off center, and touch the inner end without overlap.
- Lowered 0.05 mm below the tab face, a finger 1.4 mm off center is still inside the chamfer; 1.6 mm off center, it lands on the flat face.
- The Hand-E housing stays 1.9 mm clear of the board when pushed in (2.4 mm with the fingertips 0.5 mm off the inner end).

`maze_<L>_tab_coupon.stl` is the tab alone (48 × 60 × 12 mm). Print it first and try it in the real gripper before printing tile A. If it is too tight or too loose, change `pad_y` and re-export.

Only friction holds the board against being pulled out along −x.

## ArUco stickers (`aruco/`)

`aruco_stickers_A4.pdf` prints the four stickers at 1:1 (36 mm marker + 7 mm white border = 50 mm; 36 mm is what the lab's stickers measure, see `tag_marker`). Print at 100 %, check the 50 mm scale bar, cut on the dashed lines, and stick each one in its corner recess with the labelled edge toward the board's bottom edge. Dictionary and ids (`DICT_4X4_50`, TL 0, TR 1, BR 2, BL 3) are in `scripts/maze_params.py` → `ARUCO`; **confirm them with perception before printing**, then rerun `aruco.py` and `export_sim.py` if they change.
