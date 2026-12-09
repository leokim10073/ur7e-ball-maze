# Stage 5 figures: one style for every level and controller

How the stage 5 runs are analysed and drawn. `s5_figstyle.py` holds the style and the definitions (stall, wall hit,
replan), `s5_figset.py` the figure set, and one script per level and controller draws it.

## Run

From the repo root, with the run_report folders of a test day as the data root:

    D=docs/data/stage5_2026-12-07
    for s in l1_pid l1_lqr l1_mpc l2_pid l2_lqr l2_mpc; do
        python3 src/maze_bringup/scripts/stage5_figs/$s.py . $D /tmp/stage5_figs
    done
    # the sim batch (batch_sim --out <dir>), optionally with the robot data for the sim-vs-robot figure:
    python3 src/maze_bringup/scripts/stage5_figs/sim_l1.py . <batch dir> /tmp/stage5_figs $D

The L2 runs with the integral on (2026-12-08) and their sim batch:

    D=docs/data/stage5_2026-12-08
    python3 src/maze_bringup/scripts/stage5_figs/l2_lqr_int.py . $D /tmp/stage5_figs
    python3 src/maze_bringup/scripts/stage5_figs/l2_mpc_int.py . $D /tmp/stage5_figs
    python3 src/maze_bringup/scripts/stage5_figs/sim_l2.py . <batch dir> /tmp/stage5_figs $D

A script for another test day sets `fs.DATE` (the date in the figure titles; default 2026-12-07).
`s5_figset.fig_tilt` is the fig7 of a controller with an integral: tilt command against the cap and path error.

Needs numpy, matplotlib and pyyaml. The out dir must exist. `l2_pid.py` draws the "unstick would trigger" marks only when
`maze_control.pid.unstick` (PR #93) is importable; without it those marks are left out.
The figures in `docs/figures/stage5-L1/` and `docs/figures/stage5-L2/` were drawn with these scripts.

## 1. Colour
- Colour = controller, always: PID `#257de0` blue, LQR `#f47230` orange, MPC `#00b894` green.
  A PID-only figure draws every run in blue. Runs are told apart by panel.
- Runs overlaid on one axis, only where comparing the runs is the point (e.g. the L2 wall-riding figure): run 1 / 2 / 3 = light / mid / dark of the controller's hue (`fs.RUN_STEPS`),
  each line labelled "Run n" at its end, and listed in the legend row.
- Stall = the controller's dark step (`fs.STEPS[ctrl][2]`), the same on the map (dot) and on the timeline (bar).
- Point events are ink, told apart by shape: wall hit = small x (map) or tick (timeline); replan = hollow
  circle (map) or grey tick (timeline). Moving / other / reference = grey.
- Ordered parts of one run (legs, phases): light to dark steps of that controller's hue (`fs.STEPS`).
- Magnitude over the board (speed, path error): one-hue ramp of the controller's hue, with a colour bar.

## 2. Board map
- Walls from the CAD (`fs.cad(repo, level)`), grey `#c9c9c9`; axes "board x (mm)", "board y (mm)", +-150, equal.
- Goal: dashed ring r 17 mm (run_report's radius), labelled "goal". Start: hollow square at the nominal start.
- Path: tracked samples only (`good`), line 1.3 to 1.8.
- Wall hits on the map, small (ms 5). Replans are NOT on the fig1 map at any level; they are on the timeline.
  A figure that is about replan positions (fig3+) may draw them with `fs.mark_replans`.
- fig1 panels keep the axis ticks; "board x (mm)" on the bottom row and "board y (mm)" on the left column only.
  Bottom-left of each panel: "N wall hits, M replans".
- Legend: every figure that uses a marker, a line style or a shade says what it is. One row at the top left
  under the title (`fs.legend_row`; `fs.event_legend` for fig1, `fs.timeline_legend` for fig2), never inside a
  panel over data and never a second legend at the bottom.
- Level-specific marks (tile seams, "unstick would trigger" triangle, ...) are added by that level's script,
  in ink or grey, and named in the legend.

## 3. Definitions (same numbers in every note and figure)
- Stall: within 10 mm of where the span began for >= 2 s, lost frames skipped (`fs.stalls`).
- Wall hit: perceived clearance < 0.5 mm over the good samples (`fs.wall_hits`). Equals summary.yaml on L1; on L2 it is
  lower where lost frames split one contact or the phantom adds one (L2 PID: 14 / 45 / 30 against 14 / 46 / 31).
- Phantom sample: tracked and clearance < -5 mm; dropped from paths and stalls.
- Replan: every "new path" in the controller log after the first.
- Run time: from the planner's plan 1 (late-start corrected); write "(logged X)" when it differs.
- Runs: "Run 1..n" in time order inside a variant; void runs are listed in the note, not drawn.
- Panel title: "Run 2 (goal, 13.1 s)". Outcome words: goal / timeout / lost. A run the user may have helped
  by hand: "Run 2 (goal, assisted?, 63.9 s)".

## 4. Text and files
- English. Figure title: "L1 PID, robot, 2026-12-07: <finding as a sentence>" (`fs.suptitle`).
  Panel titles bold, left, 11 pt; panel letters A, B, ... only when the text refers to them.
- 150 dpi, white background, no top/right spines, grid `#e6e6e6`, legend without a frame (`fs.setup`).
- Files: `s5-<level>-<controller>-fig<N>-<slug>.png`, script `<level>_<controller>.py`.

## 5. The figure set: every analysis (level x controller) draws exactly these
Same seven files, same content, same order, so two analyses can be laid side by side.
1. `fig1-paths`: one board panel per run; path, stalls, wall hits. Bottom-left "N wall hits, M replans".
2. `fig2-timeline`: one bar per run on a shared time axis (`fs.timeline`): moving grey, stall in the
   controller's dark step with seconds, wall-hit ticks above, replan ticks below. Row label two lines
   (`fs.run_label`): "Run 2" / "(goal, assisted?)"; the run time is written at the end of the bar.
3. `fig3-board`: two board panels, all runs pooled, every good sample coloured by (left) ball speed and
   (right) distance from the planned path; one-hue ramp, colour bar under each panel.
4. `fig4-events`: two board panels, all runs pooled over faint paths: (left) wall hits, (right) replans.
5. `fig5-runs`: three runs overlaid in time (three at most, or it is unreadable),
   three stacked axes sharing the time axis: speed, path error, wall clearance. One shade of the controller's
   hue per run, light to dark (`s5_figset.run_colors`), a dot at each run's last tracked sample.
   Which three: the last three runs of the set (`s5_figset.pick3`); the title says "runs 4 to 6 of 6".
6. `fig6-walls`: wall clearance in time, the same three runs overlaid on one axis, cut at 20 mm. Dashed line at
   0.5 mm (run_report's contact tolerance): every dip under it is one wall hit, marked x in the run's shade; the
   legend gives each run's count.
7. `fig7-finding`: one free figure for the analysis's main finding (L1 PID: time and speed per leg; L2: wall
   riding). Same style. No further figures.
Figures 5 and 6 are `fig_runs` and `fig_walls` in `s5_figset.py`; all six scripts call them.

Which runs: only runs of the configuration that is on main (or the one under test); A/B variants that were not
merged are not drawn (L1 PID: the thresholds and displacement variants and the pre-#86 baseline are left out).
