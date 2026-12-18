# Project website v3: one frame, one corner, one diagram

Date: 2026-12-17. Builds on the local draft in `website/v2/` (branch `website-redesign`, not pushed).

## Why

The course staff gave the project a tentative low-mid A: the system worked, but our answers about it were weak.
They suggested a low-pass filter for the jitter, better controller explanations on the website, and tag-less vision.
The website is graded by the staff and will also be a portfolio piece.

The main goal is that a TA who opens the site understands **how our three controllers were designed and why they
behave differently on the robot**. The second goal is that the parts (perception, planning, control, arm) read as
one connected system, not as a list of chapters.

## Goals

- A reader sees the whole loop working on one real camera frame before reading any chapter.
- A reader can compare PID, LQR and MPC on the same piece of maze, on real robot footage, with the plots that explain
  the difference shown right next to the footage.
- A reader always knows where in the system the current page sits.

## Non-goals

- No new experiments, no robot time, no simulation runs.
- No re-running of the controllers to recover their internal state (predictions, MPC plans). Only what was recorded.

## Anti-goals (would make it a failure even if it works)

- Stylized or invented animation standing in for the real thing ("too AI"). Visuals come from recorded footage,
  recorded signals, or the existing report figures.
- A claim on the page that the recorded data does not support.

## Constraints

- Data that may be used: the 9 December bags (`/camera/image_raw/compressed`, `/ball/state`, `/board/tilt_cmd`,
  `/board/tilt_state`, `/perception/board_pose`, `/maze/path`), the per-run `states.csv`, the annotated overhead
  videos in `~/Downloads/20261209/*_record/*.mp4` (one video frame per camera frame), `website/data.js`, the report
  figures, and the numbers in `FINDINGS.md` / `COMPARISON.md` / `VIBRATION*.md`.
- Processing that is allowed: cutting and cropping frames, aligning signals by timestamp, projecting recorded ball
  positions onto the route to get path progress, and simple statistics. Not allowed: running a controller.
- Static site, no build step, same as today (served by GitHub Pages).
- If a tool is missing on the host (ffmpeg), the `maze-sim` / `ros2-humble` distroboxes may be used.

## Approaches considered

| | Idea | Trade-off |
|---|---|---|
| A | Follow one camera frame through see → plan → steer → tilt, scroll-driven | Connects the parts best; a single instant says little about controller differences |
| B | A live block diagram of the loop is the site | The staff's native language; dense, weak on mobile |
| C | Three controllers through the same L2 corner, synchronized | Best for controller understanding; one corner may not be representative |

**Picked (by Steven): all three, each where it fits.** A is the home page, C is the controller chapter, B is a small
diagram that stays in the corner of every page.

## Design

### Home page: one frame through the loop (A)

A sticky panel on the left holds one real overhead frame; text steps on the right scroll past it. Each step swaps or
adds a real layer on the same frame:

1. **The raw frame**, decoded from the bag (no annotation).
2. **Perception**: the same frame with the four detected markers and the tracked ball, from the recorded board pose
   and ball state.
3. **Planning**: the planned route (from `/maze/path`) drawn on the frame.
4. **Control**: the tilt command this run sent at this instant, as an arrow on the board, with the numbers. Beside it,
   the commands PID, LQR and MPC sent when the ball was at the same spot in their own runs (different runs, same place;
   the page says so). This is where the reader first sees that the three controllers decide differently.
5. **Arm**: a short strip of the recorded commanded tilt against the measured tilt around this instant, showing the
   lag.

The step 4 caption links to chapter 05 at the same moment. The 3D replay from v2 stays on the home page below the
frame story.

The frame comes from the corner used in chapter 05, so home and chapter 05 tell one story.

### Chapter 05: same corner, three controllers (C)

- **The corner**: one turn on L2 where the three controllers visibly differ. Proposed: the turn at about (82, −12) mm
  where the route leaves the inner corridor for the diagonal. Several record runs have their largest cross-track error
  near there. The builder confirms it by looking at the frames and picks one run per controller that is typical for
  that controller, not its best or worst; the page names the runs.
- **Footage**: three cropped overhead clips of the corner, from the annotated videos, playing together under one shared
  scrubber.
- **One timeline**: the clips and plots are aligned by path progress (the recorded ball position projected onto the
  route), not by clock time, because the three runs move at different speeds.
- **Plots under the footage**, all from `states.csv`: cross-track error, speed, and commanded vs measured tilt split
  into along-path and across-path parts. The scrubber moves a cursor through all of them.
- **Annotations on the plots** at the moments that explain the design, for example where a controller starts to brake
  or overshoots. Each annotation states only what the plotted data shows.
- **Layers** the reader can switch on over the footage: planned route and corridors; commanded vs measured tilt.
- After the comparison: each controller's one-line idea, what it was good at and what it cost, the report block
  diagrams, the T1-T7 table and the math, as in v2.

### The corner diagram (B)

- A small block diagram fixed in the bottom-right corner on every page: camera → perception → planner → controller →
  tilt_control → UR7e, with the feedback line.
- The block for the current chapter (or the current home step) is highlighted.
- Clicking expands it to a full diagram with the measured rates and delays on the wires (60 fps, 59 Hz, 60 Hz, 500 Hz,
  ≈60 ms) and the values of the home-page frame on the signals; clicking a block opens its chapter.
- On narrow screens it collapses to a single button.

### What changes elsewhere in v2

- The simulated playground in chapter 05 is removed: it is a toy simulation, and the real comparison replaces it.
- The animated loop on the home page is replaced by the frame story.
- Chapters 01-04, 06, 07, 08 keep their content, shortened where the home page now covers it.
- Chapter 06 keeps the low-pass analysis (a filter applied to the recorded commands, no controller run).
- Visual style stays the v2 notebook look; the frontend-design skill is used to review it during the build.
- The chapter 05 runs come from the "record" session (20 runs with video and full bags). The results table in chapter
  07 uses the final runs. The page states which set each section uses.

### Simulation content (added 2026-12-17, approved by Steven)

Anything shown as simulation comes from the real MuJoCo sim, never a toy model. Source: the 2026-12-10 batch in
`docs/data/sim_2026-12-10_main` (same controller, planner, perception and tilt_control code as the 12/09 record runs,
5 runs per controller and level, `states.csv` plus ground-truth `truth.csv`). Chapter 05 can switch the corner view
between robot and MuJoCo. Sim footage of the corner needs new runs with the overhead camera recorded; they run in the
`maze-sim` distrobox here, and if that fails Leo runs the same script on his machine.

## Calls made by Claude, for Steven to check

- The proposed corner and the rule for picking runs (typical, not best).
- Removing the playground.
- Keeping the low-pass analysis in chapter 06.
- Step 4 on the home page uses other runs at the same spot to show three controllers side by side.

## Left to the builder

- Clip format (short web video or a JPEG frame sequence) and size budget.
- Exact crop, frame rate and how many frames around the corner.
- Layout details and responsive behavior.
