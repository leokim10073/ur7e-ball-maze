# UR7e Ball Maze: project website

Static site, no build step. Open `index.html` in a browser to preview.

## Files

| Path | What it is |
|---|---|
| `index.html` | The page: text, styles and the replay script |
| `data.js` | Replay data: six real UR7e runs from 2026-12-09 (ball position from the camera, measured board tilt) and the arm joint angles solved for them |
| `img/` | Figures from the repository and the robot runs |
| `vendor/` | three.js r128 and OrbitControls (MIT), bundled so the 3D view works offline |
| `.nojekyll` | Tells GitHub Pages to serve the files as they are |

## Publish on GitHub Pages

1. Put these files in a repository, either at its root or in a `docs/` folder.
2. On GitHub: Settings → Pages → Source: "Deploy from a branch", pick the branch and `/ (root)` or `/docs`.
3. The site appears at `https://<user>.github.io/<repo>/` after a minute.

## Still to fill in

- The dashed video boxes (14): replace each `<div class="video">…</div>` with the YouTube embed (`<iframe>`).
- Team names and contributions in the Team section.
- The slides link under Additional materials.
- Remove the brown "Draft" bar at the top (`<div class="draft">`) when done.

## v3 (draft in `v3/`)

The redesign lives in `v3/` until it replaces `index.html`. It reads `../data.js`, `../img/` and `../vendor/`.

| Path | What it is |
|---|---|
| `v3/index.html` | The page; edit it directly |
| `v3/css/site.css` | Colours from the scene (bench grey, tag black and white, maze yellow, route cyan, trail yellow), Archivo and Source Serif 4 |
| `v3/js/site.js` | One chapter at a time by URL hash, lightbox, the low-pass charts, equation fitting |
| `v3/js/frame-story.js` | Home page: one recorded camera frame, layers added per scroll step (`assets/frame/`) |
| `v3/js/corner.js` | Steering chapter: PID, LQR and MPC through the same L2 corner, robot clips or MuJoCo paths (`assets/corner/`) |
| `v3/js/diagram.js` | The loop diagram fixed in the corner of every page |
| `v3/js/replay.js` | The 3D replay (three.js) |
| `v3/assets/` | Everything derived from recordings; rebuilt by `tools/` |

Preview with a local server (the page fetches JSON), from the repository root:

```bash
python3 -m http.server 8765 --directory website
```

then open http://localhost:8765/v3/.

### Rebuilding the assets (`tools/`)

Run inside the `maze-sim` distrobox from the repository root. The 9 December bags and overhead videos are read
from `~/Downloads/20261209/`. Tests: `website/tools/run_tests.sh`.

1. `python3 website/tools/pick_corner.py`: plot of every L2 run, to choose the corner. The choice (window and
   runs) is the constants at the top of `pick_corner.py`, explained in `v3/assets/corner_choice.md`.
2. `python3 website/tools/build_frame.py`: home-page frame (`v3/assets/frame/`).
3. `python3 website/tools/corner_series.py`: robot and MuJoCo runs aligned by route progress (`series.json`).
4. `python3 website/tools/build_clips.py`: robot clips cut from the annotated videos.
5. MuJoCo footage, on a machine fast enough for the sim (see the header of `record_sim_runs.sh`):
   `WS_INSTALL=<workspace built from current src>/install bash website/tools/record_sim_runs.sh`, then
   `python3 website/tools/build_sim_clips.py runs/website_sim_<time>`. Until then the MuJoCo view shows
   the 12/10 batch paths on the CAD map.
