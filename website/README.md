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
