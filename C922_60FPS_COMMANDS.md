# C922 at 60 fps: find exposure and gain at the lab

The C922 drops to 30 fps when the image is too dark (frame mean below ~120 of 255), even with the
exposure ≤ 166. `c922_sweep` tries gain × exposure in the lab's light and tells you what to use.
Background: [docs/perception_lab.md](docs/perception_lab.md) step 2. Full perception run:
[PERCEPTION_COMMANDS.md](PERCEPTION_COMMANDS.md).

## 0. Once: get the code and build (terminal A)

```bash
distrobox enter ros2
```

```bash
cd ~/ur7e-ball-maze
git fetch origin
git checkout wip/c922-sweep-221df5          # or the branch it was merged into
colcon build --packages-select maze_perception   # c922_sweep is a new entry point: build first
source ~/maze_env.sh
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
echo $DEV                                   # e.g. /dev/video6; empty = camera not found
```

## 1. Sweep (terminal A, BEFORE the launch)

- Nothing else may use the camera: no `real.launch.py`, no `camera.launch.py`, no rqt.
- Board with all 4 markers under the camera, lights as they will be for the runs.

```bash
ros2 run maze_perception c922_sweep $DEV
```

About 2.5 min. At the end it prints one of:

| It says | Do |
|---|---|
| `recommended: gain G, exposure E` | use them in step 3 |
| `WARN no 60 fps setting passes` + `best of the 60 fps settings` | read the reason: markers missing → check the board is in view and lit; clipping → open `c922_sweep.png` (clipped pixels in red). A lamp or window off the board is fine. Fix, rerun, or use the values given |
| `NO SETTING REACHES 60 fps` | too dark: turn room lights on, add a desk lamp over the board, rerun |

It also writes `c922_sweep.csv` (the full table) in the current folder.

## 2. Launch perception (terminal A)

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=L1 ball_radius:=0.0125
```

## 3. Apply the values (terminal B, after the launch has started the camera)

```bash
distrobox enter ros2
```

```bash
source ~/maze_env.sh
cd ~/ur7e-ball-maze
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
EXPOSURE=<E> GAIN=<G> ros2 run maze_perception c922_setup.sh $DEV    # E, G from step 1
```

The last line it prints is the frame rate, e.g. `59.4 fps (/camera/camera_info)`.
`WARN ... not 60` → too dark: back to step 1 with more light.

Rerun step 3 after every launch (usb_cam resets the camera's controls when it starts).

## 4. Check (terminal B, optional)

```bash
ros2 run maze_perception p6_check stream --seconds 30     # pass: >= 55 fps
```

## Write down

The lab's values, so next time step 1 can be skipped if the light is the same:
`EXPOSURE=____ GAIN=____` (date ________, lights ____________)

**2026-12-05, lab:** `EXPOSURE=125 GAIN=255`, room lights on, camera 50–55 cm above the maze.
59.4 fps, all 4 markers, 1.00% of the board clipped (the markers' white paper, right side).
Full table and image: [docs/figures/c922_sweep_2026-12-05.csv](docs/figures/c922_sweep_2026-12-05.csv),
[.png](docs/figures/c922_sweep_2026-12-05.png). Here 60 fps came at a frame mean of ~65 (58 still
slow), not the ~120 measured at home: the threshold depends on the scene, so rerun step 1 elsewhere.
