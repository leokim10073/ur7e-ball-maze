# Perception on the real camera: lab runbook (P6)

Step-by-step for #45 (P6, part of #13) and stage 2 of the real-robot plan (#32): the C922 over the
maze, `ball_tracker` on its images, and the numbers #45 asks for. Everything here only reads the camera
and runs perception; nothing moves the arm. Stage 2 comes after stage 1 (arm and board) has passed.

The kit (all in `maze_perception`):

| What | For |
|---|---|
| `ros2 run maze_perception preflight.sh` | is the lab machine ready (ROS, usb_cam, OpenCV, the camera, the repo) |
| `ros2 launch maze_perception camera.launch.py` | the C922 alone, on `/camera/image_raw` and `/camera/camera_info` like the sim camera |
| `ros2 run maze_perception c922_sweep` | exposure and gain that keep 60 fps under this room's light (camera not launched) |
| `ros2 run maze_perception c922_setup.sh` | lock focus, exposure and white balance |
| `ros2 launch maze_perception real.launch.py` | camera + CAD maze map + `ball_tracker`, wall clock, the 25 mm marble |
| `ros2 run maze_perception p6_check stream` | frame rate, drop-outs, board found, ball tracked, latency |
| `ros2 run maze_perception p6_check spots` | ball in five maze corners against the CAD |
| `ros2 run maze_perception p6_check noise` | still-ball noise of `/ball/state` (#32 2.6) |
| `ros2 run maze_perception p6_check layout` | board not found? marker size, placement and turn, from one frame |
| `ros2 run maze_perception p6_check overlay` | a top-down picture with the CAD walls and the ball found |
| `ros2 run maze_perception p6_check calib` | RMS of a calibration, from its tarball |
| `ros2 run maze_perception record.sh` | a bag for `replay_bag` at home |

**At the lab, the commands to paste in order:** [PERCEPTION_COMMANDS.md](../PERCEPTION_COMMANDS.md). The sections below explain each step.

## Before the lab

- [ ] The lab machine has Ubuntu 22.04 and ROS 2 Humble, plus `ros-humble-usb-cam`, `v4l-utils`,
  `ros-humble-camera-calibration` and `ros-humble-image-transport-plugins` (ask the lab staff if
  there is no sudo). OpenCV ≥ 4.7 for the ArUco detector:
  `pip install --user "opencv-contrib-python-headless==4.10.0.84" "numpy<2"`.
  On the UR station's `ros2` distrobox, `docker/lab_ros2_setup.sh` does all of this instead (OpenCV in
  `~/maze_pylibs`, not `~/.local`).
- [ ] Clone the repo on the lab machine and build: `colcon build --packages-up-to maze_perception`,
  then `source install/setup.bash`. Run everything below **from the repo root** (the CAD map reads
  `maze_CAD/scripts`).
- [ ] The board with its four ArUco stickers (#4), the marble (#19), and a printed **checkerboard**
  for calibration (e.g. 9 × 6 inner corners of 25 mm, flat on cardboard; measure a square after
  printing).
- [ ] **Measure a black square of a sticker.** `board.marker_size` in `config/perception.yaml` must
  be what was printed: ours are 36 mm (`maze_params.py` → `tag_marker`). A print 4 mm off puts the
  board fit at 7 px, over the 3 px limit, and the board is never found (`p6_check layout` names the
  size that fits).
- [ ] A way to hold the C922 about 1 m above the board, looking straight down (the sim camera sits
  1.0 m above the board center). All four markers must stay in view at ±5° of tilt.

## 1. Preflight (2 min)

Plug the C922 into a USB port of its own (720p at 60 fps needs a good share of USB 2).

```bash
ros2 run maze_perception preflight.sh
```

Fix every `FAIL`. It prints the camera's device, e.g. `/dev/video2`; use it below as `<dev>`.

## 2. Camera, focus and exposure (10 min)

**The C922 drops to 30 fps when the image is too dark**, whatever the exposure: measured 2026-12-05,
it gives 60 fps only at a frame mean of about 120 of 255 or more (30 fps at ≤ ~116), and only with the
exposure ≤ 166. `exposure_dynamic_framerate=0` does not stop the drop. In a dim room the defaults
(`EXPOSURE=100 GAIN=100`, frame mean ~80–100) run at 30 fps. So first find values for this room's
light, with the board (all four markers) under the camera, lit as for the runs, and **before
launching the camera** (only one program can open it; stop `real.launch.py` / `camera.launch.py`):

```bash
ros2 run maze_perception c922_sweep <dev>                     # ~2.5 min, nothing else on the camera
```

It locks focus and white balance, steps gain (0–255) × exposure (20–166), and for each measures the
real frame rate over 2 s, the frame mean, the share of saturated pixels (on the board, once 3+ markers
are seen; else the whole frame) and the markers found. It prints the table, writes `c922_sweep.csv`
and `c922_sweep.png` (the chosen setting's frame, saturated pixels in red), and recommends the
setting with ≥ 55 fps, ≤ 1% saturated and all four markers, then the **shortest exposure** (least
blur on the rolling ball), then the **lowest gain** (least noise), with the command to apply it, e.g.
`EXPOSURE=80 GAIN=200 ros2 run maze_perception c922_setup.sh <dev>`. If no setting reaches 60 fps it
says so: add light (room lights, a desk lamp over the board) and run it again; if 60 fps comes only
with clipping or missing markers it warns and names the best compromise. `--gains` and `--exposures`
take other grids, e.g. a finer one around the boundary.

Then:

```bash
ros2 launch maze_perception camera.launch.py video_device:=<dev>
ros2 run rqt_image_view rqt_image_view /camera/image_raw        # second terminal
ros2 run maze_perception c922_setup.sh <dev>                    # third terminal
```

`c922_setup.sh` turns autofocus, auto exposure and auto white balance off, then measures the frame
rate (from `/camera/camera_info`) and prints a `WARN` below 55 fps. Why it matters (P5): a
hunting autofocus blurs the markers until the board is lost, auto exposure drops 60 fps to 30 in dim
light and lets the board clip to white, and a drifting white balance changes the floor color.

Then tune by eye, rerunning with other values:
- `FOCUS=<n>` (0 far … 250 near; the board is ~1 m away, try 0–30): the marker edges sharp. The
  default, 10, is the focus `config/c922_calibration.yaml` was taken at; another focus needs a new
  calibration (step 3).
- `EXPOSURE=<n>` (100 µs units, default 100): **≤ 166** for 60 fps, and with the gain bright enough
  for a frame mean of ~120 (the 60 fps limit above); `c922_sweep` finds the pair. The floor bright
  but **never white**; the ball must not clip either. Turn the room light up rather than the exposure.
- `GAIN=<n>` (0–255, default 100): in manual exposure the C922 sets gain to 0, and the black
  printed board then comes out nearly black. Raise the gain before the exposure.

## 3. Calibrate (15 min, once per camera and focus)

With focus and resolution as they will be used (calibrate after step 2):

```bash
PYTHONPATH=/usr/lib/python3/dist-packages:$PYTHONPATH \
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 --no-service-check \
    --ros-args -r image:=/camera/image_raw
```

`--size` is the board's **inner** corners (a 8 × 7-square board is `7x6`). The `PYTHONPATH` puts
apt's OpenCV first: the pip OpenCV that perception needs is headless, and the calibrator's window
fails with `The function is not implemented. Rebuild the library with ... GTK+`.

Move the checkerboard over the whole image, tilted and at several distances, until the X, Y, Size
and Skew bars are green; **CALIBRATE**, then **SAVE**. The result is in
`/tmp/calibrationdata.tar.gz`:

```bash
tar -xzf /tmp/calibrationdata.tar.gz -C /tmp ost.yaml && cp /tmp/ost.yaml ~/c922_calibration.yaml
```

A good calibration reprojects within about 0.3 px; Humble's calibrator does not print it for a
mono camera, so recompute it from the saved samples:

```bash
ros2 run maze_perception p6_check calib /tmp/calibrationdata.tar.gz --size 9x6
```

It also lists the worst samples: ones much nearer than the board will be are out of focus at the
locked focus and raise the RMS without harming the calibration at 1 m. Rename
`camera_name: narrow_stereo` to `c922` in the file, or usb_cam warns.

**Our C922 is calibrated:** `config/c922_calibration.yaml` (FOCUS=10, 7 × 6 board, RMS 0.70 px), the
launch files' default. Skip this step with that camera at that focus. To use a new calibration,
copy it over that file, or pass `camera_info_url:=file://$HOME/c922_calibration.yaml`.
`config/c922_nominal.yaml` (the sim's pinhole, a few mm off near the image edges) is for a camera
without one.

## 4. Perception (5 min)

Stop `camera.launch.py` (Ctrl-C), then everything in one go:

```bash
ros2 launch maze_perception real.launch.py video_device:=<dev>
ros2 run maze_perception c922_setup.sh <dev>                    # again: the camera restarted
ros2 run rqt_image_view rqt_image_view /perception/board_image   # the rectified board
```

`ball_radius` defaults to 0.0125 (the 25 mm marble); pass the measured radius once #19 has it. In the
log, look for `maze map 'cad:L1'` (needed before the ball is looked for) and, every 10 s, the share
of frames with the board and the ball, and the capture-to-publish latency.

`config:=<file>` runs perception with another `perception.yaml` (a trial threshold, say) without
touching the installed one. Before the checks, look at the board once:

```bash
ros2 run maze_perception p6_check overlay --level L1    # writes p6_overlay.png
```

The real walls must sit on the red CAD outlines, and the green circle on the ball (or `no ball`
with none on the board). Close the second `rqt_image_view` if the frame rate is low: each viewer
costs the laptop frames.

## 5. The #45 checks (20 min)

Keep a bag of all of it (third terminal): `ros2 run maze_perception record.sh p6`.

1. **Stream, ball rolled by hand** for two minutes, under the room's normal light:
   ```bash
   ros2 run maze_perception p6_check stream --seconds 120
   ```
   Pass: ≥ 55 fps, no gap > 0.2 s, latency ≤ 50 ms, `tracking_ok` ≥ 98%.
2. **No ball** on the board for 30 s (`p6_check stream --seconds 30`): `tracking_ok` must be 0%.
   Anything else is a false detection: reflections, the gripper, a sticker. Note where
   (`ros2 topic echo /ball/state`) and keep the bag.
3. **Five corners**, board level:
   ```bash
   ros2 run maze_perception p6_check spots
   ```
   It writes `p6_spots.png`, a map of the five spots (board +y up, handle on the left), then asks for
   the ball pushed into each: the maze's four corners and the wall corner nearest the middle. Two
   walls fix the ball's center to a fraction of a mm there. Pass: within 3 mm. In the sim it is under 1 mm, corners included.
4. **Still ball** in a corner for 10 s:
   ```bash
   ros2 run maze_perception p6_check noise
   ```
   Pass: x and y std ≤ 0.5 mm. The larger std is the measured value for
   `tracking.measurement_noise` (#32 2.6).

Write the numbers into #45, with the bag's name.

## 6. At home

```bash
ros2 run maze_perception replay_bag bags/p6_<time> --csv p6.csv
```

reruns `ball_tracker` on the recording after any change (thresholds, `accel_noise`, the ball's
size), with no camera or robot.

## When something is off

| Symptom | Likely cause |
|---|---|
| ~30 fps | the image too dark (frame mean below ~120): more light, or the `c922_sweep` values; auto exposure still on, or the exposure over 166: rerun `c922_setup.sh`; a USB hub shared with other devices |
| board not found | markers blurred (focus), clipped white (exposure), or out of view at a tilt; with all four seen ("markers [0, 1, 2, 3] seen" in the log), the fit was over 3 px: `p6_check layout` (sticker size, a moved or turned sticker) |
| image too dark | gain 0 in manual exposure: `GAIN=100` (or more) for `c922_setup.sh` |
| board found, never the ball | no `/maze/map` yet (log), wrong `ball_radius`, the ball clipped white |
| ball found where there is none | a reflection or the gripper: keep the bag, note the position, raise `ball.min_score` only if it is far below the ball's own score. |
| ball jumps between frames | the exposure too long (smear) or too short (noise): see the scores in `replay_bag`'s CSV |
| `numpy` / `cv2` import errors | numpy 2 from pip: `pip install --user "numpy<2"` |
