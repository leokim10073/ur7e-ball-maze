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
| `ros2 launch maze_perception real.launch.py` | camera + C++ `ball_tracker` in one container + CAD maze map, wall clock, the 25 mm marble; `tracker:=py` falls back to the Python node |
| `ros2 run maze_perception p6_check stream` | frame rate, drop-outs, board found, ball tracked, latency |
| `ros2 run maze_perception p6_check spots` | ball in five maze corners against the CAD |
| `ros2 run maze_perception p6_check noise` | still-ball noise of `/ball/state` (#32 2.6) |
| `ros2 run maze_perception p6_check layout` | board not found? marker size, placement and turn, from one frame |
| `ros2 run maze_perception p6_check overlay` | a top-down picture with the CAD walls and the ball found |
| `ros2 run maze_perception p6_check calib` | RMS of a calibration, from its tarball |
| `ros2 run maze_perception record.sh` | a bag for `replay_bag` at home |

**At the lab, the commands:** [RUN_PERCEPTION.md](../RUN_PERCEPTION.md). The sections below explain each step.

## Before the lab

- [ ] The lab machine has Ubuntu 22.04 and ROS 2 Humble, plus `ros-humble-usb-cam`, `v4l-utils`,
  `ros-humble-camera-calibration` and `ros-humble-image-transport-plugins` (ask the lab staff if
  there is no sudo). OpenCV ≥ 4.7 for the ArUco detector:
  `pip install --user "opencv-contrib-python-headless==4.10.0.84" "numpy<2"`.
  On the UR station's `ros2` distrobox, `docker/lab_ros2_setup.sh` does all of this instead (OpenCV in
  `~/maze_pylibs`, not `~/.local`).
- [ ] Clone the repo on the lab machine and build: `colcon build --symlink-install --packages-up-to maze_perception`,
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

It locks focus and white balance (`--wb`, default 2000 K), steps gain (0–255) × exposure (20–166), and for each measures the
real frame rate over 2 s, the frame mean, the share of saturated pixels (any color channel ≥ 250, on the board, once 3+ markers
are seen; else the whole frame) and the markers found. It prints the table, writes `c922_sweep.csv`
and `c922_sweep.png` (the chosen setting's frame, saturated pixels in magenta), and recommends the
setting with ≥ 55 fps, ≤ 1% saturated and all four markers, then the **shortest exposure** (least
blur on the rolling ball), then the **lowest gain** (least noise), with the command to apply it, e.g.
`EXPOSURE=80 GAIN=200 WB=2000 ros2 run maze_perception c922_setup.sh <dev>`. If no setting reaches 60 fps it
says so: add light (room lights, a desk lamp over the board) and run it again; if 60 fps comes only
with clipping or missing markers it warns and names the best compromise. `--gains` and `--exposures`
take other grids, e.g. a finer one around the boundary.

Then:

```bash
ros2 launch maze_perception camera.launch.py video_device:=<dev>
ros2 run rqt_image_view rqt_image_view /camera/image_raw        # second terminal
ros2 run maze_perception c922_setup.sh <dev>                    # third terminal, to try other values
```

`camera.launch.py` and `real.launch.py` run `c922_setup.sh` themselves about 4 s after the camera starts
(usb_cam resets the controls at every start). `exposure:=` and `gain:=` default to the lab's values (exposure by
`level`: 150 on L2, else 125; gain 140; `RUN_PERCEPTION.md`), or to `EXPOSURE` / `GAIN` if the shell has them; `WB` and `FOCUS` are the script's
defaults or the environment. Its lines are tagged `[c922_setup-N]` in the launch output; `c922_setup:=false` skips it. Run it by hand only to change the values
while the camera is up.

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
- `WB=<K>` (2000–6500, default 2000): a lower temperature takes red down and blue up. The yellow
  floor (2026-12-06) at 4000 K had its red channel at 255 on 80% of the board while its gray level
  stayed ~214: the shadow along every wall then shows in another hue, the ball finder counts it as
  not floor, and the ball was found in only 31% of frames (lost along walls and in corners, false
  balls at wall junctions). At `EXPOSURE=125 GAIN=140 WB=2000`: 0.2% clipped, 59.4 fps, the ball
  tracked 95.5%. Check one channel, not the gray level: `c922_sweep` does.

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

**Required checkpoint (first run of the C++ tracker):** the C++ tracker has never run with the board in view on the real C922 under the system OpenCV 4.5.4 (which has a segfault history). Before anything else in this section, run `real.launch.py` with the board in view. If the container crashes (usb_cam goes down with it) or the board or ball is misdetected, fall back with `tracker:=py` and note it in the results.

Stop `camera.launch.py` (Ctrl-C), then everything in one go:

```bash
ros2 launch maze_perception real.launch.py video_device:=<dev>
# c922_setup.sh runs by itself ~4 s in: look for "[c922_setup-N] 59.x fps" (a WARN below 55)
ros2 run rqt_image_view rqt_image_view /perception/board_image   # the rectified board
```

`real.launch.py` runs usb_cam and the C++ tracker in one container (intra-process: no DDS serialization when only the tracker subscribes, one in-process copy; any other subscriber such as `p6_check`, rqt or `record.sh` brings DDS back for that subscriber); `tracker:=py` falls back to the Python node. `p6_check`, `replay_bag` and `record.sh` are unchanged.

Measured (home, dim room, 30 fps camera; the C922 drops to 30 fps below roughly 120 mean brightness, so 60 needs light), tracker's own frames/s:
`component_container` (one thread) 14.8, `component_container_mt` 29.7, `component_container_isolated` 29.7 (the default; `container:=` picks), Python node (`tracker:=py`) 22.5, camera alone 29.7.[^stray]
One thread halves the rate: usb_cam's blocking grab and the tracker share it.

[^stray]: These figures may have been taken while a stray Python `ball_tracker` was still running on domain 82, loading the CPU and the topic. The later, clean measurements (Task 8, the table below) are the ones to trust: C++ 29.7-29.8, Python 20.7-25.8 frames/s.

**Measured, C++ tracker vs Python (2026-12-05, home, C922 at `/dev/video0`, no board).**

| | `tracker:=cpp` | `tracker:=py` |
|---|---|---|
| camera (`p6_check stream`, 30 s) | 29.7 / 29.5 fps | 29.7 fps |
| tracker frames/s (its 10 s log) | 29.7–29.8 | 20.7–25.8 (drops frames) |
| ms per frame (no board, ArUco search only) | 6.5–7.7 | 4.9–5.5 |
| capture-to-publish, true (one launch each, upper bound; see below) | 22.9 ms median, 30.8 worst | 27 ms median, 37 worst |
| sim parity: error vs truth, median / p95 | 0.27 / 0.48 mm | 0.24 / 0.42 mm |
| sim parity: `tracking_ok` | 100 % | 100 % |

- **60 fps not reached at home, so the ≥ 55 fps gate moves to the lab.** Even at exposure 166 and gain 255 the
  frame mean was 81 (needs ~120), and the C922 stays at 30 fps; raw `v4l2-ctl --stream-mmap` MJPG 1280x720
  gives 29.8 fps at any exposure from 10 to 166. Use `c922_sweep` ([RUN_PERCEPTION.md](../RUN_PERCEPTION.md) step 1)
  at the lab. The ≤ 6 ms per frame gate was not met at 30 fps (6.5–7.7 ms); check it at the lab with the board,
  where the work is different (ArUco finds the markers, plus the ball). The Python figures used OpenCV 4.10, the
  C++ ones the system's 4.5.4. Board found 0 %: no board at home, expected.
- **Latency: the 0.4–1 s that the tracker log and `p6_check` showed is a usb_cam bug, not queueing.**
  usb_cam 0.8.1 (`usb_cam/utils.hpp`, `get_epoch_time_shift_us`) adds `tv_usec / 1000.0` where it means
  `tv_usec`, so every image stamp is early by 0.999 × (the microseconds of the wall clock when usb_cam
  started): a constant offset, random in 0–1 s, new on every launch. Evidence: stamp age at `/camera/image_raw`
  receipt equals the age at `/ball/state` (416.6 / 416.6 ms; 720.6 / 720.1 ms), so the tracker adds nothing;
  the same launch gave 416, 720, 499, 80, 978 and 23 ms on six starts, always 0.999 × (usb_cam start
  microseconds), mod 1 s, minus a fixed 25 ms (starting the launch at a chosen wall-clock fraction moves it at will);
  OpenCV on the raw v4l2 buffers (no ROS) gives 4 ms from buffer stamp to dequeue and 10 ms MJPEG decode.
  True figures (one launch each, whose offset was ≈ 0, so an upper bound, not a distribution): C++ 22.9 ms median buffer stamp to `/ball/state`, Python 27 ms.
  Frame-to-frame stamp differences are right, so the filter's velocities are not affected; any check of
  stamp age (the tracker's capture-to-publish line, `p6_check`'s latency ≤ 50 ms) is off by that random
  offset until usb_cam is fixed. Not fixable from our launch, config or node. Restart the launch until the
  latency reads under 50 ms (the `p6_check` gate), or patch the one line in a source build of usb_cam. Sensor exposure and
  readout before the v4l2 buffer stamp come on top and need the arm test (#32 stage 2).
- **Sim parity** (maze-sim container, mujoco 3.12): one 30 s full-chain run (PID controller, ball path 904 mm)
  recorded to a bag, replayed at half speed into `perception.launch.py tracker:=cpp` and then `tracker:=py`,
  scored against `/sim/ball/pose` and `/sim/board/pose` with `replay.Truth`. On the 815 frames both
  trackers saw: cpp 0.27 mm, py 0.24 mm median error (difference 0.03 mm, gate 0.2 mm); `tracking_ok`
  100 % both; cpp and py differ by 0.067 mm median, 0.54 mm max. Passes.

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
