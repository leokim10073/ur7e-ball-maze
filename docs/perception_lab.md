# Perception on the real camera: lab runbook (P6)

Step-by-step for #45 (P6, part of #13) and stage 2 of the real-robot plan (#32): the C922 over the
maze, `ball_tracker` on its images, and the numbers #45 asks for. Everything here only reads the camera
and runs perception; nothing moves the arm. Stage 2 comes after stage 1 (arm and board) has passed.

The kit (all in `maze_perception`):

| What | For |
|---|---|
| `ros2 run maze_perception preflight.sh` | is the lab machine ready (ROS, usb_cam, OpenCV, the camera, the repo) |
| `ros2 launch maze_perception camera.launch.py` | the C922 alone, on `/camera/image_raw` and `/camera/camera_info` like the sim camera |
| `ros2 run maze_perception c922_setup.sh` | lock focus, exposure and white balance |
| `ros2 launch maze_perception real.launch.py` | camera + CAD maze map + `ball_tracker`, wall clock, the 25 mm marble |
| `ros2 run maze_perception p6_check stream` | frame rate, drop-outs, board found, ball tracked, latency |
| `ros2 run maze_perception p6_check spots` | ball in five maze corners against the CAD |
| `ros2 run maze_perception record.sh` | a bag for `replay_bag` at home |

## At the UR station: the commands in order

The lab machine's `ros2` distrobox, set up once with `docker/lab_ros2_setup.sh` ([LAB_COMMANDS.md](../LAB_COMMANDS.md) §2). Sections 1–5 below explain each step; this is the short version. Nothing here moves the arm.

**Bring from the laptop:** `c922_calibration.yaml` (the calibration done there; still valid for the same C922 at the same resolution and focus) → copy it to `~/c922_calibration.yaml` on the lab machine. Without it, skip `camera_info_url:=` (nominal pinhole, a few mm off at the edges) or calibrate there (§3).

**Every terminal:**

```bash
distrobox enter ros2
source ~/maze_env.sh
cd ~/ur7e-ball-maze                    # the repo root: the CAD map reads maze_CAD/scripts
echo $ROS_DOMAIN_ID                    # the same in every terminal (28)
```

**P0. Check (terminal A, once):**

```bash
git pull && colcon build --packages-up-to maze_bringup --packages-ignore maze_sim_nodes && source ~/maze_env.sh
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2.aruco, 'ArucoDetector'))"   # 4.10.0 True
v4l2-ctl --list-devices                # the C922's first /dev/videoN = <dev> below
ros2 run maze_perception preflight.sh  # no FAIL
ls -l ~/c922_calibration.yaml
```

**P1. Perception up (terminal A, keep open):**

```bash
ros2 launch maze_perception real.launch.py video_device:=<dev> level:=L1 ball_radius:=0.0125 \
    camera_info_url:=file://$HOME/c922_calibration.yaml
```

Pass: the log says `maze map 'cad:L1'`. `level:=` is the printed board; `ball_radius:=` the measured radius in m.

**P2. Lock the camera (terminal B, after every camera start):**

```bash
ros2 run maze_perception c922_setup.sh <dev>
FOCUS=10 EXPOSURE=80 ros2 run maze_perception c922_setup.sh <dev>   # if the laptop needed other values
```

**P3. Look (terminal C):**

```bash
ros2 run rqt_image_view rqt_image_view /perception/board_image     # rectified board, 4 markers found
ros2 topic hz /camera/image_raw                                     # ~60 Hz
ros2 topic echo /ball/state --field tracking_ok                     # true with the ball on the board
```

**P4. Record (terminal C, keep open during the checks):**

```bash
ros2 run maze_perception record.sh p6                               # bags/p6_<time>, Ctrl-C to stop
```

**P5. The #45 checks (terminal B):**

```bash
ros2 run maze_perception p6_check stream --seconds 120              # ball rolled by hand
ros2 run maze_perception p6_check stream --seconds 30               # no ball on the board
ros2 run maze_perception p6_check spots --level L1 --radius 0.0125  # ball pushed into the five corners
```

| Check | Pass |
|---|---|
| fps | ≥ 55 |
| gaps > 0.2 s | 0 |
| `/ball/state` latency median | ≤ 50 ms |
| `tracking_ok`, ball rolled / no ball | ≥ 98% / 0% |
| five corners | each within 3 mm |

**P6. Hand over to the full chain.** Ctrl-C `real.launch.py` and `record.sh`: `full_chain.launch.py sim:=false` starts the camera and perception itself, with the same `video_device`, `camera_info_url`, `ball_radius` and `level` ([real_robot_test_plan.md](real_robot_test_plan.md) stage 3). Run `c922_setup.sh <dev>` again after it starts.

**Take home:** `bags/p6_*`, `p6_spots.png` and the numbers above (into #45).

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
- [ ] A way to hold the C922 about 1 m above the board, looking straight down (the sim camera sits
  1.0 m above the board center). All four markers must stay in view at ±5° of tilt.

## 1. Preflight (2 min)

Plug the C922 into a USB port of its own (720p at 60 fps needs a good share of USB 2).

```bash
ros2 run maze_perception preflight.sh
```

Fix every `FAIL`. It prints the camera's device, e.g. `/dev/video2`; use it below as `<dev>`.

## 2. Camera, focus and exposure (10 min)

```bash
ros2 launch maze_perception camera.launch.py video_device:=<dev>
ros2 run rqt_image_view rqt_image_view /camera/image_raw        # second terminal
ros2 run maze_perception c922_setup.sh <dev>                    # third terminal
```

`c922_setup.sh` turns autofocus, auto exposure and auto white balance off. Why it matters (P5): a
hunting autofocus blurs the markers until the board is lost, auto exposure drops 60 fps to 30 in dim
light and lets the board clip to white, and a drifting white balance changes the floor color.

Then tune by eye, rerunning with other values:
- `FOCUS=<n>` (0 far … 250 near; the board is ~1 m away, try 0–30): the marker edges sharp. The
  default, 10, is the focus `config/c922_calibration.yaml` was taken at; another focus needs a new
  calibration (step 3).
- `EXPOSURE=<n>` (100 µs units, **≤ 166** for 60 fps; default 100): the floor bright but **never
  white**; the ball must not clip either. Turn the room light up rather than the exposure.

## 3. Calibrate (15 min, once per camera and focus)

With focus and resolution as they will be used (calibrate after step 2):

```bash
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 --no-service-check \
    --ros-args -r image:=/camera/image_raw
```

Move the checkerboard over the whole image, tilted and at several distances, until the X, Y, Size
and Skew bars are green; **CALIBRATE**, then **SAVE**. The result is in
`/tmp/calibrationdata.tar.gz`:

```bash
tar -xzf /tmp/calibrationdata.tar.gz -C /tmp ost.yaml && cp /tmp/ost.yaml ~/c922_calibration.yaml
```

A good calibration reprojects within about 0.3 px; Humble's calibrator does not print it for a
mono camera, so recompute it from the saved samples with OpenCV (`cv2.calibrateCamera` on the
PNGs in the tarball). Rename `camera_name: narrow_stereo` to `c922` in the file, or usb_cam warns.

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
| ~30 fps | auto exposure still on, or the exposure over 166: rerun `c922_setup.sh`; a USB hub shared with other devices |
| board not found | markers blurred (focus), clipped white (exposure), or out of view at a tilt |
| board found, never the ball | no `/maze/map` yet (log), wrong `ball_radius`, the ball clipped white |
| ball found where there is none | a reflection or the gripper: keep the bag, note the position, raise `ball.min_score` only if it is far below the ball's own score |
| ball jumps between frames | the exposure too long (smear) or too short (noise): see the scores in `replay_bag`'s CSV |
| `numpy` / `cv2` import errors | numpy 2 from pip: `pip install --user "numpy<2"` |
