# Perception at the lab: paste one block at a time

Camera and ball tracking only; nothing here moves the arm. Why each step: [docs/perception_lab.md](docs/perception_lab.md).

Three terminals: **A** (perception, stays open), **B** (camera settings and checks), **C** (image view, bag).

---

## Step 1. Open each terminal (do this in A, B and C)

```bash
distrobox enter ros2
```

```bash
source ~/maze_env.sh
cd ~/ur7e-ball-maze
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
export LEVEL=L1          # the printed board
export BALL_R=0.0125     # ball radius in m (25 mm ball)
echo "domain=$ROS_DOMAIN_ID  camera=$DEV  level=$LEVEL  ball_r=$BALL_R"
```

✅ `domain=28` and `camera=/dev/videoN` in every terminal. Empty `camera=`: the C922 is not plugged in (`v4l2-ctl --list-devices`).

---

## Step 2. Update and build (terminal A, once)

```bash
git pull
colcon build --packages-up-to maze_bringup --packages-ignore maze_sim_nodes
source ~/maze_env.sh
```

```bash
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2.aruco, 'ArucoDetector'))"
ros2 run maze_perception preflight.sh
```

✅ `4.10.0 True`, and no `FAIL` from preflight.

---

## Step 3. Start perception (terminal A, keep it running)

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=$LEVEL ball_radius:=$BALL_R
```

✅ The log says `maze map 'cad:L1'`.

---

## Step 4. Lock focus and exposure (terminal B)

Run again **every time the camera restarts** (after every launch).

```bash
ros2 run maze_perception c922_setup.sh $DEV
```

Sets FOCUS=10 (the calibrated focus, don't change it), EXPOSURE=100, GAIN=100. Check the values it prints at the end (`gain ... value=100`).

Too dark: raise GAIN first, then EXPOSURE (max 166). Floor white (clipped): lower them.

```bash
GAIN=150 ros2 run maze_perception c922_setup.sh $DEV
EXPOSURE=80 GAIN=100 ros2 run maze_perception c922_setup.sh $DEV
```

---

## Step 5. Look at the image (terminal C)

```bash
ros2 run rqt_image_view rqt_image_view /perception/board_image
```

✅ The board straight and square in the window. Then close it, or leave it open and use terminal B below.

**Window empty, log says `board not found: markers [0, 1, 2, 3] seen`?** All four markers are found but the fit rejects them: the marker size or a sticker's position or turn does not match `perception.yaml`. Measure it (terminal B):

```bash
ros2 run maze_perception p6_check layout
```

It prints the marker size that fits best and each sticker's offset and turn. Our stickers are **36 mm** (`aruco.marker_size: 0.036`). If the config it reports is still 40 mm, the build is old: `git pull`, step 2 again.

---

## Step 6. Quick check (terminal B)

```bash
ros2 topic hz /camera/image_raw
```

✅ About 60. Ctrl-C.

Ball on the board:

```bash
ros2 topic echo /ball/state --field tracking_ok
```

✅ `true`. Ctrl-C.

---

## Step 7. Record a bag (terminal C, keep running during step 8)

```bash
ros2 run maze_perception record.sh p6
```

---

## Step 8. The checks (terminal B)

**8a. Roll the ball by hand for 2 min.**

```bash
ros2 run maze_perception p6_check stream --seconds 120
```

**8b. Take the ball off the board, 30 s.**

```bash
ros2 run maze_perception p6_check stream --seconds 30
```

**8c. Ball into five corners** (it asks for each one; board level).

```bash
ros2 run maze_perception p6_check spots --level $LEVEL --radius $BALL_R
```

| Check | Pass | Result |
|---|---|---|
| 8a fps | ≥ 55 | |
| 8a gaps > 0.2 s | 0 | |
| 8a latency median | ≤ 50 ms | |
| 8a `tracking_ok` | ≥ 98% | |
| 8b `tracking_ok` | 0% | |
| 8c five corners | each ≤ 3 mm | |

---

## Step 9. Stop

Ctrl-C in **C** (bag), then in **A** (perception).

Keep: `bags/p6_*`, `p6_spots.png`, the table above.

---

## Next: the full chain

`full_chain.launch.py` starts the camera and perception itself, so step 3 must be stopped first. Same variables:

```bash
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=none level:=$LEVEL \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=$DEV ball_radius:=$BALL_R
```

Then step 4 again in terminal B.

---

## If something is off

| What you see | Do |
|---|---|
| ~30 fps | step 4 again; the C922 on its own USB port, no hub |
| board not found, markers `[]` or fewer than 3 | markers blurred or white: step 4; all four markers in view |
| board not found, markers `[0, 1, 2, 3]` | `p6_check layout` (step 5): marker size, sticker offset or turn |
| board found, no ball | no `maze map` line in the log yet; wrong `BALL_R`; the ball white |
| ball found with no ball | a reflection or the gripper: note where, keep the bag |
| `cv2` / `numpy` errors | `source ~/maze_env.sh` was not run in that terminal |
