# C++ ball tracker: the lab test

`real.launch.py` now runs usb_cam and the C++ tracker in one container (`tracker:=cpp`, the default).
At home it tracked every frame the camera gave (29.7/s, the dim room caps the C922 at 30 fps) at 6.5–7.7 ms
per frame. Not yet tested: 60 fps, and the board in view on the real C922. This file is that test.
Background and the home numbers: [docs/perception_lab.md](docs/perception_lab.md) section 4.
Fallback at any step: add `tracker:=py` to the launch (the old Python node).

## 0. Once: get the code and build (terminal A)

```bash
distrobox enter ros2
```

```bash
cd ~/ur7e-ball-maze
git fetch origin
git checkout feat/cpp-ball-tracker
sudo apt install -y libopencv-contrib-dev        # the C++ tracker's ArUco headers; skip if installed
colcon build --packages-ignore maze_sim_nodes
source ~/maze_env.sh
ros2 run maze_perception preflight.sh            # must say "ok  OpenCV aruco headers (the C++ tracker)"
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
export LEVEL=L1
export BALL_R=0.0125
echo $DEV                                        # e.g. /dev/video6; empty = camera not found
```

Every other terminal: `distrobox enter ros2`, then the `source`, `cd` and three `export` lines above.

## 1. Exposure and gain for 60 fps

Do this **before** step 0's checkout: `c922_sweep` exists only on branch `wip/c922-sweep-221df5`. So
`git checkout wip/c922-sweep-221df5`, build, follow its `C922_60FPS_COMMANDS.md` steps 0–1 to get
`EXPOSURE` and `GAIN`, write them down, then come back to step 0 here. Without them the camera may
stay at 30 fps, and step 4 below can't pass.

## 2. Launch, board in view (A)

Board with all 4 markers under the camera, ball on the board.

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=$LEVEL ball_radius:=$BALL_R
```

Then in B (usb_cam resets the camera's controls when it starts, so after every launch):

```bash
EXPOSURE=<E> GAIN=<G> ros2 run maze_perception c922_setup.sh $DEV    # E, G from step 1
```

This branch's `c922_setup.sh` doesn't print the frame rate (the `wip/c922-sweep-221df5` one does); step 4's `p6_check stream` checks it.

## 3. Checkpoint: does it run and see the board? (A's log + C)

```bash
ros2 run rqt_image_view rqt_image_view /perception/board_image        # C
```

In A's log, every 10 s:

```
xx.x frames/s (wall clock), board found in xx%, x.x ms per frame
ball tracked in xx% of frames, capture-to-publish xx.x ms median, xx.x ms worst
```

| See | Means |
|---|---|
| `maze map 'cad:L1'` once, then board found ~100 %, ball tracked ~100 % | pass, go on |
| the container dies (`process has died`, exit -11) — usb_cam dies with it | **fail**: OpenCV 4.5.4 crash. Note the log, relaunch with `tracker:=py` |
| board found low with all 4 markers visible | **fail**: ArUco on 4.5.4 misses markers. Note it, try `tracker:=py` for comparison |
| ball tracked low, ball visible in rqt | **fail**: note it, keep the bag (step 6) |
| `frame skipped (OpenCV): ...` or `camera_info skipped ...` repeating | an error caught per frame (the container stays up): copy the line |

## 4. Rate (B)

Close rqt first (each viewer costs frames).

```bash
ros2 run maze_perception p6_check stream --seconds 30
```

Pass: camera ≥ 55 fps, and A's log `frames/s` ≥ 55. Target ≤ 6 ms per frame (must be < 16 ms, the 60 fps budget).

## 5. Latency (A's log)

usb_cam 0.8.1 has a bug: every image stamp is early by a random 0–1 s, new on every launch. The real
delay was ~23 ms at home. So `capture-to-publish` and `p6_check`'s latency are only right when that random
offset happens to be ~0: Ctrl-C and relaunch (then step 2's `c922_setup.sh` again) until `capture-to-publish`
reads under 50 ms. Then rerun step 4's `p6_check stream` for the latency gate (≤ 50 ms).

## 6. Same with Python, for the comparison (A)

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=$LEVEL ball_radius:=$BALL_R tracker:=py
```

`c922_setup.sh` again, then steps 3–4. Keep a bag of one run each if something looks off:
`ros2 run maze_perception record.sh p6` (terminal C, Ctrl-C to stop).

## 7. Full chain (A, instead of step 2)

```bash
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=none level:=$LEVEL \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=$DEV ball_radius:=$BALL_R tracker:=cpp
```

`tracker:=cpp` starts the same container as step 2, `tracker:=py` the old layout. Then `c922_setup.sh` again.

## Write down

| | `tracker:=cpp` | `tracker:=py` |
|---|---|---|
| ran with the board, no crash (y/n) | | |
| board found % | | |
| ball tracked % | | |
| camera fps (`p6_check`) | | |
| tracker frames/s (log) | | |
| ms per frame (log) | | |
| capture-to-publish median, after restarting to < 50 ms | | |

`EXPOSURE=____ GAIN=____` (date ________, lights ____________)
