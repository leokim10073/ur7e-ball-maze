# Perception at the lab: the commands for every run

Background and troubleshooting: [docs/perception_lab.md](docs/perception_lab.md). First lab run of the C++ tracker: [CPP_TRACKER_COMMANDS.md](CPP_TRACKER_COMMANDS.md).
Finding exposure/gain for 60 fps, step by step: [C922_60FPS_COMMANDS.md](C922_60FPS_COMMANDS.md).

## 1. Every terminal (A, B, C)

```bash
distrobox enter ros2
```

```bash
source ~/maze_env.sh
cd ~/ur7e-ball-maze
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
export LEVEL=L1
export BALL_R=0.0125
```

## 2. Exposure and gain for this room (A, once per session, before the launch)

The C922 runs at 30 fps when the image is too dark (frame mean below ~120 of 255), even with the
exposure ≤ 166. With the board under the camera and nothing else using it (no `real.launch.py` yet):

```bash
ros2 run maze_perception c922_sweep $DEV
```

Note the `EXPOSURE=.. GAIN=..` it recommends for step 3. "NO SETTING REACHES 60 fps": add light, rerun.

## 2b. Perception (A)

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=$LEVEL ball_radius:=$BALL_R
```

**Required lab checkpoint:** run this once with the board in view on the real C922 before trusting the C++ tracker (never run there under OpenCV 4.5.4, which has a segfault history). If it crashes (usb_cam goes down with it) or misdetects, relaunch with `tracker:=py`.

This runs usb_cam and the C++ tracker in one container; `tracker:=py` falls back to the Python node. `p6_check`, `replay_bag` and `record.sh` are unchanged.

## 3. Lock the camera (B, after every launch)

```bash
EXPOSURE=<exp> GAIN=<gain> ros2 run maze_perception c922_setup.sh $DEV   # step 2's values
```

It ends with the measured frame rate; `WARN ... not 60` means too dark: back to step 2.

## 4. Image (C)

```bash
ros2 run rqt_image_view rqt_image_view /perception/board_image
```

## 5. Measurements (B, when needed)

```bash
ros2 run maze_perception record.sh p6                                   # in C, Ctrl-C to stop
ros2 run maze_perception p6_check stream --seconds 120                  # ball rolled by hand
ros2 run maze_perception p6_check stream --seconds 30                   # no ball
ros2 run maze_perception p6_check spots --level $LEVEL --radius $BALL_R # five corners
ros2 run maze_perception p6_check noise                                 # ball still, 10 s
ros2 run maze_perception p6_check layout                                # board not found
```

## 6. Full chain instead of step 2 (A)

```bash
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=none level:=$LEVEL \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=$DEV ball_radius:=$BALL_R
```

Then step 3 again. `controller:=pid` for the closed loop.

## 7. Conclusion:

#perception command

Terminal A (keep open). Source `~/maze_env.sh`, not only `install/setup.bash`: without it the system OpenCV 4.5.4 loads, whose old ArUco detector misses markers and which segfaults on NaN (`ball_tracker` exit -11).

```bash
colcon build --packages-ignore maze_sim_nodes
source ~/maze_env.sh
ros2 launch maze_perception real.launch.py video_device:=/dev/video6 level:=L1 ball_radius:=0.0125
```

Before the launch, with nothing on the camera: `ros2 run maze_perception c922_sweep /dev/video6`
(60 fps needs a frame mean of ~120, not only exposure ≤ 166) and use its EXPOSURE/GAIN below.

Terminal B, after the launch has started the camera (usb_cam overwrites the camera's controls at start):

```bash
source ~/maze_env.sh
EXPOSURE=<exp> GAIN=<gain> ros2 run maze_perception c922_setup.sh /dev/video6
```
