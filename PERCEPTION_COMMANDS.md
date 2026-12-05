# Perception at the lab: the commands for every run

Background and troubleshooting: [docs/perception_lab.md](docs/perception_lab.md).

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

## 2. Perception (A)

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=$LEVEL ball_radius:=$BALL_R
```

## 3. Lock the camera (B, after every launch)

```bash
ros2 run maze_perception c922_setup.sh $DEV
```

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
