# Perception: camera + ball tracker

Quick reference. Background and pass numbers: [docs/perception_lab.md](docs/perception_lab.md).
Arm: [RUN_ARM.md](RUN_ARM.md).

## Setup (once per machine)

```bash
distrobox enter ros2
cd ~/ur7e-ball-maze
./docker/lab_ros2_setup.sh 2>&1 | tee ~/lab_setup.log      # apt deps, OpenCV 4.10, build, writes ~/maze_env.sh
```

Rebuild after a pull:

```bash
source ~/maze_env.sh
colcon build --symlink-install --packages-up-to maze_bringup --packages-ignore maze_sim_nodes
```

## Every terminal

```bash
distrobox enter ros2
source ~/maze_env.sh                    # not only install/setup.bash: else OpenCV 4.5.4 loads
cd ~/ur7e-ball-maze
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
```

## Check

```bash
ros2 run maze_perception preflight.sh   # everything "ok"
ros2 pkg prefix usb_cam                 # must be this workspace's install/usb_cam (stamp fix)
echo $DEV                               # C922 device, e.g. /dev/video0
```

## 1. Exposure / gain for 60 fps (before the launch, camera free)

```bash
ros2 run maze_perception c922_sweep $DEV                       # ~2.5 min, prints EXPOSURE / GAIN
ros2 run maze_perception c922_sweep $DEV \
    --gains 160,180,200,220,240,255 --exposures 100,110,120,125,140,150,166   # finer grid
```

Board with all 4 markers under the camera, lights as for the runs. Writes `c922_sweep.csv/.png`.

| Lab values | Date | Light | Notes |
|---|---|---|---|
| `EXPOSURE=125 GAIN=140 WB=2000` | 2026-12-06 | room lights on, yellow floor | 59.4 fps, red clipped on 0.2% of the floor; ball tracked 95.5% (`p6_check stream`, 120 s) |
| `EXPOSURE=150 GAIN=140` | 2026-12-08/09 | L2 board | ~59 fps; at 125 the C922 drops to 30 fps on L2 |
| `EXPOSURE=125 GAIN=255` (WB 4000) | 2026-12-05 | room lights on, old floor | camera 50–55 cm above; 59.4 fps, 4/4 markers ([sweep](docs/figures/c922_sweep_2026-12-05.png)). **Not for the yellow floor**: red clips on 80% of it, ball found 31% |

Yellow floor: GAIN 115 gives 57 fps, GAIN 100 drops to 30 fps; keep GAIN ≥ 130. The sweep holds WB at `--wb` (default 2000).

## 2. Launch (A, keep open)

```bash
ros2 launch maze_perception real.launch.py video_device:=$DEV level:=L1 ball_radius:=0.0125
```

C++ tracker + usb_cam in one container (default). `tracker:=py`: old Python tracker (slow at 60 fps).

## 3. Lock the camera (B)

The launch in step 2 does this itself about 4 s after the camera starts, with the lab values above
(defaults: `gain:=140`, and `exposure:=` by `level`: 150 on L2, 125 on the others; other values: `exposure:=... gain:=...`,
or `EXPOSURE` / `GAIN` / `WB` in the shell. An explicit value wins over the level).
Look for `[c922_setup-N] ~59 fps` in its output; a `WARN` there means 30 fps.

By hand, to try other values while the camera is up:

```bash
EXPOSURE=125 GAIN=140 WB=2000 ros2 run maze_perception c922_setup.sh $DEV   # last line: ~59 fps
```

`run_report` warns at the start of a run if `/ball/state` is below 55 Hz.

## 4. View (C)

```bash
ros2 run rqt_image_view rqt_image_view /perception/board_image   # rectified board + ball
ros2 run rqt_image_view rqt_image_view /camera/image_raw         # raw camera
```

One viewer at a time.

## 5. Checks (B)

```bash
ros2 run maze_perception p6_check overlay --level L1          # p6_overlay.png: CAD walls on the image
ros2 run maze_perception p6_check layout                      # board not found: markers, size, fit
ros2 run maze_perception p6_check stream --seconds 120        # ball rolled: fps, gaps, tracking, latency
ros2 run maze_perception p6_check stream --seconds 30         # no ball: tracking_ok must be 0%
ros2 run maze_perception p6_check spots --level L1 --radius 0.0125   # five corners, ≤ 3 mm
ros2 run maze_perception p6_check noise                       # still ball 10 s, std ≤ 0.5 mm
ros2 topic echo /ball/state                                   # raw ball output
```

## 6. Record / replay

```bash
ros2 run maze_perception record.sh p6                          # bag in bags/p6_<time>, Ctrl-C to stop
ros2 run maze_perception replay_bag bags/p6_<time> --csv p6.csv   # rerun the tracker on a bag
```

## 7. Full chain (camera + tilt_control, instead of step 2)

```bash
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=none level:=L1 \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=$DEV ball_radius:=0.0125
```

Then step 3. `controller:=pid` for the closed loop.

## If

| See | Do |
|---|---|
| ~30 fps | too dark: step 1 again, more light; rerun step 3 |
| `board not found` | `p6_check layout` |
| ball lost along the walls / in corners, false ball at wall junctions | the floor clips (one color channel at 255): lower `WB`, then `GAIN`; rerun step 3 |
| `cannot open /dev/videoN` | something else has the camera: stop the launch / rqt |
| latency jumps between launches | `ros2 pkg prefix usb_cam` is `/opt/ros`: rebuild (stamp fix) |
