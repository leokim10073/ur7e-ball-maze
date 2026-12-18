# Perception (`maze_perception`, `maze_perception_cpp`)

Part of the [UR7e ball-in-maze](../../README.md) project. Commands run from the repo root unless they `cd`.

`maze_perception` turns the overhead camera image into board coordinates. Work package: #13. So far: P1, the board pose from the four ArUco corner markers, and a rectified top-down image of the board; P3, the ball's position from that; P4, the ball's state (position, velocity, tracking flag) on `/ball/state` ([contract 2](../../docs/interfaces.md)); P5, robustness to webcam images and offline replay of rosbags; for P6, a lab kit for the real C922 ([runbook](../../docs/perception_lab.md)). The maze map is not built here: it comes from the CAD ([`maze_cad_map`](../maze_cad_map/README.md), #18).

`maze_perception_cpp` is a C++ port of the tracker (`ball_tracker_cpp`), and the default: `perception.launch.py` and `real.launch.py` take `tracker:=cpp` (default) or `tracker:=py`. On the robot the C++ tracker runs in one container with `usb_cam` (vendored in `src/usb_cam`, 0.8.1 with an upstream stamp fix).

The geometry, the ball finder and the filter are plain Python libraries (`board_pose.py`, `ball.py`, `ball_filter.py`, no ROS). `ball_tracker` is the ROS node around them: per camera frame it finds the markers once, then the board pose, the ball and the filtered state. `board_tracker` is the same without the ball, for the board pose alone.

## Run (inside `maze-sim`, next to the sim)

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_perception perception.launch.py   # from the repo root
```

This also starts `maze_cad_map` for `/maze/map`, which `ball_tracker` needs to look for the ball; pass `with_map:=false` if it already runs. On the robot, add `use_sim_time:=false`. Look at the rectified board with `ros2 run rqt_image_view rqt_image_view /perception/board_image`.

| Topic | Type | Notes |
|---|---|---|
| `/perception/board_pose` | `geometry_msgs/PoseStamped` | Board frame in the camera optical frame, stamped with the image; only for frames where the board was found |
| `/perception/board_image` | `sensor_msgs/Image` | Rectified top-down image of the plate, `rgb8`, 600×600 (2 px/mm), image right = board +x, image up = board +y; 5 Hz (`rectified_rate`) |
| `/tf` | | `camera_optical_frame` → `maze_board`, so `world` → `maze_board` comes out of TF next to the sim's `/sim/board/pose` |
| `/ball/state` | `maze_interfaces/BallState` | Contract 2: every camera frame, stamped with the capture time, `maze_board`; best effort, keep last 1 |

The board frame is the sim's and the CAD's: origin at the plate center, z up, z = 0 on the maze floor, handle on −x, m. Every 10 s the node logs frames/s, the share of frames with a board pose and with the ball, ms per frame, and the capture-to-publish latency of `/ball/state`.

[`config/perception.yaml`](config/perception.yaml) holds the marker layout (from `maze_CAD/levels/L1/sim/parts_report.json`, checked by a test), `min_markers`, the reprojection limit, the rectified image area, the ball's size, floor area and thresholds, and the filter's noise levels.

## Accuracy

On the sim's own camera image, with the board tilted up to 6° and shifted up to 2 cm in the grasp: board position within 0.5 mm and orientation within 0.12° of `/sim/board/pose`, corners reprojected within 0.75 px.

- **3 of the 4 markers are enough** (points on the board within 1 mm), so one marker hidden by the gripper is fine. With only 2 the tilt is ambiguous (up to 7° off, 6.6 mm on the board), so `min_markers` is 3.
- **OpenCV ≥ 4.7 is needed.** Ubuntu's OpenCV 4.5 found all four markers in only 0–7 of 8 synthetic board images, depending on the color around the stickers; 4.10 found them in 8 of 8. The `maze-sim` image now installs `opencv-contrib-python-headless` 4.10, so **rebuild the container** (see [Development environment](../../docker/README.md)); `test_markers.py` fails in an old one.
- `DICT_4X4_50`, 36 mm markers (the lab's stickers): at the sim camera's 1 m a marker is about 33 px wide, which 4×4 handles with margin.

## Ball (P3)

`ball.py` (no ROS) finds the ball's center in one camera image, in the board frame: a raw measurement per frame, no filtering (that is P4).

- **On the ball's plane.** The image is rectified at z = ball radius, where the ball's center lies ([contract 2](../../docs/interfaces.md)), so a rectified pixel is directly the (x, y) of a ball centered there. The z = 0 floor would put it off by up to a millimeter at the board's edge.
- **Only the floor counts:** inside the outer walls (`ball.floor`, checked against the CAD), inside the camera image, and not where a wall of the maze map (`/maze/map`) shows, from its foot to its top (`wall_height`, 22 mm) as the camera sees it. The ball is never in a wall; wall ends and blurred wall lines would otherwise look like it.
- **Not floor, ball-shaped.** The image is smoothed a little (0.5 mm). Each pixel's CIELAB distance from the floor color (median over the floor), less twice the floor's own spread (camera noise, JPEG, uneven light), is divided by `not_floor` (20) and capped at 1, so a black wall counts no more than the grey ball. The ball is where a disc of its radius is most unlike the floor compared with the ring around it. Whether it is the ball is scored there on its core (0.8 radii) against the ring 1.2–1.7 radii out, leaving out the edge band that blur, JPEG's half-resolution color and motion smear. A ball scores about 0.8; at least `min_score` (0.5) counts.
- **No ball color assumed.** The sim ball is grey on a tan floor; the real ball is a glass marble (color not picked yet, #19) on whatever the C922 makes of the real board. Tested also with dark steel on a light floor, a bright ball on a dark floor, and a green print.
- **Floor-level things are shifted.** The image is rectified at the ball's center height, so anything at floor level shows shifted toward the camera's nadir by radius × distance / camera height: 3–4 mm at the board's edge for the 25 mm ball. Two things there pulled the ball that way, 2–4 mm at the corners (#53): its own shadow, peeking out beside it, and the walls' lower faces, which the finder left out and with them the ball's outer edge when it touched a wall. Now the ring leaves out where the shadow shows (`shadow_offset()`, from the board pose), a darker floor (down to 40% of its light) counts as floor, and walls are left out only from the ball's center height up (below it, a ball against the wall hides them).
- **Seen whole or not at all:** a ball partly outside the camera image is not reported (`rectified_coverage()` marks what the camera saw).
- **Coarse to fine:** square filters at half resolution, then the disc at full resolution around the best spot, refined to a fraction of a pixel. About 10 ms per frame on a laptop CPU, rectification included.

On the sim's camera image (L1, board tilted up to 6° and shifted up to 2 cm, random ball positions, half of them against a wall): median error 0.5 mm, max 1.8 mm against `/sim/ball/pose`. Ball scores ≥ 0.78; with the ball off the board, nothing scores above 0.31 (a wall end) with the board held as gripped. Slipped 2 cm in the grasp, a gripper finger reaches over the outer wall and scores up to 0.53, a false ball; the real grasp does not slip like that (the sim's holds within 0.5°), and while the ball is tracked the filter's gate ignores it.

Not yet: the threshold and `not_floor` need checking on the real board (P6). Robustness to camera effects: P5 below.

## Ball state (P4)

`ball_filter.py` is a constant-velocity Kalman filter (state x, y, vx, vy in `maze_board`) run at each image's capture time; `ball_tracker` publishes its state on `/ball/state`, one message per camera frame.

- **Timing (contract 2):** the state is the one at `header.stamp`, the image's capture time; a controller predicts forward to now itself (`x + vx * (now − stamp)`). The node logs how far behind publishing is.
- **Ball or board not found:** the filter's prediction with `tracking_ok = false`, every frame, and a covariance that grows. After `lost_reset` (1 s) without the ball it forgets it (zeros, all-zero covariance = unknown) rather than extrapolating. Subscribers stop the run after `tracking_timeout` (0.2 s) anyway.
- **Misdetections:** a measurement more than `max_jump` (2 cm) plus 3σ from the prediction is not used (that frame is `tracking_ok = false`). A gate on distance, not a tight statistical one: a ball stopped by a wall lands a few mm off the prediction and must count. After `max_rejects` (3) in a row the ball really is there (picked up and put back) and the track restarts.
- **`accel_noise` (1 m/s²) trades steadiness for speed:** the speed error does not depend on how fast the ball goes, so for a slow ball it matters most. With 0.3 mm (1 mm) of per-frame measurement noise:

  | `accel_noise` | speed error at any speed | after a 0.3 m/s wall stop |
  |---|---|---|
  | 0.5 | 6 (12) mm/s | settled in 4–6 frames, 3–5 mm past the wall |
  | **1** | **10 (20) mm/s** | **3–4 frames, 2–3 mm** |
  | 2 | 16 (33) mm/s | 2–3 frames, 1–2 mm |

  The ball rolls at most ~0.5 m/s (5° tilt, 0.6 m/s², the longest L1 straight); a controller that keeps it at a few cm/s can lower `accel_noise` to 0.5. The real camera's per-frame noise is to be measured in P6.

In the sim (arm tilting the board up to 4° about two wrist joints every 0.7 s, ball rolling into walls and corners at up to 0.15 m/s, 62.5 Hz frames): position error 1.3 mm rms (2.4 mm max), speed error 25 mm/s rms, up to ~0.2 m/s for a frame or two when it hits a wall. With the 25 mm ball (#53) and the shadow and wall fixes above: position error 0.5–0.8 mm rms (2.2 mm max), speed error 25 mm/s rms.

## Robustness and offline replay (P5)

**Degraded camera images.** The sim's own images (L1, 24 renders: tilted and slipped board, 16 with the ball), degraded the ways a webcam is, through the whole pipeline (markers, pose, ball, with the CAD walls):

| Degradation | Board found | Ball found | Error median / max | Lowest ball score |
|---|---|---|---|---|
| none | 24/24 | 16/16 | 0.5 / 1.8 mm | 0.84 |
| noise σ 10 / 20 gray levels | 24/24 | 16/16 | 0.6 / 1.5 mm | 0.73 |
| defocus σ 1 / 2 px | 24/24 | 16/16 | 1.1–1.9 / 3.8 mm | 0.61 |
| JPEG quality 50–90 (the C922 sends MJPEG) | 24/24 | 16/16 | 0.8–1.1 / 2.2 mm | 0.66 |
| ball smeared 3–15 px (0.2–1 m/s in a 16 ms exposure) | 24/24 | 16/16 | 0.8–2 / 5.5 mm | 0.56 |
| darker ×0.3–0.5, gamma 0.5–2, white balance off | 24/24 | 16/16 | ≤ 0.8 / 1.9 mm | 0.52 |
| light varying 0.3–1.5× across the board | 24/24 | 16/16 | 0.6 / 1.6 mm | 0.77 |
| all at once, mildly (light 0.7–1.1, defocus 1 px, noise 6, JPEG 70) | 24/24 | 16/16 | 1.1 / 2.1 mm | 0.83 |

With no ball and the board held as gripped, nothing scored above 0.40 under any of these. What these fixes were for: before P5, noise σ 20 lost every ball, JPEG lost some even at quality 90, and a defocused wall end was taken for the ball.

Where it stops, to be handled on the camera side in P6:
- **Focus.** From defocus σ 2.5 px the ArUco cells (about 7 px at 1 m) blur together and the board is lost; no detector setting brings them back. Turn the C922's autofocus off and fix the focus at the board.
- **Overexposure.** At twice the exposure the tan floor and the grey ball both clip to white and the ball is gone. Set the exposure by hand so the floor stays below saturation (the sim camera already overexposes the board a little, ee206-project#20).
- **Camera shake** of 10 px in an exposure loses the markers. The board moves far less than that between frames; only the ball smears, which is fine up to 15 px.

**Offline replay.** `replay_bag` runs `ball_tracker`'s per-frame work over a rosbag, offline, so a recording from the sim or the robot can be rerun after every change:

```bash
ros2 bag record /camera/image_raw /camera/camera_info /maze/map /sim/ball/pose /sim/board/pose   # sim
ros2 run maze_perception replay_bag <bag> --csv replay.csv
```

It takes raw or compressed images. The walls come from the bag's `/maze/map`, else from the CAD (`--cad-scripts`, `--level`). With the sim's `/sim/ball/pose` and `/sim/board/pose` in the bag, each frame gets the ball's true position in the board frame and the errors are summed up. The CSV has one row per frame: board found, the raw measurement and its score, the filtered state, `tracking_ok`, and the truth. The bag is read twice (first all but the images, then image by image), so a long bag never has to fit in memory.

## On the real camera (P6)

[docs/perception_lab.md](../../docs/perception_lab.md) is the lab runbook for #45: preflight, the C922 on the same topics as the sim camera (`camera.launch.py`, `usb_cam`, 720p at 60 fps in MJPEG), focus/exposure/white balance locked (`c922_setup.sh`), calibration, everything in one launch (`real.launch.py`, wall clock, the 25 mm marble), the #45 numbers (`p6_check stream`, `p6_check spots`) and a bag for `replay_bag`.

Two changes to the ball finder came with it, both checked on synthetic camera images of the 25 mm marble:
- **Placed by lightness when it can be.** MJPEG keeps color at half resolution and about a pixel off; that pulled a blue ball 1–2 mm. Where the ball differs from the floor in lightness too, lightness (full resolution) places it: open-floor error under JPEG 50–80 is now below 0.1 mm for blue, green and red balls. The sim's grey ball, close to the floor in lightness, is still placed by color.
- **Searched at ~14 px per ball radius.** The 25 mm ball at the full 2 px/mm took 25–35 ms a frame; at its own scale (`ball_resolution()`, 1.1 px/mm) it takes ~10 ms, as the 14 mm ball does.

## Tests (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
cd src/maze_perception && python3 -m pytest test
```

`test_sim_render.py` renders the MuJoCo scene offline (no ROS) and compares the board pose, the ball and the ball state of a rolling ball against ground truth; `test_node.py` runs `board_tracker` and `ball_tracker` over ROS on synthetic images; `test_replay.py` writes a rosbag and replays it (the bag part needs ROS).
