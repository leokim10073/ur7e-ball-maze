# ee206-project: UR7e ball-in-maze

EECS C106A / C206A final project. A UR7e holds a maze board by its edge and tilts it to roll a ball from start to goal as fast as possible without dropping it into a hole. An overhead webcam maps the maze and tracks the ball; the pipeline is developed in a MuJoCo simulation behind the same ROS 2 interface as the robot.

## Team

| Name | Email |
|---|---|
| TienChun (Leo) Chen | leotcchen@berkeley.edu |
| Jing Xu | jing_xu1112@berkeley.edu |
| Chelsea Yan | chelseayan@berkeley.edu |
| Zhuoren Li | gabriel.li@berkeley.edu |
| Steven Wu | chiachien_wu@berkeley.edu |

## Links

- Proposal: [`proposal/206A_Final_Project_Proposal.pdf`](proposal/206A_Final_Project_Proposal.pdf) (source: [`proposal/main.md`](proposal/main.md))
- Work plan and task status: [GitHub Project board](https://github.com/users/leokim10073/projects/1)

## Branches and commits

Work happens on `feat/<area>` branches and merges into `main` through pull requests.

Start every commit title with the area in brackets, for example `[proposal] switch project to UR7e ball-in-maze` or `[sim] add ball friction`.

## Development environment (distrobox)

Everything runs inside one container, so nothing is installed on your machine. You only need [podman](https://podman.io) (or Docker) and [distrobox](https://distrobox.it).

Build the image and create the container once:

```bash
./docker/build.sh
distrobox assemble create --file docker/distrobox.ini
```

Enter it whenever you work on the project:

```bash
distrobox enter maze-sim
```

Your home directory is shared with the container, so the repo is at the same path inside. ROS 2 Humble is already sourced. The container does not write your dotfiles or `~/.local`; it sets `PYTHONNOUSERSITE=1` so Python packages from your own `~/.local` do not override the image's.

An NVIDIA GPU is used for the sim camera if present. `distrobox enter` reads your `~/.bashrc`, so an `RMW_IMPLEMENTATION` set there applies inside too; the image has both Fast DDS (the Humble default) and Cyclone DDS, and the tests pass on both. Use the same one as the robot's computer.

The prompt looks the same inside and outside the container, because distrobox keeps your hostname and `~/.bashrc`. `echo ${CONTAINER_ID:-host}` prints `maze-sim` inside. Running `distrobox enter` again from inside fails with "we need a container manager".

After `docker/` changes (yours or from a `git pull`), rebuild and recreate; an existing container keeps the old image:

```bash
distrobox rm -f maze-sim && ./docker/build.sh && distrobox assemble create --file docker/distrobox.ini
```

**On the lab's UR station** there is no podman, so the image can't be built there. Use the lab's own `ros2` container instead; `docker/lab_ros2_setup.sh` adds what the robot side needs (usb_cam, OpenCV 4.10, casadi; no MuJoCo) and builds the workspace:

```bash
distrobox enter ros2
./docker/lab_ros2_setup.sh      # once
source ~/maze_env.sh            # in every terminal
```

## Simulation

A MuJoCo scene of the lab UR7e holding the maze board with its Robotiq Hand-E (V-groove fingertips), plus an overhead camera, behind the same ROS 2 interface as the real robot. Lab code switches between sim and robot by changing the launch file, not the code. The design is in [`docs/superpowers/specs/2026-11-08-simulation-s1-design.md`](docs/superpowers/specs/2026-11-08-simulation-s1-design.md).

![The UR7e holding the L1 maze board at the start pose](docs/media/sim.png)

*The start pose after the automatic reset, rendered from the sim's own MuJoCo scene: the L1 maze, its four ArUco stickers and the ball in the start cell.*

### Prerequisites

The `maze-sim` container from [Development environment](#development-environment-distrobox) holds ROS 2 Humble, MuJoCo, `mujoco_ros2_control` and every Python package the sim needs.

### Build and run (inside `maze-sim`)

Build with `--symlink-install`: the install space then links to `src/`, so an edit to a Python
file, a config yaml or a launch file takes effect on the next launch with no rebuild. Rebuild
only for a new file, a C++ change, or a `setup.py` / `CMakeLists.txt` / `package.xml` change.
A workspace built without it has copies in `install/`: switch it over once with
`rm -rf build install` and a full `colcon build --symlink-install` (with no nodes running).

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch maze_sim_bringup sim.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `config` | `maze_sim_description/config/sim.yaml` | Scene and camera configuration |
| `viewer` | `true` | Open the MuJoCo viewer; `false` runs headless |
| `camera` | `true` | Render and publish the overhead camera |
| `level` | `L1` | Maze level (`L1`, `L2`): picks the board meshes, goal hole and ball start from the `levels` block of `sim.yaml` |

The launch validates `sim.yaml` first and stops with a message naming the bad key. Pick the maze with `ros2 launch maze_sim_bringup sim.launch.py level:=L2`; `maze_bringup`'s `full_chain.launch.py` takes the same `level:=L2` and passes it on to the sim, the CAD map and perception. A few seconds after start, the sim runs one `/sim/reset` so the gripper is squeezing the handle and the ball sits at rest on a level board; `/sim/reset_done` (latched) says when that is done.

**Speed.** Every 10 s the sim logs `real-time factor: <x.xx>` (sim time ÷ wall time). On the owner's machine (RTX 5070 Ti) with `viewer:=true camera:=true` it reads **1.00**. If your machine cannot keep up, sim time slows down evenly (no physics steps are skipped) and the log warns. Lab-style nodes that run on the wall clock then see the arm move less per second than on the robot; close other programs or launch with `camera:=false`.

### Try it

Leave the launch running and open a second terminal on the host. Every terminal that talks to the sim needs the same `RMW_IMPLEMENTATION` and `ROS_DOMAIN_ID` as the one running it, which holds when both come from your `~/.bashrc`.

```bash
distrobox enter maze-sim
cd <repo> && source install/setup.bash
```

Overhead camera image:

```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

Open the gripper (answers `opened`; the board falls), then put everything back (~1.5 s):

```bash
ros2 service call /toggle_gripper std_srvs/srv/Trigger
ros2 service call /sim/reset std_srvs/srv/Trigger
```

Velocity control, as the lab does it: switch from the trajectory controller to the velocity controller, then stream joint velocities (rad/s, in `/joint_states` order). The last entry turns `wrist_3`, which tilts the board about its x axis, so the ball rolls. Ctrl-C stops publishing and the arm stops.

```bash
ros2 control switch_controllers --deactivate scaled_joint_trajectory_controller --activate forward_velocity_controller
ros2 topic pub -r 50 /forward_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [0, 0, 0, 0, 0, 0.1]}"
```

![wrist_3 velocity commands tilt the board one way, then back; the ball rolls about 7 cm in the L1 maze](docs/media/velocity_control.gif)

*Recorded from the sim through ROS: `wrist_3` at −0.1 rad/s for 0.5 s, +0.1 rad/s for 1 s, −0.1 rad/s for 0.5 s (a 3° tilt each way). Rendered from the recorded joint and pose topics with the sim's MuJoCo scene.*

Back to the trajectory controller (lab 3 and lab 7 use it):

```bash
ros2 control switch_controllers --deactivate forward_velocity_controller --activate scaled_joint_trajectory_controller
```

### Interfaces

Same names and types as the lab UR7e.

| Name | Type | Notes |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | The 6 UR joints only, 500 Hz |
| `/forward_velocity_controller/commands` | `std_msgs/Float64MultiArray` | 6 joint velocities, rad/s (inactive at start) |
| `/forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 6 joint positions, rad (inactive at start) |
| `/scaled_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Active at start (lab 3) |
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | action `control_msgs/FollowJointTrajectory` | Lab 7 |
| `/controller_manager/*` | `controller_manager_msgs` services | `ros2 control switch_controllers` works unchanged |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | `world` → `base_link` → … → `tool0`, and `world` → `camera_optical_frame` |
| `/toggle_gripper` | `std_srvs/Trigger` | Opens a closed gripper or closes an open one (lab 5); answers `opened` / `closed`. Opening drops the board |
| `/camera/image_raw` | `sensor_msgs/Image` | `rgb8`, 1280×720 at 60 fps by default (C922 model) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Pinhole intrinsics from resolution and `hfov_deg`, zero distortion |

Sim only, no robot equivalent:

| Name | Type | Notes |
|---|---|---|
| `/sim/ball/pose`, `/sim/board/pose` | `geometry_msgs/PoseStamped` | Ground truth in `world`, 100 Hz, for checking perception |
| `/sim/reset` | `std_srvs/Trigger` | Arm to `initial_joints`, gripper closed, board in the grasp, ball at the level's `ball_start`, at rest (~1.5 s) |
| `/sim/reset_done` | `std_msgs/Empty` (latched) | Published after each reset |
| `/sim/camera/depth` | `sensor_msgs/Image` | Float depth, m |
| `/clock` | `rosgraph_msgs/Clock` | Sim time; every sim node runs with `use_sim_time:=true` |

Things that differ from the robot, on purpose or by the simulator:

- The camera publishes at 62.5 Hz (frames land on whole 2 ms physics steps). A slow subscriber of the 2.7 MB images can miss some (a Python subscriber gets ~56 Hz, less on a busy machine), because the publisher keeps only the newest frame. A GPU that cannot render a frame within its slot publishes fewer (an Intel Iris Xe gets ~55 Hz in sim time), and the sim logs `camera at <x> fps (sim time), below camera.fps`.
- `camera_info` puts the principal point at (w/2, h/2), half a pixel off the ROS pixel-centre convention.
- While the gripper is closed on the board, a weld holds the board in the grasp (`GraspWeldPlugin` in `maze_sim_nodes`). MuJoCo's friction is soft, so a board held by contacts alone creeps out of the grasp (about 0.014°/s while the arm moves, whatever the friction or finger force), where the real pads would not. The weld switches on only for a board within 5 mm and 3° of its grasp pose, and off as soon as the gripper opens, so dropping and regrasping still go through contacts and gravity. Held, the board still flexes up to ~0.6 mm / 0.2° against the fingers.
- Physics and the controllers run on separate threads, so the same command sequence after `/sim/reset` gives the same ball path to within ~2 mm while the ball rolls free; after the ball hits walls, runs differ by up to ~1 cm, as on real hardware.

### Board export (Steven)

MuJoCo cannot read STEP, so export the board from CAD as STL. `maze_CAD/scripts/export_sim.py --level <L>` does this and writes the parts to `maze_CAD/levels/<L>/sim/` (see [`maze_CAD/README.md`](maze_CAD/README.md)):

| Part | File | Use in the sim |
|---|---|---|
| Base plate with holes | `base.stl` | Convex-decomposed (CoACD) so the holes stay open; also the visual |
| Handle | `handle.stl` | Convex-decomposed; the fingers grip it |
| Each wall | `wall_<n>.stl`, one per wall | Collides as its convex hull, so each wall must be one straight box: split an L-shaped or bent wall into straight pieces, or it fills its corner |
| Shallow pocket (e.g. the goal) | a through hole in `base.stl` plus a convex `wall_<n>.stl` disk as its floor | CoACD fills a pocket that does not go through, and the ball rolls over it |
| ArUco stickers (optional) | `aruco/aruco_<corner>.obj` + `.png` | Drawn with their texture, never collide |
| Goal hole | center and radius | Typed into `sim.yaml` (`levels.<L>.goal_hole`); `parts_report.json` has the values |

All parts in one shared frame: origin at the board center, z up, z = 0 on the maze floor (the plate's top face), so the ball spawns at z = ball radius. State the units. Then convert (inside `maze-sim`):

```bash
build_board_assets maze_CAD/levels/L1/sim --units mm --out-dir src/maze_sim_description/meshes/board
build_board_assets maze_CAD/levels/L2/sim --units mm --out-dir src/maze_sim_description/meshes/board_L2
colcon build --symlink-install
```

A new `meshes/board_<L>` directory also needs a `data_files` entry in `src/maze_sim_description/setup.py`, or colcon will not install it.

The tool replaces every mesh and marker texture in `--out-dir` and writes `board.json`, which lists the meshes the sim loads and the units they came from. Set `board.units` in `sim.yaml` to the same units: the launch refuses a mismatch, and refuses a board whose size is 1000× off, both with a message about `board.units`.

### `sim.yaml` reference

[`src/maze_sim_description/config/sim.yaml`](src/maze_sim_description/config/sim.yaml) holds every adjustable value; all keys are required.

| Key | Meaning |
|---|---|
| `camera.position`, `look_at`, `up` | Camera pose in `world` (m); `up` is the world direction shown as image up, must not be parallel to the view direction |
| `camera.resolution`, `fps`, `hfov_deg` | Image size, rate and horizontal field of view |
| `robot.ur_type`, `initial_joints` | UR model and start/reset joint angles (rad); the default holds the board level |
| `gripper.closed_position`, `force_limit` | Finger closure at the handle (0–1 of the Hand-E's 25 mm travel per finger) and grip force (N; Hand-E 20–185) |
| `levels.<L>.mesh_dir`, `goal_hole`, `ball_start` | Per level (`L1`, `L2`): converted board meshes (`package://`, absolute, or relative to `sim.yaml`), goal hole in the board frame (`center`, `radius`), and the ball's start xy in the board frame. `level:=` picks the block |
| `board.units` | The STL units of the converted meshes |
| `board.grasp_offset` | Handle frame relative to `tool0` (`xyz` m, `rpy` rad) |
| `board.mass`, `surface_friction` | Board mass (kg), felt friction (sliding, torsional, rolling) |
| `ball.radius`, `mass`, `friction` | Ø25 glass marble (12.5 mm, ~20 g) |
| `physics.timestep`, `real_time_factor`, `noslip_iterations` | 2 ms steps, target speed (1.0 = wall clock), grasp contact solver iterations |

### Tests (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
python3 -m pytest src/maze_sim_description/test
cd src/maze_sim_bringup && python3 -m pytest test
```

The bringup tests launch the whole sim headless (about 70 s). They refuse to start while another sim is running, since it would answer the same services; stop it first. The sim's process can print a segfault on shutdown; that is an upstream `mujoco_ros2_control` bug and harmless.

## Perception

`maze_perception` turns the overhead camera image into board coordinates. Work package: #13. So far: P1, the board pose from the four ArUco corner markers, and a rectified top-down image of the board; P3, the ball's position from that; P4, the ball's state (position, velocity, tracking flag) on `/ball/state` ([contract 2](docs/interfaces.md)); P5, robustness to webcam images and offline replay of rosbags; for P6, a lab kit for the real C922 ([runbook](docs/perception_lab.md)). The maze map is not built here: it comes from the CAD (`maze_cad_map`, #18).

The geometry, the ball finder and the filter are plain Python libraries (`board_pose.py`, `ball.py`, `ball_filter.py`, no ROS). `ball_tracker` is the ROS node around them: per camera frame it finds the markers once, then the board pose, the ball and the filtered state. `board_tracker` is the same without the ball, for the board pose alone.

### Run (inside `maze-sim`, next to the sim)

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

[`config/perception.yaml`](src/maze_perception/config/perception.yaml) holds the marker layout (from `maze_CAD/levels/L1/sim/parts_report.json`, checked by a test), `min_markers`, the reprojection limit, the rectified image area, the ball's size, floor area and thresholds, and the filter's noise levels.

### Accuracy

On the sim's own camera image, with the board tilted up to 6° and shifted up to 2 cm in the grasp: board position within 0.5 mm and orientation within 0.12° of `/sim/board/pose`, corners reprojected within 0.75 px.

- **3 of the 4 markers are enough** (points on the board within 1 mm), so one marker hidden by the gripper is fine. With only 2 the tilt is ambiguous (up to 7° off, 6.6 mm on the board), so `min_markers` is 3.
- **OpenCV ≥ 4.7 is needed.** Ubuntu's OpenCV 4.5 found all four markers in only 0–7 of 8 synthetic board images, depending on the color around the stickers; 4.10 found them in 8 of 8. The `maze-sim` image now installs `opencv-contrib-python-headless` 4.10, so **rebuild the container** (see [Development environment](#development-environment-distrobox)); `test_markers.py` fails in an old one.
- `DICT_4X4_50`, 36 mm markers (the lab's stickers): at the sim camera's 1 m a marker is about 33 px wide, which 4×4 handles with margin.

### Ball (P3)

`ball.py` (no ROS) finds the ball's center in one camera image, in the board frame: a raw measurement per frame, no filtering (that is P4).

- **On the ball's plane.** The image is rectified at z = ball radius, where the ball's center lies ([contract 2](docs/interfaces.md)), so a rectified pixel is directly the (x, y) of a ball centered there. The z = 0 floor would put it off by up to a millimeter at the board's edge.
- **Only the floor counts:** inside the outer walls (`ball.floor`, checked against the CAD), inside the camera image, and not where a wall of the maze map (`/maze/map`) shows, from its foot to its top (`wall_height`, 22 mm) as the camera sees it. The ball is never in a wall; wall ends and blurred wall lines would otherwise look like it.
- **Not floor, ball-shaped.** The image is smoothed a little (0.5 mm). Each pixel's CIELAB distance from the floor color (median over the floor), less twice the floor's own spread (camera noise, JPEG, uneven light), is divided by `not_floor` (20) and capped at 1, so a black wall counts no more than the grey ball. The ball is where a disc of its radius is most unlike the floor compared with the ring around it. Whether it is the ball is scored there on its core (0.8 radii) against the ring 1.2–1.7 radii out, leaving out the edge band that blur, JPEG's half-resolution color and motion smear. A ball scores about 0.8; at least `min_score` (0.5) counts.
- **No ball color assumed.** The sim ball is grey on a tan floor; the real ball is a glass marble (color not picked yet, #19) on whatever the C922 makes of the real board. Tested also with dark steel on a light floor, a bright ball on a dark floor, and a green print.
- **Floor-level things are shifted.** The image is rectified at the ball's center height, so anything at floor level shows shifted toward the camera's nadir by radius × distance / camera height: 3–4 mm at the board's edge for the 25 mm ball. Two things there pulled the ball that way, 2–4 mm at the corners (#53): its own shadow, peeking out beside it, and the walls' lower faces, which the finder left out and with them the ball's outer edge when it touched a wall. Now the ring leaves out where the shadow shows (`shadow_offset()`, from the board pose), a darker floor (down to 40% of its light) counts as floor, and walls are left out only from the ball's center height up (below it, a ball against the wall hides them).
- **Seen whole or not at all:** a ball partly outside the camera image is not reported (`rectified_coverage()` marks what the camera saw).
- **Coarse to fine:** square filters at half resolution, then the disc at full resolution around the best spot, refined to a fraction of a pixel. About 10 ms per frame on a laptop CPU, rectification included.

On the sim's camera image (L1, board tilted up to 6° and shifted up to 2 cm, random ball positions, half of them against a wall): median error 0.5 mm, max 1.8 mm against `/sim/ball/pose`. Ball scores ≥ 0.78; with the ball off the board, nothing scores above 0.31 (a wall end) with the board held as gripped. Slipped 2 cm in the grasp, a gripper finger reaches over the outer wall and scores up to 0.53, a false ball; the real grasp does not slip like that (the sim's holds within 0.5°), and while the ball is tracked the filter's gate ignores it.

Not yet: the threshold and `not_floor` need checking on the real board (P6). Robustness to camera effects: P5 below.

### Ball state (P4)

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

### Robustness and offline replay (P5)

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

### On the real camera (P6)

[docs/perception_lab.md](docs/perception_lab.md) is the lab runbook for #45: preflight, the C922 on the same topics as the sim camera (`camera.launch.py`, `usb_cam`, 720p at 60 fps in MJPEG), focus/exposure/white balance locked (`c922_setup.sh`), calibration, everything in one launch (`real.launch.py`, wall clock, the 25 mm marble), the #45 numbers (`p6_check stream`, `p6_check spots`) and a bag for `replay_bag`.

Two changes to the ball finder came with it, both checked on synthetic camera images of the 25 mm marble:
- **Placed by lightness when it can be.** MJPEG keeps color at half resolution and about a pixel off; that pulled a blue ball 1–2 mm. Where the ball differs from the floor in lightness too, lightness (full resolution) places it: open-floor error under JPEG 50–80 is now below 0.1 mm for blue, green and red balls. The sim's grey ball, close to the floor in lightness, is still placed by color.
- **Searched at ~14 px per ball radius.** The 25 mm ball at the full 2 px/mm took 25–35 ms a frame; at its own scale (`ball_resolution()`, 1.1 px/mm) it takes ~10 ms, as the 14 mm ball does.

### Tests (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
cd src/maze_perception && python3 -m pytest test
```

`test_sim_render.py` renders the MuJoCo scene offline (no ROS) and compares the board pose, the ball and the ball state of a rolling ball against ground truth; `test_node.py` runs `board_tracker` and `ball_tracker` over ROS on synthetic images; `test_replay.py` writes a rosbag and replays it (the bag part needs ROS).

## CAD maze map

`maze_cad_map` publishes a level's maze map from `maze_CAD/scripts/levels.py` on `/maze/map` (contract 1 in [`docs/interfaces.md`](docs/interfaces.md)), and the walls alone on `/maze/map/walls` for RViz. It is the only map source, in the sim and on the real board: the camera only finds the board pose and the ball.

Run it from the repo root, inside `maze-sim` (the default `cad_scripts` path is relative to it):

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_cad_map cad_map.launch.py            # level:=L1, use_sim_time:=false on the robot
```

The grid is 60 × 60 cells of 5 mm over the plate, in `maze_board`, row 0 on the −y edge; holes, start and goal are circles and points next to it. `maze_cad_map/cad_map.py` builds the map without ROS, for tests.

### Tests (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
cd src/maze_cad_map && python3 -m pytest test
```

They check the walls, start and goal against the sim export (`parts_report.json`) and `sim.yaml`, and that a subscriber that starts late still receives the map.

## Control

`maze_control` tilts the board so the ball follows the planned path. So far: a PID path tracker, the baseline before MPC, and an LQR with a delay predictor.

The control code is plain Python (numpy, no ROS) and is tested against an offline ball simulator; `pid_node` is the ROS node around it. Pieces every controller shares live in `common/`, and each controller gets its own subpackage, so an MPC goes next to `pid/` as `mpc/`:

```
src/maze_control/
  maze_control/common/   path_tracker.py (look-ahead target on the path), ball_sim.py (offline sim),
                         config.py (YAML loader), scenarios.py (test paths)
  maze_control/pid/      pid_law.py (two-axis PID), controller.py (tracker + PID + watchdog), node.py
  config/                <controller>.yaml (pid, lqr: gains, limits, topics), ball_sim.yaml (offline
                         sim plant)
  launch/                pid.launch.py, lqr.launch.py
  scripts/               plot_trajectories.py
  scripts/compare/       compare_controllers.py (PID vs LQR vs MPC plots), sweep_corner_speed.py
                         (the MPC reference-speed sweep); both write to results/ (git-ignored)
```

### Run (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_control pid.launch.py use_sim_time:=true   # false (default) on the robot
```

Each controller's config is `<controller>.yaml`, used on the robot and in the sim. A level that needs other values gets `<controller>.<level>.yaml` next to it with only the keys that differ ([`lqr.L2.yaml`](src/maze_control/config/lqr.L2.yaml): the integral on, which L2's wall steps need and L1 was never run with); `full_chain.launch.py level:=L2`, `<controller>.launch.py level:=L2` and `batch_sim --level L2` load it on top of `<controller>.yaml`, and the run's `controller_config` then names the level's file. L1 has no such file, so it runs `<controller>.yaml` alone. `controller_config:=<file>` is used alone, without the level's file. A controller gets a `<controller>_sim.yaml` with the same keys only when the sim needs different values, so sim tuning never changes what runs on the robot; today there is none (`lqr_sim.yaml` was removed once `lqr.yaml` did better in the sim, see [docs/c3_results.md](docs/c3_results.md)).

| Topic | Type | Notes |
|---|---|---|
| `/ball/state` (in) | `nav_msgs/Odometry` | `pose.pose.position.x/y` [m], `twist.twist.linear.x/y` [m/s] in the board frame, 60 Hz; placeholder type until the ball tracker exists |
| `/maze/path` (in) | `nav_msgs/Path` | Board frame, m; a new path restarts tracking, the same path republished does not |
| `/board/tilt_cmd` (out) | `geometry_msgs/Vector3Stamped` | `x` = θx, `y` = θy [rad], frame `maze_board`, 60 Hz |

Board frame as in [Perception](#perception): origin at the plate center, +x right, +y up seen from the camera. θy > 0 rolls the ball to +x and θx > 0 rolls it to −y; both signs are parameters (`sign.*`).

[`config/pid.yaml`](src/maze_control/config/pid.yaml) holds every gain and limit: tilt 0.08 rad (4.6°) and 0.3 rad/s per axis, below arm control's hard limits of 0.087 rad and 0.5 rad/s ([contract 4](docs/interfaces.md)); look-ahead 5 cm; stop advancing within 2 cm of the goal.

Tracking loss ([contract 2](docs/interfaces.md)): states with `tracking_ok = false` are ignored. After 200 ms without a good state during a run, the board tilts back to 0 (rate limited) and the run stops (`status: stopped`). It stays stopped when the ball is found again; only a new path on `/maze/path` starts the next run.

### PID

Per axis, `u = kp·e − kd·v + ki·∫e`. `e` is the look-ahead target minus the ball position. The D term uses the Kalman-filter velocity rather than differentiating the position. The integrator runs only within 2 cm of the target (distance, not per axis), is capped, and freezes while the output is limited. The output is clipped to the tilt limit first, then to the rate limit.

![PID in the offline sim](docs/media/pid_trajectories.png)

Offline sim with a solid ball rolling without slipping (any size or mass), `a = (5/7)·g·sin θ − c·v`, an 80 ms tilt lag and 50 ms command delay: within 2 cm of the goal after 6.3 s (straight), 9.4 s (L) and 11.6 s (U), with at most 5.0 mm off the path. With a 120 ms lag, 100 ms delay and KF-like noise it still reaches the goal; at 150 ms + 150 ms it oscillates, so retune once the arm's latency is measured. The look-ahead is 3 cm: with 5 cm the target lies past the wall tip at L1's U-turn and the ball got pinned on the tip in 21 of 50 MuJoCo runs; with 3 cm it reached the goal in 50 / 50 ([docs/c3_results.md](docs/c3_results.md)). A higher `kp` would win back the speed on the fast MuJoCo arm (kp 2.3, kd 0.70: 9.7 s, 50 / 50) but diverges offline at 120 ms + 100 ms, so it waits for the robot's latency.

### LQR

```bash
ros2 launch maze_control lqr.launch.py use_sim_time:=false    # robot
ros2 launch maze_control lqr.launch.py use_sim_time:=true     # MuJoCo sim, same config
```

`lqr_node` is a drop-in for `pid_node`: same topics, QoS, path tracker and tracking-loss rules (it reuses `PidPathController` and only swaps the control law and the reference). Run one of the two, never both.

Per axis it uses the model `p' = v`, `v' = (5/7)·g·θ − c·v`, `θ' = (u(t − delay) − θ)/τ` with state `[p − p_target, v − v_ref, θ − u_ref]` and `u = u_ref − K·x`. `K` comes from the discrete Riccati equation at the 60 Hz control period (zero-order hold), with Bryson's-rule weights in [`config/lqr.yaml`](src/maze_control/config/lqr.yaml) (`q_pos`, `q_vel`, `q_tilt`, `r`; optional integral `q_int`). The tilt `θ` is not measured: it is estimated by running the lag model on the commands sent. The commands still in flight are known, so the state is predicted `delay` ahead before `K` is applied. The output goes through the PID's tilt and rate limits.

The reference (`reference` in the config) moves along the path like the MPC's: the target is `lookahead` past the ball's progress, `v_ref` is the path's direction at the MPC's speed profile (`v_ref` on straights, `v_turn` at a 90° turn, at most `a_ref` of speed change, slowing to rest over the last `slow_dist`; `common/speed_profile.py`), and `u_ref = c·v_ref/((5/7)·g)` is the tilt that holds that speed. With `reference.v_ref` 0 the LQR instead regulates onto the fixed look-ahead point at zero velocity, as it did before issue #58: at the first U-turn of L1 that point lies past the wall tip, the error pulls the ball into the tip, and the ball stays pinned there. `r_du` adds the MPC's cost on the command step, `r_du·(u_k − u_{k−1})²`: the design augments the state with the last command and solves the Riccati equation with the cross term this gives.

Why `r_du`: pinned on the wall in MuJoCo, the ball stuck and slipped 0.1–0.2 mm every ~0.13 s. Each slip was a 5–10 mm/s velocity spike that the velocity gain turned into a ~0.5° dip of the command, and the arm's response unstuck the ball again: a ~8 Hz limit cycle (13–38 command reversals/s) that swung wrist_1 at up to 1.2 rad/s. The moving reference removes the wall contact; `r_du` 10000 halves the step-to-step change of a noisy command offline and brings the command's content above 4 Hz in MuJoCo to the MPC's level.

[`config/lqr.yaml`](src/maze_control/config/lqr.yaml), for the robot and the sim: a slow-arm model (80 ms lag, 50 ms delay), moving reference (`v_ref` 0.1, `v_turn` 0.04 m/s, `a_ref` 0.15 m/s², look-ahead 2 cm), `r_du` 10000, no integral. Offline it reaches the goal in 3.5 s (straight), 5.5 s (L) and 6.9 s (U), at most 3.7 mm off the path, and stays inside 5 mm corridors in all 20 randomized runs per path (with the fixed 5 cm look-ahead target: 4.2 / 6.2 / 7.6 s, 8.9 mm, and 0 % of the L and U runs inside). With a 120 ms lag, 100 ms delay and noise it stays within 9 mm of the path (PID: 16 mm). In the MuJoCo full chain (L1, perception, 50 runs) it reaches the goal every time in 8.3 ± 0.45 s with 1.1 wall contacts per run, better than the old sim-only `lqr_sim.yaml` (fast-arm model, fixed 3 cm target, integral: 10.8 s, 10 contacts; removed, last on main `2aeaed9`) and than the MPC ([docs/c3_results.md](docs/c3_results.md)). Retune it once the robot's latency is measured.

State age (`model.max_age`, LQR and MPC): the controller runs on its 60 Hz timer, and the camera is not synchronized with it, so the latest ball state is 0 to one period old when an update runs, and now and then an update reuses the previous one. Each update first moves the state to its own time with the model (tilt held at its estimate: `p + v·age + ½·a·age²`, `v + a·age`, `a = (5/7)·g·θ̂ − c·v`), age capped at `max_age` (34 ms), before the tracker and the law use it. Without it a reused state is a period behind the commands in flight and the command jumps on the camera/timer beat: offline, 50 Hz states and `r_du` 0, 10.4 command reversals/s without and 1.2 with (1.2 with synchronized states). The PID publishes on each state instead (`publish_on_state`) and ignores the age. `max_age: 0.0` turns it off.

The predictor matters most with a long delay: at 150 ms of dead time `lqr.yaml` (without `r_du`) still tracks the L path when `model.delay` matches, and goes unstable with the predictor off. The LQR does not know the tilt limit, so heavier weights make it oscillate on large errors; that is what MPC adds.

### MPC

```bash
ros2 launch maze_control mpc.launch.py use_sim_time:=false   # true in the MuJoCo sim
```

`mpc_node` has the same state input, tilt output, watchdog and stop rules as `pid_node` and `lqr_node` (it reuses `PidPathController`), but reads the planner's full route on `/maze/route` (`PlannedRoute`, [contract 3](docs/interfaces.md)), because it needs the corridors. Run one ball controller at a time. Design: [`docs/superpowers/specs/2026-11-22-mpc-design.md`](docs/superpowers/specs/2026-11-22-mpc-design.md).

Every period it solves a constrained finite-time optimal control problem (CFTOC) over `horizon` steps (30, 0.5 s), on the LQR's model of both axes. The cost penalises the distance to a reference moving along the path, the velocity error, and the tilt beyond the one that holds the reference speed against rolling loss; the state at the end of the horizon is weighted by the LQR's Riccati matrix P (`terminal_cost: lqr`), so without active constraints and with `r_du: 0` the MPC is the LQR at any horizon (P has no Δu cost, so with `r_du` > 0 it is only an approximate cost-to-go). `r_du` (2e4) penalises changes in the command so it does not jump between the rate limits. The reference moves at `v_ref` on straights and slows to `v_turn` at a 90° turn (less for sharper turns, more for gentler ones: the turn's velocity change is held at that of `v_turn` through 90°). The turn is the angle between the path's chords from 2 to 1 `corner_window` before and from 1 to 2 after, so a 5 mm staircase is not a corner and a 90° bend straightened into two 45° bends still is. Between corners the reference changes speed at most at `a_ref`, so it brakes before a corner and speeds up after it; over the last `slow_dist` it slows linearly to rest (steeper than `a_ref`). Design: [`docs/superpowers/specs/2026-11-23-mpc-corner-speed-design.md`](docs/superpowers/specs/2026-11-23-mpc-corner-speed-design.md). The tilt and tilt-rate limits are hard constraints, and the predicted ball centre must stay in the corridor of its reference point: a soft constraint, with a slack that is heavily penalised so the problem stays solvable when noise puts the ball just outside. The problem is built once with CasADi (`Opti`, OSQP backend, `casadi==3.6.7` from the Containerfile) and warm-started from the previous plan. Like the LQR, it estimates the tilt from the commands sent and predicts the state past the dead time. When a solve fails (not converged: OSQP stops at `max_iter`, about 12 ms) or takes longer than `solve_budget` (12 ms), it plays the next step of the last good plan; after `max_fallback` (5) failures in a row, or with no plan yet, it levels the board, unless the late solve did converge: then it uses that plan, since it was computed for the current state. All values are in [`config/mpc.yaml`](src/maze_control/config/mpc.yaml).

Offline, with corridors 5 mm either side of the path and 20 runs per path with randomized friction, lag, dead time, noise and start, the MPC (`v_ref` 0.2, `v_turn` 0.08, `a_ref` 0.3 m/s²) never left them on the straight, L and U paths, an L with a 1 cm chamfer and a 45° bend, and reached the goal in a median 2.6 s, 4.3 s and 5.6 s on the first three. A constant reference speed is slower or unsafe: 0.1 m/s takes 4.7 s, 6.9 s and 8.4 s; 0.15 m/s takes 3.3 s, 4.8 s and 6.0 s but stays inside in only 15–40 % of the L and U runs. The LQR with a fixed look-ahead target left the corridors by 3.9 mm (L) and 3.7 mm (U) with nominal parameters; with its moving reference (issue #58) it stays inside. With `v_ref` 0.3 the MPC starts to leave the corridor (75–95 % of runs inside on the bends). Dead times above 70 ms were not tested with these speeds. A solve takes about 2 ms. With a 1-point route whose only corridor does not hold the ball, the MPC bangs around the corridor's edge. That does not happen with the planner, whose routes start at the ball and are replanned when it leaves its corridor.

### Tests (no ROS needed)

```bash
cd src/maze_control && python3 -m pytest test
python3 scripts/plot_trajectories.py   # rewrites docs/media/pid_trajectories.png
python3 scripts/compare/compare_controllers.py --runs 50 --jobs 4   # plots to results/compare/
python3 scripts/compare/sweep_corner_speed.py --runs 20 --jobs 4    # table behind mpc.yaml's speeds
```

`test_pid_closed_loop.py` covers a single target (and that a flipped sign fails), straight, L and U paths. `test_pid_limits_watchdog.py` covers the tilt and rate limits, the timeout and the stopped run. `test_path_tracker.py` covers the shared tracker. `test_lqr.py` covers the LQR: the matrix exponential, the Riccati solution (with a cross term) and a stable closed loop, the `r_du` gain and its smoothing, the moving reference and its holding tilt (and the fixed target without it), the same paths and limits as the PID, the delay predictor, the tilt observer, the watchdog, and `lqr.yaml` on the fast MuJoCo arm. `test_mpc.py` covers the MPC: the CFTOC (limits, corridors, agreement with the LQR without constraints, solve time), the delay predictor, the tilt observer, an unsynchronized camera, the solver fallback, the horizon reference and corridor lookup, the corner speed profile (straights, 90° and chamfered corners, U-turns, staircases, build time, invalid settings), and closed loops on all paths, with corridors, noise and a longer delay. It needs casadi (in the container).

## Arm control (tilt)

`maze_arm_control` turns `/board/tilt_cmd` into UR7e joint velocities on `/forward_velocity_controller/commands` so the board tilts about its own center (the remote pivot, ~0.325 m from the flange), and publishes `/board/tilt_state` from forward kinematics of `/joint_states` ([contract 4](docs/interfaces.md), #14). It is C++ (one control step per joint state, 500 Hz); `maze_arm`'s Python FK is the reference its FK is tested against.

**Control law.** Resolved-rate control with damped least squares: the twist of the board frame is `k·(pose error)` plus the reference's angular velocity as feed-forward, the center held at its home position; `qdot = Jᵀ(JJᵀ + λ²I)⁻¹·twist`, with λ growing only near a singularity. The command is clamped to 0.087 rad, low-passed (15 ms) and followed with a 0.5 rad/s rate limit and an 8 rad/s² acceleration limit that brakes in time to stop on the command (an abrupt stop at the end of a ramp made the lagging arm overshoot 5° steps by 1°); the twist is capped the board turns no faster than 0.5 rad/s about either of its axes (also while correcting a large error), and `qdot` is scaled to the joint speed and acceleration limits. All values are in [`config/tilt_control.yaml`](src/maze_arm_control/config/tilt_control.yaml); every key is required.

**Safety.** A steady-clock watchdog sends zero velocities when no `tilt_cmd` arrives for 200 ms or the joint states are older than 20 ms (the velocity controller has no timeout of its own). At start the node waits for fresh joint states, refuses to run if the board is more than 5 mm or 1° from the home pose (`home_joints`, the level pose), switches to `forward_velocity_controller` with STRICT and checks the result, and starts the reference from the measured tilt. A joint jump or `/sim/reset_done` resyncs (no new home check after a sim reset: see below); the velocity controller found inactive halts the node.

![tilt tracking in the sim](docs/media/tilt_tracking.png)

In the sim (ground truth from `/sim/board/pose`): 5° steps settle to 0.015° with at most 0.05° overshoot, a 3° 0.5 Hz sine is tracked within 0.24° (mostly the 60 Hz command hold and the 15 ms low-pass), and the board center moves less than 0.5 mm. Contract 4's check (2° for 0.5 s from `/sim/reset`) rolls the ball 11–13 mm toward +x or +y.

**Sim quirks.** When `forward_velocity_controller` takes over, the sim arm droops about 5 mm / 0.6° under the board and holds there; the controller pulls the center back as soon as commands come. A `/sim/reset` with the velocity controller active leaves the arm where it was before the reset (the reset only sends it zero velocities), so the node starts again from the measured tilt.

### Run (inside `maze-sim`, next to the sim)

Start it after the sim's start-up reset (`/sim/reset_done`), with the arm at the home pose:

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_arm_control tilt_control.launch.py          # use_sim_time:=false on the robot
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.035, tilt_y: 0.0}"
```

**On the real robot:** set `topics.speed_scaling` to `/speed_scaling_state_broadcaster/speed_scaling` (the node holds the arm below full speed scaling, since scaled joint velocities move the pivot), put the robot's calibrated DH values in `kinematics`, set `home_joints` to the measured level pose, and keep a hand on the e-stop: if the node dies, the velocity controller keeps the last command.

### Tests (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select maze_arm_control && colcon test-result --verbose
python3 src/maze_arm_control/scripts/export_fk_fixture.py   # after a change to maze_arm, sim.yaml or the CAD handle
```

The gtests check the FK against `maze_arm` (fixture), the Jacobian against finite differences, the tilt signs from the board's edge heights, the reference shaping, a kinematic closed loop (steps and sines on both axes), the watchdog, and the node against a fake arm and controller manager. `test_sim_tilt.py` runs the MuJoCo sim headless in its own ROS domain: contract 4's "How to check" on both axes, 5° steps and 3° sines tracked by the sim's ground-truth board pose, the watchdog, a sim reset, and `pid_node` driving the ball through this node. `TILT_RUN_DIR=<dir>` keeps its CSV runs; `scripts/plot_tilt_run.py <dir> out.png` plots them.

## Full chain (sim or robot)

`maze_bringup` starts the whole chain with one launch: camera → perception (+ CAD map) → planner → ball controller → `tilt_control` → arm. It includes each package's own launch file, and waits between steps: in the sim for `/sim/reset_done`, then for `tilt_control` to switch on `forward_velocity_controller`, before the planner and the ball controller start. Run it from the repo root, inside `maze-sim`:

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_bringup full_chain.launch.py                                   # sim, PID, L1, viewer on
ros2 launch maze_bringup full_chain.launch.py level:=L2 controller:=pid viewer:=false  # maze Level 2
ros2 launch maze_bringup full_chain.launch.py controller:=mpc viewer:=false     # <controller>.yaml, as on the robot
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=pid \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=/dev/video2           # robot: start the UR driver first
```

`controller:=none` starts everything up to `tilt_control` only, for `tilt_probe`. `run_report` (started by the launch) writes each run's numbers to `runs/<time>_<label>/`: success, time to goal, cross-track error, replans, wall contacts (CAD walls), max tilt, `/ball/state` latency and gaps. `exit_after_run:=true` ends the launch with the run, for batches.

`tilt_probe` sends open-loop tilt profiles (step, sine, hold, level) and reports the step response, a first-order + dead-time fit (`model.tau`, `model.delay`), the lag of the ArUco board tilt behind `/board/tilt_state` (camera latency), joint velocity tracking, and the ball's acceleration against `5/7 g sin θ`.

The lab procedure that uses them, stage by stage with pass numbers and a results sheet: [docs/real_robot_test_plan.md](docs/real_robot_test_plan.md).

### Controller comparison (C3, #8)

`batch_sim` runs N MuJoCo runs per controller on one level: the chain without a ball controller stays up, and for each run it moves the ball's start by a random offset (disc of `--jitter-mm`, same offsets for every controller), calls `/sim/reset`, then starts `run_report`, the planner and the controller, and stops them after the goal or `--timeout`. Each run's `summary.yaml` also has `wall_hits_truth` (contacts from the sim's true ball pose, 0.5 mm from a CAD wall) and `corridor_excursion_max_mm` (true ball center outside the planned corridors). `batch_summary` puts sim batches and robot runs (their `run_report` folders, or a hand-filled CSV with the same columns) into one table and a plot.

```bash
export ROS_DOMAIN_ID=<yours>
ros2 run maze_bringup batch_sim --controllers pid lqr mpc --runs 20 --out runs/batch_L1 \
    --mpc-pythonpath <site-packages with casadi>           # <controller>.yaml unless --config ctrl=<file>
ros2 run maze_bringup batch_summary runs/batch_L1 runs/robot_<date> --out results/c3
```

```bash
cd src/maze_bringup && python3 -m pytest test     # the metrics, the run log and the batch runner's plain parts, without ROS
```
