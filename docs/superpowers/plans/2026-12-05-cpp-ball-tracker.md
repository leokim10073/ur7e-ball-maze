# C++ ball_tracker Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Get `/ball/state` to ≥ 55 Hz from the C922 by replacing the Python `ball_tracker` with a C++ composable node. On the robot it runs in the same process as `usb_cam`, so the 2.7 MB frames never go through DDS.

**Architecture:** A new ament_cmake package `maze_perception_cpp` has a ROS-free core library: config, markers, board pose, rectify, ball finder and Kalman filter, a line-by-line port of `maze_perception/*.py`. A thin rclcpp component `maze_perception_cpp::BallTracker` sits on top, with the same parameters, topics, QoS, stamps and log lines as the Python node. On the robot, `real.launch.py` loads `usb_cam::UsbCamNode` and the tracker into one `component_container` with `use_intra_process_comms`. Python stays the reference: a generator script writes golden inputs and outputs from the Python modules, and every C++ core test is checked against them.

**Tech Stack:** C++17, ROS 2 Humble (rclcpp, rclcpp_components, tf2_ros), system OpenCV 4.5.4 (`libopencv-contrib-dev` for `cv::aruco`), Eigen3, yaml-cpp, gtest; Python golden generator using `cv2.FileStorage`.

**Spec:** this conversation's measurements, 2026-12-05 on `origin/test/0924` (86bcd2a):
- Raw C922 (v4l2): 59.4 fps.
- usb_cam `/camera/image_raw/compressed` into Python: 59.6 Hz.
- usb_cam `/camera/image_raw` (rgb8) into Python: 31.2 Hz.
- Python `ball_tracker`: 25–34 fps, needing only 3–6 ms per frame.
- The bottleneck is moving raw images over DDS into Python, not the computation.
- The 30 fps caused by camera brightness is handled in a separate branch (`c922-sweep`), not here.

## Global Constraints

- Python `maze_perception` stays unchanged and remains the reference. `p6_check`, `replay_bag`, `record.sh` and `board_tracker` stay Python.
- Same ROS interface as `maze_perception/ball_node.py` + `board_node.py`:
  - **Parameters:** `config`, `image_topic` (/camera/image_raw), `camera_info_topic` (/camera/camera_info), `board_frame` (maze_board), `publish_tf` (true), `rectified_rate` (5.0), `ball_radius` (0.0 = config's).
  - **Topics:** `/ball/state`, `/perception/board_pose`, `/perception/board_image` (rgb8), TF image frame → `board_frame`, `/maze/map` subscription.
  - **QoS:** images and camera_info best effort, keep last 1. `/maze/map` reliable + transient local. `/ball/state` best effort, depth 1. board_pose depth 10. board_image depth 1.
  - `/ball/state` header.stamp is the image's stamp; it is published every frame after the first camera_info, as in `ball_node.py`.
- Reads the same `maze_perception/config/perception.yaml`, from `maze_perception`'s share directory by default. There is no second config file.
- Images are handled in **RGB order**, as the Python code does (`COLOR_RGB2Lab`, `COLOR_RGB2GRAY`). Never convert to BGR. Accepted encodings: rgb8, bgr8, rgba8, bgra8, mono8, honoring `step`.
- No cv_bridge: wrap `msg->data` in a `cv::Mat` with `msg->step`.
- OpenCV is the system 4.5.4 for C++ (`cv::aruco::detectMarkers`, `DetectorParameters::create()`, `CORNER_REFINE_SUBPIX`). Do not build OpenCV from source unless Task 3's detection check fails.
- Parity tolerances, C++ against the golden Python outputs:

  | Quantity | Tolerance |
  |---|---|
  | Marker corners | ≤ 0.05 px |
  | Pose t | ≤ 0.5 mm |
  | Pose R | ≤ 0.05° |
  | Reprojection | ≤ 0.05 px |
  | Rectified image | mean \|diff\| ≤ 0.5 gray levels, max ≤ 3 |
  | Coverage / wall masks | ≤ 0.5 % of pixels differ |
  | Ball x, y | ≤ 0.2 mm |
  | Ball score | ≤ 0.02 |
  | Found / not found | must match exactly |
  | Filter state and covariance | ≤ 1e-9 relative |

- Style follows `src/maze_arm_control`: `-Wall -Wextra -Wpedantic`, Release by default, a static `_core` library free of ROS, gtest via `ament_add_gtest`, and node tests on their own `ROS_DOMAIN_ID` with `ROS_LOCALHOST_ONLY=1`.
- Commit messages are `[perception] ...`, with no Co-Authored-By or "Generated with" lines.
- Before any graph or code exploration, run `graphify query "<question>"`. After changing code, run `graphify update .`.

## Review Focus

1. **Lab container has no `libopencv-contrib-dev`:** the build fails at the lab. `docker/lab_ros2_setup.sh` and `docker/Containerfile` install it, and `preflight.sh` checks for `/usr/include/opencv4/opencv2/aruco.hpp` (Task 7).
2. **Real C922 distortion** (`config/c922_calibration.yaml`, non-zero D): the remap path in `rectify`, not the homography path. Golden case `distorted` covers it (Tasks 2, 4, 5).
3. **Frame stamp not newer than the last** (a bag looping, clock jump): the filter returns nothing, the node warns (throttled) and publishes nothing for that frame (Tasks 3, 6).
4. **`/maze/map` missing or late:** `/ball/state` still goes out every frame with tracking_ok false, and the ball is not searched for. Once the map arrives, the ball is found (Task 6 test `MapArrivesLate`).
5. **Fewer than `min_markers` markers, or a ball half off the image or against a wall corner:** no pose, or a detection only where Python finds one. Golden cases `two_markers` and `wall_corner` cover these (Tasks 2, 4, 5).

---

## File Structure

```
src/maze_perception_cpp/
  CMakeLists.txt, package.xml
  include/maze_perception_cpp/
    config.hpp        PerceptionConfig + load_perception_config()        (port of config.py)
    ball_filter.hpp   BallFilter, BallEstimate                            (ball_filter.py)
    markers.hpp       MarkerDetector                                      (markers.py)
    board_pose.hpp    Camera, BoardPose, estimate_board_pose, rectify...  (board_pose.py)
    ball.hpp          WallGrid, BallDetection, find_ball, locate_ball...  (ball.py)
    image.hpp         image_to_rgb(const sensor_msgs::msg::Image&)        (ros_image.py)
  src/  config.cpp ball_filter.cpp markers.cpp board_pose.cpp ball.cpp image.cpp
        ball_tracker_node.cpp   rclcpp component BallTracker (board_node.py + ball_node.py)
  test/ test_config.cpp test_ball_filter.cpp test_board_pose.cpp test_ball.cpp test_node.cpp
        golden.hpp (FileStorage readers shared by the tests)
        data/golden/   written by maze_perception/test/make_golden.py, committed
src/maze_perception/test/make_golden.py            Python reference outputs (new)
src/maze_perception/launch/real.launch.py          container: usb_cam + BallTracker (modified)
src/maze_perception/launch/perception.launch.py    tracker:=cpp|py (modified)
src/maze_perception/scripts/preflight.sh           aruco.hpp check (modified)
docker/lab_ros2_setup.sh, docker/Containerfile     libopencv-contrib-dev (modified)
docs/perception_lab.md, PERCEPTION_COMMANDS.md     the C++ tracker (modified)
```

The C++ functions keep the Python names. Python `None` becomes `std::optional`, numpy `(N, 2)` becomes `cv::Mat` CV_64F, and `R, t` become `cv::Matx33d` / `cv::Vec3d`.

---

### Task 1: Package skeleton and config loader

**Files:**
- Create: `src/maze_perception_cpp/{CMakeLists.txt,package.xml}`, `include/maze_perception_cpp/config.hpp`, `src/config.cpp`, `test/test_config.cpp`

**Interfaces:**
- Produces: structs `BoardModel{std::string dictionary; double marker_size; std::map<int, cv::Vec3d> markers; cv::Matx<double,4,3> marker_corners(int id) const;}`, `PoseSettings{int min_markers; double max_reprojection_px;}`, `RectifiedSettings{cv::Vec2d x_range, y_range; double px_per_m; cv::Size size() const;}`, `BallSettings{double radius; cv::Vec4d floor; double wall_height, not_floor, min_score;}`, `TrackingSettings{double accel_noise, measurement_noise, initial_speed, max_jump; int max_rejects; double lost_reset;}`, `PerceptionConfig{...all five}`, and `PerceptionConfig load_perception_config(const std::string& path)`, which throws `std::invalid_argument` naming the key.
- `package.xml` depends on: rclcpp, rclcpp_components, sensor_msgs, geometry_msgs, tf2_ros, maze_interfaces, maze_perception (exec, for the config share), `libopencv-contrib-dev`, eigen, yaml_cpp_vendor, ament_cmake_gtest (test).

- [ ] **Step 1: Write the failing tests** in `test/test_config.cpp`:
  - `TEST(Config, LoadsPerceptionYaml)`: on `maze_perception/config/perception.yaml` (path via compile definition `MAZE_PERCEPTION_CONFIG`), assert:
    - `dictionary == "DICT_4X4_50"`, `marker_size == 0.036`, `markers.at(2) == (0.121, -0.179, 0.0001)`
    - `min_markers == 3`, `max_reprojection_px == 4.0`
    - `size() == cv::Size(600, 600)`
    - `ball.radius == 0.0125`, `tracking.max_rejects == 3`
  - `TEST(Config, MarkerCornersOrder)`: `marker_corners(0)` row 0 `== (-0.139, 0.197, 0.0001)`, row 2 `== (-0.103, 0.161, 0.0001)`.
  - `TEST(Config, RejectsBadValues)`: write temp copies with `pose.min_markers: 5`, `ball.min_score: 1.5`, `tracking.max_rejects: 0` and a missing `ball` key. Each throws `std::invalid_argument` whose `what()` contains `min_markers`, `min_score`, `max_rejects` and `ball` respectively.
- [ ] **Step 2: Run** `colcon build --packages-select maze_perception_cpp && colcon test --packages-select maze_perception_cpp --ctest-args -R test_config && colcon test-result --verbose`. Expected: build fails (no config.cpp) or the tests fail.
- [ ] **Step 3: Implement `load_perception_config`** with yaml-cpp, running every check `config.py` runs, in the same order.
- [ ] **Step 4: Run Step 2's command.** Expected: `test_config` passes.
- [ ] **Step 5: Commit** `[perception] maze_perception_cpp: package and perception.yaml loader`

### Task 2: Golden reference data from the Python modules

**Files:**
- Create: `src/maze_perception/test/make_golden.py`, `src/maze_perception_cpp/test/data/golden/*`, `src/maze_perception_cpp/test/golden.hpp`

**Interfaces:**
- Consumes: `conftest.py`'s `board_in_camera`, `board_image_with_ball`, `render_board`; `test_ball.cad_wall_grid` (L1 walls from `maze_cad_map`); the Python modules.
- Produces, for each case `<name>`:
  - `case_<name>.png`: the RGB camera image, saved as BGR so `cv::imread` returns BGR. Tests convert with `COLOR_BGR2RGB`.
  - `case_<name>.yml` (`cv2.FileStorage`) with:
    - Camera: `K` (3x3), `D` (1xN), `width`, `height`.
    - Markers and pose: `corners_<id>` (4x2) for each detected id, `pose_found` (int), `R`, `t`, `quat` (1x4, x y z w), `reprojection_px`.
    - Rectification and masks: `walls` (uint8 grid, rows×cols), `walls_origin` (1x2), `walls_resolution`, `ball_rectified` (RGB image rectified at `ball_resolution()` and z = radius, stored as a png path `rect_<name>.png`), `coverage` (png `cov_<name>.png`, 0/255), `wall_mask` (png `wall_<name>.png`), `floor_outline` (4x2).
    - Ball: `ball_found`, `ball_x`, `ball_y`, `ball_score`, `ball_pixel` (1x2).
  - Every stage after detection is computed from the **Python** pose, so each C++ stage can be tested alone.
- `filter_sequence.yml`:
  - Inputs: `t` (N), `meas` (Nx2, NaN for None).
  - Outputs: `returned` (N, 0/1), `est` (Nx9: x, y, vx, vy, cov[4], tracking_ok).
  - The sequence must include: a start, steady rolling at 0.3 m/s at 60 Hz, a gated jump (0.05 m off), `max_rejects` jumps in a row (restart), a gap longer than `lost_reset` (forget), and a repeated stamp (returned 0).
- `golden.hpp` gives `GoldenCase load_case(const std::string& name)` and `FilterSequence load_filter_sequence()` (paths via compile definition `MAZE_PERCEPTION_CPP_GOLDEN`).

Cases (the implementer picks free cells from the L1 grid):

| Case | What it covers |
|---|---|
| `level` | sim camera, no tilt, yaw 90, ball in a free cell |
| `tilted` | tilt (5, 0), yaw 75, ball mid-corridor |
| `wall_corner` | tilt (4, 4), offset (0.02, -0.01), ball touching two walls |
| `distorted` | K and D from `config/c922_calibration.yaml`, tilt (0, -5) |
| `no_ball` | as `level` without the ball |
| `two_markers` | markers 1 and 2 painted over with the background |

- [ ] **Step 1: Write `make_golden.py`** (argparse `--out` defaulting to `src/maze_perception_cpp/test/data/golden`, run from the repo root with `PYTHONPATH` including the package and its `test/`). It asserts its own sanity: `level`, `tilted`, `wall_corner` and `distorted` have the ball found within 1 mm of the placed position, `no_ball` has none, and `two_markers` has `pose_found == 0`.
- [ ] **Step 2: Run** `python3 src/maze_perception/test/make_golden.py` with OpenCV 4.10 on PYTHONPATH. Expected: it prints one line per case and the directory is under 4 MB.
- [ ] **Step 3: Write `golden.hpp`** and a smoke `TEST(Golden, LoadsEveryCase)` in `test/test_board_pose.cpp` that loads all six cases and the filter sequence, and asserts the images are 1280x720 and `K(0,0) > 0`.
- [ ] **Step 4: Run** `colcon test --packages-select maze_perception_cpp --ctest-args -R test_board_pose`. Expected: passes.
- [ ] **Step 5: Commit** `[perception] golden Python outputs for the C++ tracker`

### Task 3: Kalman filter

**Files:**
- Create: `include/maze_perception_cpp/ball_filter.hpp`, `src/ball_filter.cpp`, `test/test_ball_filter.cpp`

**Interfaces:**
- Produces:
  - `struct BallEstimate{double stamp, x, y, vx, vy; std::array<double,4> position_covariance; bool tracking_ok;}`
  - `class BallFilter{explicit BallFilter(const TrackingSettings&); std::optional<BallEstimate> step(double t, std::optional<cv::Vec2d> measurement); void reset();}`
  - Eigen 4x4 inside, with the Joseph-form update and the gate `norm(innov) <= max_jump + 3*sqrt(trace(S)/2)`, exactly as `ball_filter.py`.

- [ ] **Step 1: Write the failing test** `TEST(BallFilter, MatchesPythonSequence)`. It feeds `filter_sequence.yml` step by step and asserts: `returned` matches, and each `est` component is within 1e-9 relative (absolute 1e-12 near zero).
- [ ] **Step 2: Run** `colcon test ... -R test_ball_filter`. Expected: fails.
- [ ] **Step 3: Implement** `BallFilter`.
- [ ] **Step 4: Run.** Expected: passes.
- [ ] **Step 5: Commit** `[perception] C++ ball filter, matches ball_filter.py`

### Task 4: Markers, board pose and geometry

**Files:**
- Create: `include/maze_perception_cpp/{markers,board_pose}.hpp`, `src/{markers,board_pose}.cpp`; extend `test/test_board_pose.cpp`

**Interfaces:**
- Produces:
  - `class MarkerDetector{MarkerDetector(const std::string& dictionary, std::set<int> ids); std::map<int, cv::Matx<double,4,2>> detect(const cv::Mat& rgb_or_gray) const;}`. It drops ids seen twice and uses `CORNER_REFINE_SUBPIX`.
  - `struct Camera{cv::Matx33d K; cv::Mat D; int width, height; bool has_distortion() const;}`
  - `struct BoardPose{cv::Matx33d R; cv::Vec3d t; std::vector<int> marker_ids; double reprojection_px;}`, with:
    - `std::array<double,4> quaternion() const` (x, y, z, w)
    - `cv::Mat board_to_pixel(const cv::Mat& pts_Nx3, const Camera&) const`: hand-written plumb_bob for ≤ 5 coefficients, `cv::projectPoints` otherwise
    - `cv::Mat pixel_to_board(const cv::Mat& px_Nx2, const Camera&, double z = 0) const`
    - `cv::Matx33d plane_homography(const Camera&, double z = 0) const`
  - Free functions:
    - `std::optional<BoardPose> estimate_board_pose(const std::map<int, cv::Matx<double,4,2>>&, const BoardModel&, const Camera&, const PoseSettings&)`: IPPE then `solvePnPRefineLM`, the facing check, and the reprojection gate
    - `cv::Mat rectified_to_board(const cv::Mat&, const RectifiedSettings&)`, `cv::Mat board_to_rectified(...)`
    - `cv::Mat rectify(const cv::Mat& rgb, const BoardPose&, const Camera&, const RectifiedSettings&, double z = 0)`, keeping the last distorted map (pose, camera, settings, z) the way `_MAP_CACHE` does
    - `cv::Mat rectified_coverage(const BoardPose&, const Camera&, const RectifiedSettings&, double z = 0)` (CV_8U 0/1)

- [ ] **Step 1: Write the failing tests:**
  - `TEST(Markers, CornersMatchPython)`: for every case, the same id set as the golden `corners_*`, each corner within 0.05 px.
  - `TEST(BoardPose, MatchesPython)`: `pose_found` matches; t within 0.5 mm; the angle of `R_cppᵀ R_py` ≤ 0.05°; reprojection within 0.05 px. `two_markers` gives `std::nullopt`.
  - `TEST(BoardPose, QuaternionRoundTrip)`: `quaternion()` of the `tilted` pose, converted back to a rotation matrix with the standard quaternion formula, equals R within 1e-9; and it equals the Python `BoardPose.quaternion()` (golden key `quat`, added in Task 2) within 1e-9.
  - `TEST(BoardPose, PixelBoardRoundTrip)`: on `distorted`, `pixel_to_board(board_to_pixel(p), z)` for a 5×5 grid of board points at z = 0.0125 returns p within 1e-6 m.
  - `TEST(BoardPose, RationalModelUsesProjectPoints)`: an 8-coefficient D gives `board_to_pixel` equal to `cv::projectPoints` within 1e-9 px.
- [ ] **Step 2: Run** `-R test_board_pose`. Expected: fails.
- [ ] **Step 3: Implement** `markers.cpp` and `board_pose.cpp` (geometry functions as in the Python docstrings).
- [ ] **Step 4: Run.** Expected: passes. **If `CornersMatchPython` fails because 4.5.4 misses markers or is off by more than 0.05 px, stop and report** the per-case numbers. That decides whether OpenCV 4.10 has to be built for C++, and it is the user's call.
- [ ] **Step 5: Commit** `[perception] C++ markers and board pose, match board_pose.py`

### Task 5: Rectification parity and the ball finder

**Files:**
- Create: `include/maze_perception_cpp/ball.hpp`, `src/ball.cpp`, `test/test_ball.cpp`; extend `test/test_board_pose.cpp`

**Interfaces:**
- Consumes: Task 4's `BoardPose`, `Camera`, `rectify`, `rectified_coverage`, `board_to_rectified`, `rectified_to_board`.
- Produces:
  - `struct WallGrid{cv::Mat cells /*CV_8U 0/1, row 0 = -y*/; cv::Vec2d origin; double resolution;}`
  - `struct BallDetection{double x, y, score; cv::Point2d pixel;}`
  - `RectifiedSettings ball_resolution(const BallSettings&, const RectifiedSettings&)`
  - `cv::Mat floor_outline(const BoardPose&, const Camera&, const BallSettings&, double z)`
  - `cv::Mat wall_mask(const BoardPose&, const Camera&, const WallGrid&, const BallSettings&, const RectifiedSettings&, double z)`
  - `cv::Vec2d shadow_offset(double x, double y, cv::Vec3d nadir, double radius, const RectifiedSettings&)`
  - `std::optional<BallDetection> find_ball(const cv::Mat& rgb, const BallSettings&, const RectifiedSettings&, const cv::Mat& valid, const cv::Mat& floor, const cv::Mat& walls, std::optional<cv::Vec3d> nadir)`. Empty `cv::Mat` stands for Python's `None` arguments.
  - `std::optional<BallDetection> locate_ball(const cv::Mat& image_rgb, const BoardPose&, const Camera&, const BallSettings&, const RectifiedSettings&, const WallGrid* walls)`
  - All constants are copied from `ball.py`: `RING 1.5`, `BALL_PX 14.0`, `SMOOTH 0.5`, `NOISE_MARGIN 2.0`, `SCORE_CORE 0.8`, `SCORE_RING (1.2, 1.7)`, `MIN_DISC_SUPPORT 0.8`, `MIN_RING_SUPPORT 0.2`, `SHADOW_MIN_K 0.4`, `NEAR_PX 4`, `LIGHTNESS_MIN 0.6`, `WALL_LEVELS 5`.

Details that are easy to get wrong when porting from numpy (each one is pinned by the golden tests):
- `_floor_model` samples every `max(1, n // 5000)`-th area pixel in row-major order. Its medians are numpy's: the **mean of the two middle values** for an even count.
- `_to_lin` uses `pow(clip(x, 0, 1), 2.2)` in float32. The Lab conversion takes float32 RGB in 0..1.
- Filters use `BORDER_CONSTANT` (0). `boxFilter` uses `normalize=false`. The half-resolution `resize` uses `INTER_AREA` for the image and `INTER_NEAREST` for masks, at size `(w/2, h/2)` with integer division.
- `fillConvexPoly` takes `shift=4` points rounded from ×16. `erode` uses the disc kernels with `BORDER_CONSTANT` 0 where Python passes it.
- The coarse `argmax` returns the first maximum in row-major order (numpy's). Use `cv::minMaxLoc` only if it is first-in-row-major for ties; otherwise scan.

- [ ] **Step 1: Write the failing tests:**
  - `TEST(Rectify, MatchesPython)`: for each case with a pose, `rectify(image, py_pose, cam, ball_resolution(...), radius)` against `rect_<name>.png`: mean |diff| ≤ 0.5, max ≤ 3. `rectified_coverage` against `cov_<name>.png`: ≤ 0.5 % of pixels differ.
  - `TEST(Ball, WallMaskMatchesPython)`: `wall_mask` against `wall_<name>.png`, ≤ 0.5 % of pixels differ. `floor_outline` within 1e-9 m.
  - `TEST(Ball, FindBallMatchesPython)`: `find_ball` on the **golden** rectified image, coverage, outline and wall mask (Python's, so only the finder is tested). Found/not found matches; x, y within 0.2 mm; score within 0.02.
  - `TEST(Ball, LocateBallMatchesPython)`: the full `locate_ball` with the Python pose, under the same tolerances.
  - `TEST(Ball, ShadowOffset)`: `shadow_offset(0.1, 0, {0, 0, 1.0}, 0.0125, settings with px_per_m 1120)` equals (-1.4, 0) within 1e-12.
- [ ] **Step 2: Run** `-R "test_ball|test_board_pose"`. Expected: the new tests fail.
- [ ] **Step 3: Implement** `ball.cpp`, a port of `ball.py` function by function, keeping the docstrings as comments.
- [ ] **Step 4: Run.** Expected: everything passes.
- [ ] **Step 5: Add `TEST(Ball, LocateBallTime)`**: the median over 50 runs of `locate_ball` on `distorted` is ≤ 6 ms in Release (it prints the time). Run it. Expected: passes. If it fails, profile with `perf` before changing any algorithm.
- [ ] **Step 6: Commit** `[perception] C++ ball finder, matches ball.py`

### Task 6: The ROS component

**Files:**
- Create: `src/ball_tracker_node.cpp`, `include/maze_perception_cpp/image.hpp`, `src/image.cpp`, `test/test_node.cpp`; modify `CMakeLists.txt` (`rclcpp_components_register_node(... PLUGIN "maze_perception_cpp::BallTracker" EXECUTABLE ball_tracker_cpp)`)

**Interfaces:**
- Consumes: everything from Tasks 1, 3, 4 and 5.
- Produces:
  - Component `maze_perception_cpp::BallTracker(const rclcpp::NodeOptions&)` and executable `ball_tracker_cpp`, with the parameters, topics and QoS from Global Constraints.
  - The image callback takes `sensor_msgs::msg::Image::ConstSharedPtr`, so intra-process delivery does not copy again.
  - `cv::Mat image_to_rgb(const sensor_msgs::msg::Image&)` throws `std::invalid_argument` on an unsupported encoding.
  - Every 10 s it logs the same two lines as the Python node: frames/s, board found %, ms per frame; then ball tracked %, capture-to-publish median and worst ms.

- [ ] **Step 1: Write the failing tests**, in process on `ROS_DOMAIN_ID=80`, `ROS_LOCALHOST_ONLY=1`, with a `SingleThreadedExecutor` holding the component and a test node:
  - `TEST(Node, ImageToRgbEncodings)`: rgb8 with padded step, bgr8, bgra8 and mono8 decode to the expected pixels; `yuv422` throws.
  - `TEST(Node, PublishesPoseAndBallState)`: publish the `level` case's camera_info and image (stamp 12.5 s) and an L1 `MazeMap` built from the golden walls. Within 5 s, expect:
    - `/perception/board_pose` with the stamp equal and position within 0.5 mm of the golden t
    - `/ball/state` with the stamp equal, `frame_id == "maze_board"`, `tracking_ok == true`, and x, y within 0.2 mm of the golden ball
  - `TEST(Node, MapArrivesLate)`: an image before any `/maze/map` gives `/ball/state` with `tracking_ok == false`. After the map and a newer image, `tracking_ok == true`.
  - `TEST(Node, OlderFrameSkipped)`: images stamped 2.0 s then 1.0 s give exactly one `/ball/state`.
  - `TEST(Node, NoCameraInfoNoOutput)`: an image without camera_info publishes nothing within 1 s.
- [ ] **Step 2: Run** `-R test_node`. Expected: fails.
- [ ] **Step 3: Implement** the component, following `board_node.py` + `ball_node.py`: TF broadcaster, `rectified_rate` throttle on the steady clock, and the `ball_radius` override. Use the node clock (not wall time) for the latency stat, as Python does.
- [ ] **Step 4: Run** the whole `maze_perception_cpp` test suite. Expected: everything passes.
- [ ] **Step 5: Commit** `[perception] ball_tracker C++ component`

### Task 7: Launch, lab setup and docs

**Files:**
- Modify:
  - `src/maze_perception/launch/real.launch.py`
  - `src/maze_perception/launch/perception.launch.py`
  - `src/maze_perception/scripts/preflight.sh`
  - `docker/lab_ros2_setup.sh`, `docker/Containerfile`
  - `docs/perception_lab.md`, `PERCEPTION_COMMANDS.md`
  - `src/maze_perception/package.xml` (exec_depend `maze_perception_cpp`, `rclcpp_components`)

**Interfaces:**
- `real.launch.py`:
  - Starts one `ComposableNodeContainer` named `perception_container` (`component_container`).
  - Loads `usb_cam::UsbCamNode` (namespace `camera`, name `c922`, same params as `camera.launch.py`) and `maze_perception_cpp::BallTracker` (`use_sim_time` false, `ball_radius`, `config`, `rectified_rate`), both with `extra_arguments=[{"use_intra_process_comms": True}]`.
  - Keeps `maze_cad_map` as its own process.
  - Adds arg `tracker` (default `cpp`): `py` falls back to today's separate-process layout.
- `perception.launch.py` gets the same `tracker:=cpp|py` argument, default `cpp`, running the `ball_tracker_cpp` executable. The sim uses this file with `use_sim_time:=true`.

- [ ] **Step 1: Write the failing launch test** `src/maze_perception/test/test_launch_args.py` (pytest, no ROS graph). It imports both launch files' `generate_launch_description()` and asserts that `real.launch.py` has a `ComposableNodeContainer` whose descriptions name `usb_cam::UsbCamNode` and `maze_perception_cpp::BallTracker`, and that both files declare `tracker` with default `cpp`.
- [ ] **Step 2: Run** `python3 -m pytest src/maze_perception/test/test_launch_args.py -q`. Expected: fails.
- [ ] **Step 3: Implement** the launch changes. Add `libopencv-contrib-dev` to both docker files' apt lists. Add a preflight check: `FAIL` without `/usr/include/opencv4/opencv2/aruco.hpp`, and `FAIL` if `ros2 pkg prefix maze_perception_cpp` fails. In the docs, replace the `ball_tracker` lines with the container, add `tracker:=py` as the fallback, and note that p6_check is unchanged.
- [ ] **Step 4: Run** Step 2's command, then `colcon build --packages-up-to maze_perception maze_perception_cpp` and `colcon test --packages-select maze_perception maze_perception_cpp`. Expected: everything passes, and Python test counts are unchanged except for the new launch test.
- [ ] **Step 5: Commit** `[perception] real.launch: usb_cam and the C++ tracker in one container`

### Task 8: Measured on the real camera and in the sim

**Files:**
- Modify: `docs/perception_lab.md` (a short "Measured" note with the numbers)

- [ ] **Step 1: Home camera, nothing on the board.** Run:
  ```bash
  ros2 launch maze_perception real.launch.py video_device:=/dev/video0
  ```
  Light the scene so the C922 is above its brightness threshold, then run `c922_setup.sh` with the values from `c922-sweep` (or skip it and leave auto exposure). Next, `ros2 run maze_perception p6_check stream --seconds 30`. Pass: `camera` ≥ 55 fps, and the tracker's own log ≥ 55 frames/s at ≤ 6 ms per frame. Board found will be 0 % without the board, which is expected. Record the capture-to-publish median.
- [ ] **Step 2: Same with `tracker:=py`.** Record the numbers next to Step 1's, as the before/after.
- [ ] **Step 3: Sim parity.** Start the sim, then run `perception.launch.py tracker:=cpp` and `tracker:=py` one after the other on the same sim scenario. Record `/ball/state` with `/sim/ball/pose` and `/sim/board/pose`, and summarize each with `replay_bag`'s truth comparison (or a short script using `replay.Truth`). Pass: the C++ median error is within 0.2 mm of Python's, and tracking_ok % is within 1 point.
- [ ] **Step 4: Write the numbers** into `docs/perception_lab.md`.
- [ ] **Step 5: Commit** `[perception] C++ tracker: measured rate and sim parity`

---

**Execution note:** branch `feat/cpp-ball-tracker` is off `origin/test/0924`. The `c922-sweep` branch also edits `docs/perception_lab.md` and `PERCEPTION_COMMANDS.md`, so rebase onto it before Task 7 if it has merged by then.
