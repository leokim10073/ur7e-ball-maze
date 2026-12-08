# Real-robot test plan (UR7e + C922)

The lab procedure for moving the sim pipeline to the real robot. It replaces the checklist in #32 with exact commands, and covers #47 (tilt_control on the UR7e), #45 (the C922), #7 / #41 (system ID), #46 (forward prediction) and #4 (the board and the grip). Results go to #49 (controller comparison) and #48 (robot video).

**Rule:** the stages go bottom-up. A stage starts only when the one before it passed. When a number fails, stop, write it down, and fix it before going on; don't "try the full chain anyway".

**Every stage measures something the sim or the controllers assume.** The table in [What the sim assumes](#what-the-sim-assumes) lists each value, where it lives in the repo and which stage measures it. Fill in [the results sheet](#results-sheet) as you go.

---

## Tools

Everything runs inside `maze-sim` (or the lab machine's ROS 2 Humble), from the repo root, after `colcon build --symlink-install && source install/setup.bash`.

| Tool | What it does |
|---|---|
| `ros2 launch maze_bringup full_chain.launch.py` | the whole chain in one launch: `sim:=true\|false`, `controller:=pid\|lqr\|mpc\|none` |
| `ros2 run maze_bringup tilt_probe` | open-loop tilt profiles (step, sine, hold, level) on `/board/tilt_cmd`; prints step response, dead time and lag fits, ArUco-vs-FK tilt, ball acceleration, joint velocity tracking |
| `ros2 run maze_bringup run_report` | one ball run: success, time, cross-track error, replans, wall contacts, max tilt, latency, frame gaps (started by `full_chain.launch.py`) |
| `ros2 run maze_bringup batch_summary <folders> [sheet.csv]` | collects `summary.yaml` files (sim batches and robot runs) and hand-filled rows into one table per controller: `runs.csv`, `summary.md`, `comparison.png` (#8, #49) |
| `ros2 run maze_bringup batch_sim` | sim only: N runs per controller with `/sim/reset` between them, for the sim side of the same table |
| `ros2 run maze_perception p6_check stream\|spots` | camera frame rate, gaps, latency, tracking; ball position at five corners (#45) |
| `ros2 run maze_perception record.sh <name>` | a bag of the camera, perception and arm topics, for `replay_bag` and system ID at home |

`tilt_probe` and `run_report` write to `runs/<time>_<label>/` (`summary.yaml` + CSVs, git-ignored). Copy that folder off the lab machine at the end of the session.

`full_chain.launch.py` starts things in order and waits between steps:

1. `sim:=true`: the sim and its start-up reset. `sim:=false`: the C922 only. **The UR driver is not in the launch**; it is started by hand first (stage 1).
2. Perception (`ball_tracker` + `maze_cad_map`) and `tilt_control`. `tilt_control` checks the home pose and switches to `forward_velocity_controller` itself.
3. Once `forward_velocity_controller` is active: the planner, the ball controller and `run_report` (skipped with `controller:=none`).

---

## Roles and safety (read before every session)

- **Two people at least.** One holds the teach pendant with a hand on the e-stop the whole time the arm is under ROS control, and does nothing else. The other runs the commands. Swap roles only with the arm stopped.
- **Before any ROS motion**, the pendant person checks: the arm is at the home pose, nothing in the workspace, the speed slider at the value the stage says, the External Control program running.
- **Limits that are already in the code** (don't change them at the lab):
  - `tilt_control`: tilt ≤ 0.087 rad (5°) and ≤ 0.5 rad/s per axis, board center held at home, twist ≤ 0.1 m/s / 1.0 rad/s, joint speed ≤ π rad/s and 20 rad/s². It refuses to start if the board is > 5 mm or 1° from `home_joints`.
  - `tilt_control` watchdog: zero joint velocities if no `/board/tilt_cmd` for 0.2 s or the joint states are > 20 ms old. It holds the arm (zero velocities) while the speed scaling is below 100%.
  - Ball controllers: tilt ≤ 0.08 rad (4.6°), ≤ 0.3 rad/s; level the board after 0.2 s without a good `/ball/state`; stop the run after 2 s.
  - `tilt_probe` refuses amplitudes over ±5°.
- **The velocity controller keeps the last command if `tilt_control` dies** (it has no timeout of its own). If `tilt_control` crashes while the arm moves: e-stop, don't Ctrl-C other nodes first.
- **Stop right away (e-stop or protective stop) if:**
  - any motion we did not command, or a protective stop;
  - the board center moves > 10 mm, or the board tilts > 5°;
  - ArUco tilt and `/board/tilt_state` differ by > 1° (the board is slipping in the gripper);
  - the gripper opens or the board knocks against anything;
  - camera drop-outs make the controller stop runs again and again (stage 5).
- **Ending a stage:** Ctrl-C the ball controller first (the board levels), then `tilt_control`, then switch the driver back to `scaled_joint_trajectory_controller` (or stop the External Control program on the pendant).

---

## Stage 0: before the lab (no robot)

| # | Check | Pass |
|---|---|---|
| 0.1 | #30 (A1 tilt control) and #31 (pid watchdog) are on `main`; this branch is merged | `git log` shows them |
| 0.2 | The full chain runs in the sim for all three controllers (see [Sim reference](#sim-reference)) | goal reached on L1 |
| 0.3 | Ball measured: diameter with calipers at 3 orientations, mass on a 0.1 g scale. Write both in #19 | diameter 25.0 ± 0.3 mm; if not, set `ball_radius` (perception, planner, launch) and `ball.radius` in `sim.yaml` |
| 0.4 | Full L1 board printed, ArUco stickers on, goal ring on (#4) | board flat to < 1 mm over 300 mm (straight edge) |
| 0.5 | Grip test at the bench: board in the Hand-E, tilted ±5° by hand on the closed gripper | no slip, no wobble |
| 0.6 | `tilt_control_real.yaml` prepared: a copy of `src/maze_arm_control/config/tilt_control.yaml` with `topics.speed_scaling: /speed_scaling_state_broadcaster/speed_scaling`. `home_joints` is filled in at stage 1 | file exists |
| 0.7 | The lab driver's controller config has `forward_velocity_controller` (ur_robot_driver's default `ur_controllers.yaml` does) | `ros2 control list_controllers` lists it at stage 1 |
| 0.8 | `casadi` installed on the lab machine (`python3 -c "import casadi"`), for the MPC | imports |
| 0.9 | Camera calibrated (`docs/perception_lab.md` §3): `config/c922_calibration.yaml`, the launch default, at FOCUS=10 | done 2026-12-03, RMS 0.70 px (defocus on close samples); 2.5 is the check |
| 0.10 | Book ~3 h of UR7e time. Pick a `ROS_DOMAIN_ID` no one else in the lab uses and export it in every terminal | |

---

## Stage 1: arm and tilt_control, no ball (#47)

Speed slider at **30%** for 1.1–1.3, then **100%** (tilt_control holds the arm below 100%: scaled velocities move the pivot).

**1.1 Driver up.** Start the UR driver as the lab does (for example `ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur7e robot_ip:=<ip> launch_rviz:=false`), start External Control on the pendant.

```bash
ros2 control list_controllers          # forward_velocity_controller present (inactive)
ros2 topic hz /joint_states            # 500 Hz
ros2 topic echo --once /speed_scaling_state_broadcaster/speed_scaling
```
Pass: `/joint_states` at 500 Hz ± 1%, `forward_velocity_controller` listed. Record: joint state rate, driver version.

**1.2 Home pose.** With the pendant, move the arm so the gripper holds the board level at the planned spot under the camera (spirit level on the board: bubble centered both ways). Then:
```bash
ros2 topic echo --once /joint_states   # copy the 6 positions (order: shoulder_pan .. wrist_3)
```
Put them in `tilt_control_real.yaml` as `home_joints`, and save the pose on the pendant as a waypoint (`maze_home`), so every later stage starts from exactly there. Record: the six values, the spirit-level reading.

**1.3 tilt_control starts.** Gripper closed on the board.
```bash
ros2 launch maze_arm_control tilt_control.launch.py use_sim_time:=false params_file:=$PWD/tilt_control_real.yaml
```
Pass: logs `at home (... mm, ... deg off)`, then `running: 'forward_velocity_controller' active`. The arm does not move. `ros2 topic echo /board/tilt_state` reads 0° ± 0.2° on both axes.
If it refuses (`refusing to run: ...`): it says why (home check, controller switch). Don't loosen `home_tolerance`; fix the pose.

**1.4 Watchdog.** In a second terminal, publish a small tilt, then stop it:
```bash
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.017, tilt_y: 0.0}"   # 1°; Ctrl-C after 2 s
```
Pass: the arm stops within 0.25 s of Ctrl-C (log: watchdog warning), board stays at ~1°. Then Ctrl-C `tilt_control` while it holds: joint velocities go to 0 (`ros2 topic echo /forward_velocity_controller/commands` shows zeros). Restart it (it starts from the measured tilt; if it refuses because the board is 1° off home, level it with the pendant first).

**1.5 Speed scaling.** Lower the slider to 90% while `tilt_control` runs and a 1° command is published. Pass: the arm holds (log says speed scaling), and follows again at 100%.

**1.6 Steps.** `tilt_control` running, no ball controller. For each axis:
```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=step -p axis:=x -p amplitude_deg:=1.0
ros2 run maze_bringup tilt_probe --ros-args -p mode:=step -p axis:=x -p amplitude_deg:=3.0
ros2 run maze_bringup tilt_probe --ros-args -p mode:=step -p axis:=x -p amplitude_deg:=5.0
# same with axis:=y
```
Each run: 0 → +A → 0 → −A → 0, 2 s each, then level. Read `step_up`, `step_down`, `step_neg`, `fit`, `max_cross_axis_deg`, `joint_velocity` in the printout.

Pass, every step:
- settles to within 0.2° (`settling_s`) in < 0.5 s,
- `overshoot_pct` < 10,
- `final_error_deg` < 0.2,
- `max_cross_axis_deg` < 0.3 (the other axis stays put),
- board center moves < 5 mm (watch a ruler against the board edge, or the ArUco position in `/perception/board_pose` once stage 2 runs).

Record per step: `dead_time_s`, `rise_10_90_s`, `overshoot_pct`, `settling_s`; per run: `fit.tau_s`, `fit.delay_s`, `fit.fit_rms_deg`; per joint: `joint_velocity.<joint>.error_rms` and `lag_ms`. **These are the arm half of the model in `lqr.yaml` / `mpc.yaml` (`model.tau`, `model.delay`) and the sim's arm response (#7).**

Pass for joint velocity tracking: every joint's `lag_ms` < 20 and `error_rms` < 10% of its `cmd_peak`. More lag than that means the driver or the network adds delay; write it down, it adds to the dead time.

**1.7 Sine.** Both axes:
```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=x -p amplitude_deg:=3.0 -p freq:=0.5
ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=x -p amplitude_deg:=3.0 -p freq:=2.0
```
Pass at 0.5 Hz: `tracking.error_max_deg` ≤ 0.5. Record at both frequencies: `lag_state_behind_cmd_ms`, `tracking.error_rms_deg`, `fit`.

**1.8 Full speed.** Slider to 100% (if it wasn't), repeat the 5° step on both axes. Same pass numbers.

Sim reference for 1.6–1.7 (README, arm control): 5° steps settle to 0.015° with 0.05° overshoot; a 3° 0.5 Hz sine within 0.24°; center < 0.5 mm.

---

## Stage 2: camera and perception, ball by hand (#45)

Follow `docs/perception_lab.md` §1–5 (preflight, focus and exposure lock, calibration, `real.launch.py`, the #45 checks). In short:

```bash
ros2 launch maze_perception real.launch.py video_device:=<dev> ball_radius:=<measured r>
ros2 run maze_perception c922_setup.sh <dev>
ros2 run maze_perception record.sh p6                         # bag, third terminal
ros2 run maze_perception p6_check stream --seconds 120        # ball rolled by hand
ros2 run maze_perception p6_check stream --seconds 30         # no ball
ros2 run maze_perception p6_check spots
```

| # | Check | Pass | Record |
|---|---|---|---|
| 2.1 | Frame rate and gaps over 2 min | ≥ 55 fps, 0 gaps > 0.2 s | fps, median gap, max gap, number of gaps > 50 ms |
| 2.2 | `/ball/state` capture-to-receive latency (stamp vs receive) | median ≤ 50 ms | median, p95, max |
| 2.3 | Ball rolled by hand | `tracking_ok` ≥ 98% | % |
| 2.4 | No ball, 30 s | `tracking_ok` 0% | where any false detection was |
| 2.5 | Ball at five corners | each within 3 mm | the five errors |
| 2.6 | Per-frame noise: ball still in a corner for 10 s, `ros2 topic echo /ball/state` → CSV | std of x, y < 0.5 mm | std x, y (mm); speed noise (mm/s) |

2.6 sets the filter's measurement noise and `accel_noise` (README, P4); the sim's camera noise should match it.

**2.7 Camera on the moving board.** Start the arm again (stage 1 setup) next to `real.launch.py`, no ball:
```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=x -p amplitude_deg:=3.0 -p freq:=0.5
ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=y -p amplitude_deg:=3.0 -p freq:=0.5
```
Now the probe also reads `/perception/board_pose`. Record `lag_aruco_behind_state_ms` and `board_pose_rate_hz`.

`/board/tilt_state` is stamped with the joint states; `/perception/board_pose` with the image's stamp. If the image stamp were the true capture time, the lag would be ~0. **Whatever lag shows up is camera latency hidden from the stamps** (exposure, USB, MJPEG decode before stamping). Total camera dead time = this lag + the 2.2 latency.

Pass: `lag_aruco_behind_state_ms` + 2.2 median ≤ 50 ms (#45's total latency). If it is more, it is not a fail by itself; it goes into `model.delay` (stage 4), and the controllers must be checked offline at that delay before stage 5.

**2.8 Grip check (#4, #47).** Board level, then 5 min of motion, then level again:
```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=level -p duration:=30.0      # before
for i in 1 2 3 4 5; do
  ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=x -p amplitude_deg:=4.0 -p freq:=0.5 -p duration:=30.0
  ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=y -p amplitude_deg:=4.0 -p freq:=0.5 -p duration:=30.0
done
ros2 run maze_bringup tilt_probe --ros-args -p mode:=level -p duration:=30.0      # after
```
Each probe takes the ArUco orientation at its own start as zero, and `tilt_state` is relative to `home_joints`, so the two start apart by `aruco_minus_state_deg.start_offset` (how far the board was from home; in the sim ~0.6°, from the arm drooping when the velocity controller takes over). `drift_max_abs` is the change from that offset during the run.
Pass: `drift_max_abs` < 0.5° in every run (it includes the camera lag: 4° at 0.5 Hz with 20 ms of lag adds ~0.25°), and the `start_offset` of the two `level` runs differs < 0.5°. More means the board slips in the gripper, which `tilt_control` can't see. **Stop if > 1°.**

---

## Stage 3: the ball, open loop (#7, #41)

`tilt_control` + perception running, no ball controller: `ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=none tilt_params:=$PWD/tilt_control_real.yaml video_device:=<dev> ball_radius:=<r>`. Ball at the start cell, held by hand until the probe starts; hand away after its first second (it holds level for 1 s first).

**3.1 Sign check (Contract 4).**
```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=hold -p axis:=x -p amplitude_deg:=2.0 -p duration:=0.5
ros2 run maze_bringup tilt_probe --ros-args -p mode:=hold -p axis:=y -p amplitude_deg:=2.0 -p duration:=0.5
```
Pass: `ball.moved_mm` > 0 for both (+`tilt_x` rolls toward +x, +`tilt_y` toward +y). In the sim it rolls 11–13 mm. **If a sign is wrong, stop:** a flipped axis makes every controller diverge.

**3.2 Rolling model and stiction.** Put the ball where it has a free straight of ≥ 10 cm in the probed direction (`p6_spots.png` from stage 2 shows the maze). For each axis and both signs (a negative `amplitude_deg` rolls the ball toward −x / −y), tilts:

| tilt | 0.25° | 0.5° | 1° | 2° | 3° |
|---|---|---|---|---|---|
| duration | 2.0 s | 1.5 s | 1.0 s | 0.6 s | 0.5 s |

```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=hold -p axis:=x -p amplitude_deg:=1.0 -p duration:=1.0
```
Record per run: `ball.accel_m_s2`, `ball.model_ratio` (1.0 = `a = 5/7 g sin θ`), `moved_mm`. Three repeats each.

Results:
- **Smallest tilt that starts the ball** (stiction on the printed floor): the first tilt with `moved_mm` > 2 mm.
- **`model_ratio`** vs tilt: ≈ 1 at large tilts means the 5/7 model holds; less means rolling loss. Fit `a = k·(5/7)g·sin θ − c·v` from `ball.csv` (v from the filter) for `model.c` in the controllers' configs and the sim's rolling friction (`sim.yaml` `ball.friction`).
- Rolling should be smooth: look at `ball.csv` `vx` for jumps (a ball catching on print lines).

**3.3 Bag for system ID at home.** `record.sh sysid` during a 3° 0.5 Hz sine with the ball rolling free (catch it before a wall). This feeds #7's fit of the full model (arm lag + delay + ball), offline.

---

## Stage 4: update the model, check offline (no robot, ~20 min at the lab or that evening)

From stages 1–3 (fill in [What the sim assumes](#what-the-sim-assumes)):

- Total dead time `d` = arm `fit.delay_s` (1.6, median over runs) + camera dead time (2.7 lag + 2.2 median latency) + ~8 ms for one 60 Hz control period.
- Arm lag `tau` = `fit.tau_s` (1.6, 1° and 3° steps; the 5° ones are rate limited).
- Rolling loss `c` from 3.2.

Then:
1. Put `d`, `tau`, `c` in `src/maze_control/config/ball_sim.yaml` (`delay`, `tau`, `c`) and run the offline comparison:
   ```bash
   cd src/maze_control && python3 scripts/compare/compare_controllers.py --runs 50 --jobs 4
   ```
   Its delay sweep runs 30–110 ms. Check the measured `d` is inside the range where each controller stays in the corridor.
2. Put `d` and `tau` in `lqr.yaml` and `mpc.yaml` (`model.delay`, `model.tau`).
3. **MPC `r_du` (PR #59):** with `r_du` > 0 the MPC diverged offline at 110 ms of true delay (`r_du` 0 does not). If `d` > 90 ms, run the delay sweep with the `r_du` you plan to use, and use `r_du` 0 on the robot if it diverges at `d` + 20 ms.
4. **Forward prediction (#46):** if the camera dead time is > 30 ms, PID has no predictor (LQR and MPC do). Expect PID to overshoot in U-turns; note it, don't fix it at the lab.
5. Update the sim (#7, #41): camera latency and frame gaps, arm `tau`/`delay`, ball mass and radius, rolling friction. Rerun [Sim reference](#sim-reference) after, so the sim and robot numbers compare.

---

## Stage 5: closed loop, one controller at a time

Pendant person ready, speed slider 100%. Start with PID (fewest assumptions), then LQR, then MPC.

**5.1 Straight first.** Place the ball in a long straight corridor near the start (stage 3 picture). Run the full chain; Ctrl-C the controller if the ball goes the wrong way.

```bash
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=pid \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=<dev> \
    ball_radius:=<r> label:=robot_pid_L1
```
Pass: the ball follows the path; `/board/tilt_cmd` stays < 4.6° (it can't go over); no `status: stopped` from camera drop-outs.

**5.2 Full L1, 10 runs per controller.** For each run: ball in the start cell, start the launch (or, with it running, put the ball back at the start: the planner replans, and restart `run_report` in a second terminal: `ros2 run maze_bringup run_report --ros-args -p label:=robot_pid_L1_<n> -p platform:=robot -p controller:=pid -p controller_config:=pid.yaml -p run:=<n> -p out_dir:=runs/robot_<date>/pid`). `full_chain.launch.py` sets `platform`, `controller` and `controller_config` itself; `run` and `notes` (`-p notes:="stuck at corner 2"`) are by hand. A run ends at the goal or after 60 s (`run_report` `timeout`). Record every run in [the results sheet](#results-sheet), also failures (where, why).

Pass for the demo (#49): ≥ 7 / 10 for at least one controller.

At the end of the session, one table for sim and robot (#8): `ros2 run maze_bringup batch_summary runs/robot_<date> runs/batch_L1 --out results/c3`. A run that has no `run_report` folder (crashed, not started) goes into a CSV with the `runs.csv` columns (`platform,level,controller,controller_config,run,success,time_to_goal_s,wall_hits,notes`, the rest may stay empty) passed as one more input. On the robot, `wall_hits` comes from `/ball/state` (perception); the sim's `wall_hits_truth` (true ball pose) has no robot counterpart, so compare robot against the sim's `wall_hits` column.

What to look at during a run: the controller's `status:` lines (`timeout` = camera gap; `stopped` = lost for 2 s), the planner's `plan N` lines (replans), and whether the board center stays put.

**5.3 Video (#48).** One good run per controller, filmed from the side with the arm and the board in view, plus a screen recording of `rqt_image_view /perception/board_image`.

**5.4 Bags.** `record.sh robot_<ctrl>` during at least 3 runs per controller; they replay offline and feed the #8 harness.

If a controller overshoots U-turns: lower `v_ref` / `v_turn` (LQR, MPC) or the PID gains, one change per run, and write each change into the results sheet. Don't tune more than ~30 min per controller at the lab; take the bags home.

---

## What the sim assumes

| Quantity | Assumed now (where) | Measured in | Measured value |
|---|---|---|---|
| Arm tilt lag `tau` | sim ~10 ms (identified on the MuJoCo chain); robot default 80 ms (`lqr.yaml`, `mpc.yaml`, `ball_sim.yaml`) | 1.6, 1.7 | 10 ms small-signal (sine, 2026-12-06 tilt_control); steps 20–40 ms at 1–3° (accel limit) |
| Arm dead time | sim ~20 ms; robot default 50 ms total (`model.delay`) | 1.6 | arm ~1 ms + first-order hold ~15 ms at 60 Hz; total `d` 60 ms (stage 4) |
| Joint velocity tracking lag | sim: none (MuJoCo velocity actuators) | 1.6 `joint_velocity` | |
| Camera frame rate | sim 62.5 fps nominal, ~46 fps with stalls (#43); `/ball/state` 22–28 Hz | 2.1 | |
| Camera frame gaps | sim: 0.2–0.5 s stalls a few times / 10 s (#43) | 2.1 | |
| `/ball/state` latency (stamp → receive) | sim: 8 ms capture-to-publish, 20–24 ms median at a subscriber | 2.2 | |
| Hidden camera latency (before the stamp) | sim: 0 | 2.7 | 10–18 ms (x 10–16, y 18; board pose every 16 ms, so coarse); total dead time 33–41 ms (2026-12-06) |
| Ball position noise | sim 0.5–0.8 mm rms | 2.6 | |
| Board tilt vs `/board/tilt_state` | sim: weld, < 0.2° flex | 2.8 | 2.8 not run (2026-12-06). From the 2.7 sines: mean −0.06 to +0.32°, single frames up to 1.1–2.4° (likely bad pose fits, not checked) |
| Ball diameter | 25.0 mm (`sim.yaml`, `planner.yaml`, `perception.yaml`) | 0.3 | |
| Ball mass | 0.064 kg "steel" (`sim.yaml`); the real ball is glass, ~20 g (#19) | 0.3 | |
| Rolling model `a = 5/7 g sin θ` | all controllers, sim | 3.2 `model_ratio` | k ≈ 1.0 both axes (3.3 bags, stage 4); y holds 0.44–0.62 were a slope and near-stiction area, not general |
| Rolling loss `c` | 0.3 /s (`ball_sim.yaml`), ~1 /s in the sim | 3.2 | Coulomb-like 0.085 m/s² (~0.7°) both axes; viscous c not determined (stage 4) |
| Stiction (smallest tilt that starts the ball) | sim: none | 3.2 | 1–2.5° by spot; floor not flat (local slopes 0.5–1.3°) |
| Home pose | `sim.yaml` `initial_joints` | 1.2 | |

---

## Sim reference

The same launch in the MuJoCo sim (`maze-sim`, headless, L1, Hand-E, Ø25 ball, perception from the sim camera, not ground truth). Rerun after any change, so the robot numbers have a baseline:

```bash
ros2 launch maze_bringup full_chain.launch.py controller:=pid viewer:=false exit_after_run:=true
ros2 launch maze_bringup full_chain.launch.py controller:=lqr viewer:=false exit_after_run:=true
ros2 launch maze_bringup full_chain.launch.py controller:=mpc viewer:=false exit_after_run:=true   # casadi
```

Measured 2026-11-30 (3 runs each, sim real-time factor 1.00). Configs: `pid.yaml`, `lqr_sim.yaml` (the old sim-only LQR tuning, since removed: the sim now runs `lqr.yaml`), and `mpc.yaml` as on main 4620a94 (`r_du` 2e4, PR #59). The 50-run comparison is in [c3_results.md](c3_results.md):

| | PID | LQR (`lqr_sim.yaml`) | MPC (`r_du` 2e4) |
|---|---|---|---|
| Goal reached | 3 / 3 | 3 / 3 | 3 / 3 |
| Time to goal (s) | 7.7 / 8.8 / 7.8 | 9.5 / 9.5 / 11.5 | 10.2 / 9.2 / 8.5 |
| Replans | 1 / 2 / 2 | 6 / 4 / 8 | 6 / 5 / 4 |
| Cross-track mean (mm) | 1.5–2.2 | 5.2–7.8 | 7.4–8.8 |
| Cross-track max (mm) | 6.9–8.0 | 30–57 | 30–44 |
| Wall contacts (ball within 0.5 mm of a CAD wall) | 0–2 | 6–7 | 3–7 |
| Max tilt command (°) | 3.4–4.0 | 4.58 (the limit) | 4.58 (the limit) |
| `/ball/state` rate (Hz) | 22–28 | 23–26 | 22–26 |
| Gaps > 0.2 s per run (max gap) | 0–2 (0.27 s) | 0–3 (0.27 s) | 1–2 (0.43 s) |
| `/ball/state` latency median / p95 (ms) | 20–24 / 76–82 | 22–24 / 69–77 | 20 / 66–72 |

How to read it:
- **Cross-track error** is measured against the newest route. The max for LQR and MPC comes right after replans, when the ball is far from the new route's start; the mean is the better number. Wall contacts are judged on the perceived ball position, which is ~1 mm off near walls (README, P3/P4), so a contact may be a near miss.
- **LQR and MPC sit at the tilt limit**, hit walls and replan more than PID, and are not faster on L1 here. This is the sim behaviour of #58 / #61, not new.
- **Time to goal** runs from the capture stamp of the run's first ball state. The planner stamps its first route 0 when it plans before its first `/clock`, so route stamps are not used.
- **Spread:** extra runs recorded for the #29 video took 8.3 s (MPC), 9.9 s (LQR), 7.8 s (PID), and one PID run got stuck after a replan (no goal in 60 s). Treat 3 runs as a smoke test, not a comparison (#8).
- **The MPC fell back 11–23 times per run** (solve over the 12 ms budget or not converged, `mpc: fallback` in the log) with perception and the sim on the same machine. Check its solve time on the lab machine. With `r_du` 0 (before PR #59) the same 3 runs took 9.1 / 9.3 / 8.2 s with 7–8 replans, 7–8 wall contacts and 20–38 fallbacks.
- **`/ball/state` comes at 22–28 Hz, not 60**: the sim camera publishes ~46 Hz with 0.2–0.45 s stalls (#43), and `ball_tracker` takes 17–20 ms a frame next to the sim. The controllers level the board during each gap > 0.2 s (`status: timeout` in the log). The real C922 must do better (2.1).

`tilt_probe` in the sim (`controller:=none`): 3° steps on x: dead time 35 ms, rise 10–90% 93 ms, overshoot 1%, settling to 0.2° in 0.15 s, fit `tau` 40 ms + `delay` 55 ms (the step fit includes `tilt_control`'s rate and acceleration limits). 3° 0.5 Hz sine on y: error max 0.25°, lag 22 ms. ArUco tilt lags `/board/tilt_state` by 2 ms and drifts < 0.25° from it. Joint velocity lag 4–6 ms on the moving joints. A 2° hold moves the ball 17 mm in 0.5 s at 0.78 × `5/7 g sin θ`.

---

## Results sheet

Copy into #32 (or a lab notes file) and fill in at the lab. Keep the `runs/` folders and bags with the date.

**Session:** date ______ · people (pendant / commands) ______ · `ROS_DOMAIN_ID` ____ · commit ______ · ball Ø ____ mm, ____ g

### Stage 1: arm

**Lab 2026-12-05** · `ROS_DOMAIN_ID` 28 · commit 1dbc26d + tilt_probe at 500 Hz (a8068fb) · 100% speed · `runs/20261205_0101*`–`0136*` on the lab machine. Each cell: the range over step_up / step_down / step_neg.

| Check | Axis | 1° | 3° | 5° | Pass |
|---|---|---|---|---|---|
| dead time (s) | x | 0.038–0.040 | 0.045–0.048 | 0.038–0.056 | |
| | y | 0.025–0.039 | 0.033–0.049 | 0.039–0.055 | |
| rise 10–90 (s) | x | 0.050–0.054 | 0.090–0.094 | 0.140–0.142 | |
| | y | 0.044 | 0.090–0.092 | 0.140–0.142 | |
| overshoot (%) | x | 6.8–8.9 | 3.0–3.4 | 1.3–2.1 | < 10 ✓ |
| | y | 7.4–8.4 | 3.3–3.8 | 1.9–2.0 | < 10 ✓ |
| settling to 0.2° (s) | x | 0.08 | 0.15–0.16 | 0.21–0.23 | < 0.5 ✓ |
| | y | 0.07–0.08 | 0.14–0.16 | 0.21–0.22 | < 0.5 ✓ |
| fit `tau` / `delay` (ms) | x | 20 / 40 | 45 / 55 | 65 / 70 | |
| | y | 15 / 40 | 40 / 55 | 70 / 65 | |
| cross-axis max (°) | x | 0.011 | 0.011 | 0.013 | < 0.3 ✓ |
| | y | 0.011 | 0.007 | 0.006 | < 0.3 ✓ |
| board center moved (mm) | | | | none seen (by eye) | < 5 ✓ |

| Check | Value | Pass |
|---|---|---|
| joint states rate (Hz) | 500.01 | 500 ✓ |
| home tilt_state at start (°) x / y | 0.005 / −0.001 (home 0.08 mm, 0.007° off) | ± 0.2 ✓ |
| watchdog stop time (s) | 0.202, 0.205 | < 0.25 ✓ |
| speed scaling < 100% holds the arm | yes (90%: held at 0.97° while 2° was commanded; followed at 100%) | yes ✓ |
| sine 0.5 Hz 3°: error max (°) x / y | 0.165 / 0.150 | ≤ 0.5 ✓ |
| sine 0.5 Hz: lag (ms) x / y | 16 / 14 | |
| sine 2 Hz: lag (ms), error rms (°) x / y | 84, 1.75 / 84, 1.73 (rate-limited at max_rate 0.5 rad/s: 2.77° reached) | |
| joint velocity lag (ms), worst joint | 8 (steps, joints with peak > 0.05 rad/s) | < 20 ✓ |
| joint velocity error rms / peak, worst joint | 3.5% (wrist_3, y 1°; joints with peak > 0.05 rad/s) | < 10% ✓ |
| 5° step at 100% speed passes | yes (all of 1.6 ran at 100%) | yes ✓ |

**Fault during 1.7 (fixed in tilt_probe only):** the first 3° 0.5 Hz sine, with tilt_probe still at 60 Hz, faulted the UR after 9.4 s: C306A3, wrist 1, *joint acceleration failed to pass sanity check* (also C281A3). tilt_control at 500 Hz saw the 60 Hz command as a staircase and turned each stair into a joint-velocity pulse (wrist_1: 15–16.5 rad/s² every 1/60 s; measured 50–70 Hz ripple 0.030–0.056 rad/s). tilt_probe now publishes at 500 Hz (ripple about 40x lower). **Before stage 5**, tilt_control must smooth low-rate commands itself: the ball controllers publish at the camera rate (about 30 Hz).

**Camera notes (stage 2):** during the steps the ArUco tilt differed from `/board/tilt_state` by a median of 0.24°, but single frames were off by up to 4–8° (wrong poses). The ArUco timestamps lagged by about 0.3–0.4 s, and the board pose rate dropped to 14.7 Hz at 5°.

### Stage 2: camera

**Lab 2026-12-06** · new maze floor, C922 at EXPOSURE=125 GAIN=140 WB=2000, `perception_real.yaml` (marker 34.6 mm, max reprojection 6 px) · tilt_control at 9c724b5 + df1088f (reference and feedback fixes for the joint noise) · 2.7: `runs/20261206_103407_*`, `113909_*`, `114035_*` (x), `114439_*` (y).

| Check | Value | Pass |
|---|---|---|
| fps | 58.9 | ≥ 55 ✓ |
| gaps > 0.2 s in 2 min / max gap (s) | | 0 |
| `/ball/state` latency median / p95 (ms) | 22.8 / | ≤ 50 ✓ |
| hidden latency: ArUco lag behind tilt_state (ms) | x 10–16 (3 runs), y 18; board pose rate 62.5 Hz | |
| total camera dead time (ms) | x 33–39, y 41 (lag + 22.8 median) | ≤ 50 ✓ |
| `tracking_ok` ball rolled (%) | 95.5 (board 98%; ball lost along walls; accepted) | ≥ 98 ✗ (accepted) |
| `tracking_ok` no ball (%) | | 0 |
| five corners: errors (mm) | | each ≤ 3 |
| ball noise std x / y (mm), speed noise (mm/s) | | < 0.5 |
| grip: `drift_max_abs` worst run (°); `start_offset` level before → after (°) | 2.8 skipped; 2.7 sines: 1.1–2.4 (single frames), `start_offset` −0.04 to +0.01 | < 0.5 (not run) |

### Stage 3: ball

**Lab 2026-12-06** · L1, Ø25 ball · tilt_control 9c724b5 + df1088f · `runs/20261206_1152*`–`2236*` (`*_probe_hold_*`), sysid bag `bags/sysid_20261206_221804` (`runs/20261206_221821_probe_sine_x`). Runs 12:05:31–12:07:09 are void: speed slider at 20% after freedrive, so the board did not tilt (tilt_state 0.01°); tilt_probe does not flag this, check `tilt_state` in the run.

**Level re-done during stage 3:** the 12-05 home was ~2.1° (x) / 1.2° (y) off level. Leveled by hand on the pendant, then tilt_x −0.5° from the ball (it rolled toward +x on a level board), set with `tilt_cmd` and read back: `home_joints` [3.1890, −2.6377, −1.3637, 0.8612, 1.5166, −4.7434]. After stage 3 re-leveled again by hand (freedrive), ~0.4° about board x (shoulder_lift/elbow/wrist_1 only); at rest the ball no longer rolls anywhere (stiction hides slopes under ~1°): `home_joints` [3.1890, −2.6259, −1.3633, 0.8559, 1.5166, −4.7434] in `tilt_control_real.yaml` and `RUN_ARM.md`.

**The floor is not flat** (new floor material): local slopes ~0.5–1.3°, irregular. On a level board the ball often rolls toward +x (the lower long corridor and the right corridor slope to the +x wall); a dent near (−3, 22) mm traps it. Stiction and the rolling numbers depend on where the ball is. 3.2 was cut short for this reason (not the full table: one or two runs per tilt and direction, several spots).

| Check | x | y |
|---|---|---|
| 3.1 sign (2°, old home) | +4.4 mm ✓ | +23.8 mm ✓ |
| smallest tilt that starts the ball (moves > 10 mm) | 1–2.5° by spot (+x 1° at one spot, ±2° not at the dent; −x 2.5°) | 1.5–2.5° by spot and sign |
| `model_ratio` while rolling (accel at full tilt, rolling samples only) | 0.99, 1.02, 1.05 (1–2°), 1.12 (2.6°) | +3°: 0.44, 0.46; −3°: 0.62 (all from the gap at (−120, −50)) |
| rolling loss | small (ratio ≈ 1) | ≈ 0.18 m/s² (~1.5° equivalent) with ~0.25° slope toward −y; floor maybe anisotropic, or that area rough (not checked at a second spot) |
| `c` fit | stage 4 (from the sysid bag, x only) | hold runs only |

Signs correct (+x → +x, +y → +y): ✓ · smallest tilt that starts the ball: 1–2.5° (by spot) · fitted `c`: stage 4

**3.3:** 3° 0.5 Hz x sine (`bags/sysid_20261206_221636`): the ball sat in the dent and never moved; not usable. Redone at 4° from (−2, 76) mm: `bags/sysid_20261206_221804`, ball rolled x −2…131 mm, up to 292 mm/s, hit the +x wall several times (exclude those parts). Arm in that run: error 0.10° rms, lag 12 ms.

**3.3 extra bags** (4°, 0.5 Hz; fit as in stage 4: k free / k = 1 with Coulomb `fc` and a slope bias, rolling samples away from walls):

| bag (`bags/`) | level | ball | k | `fc` (k = 1) | slope bias (k = 1) |
|---|---|---|---|---|---|
| `sysid_20261206_221804` (x) | 1st | above | 1.19 | 0.076 m/s² | +1.5° (toward +x) |
| `sysid_y_20261206_224217` (y) | 1st | gripper-side corridor, drifts to the +x wall after 6 s | 1.05 | 0.053 | −0.45° |
| `sysid_x_20261206_230437` (x) | 2nd | from (−4, 73): slides +y to the top wall by 2.5 s (no y tilt), then rolls along it | 1.01 (40 samples) | ≈ 0 | −0.4° |
| `sysid_x_20261206_230618` (x) | 2nd | same, top wall by 3 s | 1.10 | 0.088 | +0.8° |
| `sysid_y_20261206_230726` (y) | 2nd | stays in the gripper-side corridor (x −130…−98) for all 10 s; stuck ~1 s near (−99, −114) | 0.99 | 0.102 | −0.74° |

k ≈ 1 and `fc` ≈ 0.05–0.10 m/s² on both axes, before and after the re-level: the model does not depend on the level, only the slope bias does. The area above the long wall slopes toward +y (both x takes at the 2nd level), so a clean long x run is not possible there.

### Stage 4: model update

| | value | went into |
|---|---|---|
**2026-12-06 (offline)** · data: 1.6 sines with tilt_control 9c724b5 + df1088f (`runs/20261206_11*_probe_sine_*`), 2.2/2.7, 3.2 holds, 3.3 bags (see stage 3). Fit: a = k·5/7 g sin θ − c·v − f_c·sign v + bias on rolling samples (|v| > 20 mm/s, > 3 mm from a wall ±0.1 s), accel/speed from a centred Savitzky-Golay filter, θ from `tilt_state` 14 ms before the ball stamp.

| | value | went into |
|---|---|---|
| total dead time `d` (ms) | **60** (52–70; PID ~53, no control period) = arm 1 + first-order hold ~15 (one 60 Hz command period, from `reference.cpp`, not measured) + camera 37 (hidden 14 + `/ball/state` latency 22.8) + period 8. The 12-05 step delays would give 85–100 ms (large steps, worst case) | `lqr.yaml`, `mpc.yaml` `model.delay` 0.05 → 0.06, `ball_sim.yaml` `delay` 0.05 → 0.06 |
| `tau` (ms) | **10** (sine lag 10–12 ms in total; a 0.5 Hz sine can't split tau from delay). Steps are amplitude dependent (8 rad/s² limit in tilt_control): tau/delay 11/22 ms at 0.25°, 20/34 at 1°, 28/47 at 2°, 40/53 at 3° | `model.tau` 0.08 → 0.01, `ball_sim.yaml` `tau` 0.08 → 0.01 |
| `c` (1/s) | **not determined** (0 ± 0.3 with a Coulomb term). The loss is Coulomb-like: f_c 0.085 m/s² (~0.7°) on both axes (x 0.084 ± 0.008, y 0.086 ± 0.011), flat over 30–160 mm/s. Viscous-only stand-in c 0.82 (x) / 0.64 (y). k ≈ 1.0 on both axes (fits 0.9–1.19; > 1 on x likely floor slope leaking in). x and y need no separate values | `ball_sim.yaml` `c` 0.3 → 0.8; `model.c` left 0.3 (feed-forward only) |
| floor slope bias | x +0.8 to +1.5° (toward +x), y −0.4 to −0.7° near x ≈ −120; by spot, not one number. Residual ~1° rms is floor shape | not modelled; integral action |
| offline: each controller stays in the corridor at `d` | PID ✓ / LQR ✓ / MPC ✓: U path, delay 30–130 ms, tau 10 and 30 ms, ≤ 0.4 mm outside. Randomized near the measured plant (tau 5–40 ms, delay 50–80 ms, c 0.3–1.2): 100% | |
| offline on a rough floor (assumed, not fitted: ±0.8° slope field + 0.5° slope, 0.08 m/s² Coulomb, stiction 1.5°) | success line / L / U: PID 25 / 0 / 0%, LQR 80 / 30 / 5%, MPC 65 / 65 / 20%. PID tops out near 3° and stalls | stage 5 risk: the floor, not the delay |
| MPC `r_du` used on the robot | 2e4 (d < 90 ms; stays in the corridor up to 130 ms with 2e4 and 0) | |

`compare_controllers.py --runs 50` after the change: U time to goal PID / LQR / MPC 12.9 / 7.4 / 6.3 s (was 11.6 / 6.9 / 5.6); delay sweep 30–110 ms all ≤ 0.6 mm outside (MPC 0.1 left by 36.6 mm at 110 ms before). Its randomized rows draw the plant tau from 60–100 ms (hard-coded), so with the model at 10 ms MPC drops to 88% on U: not the measured plant. PID: camera dead time 37 ms > 30 ms and no predictor (#46): expect overshoot in U-turns. Sim update (step 5) not done: randomized ranges in `compare_controllers.py`, Coulomb loss/slope/stiction in `ball_sim`, ball mass 0.0205 kg (#19), hidden camera latency 14 ms in `sim.yaml`.

### Stage 5: closed loop (one row per run)

| Run | Controller | Config changes | Goal (y/n) | Time (s) | Cross-track mean / max (mm) | Wall contacts | Replans | Max tilt cmd (°) | Gaps > 0.2 s | Notes (where it failed) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 (L1, 2026-12-07 00:01) | PID | none (main 15d173e: `pid.yaml` lookahead 3 cm; tilt_control with the 2026-12-06 noise fixes) | y | 45.6 | 4.2 / 25.6 | 26 | 17 | 4.43 (tilt_state 4.64) | 0 | stalled 4 times, 25 s of the 45: 15.4 s at (8, 18) mm (the floor dent next to the middle wall's tip), 3.5 s at (115, 45), 3.0 s at (55, 8), 2.8 s at (−80, −17) |
| 2 (L1, 2026-12-07 18:44) | PID | `fix/pid-stall-integral`@b1c8413 (kp 2.0, stall integrator; = main after #86) | y | 14.0 | 5.1 / 27.5 | 4 | 6 | 4.58 (tilt_state 4.74) | 0 | no stall; a start at 18:44:06 before it is void (board never moved, tilt_state 0.007°, Ctrl-C) |
| 3 (L1, 2026-12-07 18:47) | PID | `fix/pid-stall-integral`@b1c8413 | y | 12.2 | 4.4 / 16.4 | 4 | 5 | 4.58 (tilt_state 4.71) | 0 | no stall |
| 4 (L1, 2026-12-07 18:47) | PID | `fix/pid-stall-integral`@b1c8413 | y | 13.2 | 4.2 / 15.3 | 3 | 8 | 4.37 (tilt_state 4.37) | 0 | no stall |
| 5 (L1, 2026-12-07 18:53) | PID | `fix/pid-stall-thresholds`@ceac542 | y | 13.5 | 3.9 / 22.6 | 5 | 7 | 4.58 (tilt_state 4.72) | 0 | still 1.2 s once |
| 6 (L1, 2026-12-07 18:54) | PID | `fix/pid-stall-thresholds`@ceac542 | y | 12.7 | 3.9 / 11.3 | 3 | 5 | 4.38 (tilt_state 4.42) | 0 | no stall |
| 7 (L1, 2026-12-07 18:54) | PID | `fix/pid-stall-thresholds`@ceac542 | y | 12.0 | 4.1 / 12.7 | 2 | 9 | 4.31 (tilt_state 4.38) | 0 | no stall |
| 8 (L1, 2026-12-07 18:56) | PID | `fix/pid-stall-displacement`@2d0245a | y | 12.6 | 3.8 / 15.2 | 4 | 7 | 4.25 (tilt_state 4.34) | 0 | no stall |
| 9 (L1, 2026-12-07 18:56) | PID | `fix/pid-stall-displacement`@2d0245a | y | 11.6 | 4.9 / 16.7 | 5 | 5 | 4.58 (tilt_state 4.68) | 0 | no stall |
| 10 (L1, 2026-12-07 18:57) | PID | `fix/pid-stall-displacement`@2d0245a | y | 12.8 | 4.7 / 23.5 | 7 | 10 | 4.58 (tilt_state 4.72) | 0 | still 1.1 s once |
| 11 (L1, 2026-12-07 19:09) | LQR | main@5ce3942 (#89 state age; lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y | 9.5 | 4.8 / 12.6 | 4 | 4 | 4.53 (tilt_state 4.62) | 0 | no stall |
| 12 (L1, 2026-12-07 19:15) | LQR | main@5ce3942 (#89 state age; lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y | 10.8 | 5.1 / 19.5 | 7 | 6 | 4.58 (tilt_state 4.71) | 0 | no stall; two starts before it (19:12:51, 19:13:48) are void: tilt_control had halted at 19:10:41 (`forward_velocity_controller` switched away, likely the move home), the board never moved; full_chain restarted 19:14:56 |
| 13 (L1, 2026-12-07 19:16) | LQR | main@5ce3942 (#89 state age; lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y | 14.9 | 6.4 / 34.3 | 7 | 6 | 4.58 (tilt_state 4.73) | 0 | stalled 4.9 s at (98, −90) mm, ~30 mm before the goal, in the open (q_int 0, reference speed ramps to 0 near the goal); cut the first turn to (−15, 95) mm |
| 14 (L1, 2026-12-07 19:31) | LQR (retest) | main@5ce3942 (#89 state age; lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y | 18.1 | 3.5 / 15.1 | 7 | 8 | 4.48 (tilt_state 4.61) | 0 | still 7.2 s at (100, −80) mm, ~25 mm before the goal (as run 13) |
| 15 (L1, 2026-12-07 19:34) | LQR (retest) | main@5ce3942 (#89 state age; lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y | 9.9 | 4.4 / 14.1 | 7 | 8 | 4.58 (tilt_state 4.72) | 0 | no stall |
| 16 (L1, 2026-12-07 19:35) | LQR (retest) | main@5ce3942 (#89 state age; lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y | 18.2 | 2.6 / 13.4 | 4 | 6 | 4.58 (tilt_state 4.71) | 0 | still 9.0 s pinned on the left tip of the lower wall, (−103, −34) mm: on the path (cross-track ~0), wall clearance −1 mm |
| 17 (L1, 2026-12-07 19:38) | PID (retest) | main@5ce3942 (pid.yaml: kp 2.0, kd 0.66, ki 1.0 stall integrator) | y | 13.9 | 4.3 / 16.2 | 5 | 6 | 4.58 (tilt_state 4.74) | 0 | still 1.0 s once |
| 18 (L1, 2026-12-07 19:39) | PID (retest) | main@5ce3942 (pid.yaml: kp 2.0, kd 0.66, ki 1.0 stall integrator) | y | 12.5 | 5.0 / 31.8 | 5 | 8 | 4.58 (tilt_state 4.74) | 0 | no stall; `reached → done` twice at the goal: a replan in the pocket (planner plan 10, 0.014 m) cleared done 0.15 s after it latched, and it latched again 0.04 s later (as #88 intends) |
| 19 (L1, 2026-12-07 19:39) | PID (retest) | main@5ce3942 (pid.yaml: kp 2.0, kd 0.66, ki 1.0 stall integrator) | y | 13.3 | 5.3 / 40.3 | 4 | 12 | 4.58 (tilt_state 4.75) | 0 | no stall; swung to (72, −14) mm after the right U-turn, cross-track 40 mm |
| 20 (L1, 2026-12-07 19:26) | MPC | main@5ce3942 (#89; mpc.yaml: v_ref 0.2, v_turn 0.08, horizon 30, solve_budget 12 ms) | y | 7.7 | 8.6 / 59.3 | 5 | 9 | 4.58 (tilt_state 4.74) | 0 | no stall; swung 59 mm off the path to (107, −130) mm before the goal; 9 failed solves (none 2 in a row) |
| 21 (L1, 2026-12-07 19:26) | MPC | main@5ce3942 (#89; mpc.yaml: v_ref 0.2, v_turn 0.08, horizon 30, solve_budget 12 ms) | y | 9.3 | 5.3 / 20.6 | 9 | 9 | 4.58 (tilt_state 4.76) | 0 | no stall; 30 failed solves (none 2 in a row) |
| 22 (L1, 2026-12-07 19:27) | MPC | main@5ce3942 (#89; mpc.yaml: v_ref 0.2, v_turn 0.08, horizon 30, solve_budget 12 ms) | y | 9.4 | 8.5 / 65.8 | 9 | 8 | 4.58 (tilt_state 4.74) | 0 | no stall; looped 66 mm off the path at the left U-turn, (−116, 33) mm; 11 failed solves (none 2 in a row) |
| 23 (L2, 2026-12-07 19:58) | PID | main@5ce3942 (pid.yaml unchanged: kp 2.0, ki 1.0, i_max 3°) | n (timeout 90 s) | – | 2.0 / 37.9 | 14 | 19 | 4.58 (tilt_state 4.77) | 0 | pinned ~65 s against the outer right wall at (128, −20) mm, right-hand corridor (wall clearance 0, cross-track ~2 mm); still 78.5 s of 90 |
| 24 (L2, 2026-12-07 20:06) | PID | main@5ce3942 (pid.yaml unchanged: kp 2.0, ki 1.0, i_max 3°) | y? | 61.9 | 3.9 / 19.4 | 46 | 41 | 4.58 (tilt_state 4.78) | 0 | still 39 s in total: 20 s at (128, −20) again, 3–9 s at four more spots; a start at 20:03:37 before it is void (board never moved: tilt_control halted after a controller switch) |; goal call: last real reading (−41, 68) mm at the U's mouth, then the phantom spot (see the L2 notes)
| 25 (L2, 2026-12-07 20:09) | PID | main@5ce3942 (pid.yaml unchanged: kp 2.0, ki 1.0, i_max 3°) (`i_max` edited to 0.15 in src at 20:07 but not built: not in effect) | y? | 59.5 | 5.1 / 33.5 | 31 | 39 | 4.58 (tilt_state 4.74) | 0 | still 34 s in total: 14 s at (128, −20), 11.5 s at another spot |; goal call: last real reading (−39, 67) mm at the U's mouth, then the phantom spot (see the L2 notes)
| 26 (L2, 2026-12-07 20:40) | LQR | main@5ce3942 (lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | n (timeout 90 s) | – | 3.5 / 16.5 | 84 | 26 | 4.58 (tilt_state 4.74) | 0 | ends pinned at the tip of the lower-left wall, (−78, −58) mm; still 50 s. Ball state ~30 Hz (camera exposure not re-applied after the 20:22 restart). A start at 20:28 before it is void: the ball state was at 14 Hz because an offline sim sweep loaded the CPU (load 19) |
| 27 (L2, 2026-12-07 20:43) | LQR | main@5ce3942 (lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | **n** (run_report: goal 35.7 s, false) | – | 1.8 / 15.0 | 7 | 12 | 4.58 (tilt_state 4.75) | 0 | **false goal**: the last real reading is (129, −7) mm against the right wall; then one frame of the phantom ball at (−53, 53) (see the L2 notes) ended the run as "goal". Still 18.6 s, mostly at the right-wall trap |
| 28 (L2, 2026-12-07 20:46) | LQR | main@5ce3942 (lqr.yaml: v_ref 0.1, v_turn 0.04, q_int 0) | y? | 46.0 | 5.6 / 34.1 | 85 | 42 | 4.58 (tilt_state 4.80) | 0 | last real reading (−46, 66) mm at the U's mouth, 25 mm from the goal, then the phantom spot. A start at 20:45:22 before it is void (board never moved: tilt_control restarted at 20:45:36) |
| 29 (L2, 2026-12-07 20:48) | MPC | main@5ce3942 (mpc.yaml: v_ref 0.2, v_turn 0.08) | y | 18.2 | 7.8 / 58.9 | 40 | 25 | 4.58 (tilt_state 4.74) | 0 | tracked to (−47, 54) mm, 14 mm from the goal; no stall |
| 30 (L2, 2026-12-07 20:50) | MPC | main@5ce3942 (mpc.yaml: v_ref 0.2, v_turn 0.08) | y? | 26.8 | 8.4 / 68.0 | 47 | 30 | 4.58 (tilt_state 4.78) | 0 | last real reading (−38, 64) mm at the U's mouth, then the phantom spot. A start at 20:50:01 before it is void (board never moved) |
| 31 (L2, 2026-12-07 20:52) | MPC | main@5ce3942 (mpc.yaml: v_ref 0.2, v_turn 0.08) | y? | 35.0 | 7.1 / 59.3 | 71 | 40 | 4.58 (tilt_state 4.77) | 0 | last real reading (−47, 67) mm at the U's mouth, then the phantom spot; still 2.1 s |
| 32 (L2, 2026-12-07 21:22) | MPC | main@5ce3942 (mpc.yaml: v_ref 0.2, v_turn 0.08) | y | 72.4 | 5.6 / 57.7 | 95 | 48 | 4.58 (tilt_state 4.75) | 0 | tracked to 16 mm from the goal (no phantom); still 40 s: 8.9 s at the lower-left wall tip (−77, −60), ~25 s at (−6, −47) mm; 166 failed solves, 6 in a row once (levelled); ball state 31 Hz. Four starts before it are void (board never moved, tilt_state 0.00–0.01°): 21:06:56 and 21:07:10 (tilt_control refused to start: board 1.06° from home > 1.00°), 21:18:02 and 21:19:51 (board did not move; tilt_control restarted at 21:19:24 and 21:20:24) |
| … | | | | | | | | | | |

**Lab 2026-12-07** · L1 · data: `docs/data/stage5_2026-12-07/pid/` (`run_report` folders), figures: [paths](figures/stage5_L1_2026-12-07_paths.png), [run 1](figures/stage5_L1_2026-12-07_20261207_000120_robot_pid_L1_s51.png) (`src/maze_bringup/scripts/plot_robot_runs.py`; orange = ball within 10 mm for > 2 s). Run 1 was the 5.1 check, started from the L1 start, so it is also the first full L1 run.

- A start at 23:59 is void, not a controller failure: no ball tracked for 35 s (`tracking_ok` 0 %) and the board did not move (tilt_state 0.01°): the speed slider was not at 100 % and/or `c922_setup.sh` had not run yet after the launch. Kept in the data folder.
- Order that works at the lab: full_chain with `controller:=none` (camera, perception, tilt_control), then `c922_setup.sh`, then planner + controller + `run_report`, so the camera is locked before anything pushes the ball.
- After the goal the controllers keep holding the goal point (`path_tracker` `goal_tol`); stop them by hand until done-at-goal (`feat/controller-goal-done`) is merged.
- Max tilt: commanded 4.43°, measured 4.64° (the ~0.1–0.2° step overshoot on top), close to the 4.6° limit.

**PID stall A/B (2026-12-07 evening)** · L1, runs 2–10 above, 3 runs per branch, all from the L1 start · data: `docs/data/stage5_2026-12-07/pid_{integral,thresholds,displacement}/` (see its `README.md`: the run labels of the thresholds and displacement runs say `pid_integral` because the TAG was not changed; `summary.yaml` `notes` has the real branch@commit) · figures: [paths, baseline + 3 variants](figures/stage5_L1_2026-12-07_pid_stall_ab_paths.png), [run 3](figures/stage5_L1_2026-12-07_20261207_184729_robot_pid_integral_L1_2.png). The three branches share kp 1.4 → 2.0 and a stall integrator (ki 1.0, cap 3°); they differ only in how a stall is detected (speed thresholds, refit thresholds, net travel).

| Variant | Goal | Time (s) | Mean (s) | Wall contacts | Replans | Max tilt cmd / state (°) |
|---|---|---|---|---|---|---|
| main PID before #86 (run 1, kp 1.4) | 1/1 | 45.6 | 45.6 | 26 | 17 | 4.43 / 4.64 |
| integral (b1c8413, now main) | 3/3 | 14.0, 12.2, 13.2 | 13.1 | 4, 4, 3 | 6, 5, 8 | 4.58 / 4.74 |
| thresholds (ceac542) | 3/3 | 13.5, 12.7, 12.0 | 12.7 | 5, 3, 2 | 7, 5, 9 | 4.58 / 4.72 |
| displacement (2d0245a) | 3/3 | 12.6, 11.6, 12.8 | 12.3 | 4, 5, 7 | 7, 5, 10 | 4.58 / 4.72 |

- Time the ball sat still (stayed within 5 mm for ≥ 1 s, from `states.csv`): run 1 23.5 s of 45.5; integral 0 / 0 / 0 s; thresholds 1.2 / 0 / 0 s; displacement 0 / 0 / 1.1 s. Median speed 23 mm/s → 65–77 mm/s.
- The three variants are the same on L1 within the noise of 3 runs each. With kp 2.0 the ball almost never stalls (push kp·L ≈ 3.4° vs the ≈ 2.5° the floor needs, `pid.yaml`), so the stall detection, the only thing that differs, barely triggers. The 45.6 → ~12.5 s gain is likely mostly kp 1.4 → 2.0, but that is not proven: the integrator state is not logged and there was no kp 2.0 / ki 0 run.
- To separate the variants: L2, or start the ball in the floor dent at (8, 18) mm (run 1's 15 s stall); and one kp 2.0 / ki 0 run on L1.
- Max tilt: commanded 4.58° (the cap) and measured 4.68–4.74° in the same 5 of 9 runs (the ~0.15° step overshoot on top), above the 4.6° line, below the arm's 5° hard limit.
- Logs (thresholds and displacement runs): no errors; the only warning is the Ctrl-C shutdown (`[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)`). Every PID log ends `status: tracking` → `status: reached` → `status: done`, e.g. `[maze_pid_controller]: status: reached` at 1796698420.92 then `status: done` 0.13 s later: done-at-goal (#88) works on the robot.

**LQR vs PID (2026-12-07 evening)** · L1, LQR runs 11–16 above vs PID runs 2–4 and 17–19 (main's PID) · data: `docs/data/stage5_2026-12-07/lqr/` and `lqr_retest/` (runs 14–16; the operator suspected the first set and reran it with the same code and config; with `logs/`) · figures: [paths, PID vs LQR](figures/stage5_L1_2026-12-07_lqr_vs_pid_paths.png), [run 13](figures/stage5_L1_2026-12-07_lqr_vs_pid_20261207_191610_robot_lqr_L1_3.png), [run 16](figures/stage5_L1_2026-12-07_lqr_retest_20261207_193516_robot_lqr_retest_L1_3.png).

| Controller | Goal | Time (s) | Mean (s) | Wall contacts | Speed median / p95 (mm/s) | Cross-track p95 (mm) | Time within 1 mm of a wall |
|---|---|---|---|---|---|---|---|
| PID (main, runs 2–4) | 3/3 | 14.0, 12.2, 13.2 | 13.1 | 4, 4, 3 | 65–71 / 103–113 | 10.5–15.6 | 2–8 % |
| PID retest (runs 17–19) | 3/3 | 13.9, 12.5, 13.3 | 13.2 | 5, 5, 4 | 58–70 / 109–119 | 11.3–15.8 | 3–6 % |
| LQR (runs 11–13) | 3/3 | 9.5, 10.8, 14.9 | 11.7 | 4, 7, 7 | 51–95 / 155–166 | 11.7–15.9 | 9–11 % |
| LQR retest (runs 14–16) | 3/3 | 18.1, 9.9, 18.2 | 15.4 | 7, 7, 4 | 13–83 / 147–156 | 9.2–12.5 | 12–55 % |

- LQR is faster (runs 11–12 ~25 % under PID; p95 speed ~50 % higher) but touches the walls more.
- Run 13 stalled 4.9 s in the open ~30 mm before the goal: the LQR integral is off (`q_int: 0`), and its push shrinks as the reference speed ramps to 0 at the goal, so a local slope / stiction holds the ball. Without it run 13 would be ~10 s. Next: turn `q_int` on (capped by `i_max` 1°), then if needed `v_ref` 0.1 → 0.08.
- The retest (runs 14–16) reproduces it: 2 of 3 stalled, 7.2 s at the same spot before the goal as run 13, and 9.0 s pinned on the left tip of the lower wall (on the path, against the wall, the push points into the corner). Over all 6 LQR runs: 3 clean runs at 9.5–10.8 s, 3 with a 4.5–9 s stall; mean 13.6 s, slower than PID's 13.1. LQR's problem on the robot is the missing integral, not its speed: `q_int` on is the next test.
- The PID retest (runs 17–19, `docs/data/stage5_2026-12-07/pid_retest/`, with `logs/`) repeats runs 2–4: 13.2 s mean vs 13.1, no stall > 1 s, 4–5 wall contacts. Over 6 runs PID is 12.2–14.0 s every time: slower than a clean LQR run, but it never stalls, so its mean (13.2 s) beats LQR's over 6 (13.6 s).
- Max tilt: measured 4.71–4.73° in runs 12–16, as with PID (4.74–4.75° in runs 17–19).
- Logs: LQR `status: tracking` → `reached` → `done` (#88 works for LQR too). tilt_control's log has the halt at 19:10:41 that voided the two starts before run 12.

**MPC (2026-12-07 evening)** · L1, runs 20–22 above (run between LQR runs 13 and 14; numbered after the others) · data: `docs/data/stage5_2026-12-07/mpc/` (with `logs/`) · figures: [paths, all controllers](figures/stage5_L1_2026-12-07_controllers_paths.png), [run 22](figures/stage5_L1_2026-12-07_mpc_20261207_192707_robot_mpc_L1_3.png).

| Controller | Goal | Time (s) | Mean (s) | Wall contacts | Speed median / p95 (mm/s) | Cross-track p95 (mm) | Time within 1 mm of a wall |
|---|---|---|---|---|---|---|---|
| PID (runs 2–4, 17–19) | 6/6 | 12.2–14.0 | 13.2 | 3–5 | 58–71 / 103–119 | 10.5–15.8 | 2–8 % |
| LQR (runs 11–16) | 6/6 | 9.5–18.2 | 13.6 | 4–7 | 13–95 / 147–166 | 9.2–15.9 | 9–55 % |
| MPC (runs 20–22) | 3/3 | 7.7, 9.3, 9.4 | 8.8 | 5, 9, 9 | 103–132 / 188–202 | 14.7–44.6 | 7–14 % |

- MPC is the fastest (8.8 s mean, no stall) but its `v_ref` is 0.2 m/s, twice the LQR's 0.1: it reaches ~200 mm/s on the straights and swings wide at the turns (cross-track up to 66 mm, a loop at the left U-turn in run 22; 9 wall contacts in runs 21–22). Not a like-for-like comparison with the LQR; next: MPC at `v_ref` 0.1 / `v_turn` 0.04, or tighter corridor weights.
- Solver: 9, 30 and 11 failed solves per run (~1.5–5 % of ~600 updates, unconverged or over the 12 ms budget: the log does not say which), never two in a row, so the last plan always covered them (`max_fallback` 5 never reached, the board was never levelled).
- Max tilt: commanded 4.58° (the cap) and measured 4.74–4.76°, the highest of the three controllers.
- Logs: `status: tracking` → `reached` → `done` in all three.

**PID on L2 (2026-12-07 evening)** · runs 23–25 above, main's PID unchanged · data: `docs/data/stage5_2026-12-07/pid_L2/` (with `logs/`) · figures: [paths](figures/stage5_L2_2026-12-07_pid_paths.png), [run 23](figures/stage5_L2_2026-12-07_20261207_195839_robot_pid_L2_1.png).

- 2 of 3 reach the goal (61.9, 59.5 s); run 23 times out. Last night's PID (kp 1.4, no integrator) timed out with 145 wall contacts; now 14–46.
- The ball is still for 34–79 s of each run (moved < 5 mm in 1 s), against a wall 52–95 % of the time. The same spot holds it every run: the outer right wall at (128, −20) mm in the right-hand corridor (65 s, 20 s, 14 s). L2's 35 mm cells leave ~10 mm beside a 25 mm ball, so the ball rides a wall; L1 never stalled.
- Parameters: all three ran main's `pid.yaml`. The operator edited `i_max` to 0.15 rad in src at 20:07 before run 25, but `maze_control` was not rebuilt, so the installed `pid.yaml` (3°) was used: a yaml edit needs `colcon build --packages-select maze_control`, not only `source`.
- L2 tuning: the outer-right-wall trap is at the 4.58° cap along track, so a larger `i_max` cannot help there; an offline analysis ranks `ki` 1 → 3 first, then the stall thresholds, then keeping the integral across replans. Check the tile seam at y ≈ −30 mm first.

**L2: LQR and MPC, and the phantom ball (2026-12-07 night)** · runs 26–32 above · data: `docs/data/stage5_2026-12-07/{lqr_L2,mpc_L2}/` (with `logs/`) · figure: [paths, PID / LQR / MPC](figures/stage5_L2_2026-12-07_controllers_paths.png).

- **Phantom ball at the goal.** On L2 the goal cell (the U around the pocket) looks like a dark ~48 × 48 mm square to the camera, and the ball finder scores it 0.55 against `ball.min_score` 0.5. When the real ball is lost for a frame, `/ball/state` jumps to a fixed (−52.7, +53.6) mm with `tracking_ok` 1. That point is 17.6 mm from the goal, inside `goal_tol` 20 mm, so run_report ends the run as "goal". `p6_check overlay --level L2` at 20:25 drew that false ball with no ball on the board.
  - Every L2 "goal" ends on that spot (PID runs 24–25, LQR 27–28, MPC 30–31), except MPC run 29, which tracks to 14 mm from the goal.
  - In run 27 the real ball was against the right wall: a false goal. In the others the last real reading is at the U's mouth, 23–27 mm from the goal, so they probably did reach it: marked "y?", with the time to goal ~0.2 s late at most.
  - Run 23 (PID) also jumped to it for 2 frames at 85.8 s.
  - The walls in that overlay match L2 (41.1 mm pitch; they look offset only because they are drawn at floor level and the 22 mm wall tops lean out in perspective), and every node logged `cad:L2`: the map is right.
  - **Fix before more L2 runs:** light the goal cell, or cover it around the pocket in a floor colour, until `p6_check overlay --level L2` shows no ball on an empty board. Or raise `ball.min_score` once a bag confirms the real ball scores well above 0.55.
- Results, with that caveat:
  - **MPC** 4 of 4 (18.2, 26.8?, 35.0?, 72.4 s): fastest, but 40–95 wall contacts and up to 68 mm off the path. Run 32 (72.4 s) stalled 40 s, at the lower-left wall tip and at (−6, −47) mm.
  - **LQR** 1 of 3 (46.0? s): run 26 timed out pinned on the lower-left wall tip; run 27 was stuck at the right-wall trap (the false goal); run 28 took 85 contacts.
  - **PID** 2 of 3 (61.9?, 59.5? s).
  - The same two traps hold every controller: the outer right wall at y ≈ −20 mm (a tile seam at y = −30) and the lower-left wall tip at (−78, −58).
- MPC solver on L2: solves take 8.7–10.8 ms median (6.3–7.5 on L1) against `solve_budget` 12 ms, max 14–20 ms, so 1–8 % of updates fall back to the last plan (25–166 per run). Almost always one at a time; twice 6 in a row, which levels the board for a step. `solve_budget` 0.014 (of the 16.7 ms period) would cut most of them.
- Shutdown noise in the MPC logs, harmless: a casadi input dump when Ctrl-C interrupts a solve, `RCLError: ... publisher's context is invalid` from a timer firing after shutdown, and the launch escalating to SIGTERM after 5 s.
- Ball state ran at ~30 Hz in all LQR/MPC L2 runs (60 Hz on L1): `c922_setup.sh` was not rerun after the 20:22 and 20:45 restarts. So the L2 LQR/MPC results are with half the camera rate.

**Per controller (for #49):**

| Controller | Completion (n / 10) | Time median (s) | Wall contacts / run | Cross-track mean (mm) | Video (#48) |
|---|---|---|---|---|---|
| PID | | | | | |
| LQR | | | | | |
| MPC | | | | | |
