# Arm: UR7e + gripper + tilt_control

Quick reference. Setup and the every-terminal lines: [RUN_PERCEPTION.md](RUN_PERCEPTION.md).
Test procedure and pass numbers: [docs/real_robot_test_plan.md](docs/real_robot_test_plan.md).

Slider at 30% until tilt_control runs, one person on the e-stop.

## Every terminal

```bash
distrobox enter ros2
source ~/maze_env.sh
cd ~/ur7e-ball-maze
echo $ROS_DOMAIN_ID                     # same in every terminal
```

## Build (lab PC)

`~/maze_env.sh` has `export MAZE_NO_SIM=1` (written by `docker/lab_ros2_setup.sh`; add it by hand to an older one).
It drops the MuJoCo dependencies, so plain colcon builds every robot package:

```bash
colcon build --symlink-install --packages-select maze_arm_control maze_control maze_perception maze_bringup
```

Without it, `maze_arm_control` and `maze_bringup` fail with `Failed to find .../maze_sim_nodes/.../package.sh`.
A new `tilt_control` needs a restart of the launch that runs it (terminal A).

## 1. Bring up (A, keep open)

```bash
ros2 run ur7e_utils enable_comms        # driver; External Control on the pendant
```

## 2. Gripper (B)

```bash
ros2 run ur7e_utils enable_gripper                            # if /toggle_gripper is missing
ros2 service call /toggle_gripper std_srvs/srv/Trigger {}     # open / close (look first)
```

## 3. Move by hand / park

```bash
ros2 run ur7e_utils freedrive           # move the arm by hand, Ctrl-C when done
ros2 run ur7e_utils tuck                # park pose
```

## 4. Status

```bash
ros2 topic echo --once /joint_states    # where the arm is
ros2 topic hz /joint_states             # ~500 Hz
ros2 control list_controllers           # which controller is active
```

## 5. Go to maze home

Close to home first (freedrive / pendant): the joint path ignores the table and camera.
`wrist_3` must be near -4.7, not +1.5.

```bash
ros2 control switch_controllers --activate scaled_joint_trajectory_controller --deactivate forward_velocity_controller freedrive_mode_controller
ros2 action send_goal /scaled_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], points: [{positions: [3.1890, -2.6259, -1.3633, 0.8559, 1.5166, -4.7434], time_from_start: {sec: 1}}]}}"
ros2 control switch_controllers --activate forward_velocity_controller --deactivate scaled_joint_trajectory_controller
ros2 service call /io_and_status_controller/set_speed_slider ur_msgs/srv/SetSpeedSliderFraction "{speed_slider_fraction: 1.0}"
```

Positions = `home_joints` in `tilt_control_real.yaml`: change both together.

The last two lines are optional before a launch that starts `tilt_control` (§6, or `full_chain` in terminal A):
at start it checks home (within 1° / 5 mm, else `refusing to run`), then activates `forward_velocity_controller`
itself. `lab_run_ctrl.sh` (§9) sets the slider.

The first switch deactivates `forward_velocity_controller`, and a running `tilt_control` then halts until it is restarted. Switching back does not resume it: restart `tilt_control` after going home (§6, or the launch that runs it).

## 6. tilt_control (C, gripper closed on the board)

```bash
ros2 launch maze_arm_control tilt_control.launch.py use_sim_time:=false params_file:=$PWD/tilt_control_real.yaml
ros2 topic echo /board/tilt_state       # B: 0 ± 0.2° at home
```

Log `at home`, then `running`. Slider to 100% after this. `refusing to run`: fix the pose.

## 7. Tilt by hand (B)

```bash
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.017, tilt_y: 0.0}"   # 1°, Ctrl-C after 2 s
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.0, tilt_y: 0.0}"     # level
```

Stops within 0.25 s of Ctrl-C (watchdog).

## 8. Step / sine response (B)

```bash
ros2 run maze_bringup tilt_probe --ros-args -p mode:=step -p axis:=x -p amplitude_deg:=3.0
ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=x -p amplitude_deg:=3.0 -p freq:=0.5
```

`axis:=y` for the other axis. Results in `runs/<time>_probe_*`.

## 9. Ball runs: pre-run checks and run (`docker/lab_run_ctrl.sh`)

Terminal A runs `full_chain ... controller:=none` (RUN_PERCEPTION.md), with the arm at home (§5).
Each run is planner + controller + `run_report`. First it checks three things and refuses to start if one fails:
1. `forward_velocity_controller` is active (else it switches to it).
2. `/tilt_control/phase` is `running`.
3. The speed slider is at 100 % (it sets it).

```bash
CHECK_ONLY=1 docker/lab_run_ctrl.sh pid L2 1      # checks only, no run
TAG=<tag> docker/lab_run_ctrl.sh pid L2 1          # <pid|lqr|mpc> <L1|L2> <run#> [notes]
ln -sf "$PWD/docker/lab_run_ctrl.sh" ~/run_ctrl.sh # once: then ~/run_ctrl.sh is this script
```

`WARN: tilt_control is not running`: it halted (freedrive, or going home switched the controller off).
Go home (§5), then restart terminal A. Output: `runs/robot_<date>/<ctrl>[_<tag>]/`, logs in `logs/`.

`RECORD=1` also records a bag of the run (camera images compressed, ball, tilt, joints, path; ~11 MB/s,
perception stays at 59 Hz) to `bags/<date>/<ctrl>[_<tag>]/<level>_run<n>_<time>/`. Off by default.

## Stop

Ctrl-C tilt_control (velocities go to 0), then `enable_comms`. E-stop if anything keeps moving.
