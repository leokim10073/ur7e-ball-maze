# Lab run: home, perception + tilt_control, ball runs

One page for a robot session on the lab PC. Details: [RUN_ARM.md](RUN_ARM.md) (arm), [RUN_PERCEPTION.md](RUN_PERCEPTION.md) (camera).

Order matters: `tilt_control` checks the home pose when it starts, so go home **before** terminal A.

## 0. Every terminal

```bash
distrobox enter ros2
source ~/maze_env.sh
cd ~/ur7e-ball-maze
export DEV=$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')
```

After a `git pull` or branch switch:

```bash
colcon build --symlink-install --packages-select maze_arm_control maze_control maze_perception maze_bringup
source install/setup.bash
```

## 1. Driver (terminal D, keep open)

```bash
ros2 run ur7e_utils enable_comms        # then External Control on the pendant
```

## 2. Set home (terminal B)

Bring the arm close to home first (freedrive or pendant): the joint move ignores the table and camera.
`wrist_3` must be near -4.7, not +1.5.

```bash
ros2 run ur7e_utils freedrive           # if needed: move by hand, Ctrl-C when done
ros2 control switch_controllers --activate scaled_joint_trajectory_controller --deactivate forward_velocity_controller freedrive_mode_controller
ros2 action send_goal /scaled_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], points: [{positions: [3.1890, -2.6259, -1.3633, 0.8559, 1.5166, -4.7434], time_from_start: {sec: 1}}]}}"
```

Positions = `home_joints` in `tilt_control_real.yaml`: change both together.

## 3. Perception + tilt_control (terminal A, keep open)

```bash
ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=none level:=L2 \
    tilt_params:=$PWD/tilt_control_real.yaml video_device:=$DEV ball_radius:=0.0125
```

- `level:=L1` or `L2`. Exposure follows the level (150 on L2, 125 on L1), gain 140.
- Look for `~59 fps` from `c922_setup`, then `at home` and `running` from `tilt_control`.
- `refusing to run`: not at home. Ctrl-C, go back to step 2.

## 4. Ball runs (terminal B)

```bash
ln -sf "$PWD/docker/lab_run_ctrl.sh" ~/run_ctrl.sh   # once
CHECK_ONLY=1 ~/run_ctrl.sh pid L2 1                  # checks only
TAG=<tag> ~/run_ctrl.sh pid L2 1                     # <pid|lqr|mpc> <L1|L2> <run#> [notes]
```

- Before each run it checks: `forward_velocity_controller` active (switches to it if not),
  `/tilt_control/phase` is `running`, speed slider 100 % (sets it). Any failure: no run.
- `RECORD=1` also records a bag. Off by default.
- Output: `runs/robot_<date>/<ctrl>[_<tag>]/`, logs in `logs/`.

## Freedrive or going home mid-session

That switches `forward_velocity_controller` off, and `tilt_control` halts for good
(`WARN: tilt_control is not running` from step 4). Ctrl-C terminal A, go home (step 2), start terminal A again (step 3).

## Stop

Ctrl-C terminal A (velocities go to 0). E-stop if anything keeps moving.
