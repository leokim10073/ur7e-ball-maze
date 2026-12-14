# Full chain, sim or robot (`maze_bringup`)

Part of the [UR7e ball-in-maze](../../README.md) project. Commands run from the repo root unless they `cd`.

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

The lab procedure that uses them, stage by stage with pass numbers and a results sheet: [docs/real_robot_test_plan.md](../../docs/real_robot_test_plan.md).

## Controller comparison (C3, #8)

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
