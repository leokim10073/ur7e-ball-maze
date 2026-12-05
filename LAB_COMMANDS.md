# Lab commands (UR station, `ros2` distrobox)

Step by step for the lab machine. Full procedure and pass numbers: [docs/real_robot_test_plan.md](docs/real_robot_test_plan.md).

## 1. Get the code

```bash
distrobox enter ros2
cd ~/ur7e-ball-maze            # or wherever the repo is cloned
git fetch origin && git checkout test/0924 && git pull
```

## 2. Set up the container (once; rerun after a pull that changes code)

```bash
./docker/lab_ros2_setup.sh 2>&1 | tee ~/lab_setup.log
```

It installs usb_cam, v4l-utils, camera_calibration and image_transport_plugins (apt), puts OpenCV 4.10 and casadi in `~/maze_pylibs`, builds the workspace without the MuJoCo plugin, and writes `~/maze_env.sh`.

Pass: it ends with `Done.` and printed a line like `numpy 1.21.5, OpenCV 4.10.0, casadi 3.6.7, rclpy ok`.
If it fails, send `~/lab_setup.log`.

To rebuild only (after a `git pull`):

```bash
source ~/maze_env.sh
colcon build --packages-up-to maze_bringup --packages-ignore maze_sim_nodes
```

## 3. Every new terminal

```bash
distrobox enter ros2
source ~/maze_env.sh
echo $ROS_DOMAIN_ID            # must be the same in every terminal (28 when checked)
```

## 4. Check the environment

```bash
python3 -c "import cv2, casadi; print(cv2.__version__, casadi.__version__, hasattr(cv2.aruco, 'ArucoDetector'))"
ros2 pkg prefix usb_cam maze_bringup maze_arm_control maze_perception
v4l2-ctl --list-devices        # the C922's first /dev/videoN is <dev> below
ros2 run maze_perception preflight.sh
```

Pass: `4.10.0 3.6.7 True`, every package found, `preflight.sh` without `FAIL`.

## 5. Arm and gripper (terminal A, keep open)

```bash
ros2 run ur7e_utils enable_comms
```

Terminal B:

```bash
ros2 run ur7e_utils enable_gripper                      # if /toggle_gripper is not there yet
ros2 service list | grep -i grip
ros2 service call /toggle_gripper std_srvs/srv/Trigger {}   # toggles: look at the gripper first
```

## 6. Stage 1.1 checks (terminal B)

```bash
ros2 control list_controllers          # forward_velocity_controller listed
ros2 topic hz /joint_states            # ~500 Hz
ros2 topic echo --once /speed_scaling_state_broadcaster/speed_scaling
```

## 7. Stage 1.3: start tilt_control (terminal C; slider 30%, gripper closed on the board)

```bash
ros2 launch maze_arm_control tilt_control.launch.py use_sim_time:=false params_file:=$PWD/tilt_control_real.yaml
ros2 topic echo /board/tilt_state      # terminal B
```

Pass: the log says `at home (...)`, then `running: 'forward_velocity_controller' active`; **the arm doesn't move**; `/board/tilt_state` reads 0 ± 0.2° on both axes. Below 100% speed it logs that it holds the arm: that's expected.
If it says `refusing to run: ...`, read why; fix the pose, don't loosen `home_tolerance`.

## 8. Stage 1.4: watchdog (slider 100%, hand on the e-stop)

```bash
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.017, tilt_y: 0.0}"   # 1 deg; Ctrl-C after 2 s
```

Pass: the arm stops within 0.25 s of Ctrl-C (watchdog warning in the log); the board stays at ~1°. If it keeps moving: **e-stop**.
Then Ctrl-C `tilt_control`: `ros2 topic echo /forward_velocity_controller/commands` shows zeros. Level the board with the pendant before restarting it.

## 9. Early sign check with the ball (optional, ~1 min; stage 3.1 done early)

Checks `mount.grasp_rpy` before any camera is up. `tilt_control` running, slider 100%, ball in the middle of the board, hand on the e-stop. Signs from `docs/interfaces.md` (Contract 4):

```bash
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.017, tilt_y: 0.0}"   # Ctrl-C after 2 s
```
Pass: the ball rolls toward **+x, away from the handle**. Level the board again (publish `{tilt_x: 0.0, tilt_y: 0.0}` for 2 s), then:

```bash
ros2 topic pub -r 60 /board/tilt_cmd maze_interfaces/msg/BoardTilt "{tilt_x: 0.0, tilt_y: 0.017}"   # Ctrl-C after 2 s
```
Pass: the ball rolls toward **+y: to the left, seen from the handle side** looking across the board.

| Result | Meaning |
|---|---|
| both right | `grasp_rpy` is right; go on with 1.5 / 1.6 |
| only `tilt_x` reversed | the gripper yaw is off by 180° (the model's board y and z point the wrong way, and `tilt_x` turns about board y): set `grasp_rpy` back to `[3.141593, -1.570796, 0.0]` |
| `tilt_y` reversed, or both | something else in the model: stop and report |

## 10. Option: the `maze-sim` image from Docker Hub (on the host, not in `ros2`)

The laptop's image, pushed 2026-12-03. Public, so no login. It has no casadi (stage 5 MPC needs it).

```bash
df -h /run/user/$(id -u)   # needs ~4 GB free
distrobox create --name maze-sim --image docker.io/leokim10073/maze-sim:latest --nvidia --additional-flags "--env PYTHONNOUSERSITE=1"
distrobox enter maze-sim
export ROS_DOMAIN_ID=28    # inside maze-sim, every terminal
```

podman's storage here is under `/run/user/...`, so the image may be gone after a reboot: pull it again.

## Notes

- `tilt_control_real.yaml`: `home_joints` and `mount.grasp_rpy` fixed for the lab pose. At 1.3, `/board/tilt_state` should read 0 ± 0.2° on both axes; confirm the tilt signs against ArUco in 1.6 (`tilt_probe`) before any closed loop.
- Perception (camera, ball tracking, the #45 checks): [PERCEPTION_COMMANDS.md](PERCEPTION_COMMANDS.md), one block at a time; background in [docs/perception_lab.md](docs/perception_lab.md).
