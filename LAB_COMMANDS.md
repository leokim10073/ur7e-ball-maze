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
colcon build --packages-up-to maze_bringup --packages-skip maze_sim_nodes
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

## Notes

- `tilt_control_real.yaml`: `home_joints` and `mount.grasp_rpy` fixed for the lab pose. At 1.3, `/board/tilt_state` should read 0 ± 0.2° on both axes; confirm the tilt signs against ArUco in 1.6 (`tilt_probe`) before any closed loop.
- Camera calibration (stage 0.9) and perception: [docs/perception_lab.md](docs/perception_lab.md), with `video_device:=<dev>`.
