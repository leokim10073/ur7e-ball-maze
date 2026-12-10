#!/usr/bin/env bash
# Set up the lab's `ros2` distrobox (EE106A UR stations) to run the real-robot chain.
#
#   distrobox enter ros2
#   cd <repo> && ./docker/lab_ros2_setup.sh
#   source ~/maze_env.sh          # in every terminal, then use ros2 as usual
#
# The lab machine has no podman, so the maze-sim image (docker/Containerfile) can't be built there.
# This adds only what the robot side needs to the lab container (checked 2026-12-03: Humble,
# ur_robot_driver, ur7e_utils, ROS_DOMAIN_ID 28, numpy 1.21, OpenCV 4.5.4, sudo works):
#   - apt: usb_cam (the C922), v4l-utils (c922_setup.sh), camera_calibration, image_transport_plugins
#   - Python, in its own folder on PYTHONPATH (the lab's Python stays untouched): OpenCV 4.10
#     (4.5 has no cv2.aruco.ArucoDetector and misses the markers) and casadi for the MPC, same pins
#     as docker/Containerfile. --no-deps keeps the system numpy 1.21 that the apt packages use.
#     PYTHONPATH, not a venv: ros2 run starts our nodes with /usr/bin/python3, which ignores a venv.
#   - colcon build of the robot packages. maze_sim_nodes (the MuJoCo plugin) is ignored: the lab
#     container has no mujoco_ros2_control, and full_chain sim:=false doesn't use it. Ignore, not
#     skip: with --packages-skip, maze_sim_bringup fails looking for maze_sim_nodes' install.
# Safe to rerun.
set -euo pipefail
cd "$(dirname "$0")/.."
REPO="$(pwd)"
PYLIBS="${MAZE_PYLIBS:-$HOME/maze_pylibs}"
ENV_FILE="$HOME/maze_env.sh"

if [ "${CONTAINER_ID:-}" != "ros2" ]; then
    echo "Run this inside the lab container: distrobox enter ros2 (CONTAINER_ID is '${CONTAINER_ID:-unset}')" >&2
    exit 1
fi

echo "== apt"
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends \
    ros-humble-usb-cam \
    ros-humble-camera-calibration \
    ros-humble-image-transport-plugins \
    v4l-utils \
    libopencv-contrib-dev \
    python3-pip

echo "== python packages in $PYLIBS"
python3 -m pip install -q --upgrade --no-deps --target "$PYLIBS" \
    opencv-contrib-python-headless==4.10.0.84 \
    casadi==3.6.7

cat > "$ENV_FILE" <<EOF
# Written by $REPO/docker/lab_ros2_setup.sh. Source in every terminal inside distrobox ros2.
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PYLIBS\${PYTHONPATH:+:\$PYTHONPATH}"
# no MuJoCo here: package.xml drops the sim dependencies, so colcon builds maze_arm_control and maze_bringup
export MAZE_NO_SIM=1
if [ -f "$REPO/install/setup.bash" ]; then source "$REPO/install/setup.bash"; fi
EOF

# ROS setup files read unset variables and return non-zero, so -e and -u are off while sourcing them
set +eu
# shellcheck disable=SC1090
source "$ENV_FILE"
set -eu
python3 - <<'EOF'
import casadi, cv2, numpy, rclpy
assert hasattr(cv2.aruco, "ArucoDetector"), f"OpenCV {cv2.__version__} has no ArucoDetector"
assert numpy.__version__.startswith("1."), f"numpy {numpy.__version__}: the apt packages need 1.x"
print(f"numpy {numpy.__version__}, OpenCV {cv2.__version__}, casadi {casadi.__version__}, rclpy ok")
EOF

echo "== colcon build"
colcon build --symlink-install --packages-up-to maze_bringup --packages-ignore maze_sim_nodes

cat <<EOF

Done. In every terminal (inside distrobox ros2):  source $ENV_FILE
ROS_DOMAIN_ID is ${ROS_DOMAIN_ID:-unset} here; the arm (ur7e_utils enable_comms) must use the same.
EOF
