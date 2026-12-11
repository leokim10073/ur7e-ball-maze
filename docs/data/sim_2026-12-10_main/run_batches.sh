#!/bin/bash
# Sim batches on latest main (ee70941): L1 and L2, PID/LQR/MPC, 5 runs each. One sim at a time.

cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1
MPC=/home/leo/.local/lib/python3.10/site-packages
ros2 run maze_bringup batch_sim --level L1 --controllers pid lqr mpc --runs 5 --seed 1 --jitter-mm 3 \
    --mpc-pythonpath $MPC --out docs/data/sim_2026-12-10_main/L1 > docs/data/sim_2026-12-10_main/L1.log 2>&1
echo "L1 exit $?"
ros2 run maze_bringup batch_sim --level L2 --controllers pid lqr mpc --runs 5 --seed 1 --jitter-mm 3 --timeout 90 \
    --mpc-pythonpath $MPC --out docs/data/sim_2026-12-10_main/L2 > docs/data/sim_2026-12-10_main/L2.log 2>&1
echo "L2 exit $?"
