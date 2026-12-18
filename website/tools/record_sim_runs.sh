#!/bin/bash
# MuJoCo footage for the website's corner comparison: one L2 run per controller (PID, LQR, MPC) with the
# sim's overhead camera recorded. Same code path as the 12/10 batch (batch_sim), start offset 0.
# Run inside the maze-sim distrobox from the repo root, with no other sim running:
#   bash website/tools/record_sim_runs.sh
# Needs a workspace built from the current src (WS_INSTALL, default install; build it with
#   colcon build --symlink-install --build-base runs/ws/build --install-base runs/ws/install).
# Check runs.csv afterwards: state_rate_hz should be about 62 and latency_median_ms about 16, as in the
# 12/10 batch. A slower machine gives worse runs (build_sim_clips.py skips them). On a ThinkPad X1
# (i7-1185G7) it reached only 27 to 40 Hz and the MPC missed its 12 ms solve budget.
# Output: runs/website_sim_<time>/ (camera.mp4, camera_stamps.csv, batch_sim folders). Then:
#   python3 website/tools/build_sim_clips.py runs/website_sim_<time>
set -e
source /opt/ros/humble/setup.bash
source ${WS_INSTALL:-install}/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-84} ROS_LOCALHOST_ONLY=1
OUT=${OUT:-runs/website_sim_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$OUT"
nice -n 19 python3 website/tools/sim_recorder.py "$OUT/camera.mp4" "$OUT/camera_stamps.csv" "$OUT/board_pose.csv" > "$OUT/recorder.log" 2>&1 &
REC=$!
ros2 run maze_bringup batch_sim --level L2 --controllers ${CONTROLLERS:-pid lqr mpc} --runs 1 --seed 1 --jitter-mm 0 \
    --timeout 90 ${MPC_PYTHONPATH:+--mpc-pythonpath "$MPC_PYTHONPATH"} --out "$OUT" > "$OUT/batch_sim.log" 2>&1
STATUS=$?
kill -INT $REC; wait $REC || true
echo "batch_sim exit $STATUS, output in $OUT"; tail -1 "$OUT/recorder.log"
