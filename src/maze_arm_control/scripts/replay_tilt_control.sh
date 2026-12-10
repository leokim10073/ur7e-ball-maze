#!/usr/bin/env bash
# replay_tilt_control.sh <bag dir> <out dir>: rebuild the joint velocity commands tilt_control sent during a
# recorded run. Plays the bag's /joint_states and /board/tilt_cmd at real speed into a real tilt_control
# (tilt_control_real.yaml) with a fake controller manager and speed scaling 100 %, in its own ROS domain,
# and records /forward_velocity_controller/commands, /tilt_control/phase and /board/tilt_cmd to <out dir>.
# Check the result with: replay_check <bag dir> <out dir>.  Run from the repo root, workspace sourced.
set -euo pipefail
BAG=${1:?usage: replay_tilt_control.sh <bag dir> <out dir>}
OUT=${2:?usage: replay_tilt_control.sh <bag dir> <out dir>}
HERE=$(dirname "$(readlink -f "$0")")
PARAMS=${PARAMS:-$PWD/tilt_control_real.yaml}
export ROS_DOMAIN_ID=${REPLAY_DOMAIN:-81} ROS_LOCALHOST_ONLY=1
[ -e "$OUT" ] && { echo "$OUT exists" >&2; exit 1; }
LOG=$OUT.log
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 1
            for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT

python3 "$HERE/fake_controller_manager.py" > "$LOG.cm" 2>&1 & pids+=($!)
ros2 run maze_arm_control tilt_control --ros-args --params-file "$PARAMS" -p use_sim_time:=false > "$LOG" 2>&1 & pids+=($!)
ros2 bag record -o "$OUT" /forward_velocity_controller/commands /tilt_control/phase /board/tilt_cmd \
    > "$LOG.rec" 2>&1 & pids+=($!)
sleep 2
python3 "$HERE/replay_preroll.py" "$BAG" 2.0
grep -q "running:" "$LOG" || { echo "tilt_control not running after the preroll:" >&2; tail -5 "$LOG" >&2; exit 1; }
ros2 bag play "$BAG" --topics /joint_states /board/tilt_cmd > "$LOG.play" 2>&1
sleep 0.5
echo "replayed $BAG -> $OUT ($(grep -c . "$LOG") log lines; phase changes: $(grep -cE 'running:|halted|refusing' "$LOG"))"
