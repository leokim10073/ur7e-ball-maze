#!/usr/bin/env bash
# lab_run_ctrl.sh <pid|lqr|mpc> <level L1|L2> <run#> [notes]: planner + ball controller + run_report for one
# robot run, with the camera, perception and tilt_control already up (full_chain controller:=none, terminal A).
# On the lab machine, inside distrobox ros2:  ln -sf <repo>/docker/lab_run_ctrl.sh ~/run_ctrl.sh
#   TAG=<name> (env): label robot_<ctrl>_<TAG>_<level>_<run>, out_dir runs/robot_<date>/<ctrl>_<TAG> (A/B variants).
#   CHECK_ONLY=1 (env): run the pre-run checks below and stop.
#   RECORD=1 (env): record a bag (default: none). The run records maze_perception's record.sh topics (compressed camera
#     images, /ball/state, tilt, joints, path; ~11 MB/s, does not slow perception: 59 Hz either way, 2026-12-09)
#     to bags/<date>/<ctrl>[_TAG]/<level>_run<n>_<time>/ (bags/ is git-ignored, outside runs/ so log pushes skip it).
# Logs: runs/robot_<date>/<ctrl>[_TAG]/logs/<time>_<level>_run<n>.{planner,<ctrl>,report}.log
# Ctrl-C (or the run ending) stops the planner and the controller too.
#
# Pre-run checks (2026-12-09: a PID run started while tilt_control was not running; the command reached
# 4.58 deg and the board stayed level):
#   1. forward_velocity_controller active; if not (freedrive or the trajectory controller left on), switch to it.
#   2. tilt_control running: /tilt_control/phase (latched) says "running". It halts for good once
#      forward_velocity_controller goes inactive, so after freedrive or going home, restart terminal A.
#      No message (tilt_control not up, crashed, or built before the phase topic) also stops the run.
#   3. speed slider at 100 %.
# A failed check prints why and the run does not start. The arm's home pose is not checked here.
set -m
set -o pipefail
CTRL=${1:?usage: lab_run_ctrl.sh <pid|lqr|mpc> <L1|L2> <run#> [notes]}
LEVEL=${2:-L1}
RUN=${3:-1}
NOTES=${4:-}
TIMEOUT=$([ "$LEVEL" = L2 ] && echo 90.0 || echo 60.0)

REPO=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
cd "$REPO" || exit 1
[ -f ~/maze_env.sh ] && source ~/maze_env.sh
source install/setup.bash

# --- pre-run checks ---
VEL=forward_velocity_controller
# list_controllers colors its lines (ANSI codes even into a pipe): "<name>  <type>  <state>"
ctrl_state() { ros2 control list_controllers 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g' | awk -v n="$1" '$1 == n {print $NF}'; }
if [ "$(ctrl_state $VEL)" != active ]; then
    off=()
    for c in freedrive_mode_controller scaled_joint_trajectory_controller; do
        [ "$(ctrl_state $c)" = active ] && off+=("$c")
    done
    echo "check: $VEL not active, switching to it (deactivating: ${off[*]:-none})"
    switch=(ros2 control switch_controllers --activate $VEL)
    [ ${#off[@]} -gt 0 ] && switch+=(--deactivate "${off[@]}")
    if ! "${switch[@]}" || [ "$(ctrl_state $VEL)" != active ]; then
        echo "WARN: could not activate $VEL. Not starting."; exit 1
    fi
fi
PHASE=$(timeout 5 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
    /tilt_control/phase std_msgs/msg/String 2>/dev/null | sed -n 's/^data: *//p')
if [ "$PHASE" != running ]; then
    echo "WARN: tilt_control is not running (phase: ${PHASE:-no message in 5 s}). Not starting."
    echo "      Restart terminal A (full_chain), with the arm at home."
    exit 1
fi
if ! ros2 service call /io_and_status_controller/set_speed_slider ur_msgs/srv/SetSpeedSliderFraction \
        "{speed_slider_fraction: 1.0}" 2>&1 | grep -q "success=True"; then
    echo "WARN: could not set the speed slider to 100 %. Not starting."; exit 1
fi
echo "check: $VEL active, tilt_control running, speed slider 100 %"
[ -n "${CHECK_ONLY:-}" ] && exit 0

DAY=$(date +%Y%m%d)
SUF=${TAG:+_$TAG}
COMMIT=$(git rev-parse --short HEAD)
BR=$(git branch --show-current)
# detached HEAD (e.g. git switch --detach origin/<branch>): name the remote branch it sits on
[ -n "$BR" ] || BR=$(git branch -r --points-at HEAD 2>/dev/null | grep -v -- '->' | head -1 | sed 's#^ *origin/##')
[ -n "$BR" ] || BR=detached
OUT=runs/robot_$DAY/$CTRL$SUF
LOGDIR=$OUT/logs
mkdir -p "$LOGDIR"
LOG=$LOGDIR/$(date +%H%M%S)_${LEVEL}_run$RUN
NOTES="$BR@$COMMIT${NOTES:+; $NOTES}"
# the value is parsed as YAML: quote it so '@', ':' or '#' in it stay text
NOTE_ARG=(-p "notes:='${NOTES//\'/}'")

P4=
if [ "${RECORD:-0}" != 0 ]; then
    mkdir -p "bags/$DAY/$CTRL$SUF"
    # stdin from /dev/null: a background job that reads the terminal is stopped (SIGTTIN) and never writes the bag
    ros2 run maze_perception record.sh "$DAY/$CTRL$SUF/${LEVEL}_run$RUN" > "$LOG.record.log" 2>&1 < /dev/null &
    P4=$!
    sleep 2  # record.sh lists the topics first; the bag should start before the run
fi

ros2 launch maze_planning planner.launch.py use_sim_time:=false > "$LOG.planner.log" 2>&1 &
P1=$!
ros2 launch maze_control "$CTRL.launch.py" use_sim_time:=false > "$LOG.$CTRL.log" 2>&1 &
P2=$!
tail -F -n +1 "$LOG.$CTRL.log" 2>/dev/null | grep --line-buffered -E "status|ERROR|WARN|rror" &
P3=$(jobs -p %%)  # the pipeline just started (not %3: with the bag recorder it is job 4)

cleanup() {
    kill -TERM -"$P3" 2>/dev/null
    kill -INT -"$P1" -"$P2" 2>/dev/null
    sleep 2
    kill -TERM -"$P1" -"$P2" 2>/dev/null
    if [ -n "$P4" ]; then
        # the bag writes its metadata on SIGINT: let it finish (TERM would leave it without metadata.yaml)
        kill -INT -"$P4" 2>/dev/null
        for _ in $(seq 20); do kill -0 -"$P4" 2>/dev/null || break; sleep 0.5; done
        kill -TERM -"$P4" 2>/dev/null
    fi
    wait 2>/dev/null
    echo "... logs: $LOG.*"
    [ -n "$P4" ] && echo "... bag: $(sed -n 's/^recording to \([^:]*\):.*/\1/p' "$LOG.record.log")"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

ros2 run maze_bringup run_report --ros-args \
    -p label:="robot_${CTRL}${SUF}_${LEVEL}_${RUN}" -p platform:=robot \
    -p controller:="$CTRL" -p controller_config:="$CTRL.yaml" -p level:="$LEVEL" -p ball_radius:=0.0125 \
    -p timeout:="$TIMEOUT" -p run:="$RUN" "${NOTE_ARG[@]}" -p out_dir:="$OUT" 2>&1 | tee "$LOG.report.log"
