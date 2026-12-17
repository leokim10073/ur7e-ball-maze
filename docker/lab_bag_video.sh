#!/usr/bin/env bash
# lab_bag_video.sh [bag dir or folder of bags] [--plain] [--force] [--crf N]: robot-run bags -> mp4s with the
# path and ball trail drawn on the camera image (src/maze_bringup/scripts/bag_video.py; each mp4 next to its bag).
# No path: today's bags, bags/<YYYYMMDD>. Paths are relative to the repo. Bags with an mp4 already are skipped.
# On the lab machine, inside distrobox ros2:  ln -sf <repo>/docker/lab_bag_video.sh ~/bag_video.sh
REPO=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
cd "$REPO" || exit 1
[ -f ~/maze_env.sh ] && source ~/maze_env.sh
source install/setup.bash
if [ $# -eq 0 ] || [[ $1 == -* ]]; then
    set -- "bags/$(date +%Y%m%d)" "$@"
fi
exec nice -n 10 python3 src/maze_bringup/scripts/bag_video.py "$@"
