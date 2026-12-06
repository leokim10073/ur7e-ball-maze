#!/usr/bin/env bash
# Lock the C922's focus, exposure and white balance for perception (P6, docs/perception_lab.md).
#
#   ros2 run maze_perception c922_setup.sh [/dev/videoN]        # default: the first C922 found
#   FOCUS=10 EXPOSURE=80 GAIN=150 WB=2000 ros2 run maze_perception c922_setup.sh  # other values
#
# Why: autofocus hunting blurs the ArUco markers past reading (P5: from 2.5 px of blur the board is
# lost), auto exposure drops 60 fps to 30 in dim light and lets the board clip to white, and auto
# white balance changes the floor color under the ball finder. Run it after the camera has started
# (usb_cam sets controls of its own at start); the values stay until the camera is unplugged.
#
# FOCUS     focus_absolute, 0 (far) .. 250 (near); the board is about 1 m away. Default 10,
#           the focus config/c922_calibration.yaml was taken at: change it and recalibrate.
# EXPOSURE  exposure time in 100 us units; at most 166 for 60 fps (and see below). Default 100 (10 ms: a ball at
#           0.3 m/s smears 3 mm). Raise it if the image is too dark, keep the floor below white.
# GAIN      0 .. 255. Default 100: in manual exposure the C922 drops gain to 0, and the black
#           printed board then comes out too dark to find the ball on. Raise it before EXPOSURE,
#           which costs motion blur and, past 166, the frame rate.
# WB        white balance temperature, K. Default 2000: the yellow floor (2026-12-06) clips its red
#           channel at 4000 (80% of the board), which turns the shadow along the walls into another
#           hue and costs the ball finder the ball there. Lower K = less red, more blue.
# Exposure <= 166 is not enough for 60 fps: the C922 also drops to 30 fps when the image is too dark
# (frame mean below ~120 of 255). Find values for the room with c922_sweep (before the launch).
# At the end the frame rate is measured (from /camera/camera_info while usb_cam runs, else by
# streaming the device) and a WARN printed below 55 fps.
# Kernel versions name the controls differently (focus_auto / focus_automatic_continuous, ...);
# each setting tries every name it is known by.
set -euo pipefail

FOCUS="${FOCUS:-10}"
EXPOSURE="${EXPOSURE:-100}"
GAIN="${GAIN:-100}"
WB="${WB:-2000}"

command -v v4l2-ctl >/dev/null || { echo "v4l2-ctl missing: sudo apt install v4l-utils" >&2; exit 1; }

DEV="${1:-}"
if [[ -z "$DEV" ]]; then
  DEV="$(v4l2-ctl --list-devices 2>/dev/null | awk '/C922/ {getline; print $1; exit}')"
  [[ -n "$DEV" ]] || { echo "no C922 found (v4l2-ctl --list-devices); pass the device" >&2; exit 1; }
fi
echo "C922 at $DEV"
CTRLS="$(v4l2-ctl -d "$DEV" --list-ctrls)"

set_ctrl() {  # set_ctrl VALUE NAME [NAME ...]: the first name this camera has
  local value="$1"; shift
  for name in "$@"; do
    if grep -qE "^\s*${name}\b" <<<"$CTRLS"; then
      v4l2-ctl -d "$DEV" -c "${name}=${value}" && echo "  ${name}=${value}"
      return 0
    fi
  done
  echo "  (none of $* on this camera)" >&2
}

# automatic modes off first, or the manual values are ignored
set_ctrl 0 focus_automatic_continuous focus_auto
set_ctrl "$FOCUS" focus_absolute
set_ctrl 1 auto_exposure exposure_auto                    # 1 = manual
set_ctrl 0 exposure_dynamic_framerate exposure_auto_priority  # keep 60 fps
set_ctrl "$EXPOSURE" exposure_time_absolute exposure_absolute
set_ctrl "$GAIN" gain
set_ctrl 0 white_balance_automatic white_balance_temperature_auto
set_ctrl "$WB" white_balance_temperature
set_ctrl 2 power_line_frequency                           # 60 Hz mains (US): no flicker bands

echo
v4l2-ctl -d "$DEV" --list-ctrls | grep -E "focus|exposure|gain|white_balance|power_line"

# measure the frame rate: the C922 takes about a second to switch between 30 and 60 fps
sleep 1.5
FPS=""
if v4l2-ctl -d "$DEV" --set-fmt-video=width=1280,height=720,pixelformat=MJPG --set-parm=60 >/dev/null 2>&1; then
  FPS="$(v4l2-ctl -d "$DEV" --stream-mmap --stream-count=180 2>&1 | grep -oE '[0-9.]+ fps' | tail -1 | cut -d' ' -f1 || true)"
  SRC="streaming $DEV"
fi
if [[ -z "$FPS" ]] && command -v ros2 >/dev/null; then  # the device is busy: usb_cam has it
  FPS="$(timeout 6 ros2 topic hz /camera/camera_info 2>/dev/null | awk '/average rate/ {r=$3} END {print r}' || true)"
  SRC="/camera/camera_info"
fi
echo
if [[ -z "$FPS" ]]; then
  echo "frame rate not measured (device busy and no /camera/camera_info): check with p6_check stream"
elif awk -v f="$FPS" 'BEGIN {exit !(f < 55)}'; then
  echo "WARN ${FPS} fps (${SRC}), not 60: the image is too dark for the C922 (it needs a frame mean of"
  echo "     ~120 of 255) or EXPOSURE is over 166. Raise GAIN/EXPOSURE or add light;"
  echo "     c922_sweep (with usb_cam stopped) finds values for this room."
else
  echo "${FPS} fps (${SRC})"
fi
