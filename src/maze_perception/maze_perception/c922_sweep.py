"""Find C922 exposure and gain values that keep 60 fps under this room's light (docs/perception_lab.md).

    ros2 run maze_perception c922_sweep [/dev/videoN] [--gains 0,64,..] [--exposures 20,40,..] [--wb 2000]

Run it BEFORE real.launch.py, with usb_cam stopped: only one program can stream the camera.
Put the board (with its four markers) under the camera first, lit as it will be for the runs.

Why: the C922 firmware drops from 60 to 30 fps when the image is too dark (frame mean below
~120 of 255, measured 2026-12-05), whatever exposure_dynamic_framerate says, and it needs the
exposure at most 166 (16.6 ms) for 60 fps. Brightness comes from exposure times gain: a short
exposure blurs the rolling ball less, a low gain is less noisy, and neither may clip the floor or
the ball to white or lose the ArUco markers.

Clipping is counted per color channel, not on the gray level: the yellow floor (2026-12-06) had its
red channel at 255 on 80% of the board while its gray level stayed near 214, and a clipped channel
turns the floor's shadow along the walls into another hue, which the ball finder takes for the ball
(ball found in 31% of frames). The white balance (--wb) moves that: a low temperature takes red
down and blue up at the same brightness, so a warm floor reaches 60 fps without clipping.

For each gain x exposure the sweep discards 0.5 s of frames, counts frames over --seconds to get
the real frame rate, then decodes a few frames for the mean brightness, the share of saturated
pixels and the markers found. It prints a table, writes a CSV, recommends the setting with
>= 55 fps, no clipping and all markers, then the shortest exposure, then the lowest gain, and
prints the c922_setup.sh command for it. At the end the recommended setting is left applied.
Exit status: 0 recommended, 2 only a compromise at 60 fps (missing markers or clipping), 1 no 60 fps.
"""

import argparse
import csv
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence

import cv2
import numpy as np

MIN_FPS = 55.0
SATURATED = 250  # level counted as clipped, in any one color channel
MAX_SATURATED_PCT = 1.0  # % of pixels with a channel at or above SATURATED before a setting counts as clipping
DEFAULT_GAINS = (0, 50, 100, 150, 200, 255)
DEFAULT_EXPOSURES = (20, 40, 60, 80, 100, 125, 166)
EXPOSURE_MAX = 166  # 100 us units; above this the C922 cannot do 60 fps
FOCUS = 10  # c922_setup.sh default: the focus c922_calibration.yaml was taken at
DEFAULT_WB = 2000  # K; lab value for the yellow floor (2026-12-06), see the module doc


@dataclass
class Result:
    gain: int
    exposure: int
    fps: float
    mean: float
    saturated_pct: float
    markers: int

    def ok(self, need_markers: int) -> bool:
        return (self.fps >= MIN_FPS and self.saturated_pct <= MAX_SATURATED_PCT
                and self.markers >= need_markers)


def find_c922() -> Optional[str]:
    """The first /dev/video node of a C922, as c922_setup.sh finds it."""
    try:
        out = subprocess.run(["v4l2-ctl", "--list-devices"], capture_output=True, text=True).stdout
    except FileNotFoundError:
        sys.exit("v4l2-ctl missing: sudo apt install v4l-utils")
    lines = out.splitlines()
    for i, line in enumerate(lines):
        if "C922" in line and i + 1 < len(lines):
            return lines[i + 1].strip()
    return None


class Controls:
    """v4l2-ctl controls, each tried under every name kernels give it (as c922_setup.sh does)."""

    def __init__(self, dev: str):
        self.dev = dev
        out = subprocess.run(["v4l2-ctl", "-d", dev, "--list-ctrls"], capture_output=True, text=True).stdout
        self.names = set(re.findall(r"^\s*(\w+)\s+0x", out, re.M))

    def set(self, value: int, *names: str) -> None:
        for name in names:
            if name in self.names:
                subprocess.run(["v4l2-ctl", "-d", self.dev, "-c", f"{name}={value}"], check=True)
                return
        print(f"  (none of {', '.join(names)} on this camera)", file=sys.stderr)

    def lock(self, wb: int) -> None:
        self.set(0, "focus_automatic_continuous", "focus_auto")
        self.set(FOCUS, "focus_absolute")
        self.set(1, "auto_exposure", "exposure_auto")  # 1 = manual
        self.set(0, "exposure_dynamic_framerate", "exposure_auto_priority")
        self.set(0, "white_balance_automatic", "white_balance_temperature_auto")
        self.set(wb, "white_balance_temperature")
        self.set(2, "power_line_frequency")  # 60 Hz mains

    def apply(self, gain: int, exposure: int) -> None:
        self.set(exposure, "exposure_time_absolute", "exposure_absolute")
        self.set(gain, "gain")


def open_camera(dev: str) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        sys.exit(f"cannot open {dev}: is usb_cam (real.launch.py) still running? Stop it first.")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if (w, h) != (1280, 720):
        sys.exit(f"{dev} gives {w}x{h}, not 1280x720: is it the C922's capture node?")
    return cap


def board_mask(shape, corners) -> Optional[np.ndarray]:
    """The board's area in the image (hull of 3+ markers' corners), or None."""
    if len(corners) < 3:
        return None
    mask = np.zeros(shape[:2], np.uint8)
    hull = cv2.convexHull(np.concatenate(list(corners.values())).astype(np.int32))
    cv2.fillConvexPoly(mask, hull, 1)
    return mask.astype(bool)


def clipped(image: np.ndarray) -> np.ndarray:
    """Per pixel: any channel (or the gray level, for a gray image) >= SATURATED."""
    return (image.max(axis=2) if image.ndim == 3 else image) >= SATURATED


def saturated_pct(image: np.ndarray, mask: Optional[np.ndarray] = None) -> float:
    """% of pixels (in mask, if given) with a channel >= SATURATED (image: BGR or gray)."""
    px = clipped(image) if mask is None else clipped(image)[mask]
    return 100.0 * float(np.count_nonzero(px)) / max(px.size, 1)


def preview(frame: np.ndarray) -> np.ndarray:
    """Half-size copy with the saturated pixels (any channel) painted magenta."""
    small = cv2.resize(frame, (frame.shape[1] // 2, frame.shape[0] // 2), interpolation=cv2.INTER_AREA)
    small[clipped(small)] = (255, 0, 255)
    return small


def measure(cap: cv2.VideoCapture, detector, seconds: float, settle: float = 1.0, decoded: int = 3):
    """(fps, mean, saturated %, most markers in one frame, preview image).

    The frame rate is timed on grabs only, without decoding. The firmware takes up to ~1 s to
    switch between 30 and 60 fps after a change, hence the settle time. Saturation is counted on the
    board (the markers' hull) when 3+ markers are seen, else on the whole frame.
    """
    t_end = time.monotonic() + settle
    while time.monotonic() < t_end:
        cap.grab()
    stamps = []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        if cap.grab():
            stamps.append(time.monotonic())
    fps = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0
    means, sats, markers, last = [], [], 0, None
    for _ in range(decoded):
        ok, frame = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found = detector.detect(gray) if detector is not None else {}
        markers = max(markers, len(found))
        means.append(float(frame.mean()))
        sats.append(saturated_pct(frame, board_mask(gray.shape, found)))
        last = frame
    if not means:
        return fps, float("nan"), float("nan"), 0, None
    return fps, float(np.mean(means)), float(np.mean(sats)), markers, preview(last)


def recommend(results: Sequence[Result], need_markers: int) -> Optional[Result]:
    """60 fps, no clipping, all markers; then the shortest exposure; then the lowest gain."""
    good = [r for r in results if r.ok(need_markers)]
    return min(good, key=lambda r: (r.exposure, r.gain)) if good else None


def fallback(results: Sequence[Result]) -> Optional[Result]:
    """No setting passes: the 60 fps one with the most markers, then the least clipping."""
    fast = [r for r in results if r.fps >= MIN_FPS]
    return min(fast, key=lambda r: (-r.markers, round(r.saturated_pct, 1), r.exposure, r.gain)) if fast else None


def make_detector(config: Optional[str]):
    """(MarkerDetector or None, marker count) from perception.yaml."""
    try:
        from maze_perception.config import load_perception_config
        from maze_perception.markers import MarkerDetector, opencv_version_warning
        if config is None:
            from ament_index_python.packages import get_package_share_directory
            config = str(Path(get_package_share_directory("maze_perception")) / "config" / "perception.yaml")
        board = load_perception_config(config).board
        warn = opencv_version_warning()
        if warn:
            print("WARN " + warn, file=sys.stderr)
        return MarkerDetector(board.dictionary, board.markers.keys()), len(board.markers)
    except Exception as e:  # noqa: BLE001 - the sweep is still useful without markers
        print(f"WARN no marker detection ({e}); pass --config perception.yaml", file=sys.stderr)
        return None, 0


def _ints(text: str) -> List[int]:
    return [int(v) for v in text.split(",") if v.strip()]


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Sweep the C922's gain x exposure and recommend values that keep 60 fps. "
                    "Run it before real.launch.py, with usb_cam stopped: the camera can only be "
                    "open in one program at a time.",
        epilog="Then: ros2 launch ... real.launch.py, and EXPOSURE=.. GAIN=.. WB=.. "
               "ros2 run maze_perception c922_setup.sh <dev> with the printed values.")
    ap.add_argument("device", nargs="?", default=None, help="default: the first C922 found")
    ap.add_argument("--gains", default=",".join(map(str, DEFAULT_GAINS)), help="0..255, comma-separated")
    ap.add_argument("--exposures", default=",".join(map(str, DEFAULT_EXPOSURES)),
                    help=f"100 us units, comma-separated, each <= {EXPOSURE_MAX}")
    ap.add_argument("--wb", type=int, default=DEFAULT_WB,
                    help=f"white balance temperature held during the sweep, K (2000..6500, default {DEFAULT_WB})")
    ap.add_argument("--seconds", type=float, default=2.0, help="frame-rate window per setting")
    ap.add_argument("--config", default=None, help="perception.yaml (default: the installed one)")
    ap.add_argument("--csv", default="c922_sweep.csv", help="where to write the table")
    ap.add_argument("--png", default="c922_sweep.png",
                    help="the recommended setting's frame, saturated pixels in magenta")
    args = ap.parse_args(argv)

    gains, exposures = _ints(args.gains), _ints(args.exposures)
    if any(not 0 <= g <= 255 for g in gains):
        ap.error("gains must be 0..255")
    if any(not 3 <= e <= EXPOSURE_MAX for e in exposures):
        ap.error(f"exposures must be 3..{EXPOSURE_MAX}: above {EXPOSURE_MAX} the C922 cannot do 60 fps")
    if not 2000 <= args.wb <= 6500:
        ap.error("--wb must be 2000..6500")
    dev = args.device or find_c922()
    if dev is None:
        sys.exit("no C922 found (v4l2-ctl --list-devices); pass the device")

    detector, n_markers = make_detector(args.config)
    n = len(gains) * len(exposures)
    print(f"C922 at {dev}, white balance {args.wb} K: {n} settings, about {n * (args.seconds + 1.2) / 60:.1f} min")
    cap = open_camera(dev)
    ctrls = Controls(dev)
    ctrls.lock(args.wb)

    results: List[Result] = []
    previews = {}
    print(f"{'gain':>5} {'exp':>5} {'fps':>6} {'mean':>6} {'sat%':>6} {'markers':>8}")
    try:
        for g in gains:
            for e in exposures:
                ctrls.apply(g, e)
                fps, mean, sat, markers, img = measure(cap, detector, args.seconds)
                r = Result(g, e, fps, mean, sat, markers)
                results.append(r)
                previews[(g, e)] = img
                flag = "" if fps >= MIN_FPS else "  <- 30 fps" if fps < 45 else "  <- slow"
                if sat > MAX_SATURATED_PCT:
                    flag += "  clipped"
                print(f"{g:5d} {e:5d} {fps:6.1f} {mean:6.1f} {sat:6.2f} {markers:5d}/{n_markers}{flag}",
                      flush=True)
    except KeyboardInterrupt:
        print("\ninterrupted: recommending from the settings measured so far")
    finally:
        cap.release()

    with open(args.csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["gain", "exposure", "fps", "mean", "saturated_pct", "markers"])
        for r in results:
            w.writerow([r.gain, r.exposure, f"{r.fps:.2f}", f"{r.mean:.1f}", f"{r.saturated_pct:.3f}", r.markers])
    print(f"\nwrote {args.csv}")

    fast = [r for r in results if r.fps >= MIN_FPS]
    if fast:
        dark60 = min(r.mean for r in fast)
        print(f"60 fps from a frame mean of {dark60:.0f}; ", end="")
    slow = [r for r in results if r.fps < MIN_FPS]
    if slow:
        print(f"below {MIN_FPS:.0f} fps up to a mean of {max(r.mean for r in slow):.0f}", end="")
    print()

    if not fast:
        print("\nNO SETTING REACHES 60 fps: the room is too dark for the C922 (it needs a frame mean "
              f"of ~120 with exposure <= {EXPOSURE_MAX}). Add light over the board (room lights on, "
              "a desk lamp) and run this again.")
        ctrls.set(3, "auto_exposure", "exposure_auto")  # back to auto: nothing worth leaving set
        return 1
    best, status = recommend(results, n_markers), 0
    if best is None:
        best, status = fallback(results), 2
        why = []
        if not any(r.markers >= n_markers for r in fast):
            why.append(f"none sees all {n_markers} markers (is the board under the camera, lit?)")
        if not any(r.saturated_pct <= MAX_SATURATED_PCT for r in fast):
            where = "the board" if best.markers >= 3 else "the frame (no board found)"
            why.append(f"all clip over {MAX_SATURATED_PCT:g}% of {where}: see the magenta in {args.png}; "
                       "a lamp or window in view only matters if it is on the board")
        print("\nWARN no 60 fps setting passes: " + "; ".join(why or ["markers and clipping trade off"]))
        print("     More light lets a shorter exposure and a lower gain reach 60 fps.")
    if previews.get((best.gain, best.exposure)) is not None:
        cv2.imwrite(args.png, previews[(best.gain, best.exposure)])
        print(f"wrote {args.png}")
    ctrls.apply(best.gain, best.exposure)
    label = "recommended" if status == 0 else "best of the 60 fps settings"
    print(f"\n{label}: gain {best.gain}, exposure {best.exposure} ({best.exposure / 10:.1f} ms): "
          f"{best.fps:.1f} fps, mean {best.mean:.0f}, {best.saturated_pct:.2f}% saturated, "
          f"{best.markers}/{n_markers} markers (left applied)")
    print("after starting real.launch.py:")
    print(f"  EXPOSURE={best.exposure} GAIN={best.gain} WB={args.wb} ros2 run maze_perception c922_setup.sh {dev}")
    return status


if __name__ == "__main__":
    sys.exit(main())
