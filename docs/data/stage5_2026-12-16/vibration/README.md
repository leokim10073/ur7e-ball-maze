# Board vibration tests, 2026-12-16

Purpose: find what shakes the board at 7-9 Hz in the 12/09 robot runs, and get numbers for an x-axis notch on the tilt command.

## Setup

Code: main a672203. Level L1 on the board. `full_chain sim:=false controller:=none` was running (camera, perception, tilt_control); no ball controller.

Tool: `tilt_probe` (`src/maze_bringup/maze_bringup/tilt_probe.py`, 500 Hz command). It records:
- the command;
- `/board/tilt_state`, the arm FK tilt;
- the ArUco board tilt from `/perception/board_pose`, which comes from the camera;
- `/ball/state`, joint velocities and joint velocity commands.

Camera and perception rates: `/ball/state` 59.3 Hz, `/perception/board_pose` 62.5 Hz, `aruco.csv` 59.4 Hz. The camera runs at about 60 fps.

Tests:
- **Part 1** `20261216_183242_probe_level_x/`: `mode:=level duration:=60.0`. Ball at rest in the L1 goal pocket, board held level. The `_x` in the folder name is only the default axis label.
- **Part 2**, the tap test: skipped (the user's call).
- **Part 3** sine sweep: `mode:=sine duration:=6.0`, 1 s fade in and 1 s fade out. No ball: `/ball/state` tracking is 0 % in every sweep run.
  - Runs: 19, listed in `sweep_index.txt` (axis, Hz, amplitude in deg, folder).
  - Amplitude: 0.25 deg at first. x 7 Hz at 0.25 deg shook the board about 2.5 deg peak to peak, so the remaining runs near and above the x mode used 0.08 deg.
  - No UR faults. tilt_control stayed `running` throughout.
- **Invalid, not used:** `20261216_183850_probe_sine_x/` (x 2 Hz). The UR speed slider was at 20 %, so tilt_control held the arm at zero velocity and the board did not move. tilt_probe does not check the slider.

Analysis: `src/maze_bringup/scripts/vibration_sweep.py docs/data/stage5_2026-12-16/vibration` writes `gain_phase.csv`, `fits.yaml`, `bode.png` and `ringdown.png`.

## Measured

### Part 1: ball velocity noise at rest

- Velocity std: vx 0.38 mm/s, vy 0.47 mm/s.
- 6-12 Hz RMS: vx 0.21 mm/s, vy 0.27 mm/s. The spectrum is flat, with no peak near 9 Hz.
- That noise times kv 0.9 is 0.011 / 0.014 deg of tilt command.
- The 12/09 PID record runs had 6-12 Hz tilt_cmd RMS of x 0.13-0.17 deg and y 0.16-0.23 deg.

### Part 3: gain and phase at the drive frequency

Method: a least-squares sine fit over 2.0-4.9 s after the command starts.
- **State/cmd** is arm FK tilt over the command; **ArUco/cmd** is camera tilt over the command; **board/arm** is ArUco over tilt_state.
- **Cross** is ArUco tilt on the *other* axis at the drive frequency, over the command.
- Phases are lags in degrees, unwrapped along frequency.
- Gain fit uncertainty (2 s.e.) is 0.02-0.16 on ArUco/cmd.

| axis | Hz | amp (deg) | state/cmd | ArUco/cmd | phase | board/arm | cross |
|---|---|---|---|---|---|---|---|
| x | 2 | 0.25 | 1.11 | 1.05 | -21 | 0.94 | 0.06 |
| x | 4 | 0.25 | 1.19 | 1.19 | -55 | 1.00 | 0.09 |
| x | 6 | 0.25 | 1.10 | 1.10 | -123 | 1.00 | 0.02 |
| x | 7 | 0.25 | 0.96 | 4.99 | -344 | 5.2 | 0.44 |
| x | 7 | 0.08 | 0.73 | 5.52 | -236 | 7.6 | 0.62 |
| x | 7.5 | 0.08 | 0.70 | **12.7** | -330 | **18.2** | 1.20 |
| x | 8 | 0.08 | 1.06 | 10.8 | -394 | 10.2 | 0.97 |
| x | 8.5 | 0.08 | 1.05 | 9.2 | -429 | 8.8 | 0.89 |
| x | 9 | 0.08 | 0.98 | 8.2 | -448 | 8.4 | 0.99 |
| x | 10 | 0.08 | 0.77 | 7.3 | -482 | 9.5 | **2.84** |
| x | 12 | 0.08 | 0.65 | 7.1 | -547 | 10.9 | **6.86** |
| y | 2 | 0.25 | 1.11 | 0.95 | -22 | 0.85 | 0.30 |
| y | 4 | 0.25 | 1.20 | 1.11 | -55 | 0.92 | 0.32 |
| y | 6 | 0.25 | 1.19 | 1.21 | -85 | 1.02 | 0.32 |
| y | 7 | 0.08 | 1.07 | 0.89 | -114 | 0.83 | 0.75 |
| y | 8 | 0.08 | 1.00 | 0.88 | -129 | 0.87 | 0.69 |
| y | 9 | 0.08 | 0.94 | 0.88 | -146 | 0.93 | 0.66 |
| y | 10 | 0.25 | 0.65 | 1.11 | -241 | 1.71 | 0.15 |
| y | 12 | 0.25 | 0.41 | 0.88 | -273 | 2.14 | 0.16 |

![gain and phase](bode.png)

### Free ringing after the command ends (x runs at 7-8 Hz)

Method: a damped sine plus constant, fitted to ArUco tilt_x over 6.05-7.0 s after the command starts. The command is 0 from 6.0 s, and the arm FK tilt there moves only 0.02-0.04 deg peak to peak. Each fit uses 55-56 samples at 59.3-59.5 Hz, about 7.5 samples per cycle and about 7.5 cycles.

| run | f_n (Hz) | zeta | start amplitude (deg) | fit RMS (deg) |
|---|---|---|---|---|
| x 7.0 Hz, 0.25 deg | 7.83 | 0.048 | 0.91 | 0.049 |
| x 7.0 Hz, 0.08 deg | 8.24 | 0.026 | 0.39 | 0.019 |
| x 7.5 Hz, 0.08 deg | 8.06 | 0.035 | 0.68 | 0.040 |
| x 8.0 Hz, 0.08 deg | 8.19 | 0.024 | 0.39 | 0.029 |

![ring-down](ringdown.png)

### Half-power width of the board/arm peak (x)

- Peak 18.2x at 7.5 Hz. Half-power crossings, interpolated linearly, at 7.25 and 7.83 Hz.
- That gives f_n 7.5 Hz and zeta 0.039.
- Only three points lie in the peak (7, 7.5 and 8 Hz, 0.5 Hz apart), so this estimate is coarse.

## Inferred

1. **Rest noise does not cause the 6-12 Hz in tilt_cmd.** It is about 15x too small. During 12/09 runs the ball's velocity really oscillated at 7-10 Hz.
2. **The arm joints do not resonate; the board does, past the arm.** tilt_state stays at 0.65-1.2x from 2 to 12 Hz on both axes. ArUco x jumps to 12.7x at 7.5 Hz, so the flexible part sits between the tool flange and the board: the gripper or the board mount. The arm FK dips to about 0.7x at 7-7.5 Hz, consistent with the board mode loading the wrist.
3. **The x mode.**
   - **f_n:** about 8.1-8.2 Hz at small amplitude (board around 0.4 deg). At 0.9 deg it is lower, about 7.8 Hz, so the mode softens with amplitude.
   - **zeta:** about 0.025-0.035 at small amplitude, about 0.05 at the larger amplitude.
   - **Reliability:** the ring-down fits are clean. Their formal errors (f_n ±0.02 Hz, zeta ±0.002) understate the real spread, so use the run-to-run range.
   - **Camera rate:** 60 fps against 8 Hz is about 7.5 samples per cycle, enough for a parametric damped-sine fit (Nyquist is 30 Hz). Camera timestamp jitter and the about 0.014 deg ArUco noise mostly affect zeta.
   - **The 0.25 deg run:** its decaying offset is not in the model, which probably inflates its zeta.
   - **Half-power estimate** (7.5 Hz, 0.039): consistent in size but coarse. The forced peak also sits below the free f_n because the 0.25 deg / 0.08 deg points mix amplitudes and the arm's own response dips there.
4. **y has no mode from 2 to 12 Hz.** ArUco y is 0.88-1.21x. The arm FK on y falls off above 9 Hz (0.41x at 12 Hz), which is the arm's own response.
5. **x at 10-12 Hz: probably not a clean x tilt, but not settled.**
   - Against it being real x tilt:
     - A single mode above f_n should roll off, but ArUco x stays at about 7x.
     - The cross-axis ArUco tilt grows to 2.8x at 10 Hz and 6.9x at 12 Hz, as large as the on-axis tilt.
     - The phase falls by about 300 deg from 6 to 9 Hz, more than one second-order mode plus the about 14 ms camera delay allows.
   - What it could be: a second mode, or board translation (with rolling shutter, perhaps) that the top-down PnP reads as tilt.
   - These runs cannot tell which. tilt_probe saved only the ArUco tilt, not the `board_pose` translation, and no ball was on the board.
   - To settle it: rerun x 8, 10 and 12 Hz at 0.08 deg while recording `/perception/board_pose` and the camera images in a bag.
6. **For the notch:** centre about 8.0 Hz, wide enough for 7.5-8.3 Hz, since f_n moves with amplitude and the forced peak sits at 7.5 Hz. With mode zeta about 0.03, the board gain at the peak is about 1/(2 zeta), about 15-20x, which matches the measured 18x board/arm.
7. **Phase caveat:** the phase branch between x 6 and 7 Hz, and between 7 and 7.5 Hz, is ambiguous because the steps exceed 90 deg. The x 7 Hz runs at 0.25 deg and 0.08 deg differ by about 110 deg, also consistent with f_n moving with amplitude.
