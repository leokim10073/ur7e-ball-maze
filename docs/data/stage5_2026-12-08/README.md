# Stage 5 robot runs, 2026-12-08: PID unstick on L2

`run_report` folders (`summary.yaml` and `states.csv`; `states.csv` now also has the tilt command, the measured tilt and the plan number, #91). Per-run logs are in `pid_unstick/logs/` (`<time>_L2_run<n>.{pid,planner,report}.log`).

Setup:
- Level L2, ball at the L2 start.
- Camera at `exposure:=150 gain:=140`. At 125 / 140 the C922 ran at 30 fps on L2: the frame mean is 52.8 against 58.9 on L1, below the camera's 60 fps threshold. At 150 it ran at 59.4 fps, and `/ball/state` at 62–63 Hz in these runs.

| Run | Code (branch@commit) | Result | Notes |
|---|---|---|---|
| `161213` (run 1) | `feat/stage5-controller-tuning`@3db7ad9 (PID unstick, b55ec28) | stopped by hand after 60 s | 10 unsticks, all at the outer right wall (129, −18…−20) mm; still 36 s of 60; 71 replans |
| `161519` (run 2) | same | stopped by hand after 20 s | 3 unsticks, same spot |
| `161835` (run 3) | **main@69c341f, no unstick**: the checkout was switched to main at 16:16:02, before this run | timeout 90 s | still 85 s at (129, −21) mm: yesterday's trap, as before |

The run folders are all labelled `pid_unstick`, but run 3 ran main's PID (see `notes` in its `summary.yaml`).

## What the unstick did

[Run 1](../../figures/stage5_L2_2026-12-08_20261208_161213_robot_pid_unstick_L2_1.png), [paths](../../figures/stage5_L2_2026-12-08_pid_unstick_paths.png).

**It works as designed:**
- After about 2 s stalled it tilts the board back.
- The ball rolls back up the right corridor, to y ≈ +40 mm, about 60 mm.
- The PID then sends it down again at 100–130 mm/s.
- This repeats about every 6 s: `status: unstick`, 10 times in run 1.

**But the ball stops at the same point every time**, (129, −20) mm, against the outer right wall: wall clearance 0, and cross-track spikes to ~45 mm at each back-off. Even arriving at 100–130 mm/s it doesn't get over.

So this is a hard step at the wall, about 10 mm before the tile seam at y = −30 mm, not friction a run-up can beat. Yesterday's escapes (2026-12-07 runs 24 and 25) happened only after the ball moved 5–10 mm off the wall, to x ≈ 118–124 mm.

## Next
- **Board:** inspect and level the seam at the outer right wall, y ≈ −30 mm.
- **Code:** back off away from the wall as well as back along the path, so the second attempt passes the spot off the wall. Or push laterally off the wall while stalled there.
