# Chapter 05 corner: which stretch of L2, which runs

Plot: `corner_choice.png` (from `website/tools/pick_corner.py`). Cross-track is the distance from the
CAD route in `website/data.js` (`levels.L2.route`), left of travel positive, on the ball's first pass.

## Window: route progress s = 0.82 to 1.07 m (of 1.13)

In the overhead image: the ball comes down the channel right of the centre wall, rounds the wall's lower
end, and turns onto the diagonal toward the goal pocket. In board coordinates it passes (20, -42),
(70, -41), (72, -2) and (36, 34) mm; the spec's candidate turn at (82, -12) mm is at s = 0.935. This is where
the robot runs differ most: MPC runs leave the route by 22 to 38 mm, LQR by 20 to 37, PID by 13 to 23.
The MuJoCo runs of the same code stay within 2 to 7 mm here.

## Runs: the median peak per controller (typical, not best)

| Ctrl | Robot record run (peak, mm) | Bag | MuJoCo 12/10 run (peak, mm) |
|---|---|---|---|
| PID | L2_2 (14.2; others 13.3, 23.3) | pid_record/L2_run2_20261209_170830 | pid_L2_001 (5.7) |
| LQR | L2_1 (20.1; others 19.5, 37.2) | lqr_record/L2_run1_20261209_171041 | lqr_L2_000 (5.2) |
| MPC | L2_3 (24.3; others 22.5, 35.7, 38.0) | mpc_record/L2_run3_20261209_171528 | mpc_L2_001 (2.2) |

Even counts take the lower middle. MuJoCo pid_L2_003 never reached the window (timed out at s = 0.47)
and is left out of the PID median.
