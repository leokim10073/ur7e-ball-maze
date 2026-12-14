# Stage 5 robot runs, 2026-12-09: PID speed mode with the L2 tuning (PR #101) on L2

What we found, in one page (controllers and board vibration, with links to the figures): [`FINDINGS.md`](FINDINGS.md).

Comparison of PID, LQR and MPC on the `*_record` runs (findings, verdicts per claim, what each took): [`COMPARISON.md`](COMPARISON.md).

`run_report` folders (`summary.yaml` and `states.csv`, with the tilt command, the measured tilt and the plan number).
Per-run logs are in `<folder>/logs/` (`<time>_L2_run<n>.{pid,planner,report}.log`).

Setup:
- Level L2, ball at the L2 start, board as after the 2026-12-08 fix.
- main 4f31346 with `exposure:=150`. Ball state at 63 Hz, tracking 100 %.
- Code: `feat/pid-L2-speed-tuning-2026-12-08`@d4508a5 (PR #101). This is the PID speed mode without unstick:
  - it pushes along the ball's own path direction and integrates while the ball rocks in place;
  - L2 tuning: `kv` 0.9, `v_turn` 0.06, `a_ref` 0.3, `max_rate` 0.4;
  - unchanged: `v_ref` 0.15.

## `pid_pr101/`

| Run | Result | Wall contacts | Cross-track mean / max (mm) | Still | Where it was held |
|---|---|---|---|---|---|
| `063255` (run 1, false start) | stopped by hand after 6 s | 0 | – | 6 s | the start: the command sat at +4.58° in x but the measured tilt stayed 0.00°, so the arm did not move (tilt_control not running) |
| `063336` (run 1) | **goal 15.0 s** | 20 | 4.9 / 34.7 | 3 s | – |
| `063528` (run 2) | timeout 90 s | 29 | 1.0 / 25.4 | 77 s | **(6, 83) mm, 77 s** |
| `064026` (run 3) | timeout 90 s | 23 | 1.8 / 40.4 | 80 s | **(22, 87) 54 s, then (11, 77) 26 s** |

**The bottom row is no longer the problem.**
- All three real runs got over the bottom-row step at x ≈ 75 mm. That step held the PID, LQR and MPC on 2026-12-08.
- Run 1 reached the goal in 15.0 s, the fastest L2 goal so far: the LQR qint best was 17.4 s and the MPC integral best 17.8 s.

**The new trap is the inner top corridor at x ≈ 5–25 mm, y ≈ 77–87 mm.** The route there heads −x toward the cup.
- Runs 2 and 3 were held there with the x command at the −4.58° limit for 75–77 s, and the measured tilt followed it. The cross command was +0.1 / +0.8°.
- The ball was off the wall, 2.6–4.8 mm clearance. So a full push along the route does not move it. It is a physical step, probably a tile seam near x ≈ 0–20 mm.
- Run 1 got through the same stretch in 2 s at speed (median 83 mm/s).
- The MPC integral runs of 2026-12-08 also slowed and stopped in this area: at (28, 79) and (11, 63), and its 903a700 run was held 22 s at (28, 64).

Next:
- Check the board at x ≈ 0–25, y ≈ 60–90 by hand.
- Or give the PID a run-up there (back-off / unstick); the push is already at the tilt limit.

## `pid_pr101_fix2/`: same code, after a second adjustment of the board (~06:50)

Code: `feat/pid-L2-speed-tuning-2026-12-08`@d4508a5. Logs only, no analysis yet.

| Run | Result |
|---|---|
| `065251` (run 1) | goal 14.5 s |
| `065320` (run 2) | goal 12.9 s |
| `065350` (run 3) | goal 15.9 s |

## `lqr_stall2/`: LQR stall integrator, new thresholds (board after the second adjustment, ~06:58)

Code: `feat/lqr-stall-integrator-2026-12-08`@5093777. The integral builds below 0.05 m/s, holds up to 0.10 m/s and fades above that with 0.3 s. Cap is 3°, and a moving ball gets the q_int 0 gains. Logs only, no analysis yet.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `065821` (run 1) | goal 19.0 s | 20 | 23.4 |
| `065854` (run 2) | goal 19.5 s | 41 | 29.5 |
| `065931` (run 3) | goal 16.9 s | 23 | 16.9 |

## `mpc_stall/` and `mpc_stall_tilt08/`: MPC integral with the stall rule (~07:03 and ~07:07)

Code: `feat/mpc-integral-L2-2026-12-08`@7d63ef6.
- Integral: `k_int` 2.0, `i_max` 3°.
- Stall rule: `v_stall` 0.03, `v_hold` 0.06, `i_decay` 0.3.
- `v_ref` 0.2.

Logs only, no analysis yet.

`mpc_stall/`: as committed, `max_tilt` 0.085 rad (4.87°).

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `070313` (run 1) | goal 13.7 s | 28 | 19.5 |
| `070347` (run 2) | goal 17.3 s | 36 | 42.7 |
| `070417` (run 3) | goal 17.2 s | 31 | 71.1 |

`mpc_stall_tilt08/`: the same code with `max_tilt` set back to 0.080 rad (4.58°) in the working tree. This edit is not committed, and the notes in summary.yaml say only `@7d63ef6`.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `070715` (run 1) | goal 16.1 s | 27 | 20.5 |
| `070750` (run 2) | goal 25.9 s | 43 | 60.3 |
| `070812` (run 3) | goal 13.4 s | 26 | 21.9 |

## `pid_smooth/`: PID L2 tuning, smoother (~07:10)

Code: `feat/pid-L2-speed-tuning-2026-12-08`@0201727. This is PR #101 plus `max_rate` 0.4 → 0.3 and `kv` 0.9 → 0.75. Logs only, no analysis yet.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `071046` (run 1) | goal 16.5 s | 33 | 31.8 |
| `071148` (run 2) | goal 13.4 s | 25 | 31.3 |
| `071220` (run 3) | goal 13.4 s | 35 | 28.7 |

## `pid_slow/`: PID L2 tuning, slower (~07:33)

Code: `feat/pid-L2-speed-tuning-2026-12-08`@435a9c6. This is the smoother version with `v_ref` 0.15 → 0.10 and `a_ref` 0.3 → 0.2. Logs only, no analysis yet. An earlier run 1 at 07:25 was deleted at the user's request.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `073323` (run 1) | goal 22.0 s | 41 | 38.5 |

## `mpc_rho1e3/`: MPC integral with `rho_lin` 1e4 → 1e3 (~08:11)

Code: `feat/mpc-integral-L2-2026-12-08`@4ddf4d6. This is the stall-rule MPC with `max_tilt` 0.08 and the linear corridor-slack weight cut by 10. In MuJoCo L2 that cut the time at the rate limit from 53 to 33 % and the wall contacts from 25 to 15. Logs only, no analysis yet.

There are two starts of run 2. The one at 08:13:13 left logs but no run folder.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `081136` (run 1) | goal 15.3 s | 26 | 22.1 |
| `081340` (run 2) | goal 18.2 s | 32 | 39.4 |
| `081418` (run 3) | goal 28.1 s | 38 | 39.8 |

## L1 runs (~08:22-08:30)

The same L1 board as on 12-07, after the L2 sets. Run folders and logs carry `_L1_` in their names and sit in the same folders as the L2 runs of the same code. Logs only, no analysis yet.

`pid_pr101/` on L1: `feat/pid-L2-speed-tuning-2026-12-08`@d4508a5 (PR #101).

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `082240` (run 1) | goal 10.8 s | 12 | 14.6 |
| `082302` (run 2) | goal 9.5 s | 9 | 26.6 |
| `082318` (run 3) | goal 8.5 s | 6 | 23.6 |

`lqr_stall2/` on L1: `feat/lqr-stall-integrator-2026-12-08`@5093777.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `082626` (run 1) | goal 8.7 s | 9 | 15.3 |
| `082705` (run 2) | goal 6.9 s | 6 | 14.6 |
| `082726` (run 3) | goal 10.0 s | 8 | 22.3 |

`mpc_rho1e3/` on L1: `feat/mpc-integral-L2-2026-12-08`@4ddf4d6.

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `082934` (run 1) | goal 7.5 s | 6 | 32.4 |
| `082950` (run 2) | goal 7.7 s | 5 | 14.0 |
| `083006` (run 3) | goal 7.0 s | 6 | 16.8 |

## `*_record/`: the three controllers on main, L2 then L1, each run recorded (~17:07–17:36)

Code: `fix/lab-build-without-sim-2026-12-09`@a7ca002. This is main de82273 (#110 exposure by level, #111 pre-run checks) plus the lab build fix and per-run bag recording.
- PID: PR #101 (`kv` 0.9, `max_rate` 0.4, `v_ref` 0.15).
- LQR: stall integrator (`v_stall` 0.05, `v_hold` 0.10).
- MPC: `rho_lin` 1e3, `max_tilt` 0.08.
- Exposure came from the level: 150 on L2, 125 on L1.

Runs were started with `TAG=record ~/run_ctrl.sh <ctrl> <level> <n>` (`docker/lab_run_ctrl.sh`). Logs only, no analysis yet.

Each run also has a bag (compressed camera images, ball, tilt, joints, path) and an mp4 with the path and ball trail drawn on the camera image. These stay off git: `bags/20261209/<ctrl>_record/` on the lab PC, about 200–270 MB per bag and 3–6 MB per video.
- MPC L2 run 3: the recorder died at the end because the disk quota was full. Its `metadata.yaml` was rebuilt with `ros2 bag reindex`, and the bag covers the whole run.
- MPC L2 run 4: its bag has every topic except the camera images (0 messages), so it has no video.

`pid_record/`:

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `170757` (L2 run 1) | goal 13.8 s | 39 | 18.4 |
| `170847` (L2 run 2) | goal 13.6 s | 40 | 26.4 |
| `170924` (L2 run 3) | goal 12.6 s | 39 | 23.3 |
| `173025` (L1 run 1) | goal 8.6 s | 9 | 43.1 |
| `173057` (L1 run 2) | goal 10.6 s | 13 | 57.9 |
| `173123` (L1 run 3) | goal 8.3 s | 4 | 21.9 |

`lqr_record/`:

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `171105` (L2 run 1) | goal 20.1 s | 47 | 43.8 |
| `171143` (L2 run 2) | goal 16.8 s | 38 | 19.5 |
| `171225` (L2 run 3) | goal 22.0 s | 34 | 25.1 |
| `173157` (L1 run 1) | goal 10.6 s | 7 | 20.5 |
| `173226` (L1 run 2) | goal 10.2 s | 7 | 38.5 |
| `173258` (L1 run 3) | goal 10.1 s | 10 | 41.0 |
| `173551` (L1 run 4) | goal 10.8 s | 8 | 34.2 |

`mpc_record/`:

| Run | Result | Wall contacts | Max cross-track (mm) |
|---|---|---|---|
| `171305` (L2 run 1) | goal 15.2 s | 32 | 22.5 |
| `171411` (L2 run 2) | goal 20.0 s | 45 | 43.2 |
| `171547` (L2 run 3) | goal 16.6 s | 37 | 37.5 |
| `172901` (L2 run 4) | goal 13.1 s | 27 | 35.7 |
| `173338` (L1 run 1) | goal 11.2 s | 13 | 50.0 |
| `173410` (L1 run 2) | goal 11.9 s | 12 | 25.8 |
| `173443` (L1 run 3) | goal 11.0 s | 7 | 24.7 |
