# Stage 5 robot runs, 2026-12-07 (L1; `pid_L2/` is L2)

`run_report` folders (`summary.yaml` + `states.csv`), one folder per variant. Results and figures:
`docs/real_robot_test_plan.md`, stage 5.

| Folder | Code (branch@commit) | Runs |
|---|---|---|
| `pid/` | main 15d173e, PID kp 1.4, no stall integrator: the **baseline** | `000120` (45.6 s); `235932` is void (no ball tracked) |
| `pid_integral/` | `fix/pid-stall-integral`@b1c8413 (merged to main as #86) | `184450`, `184729`, `184759`; `184406` is **void** |
| `pid_thresholds/` | `fix/pid-stall-thresholds`@ceac542 (not merged) | `185341`, `185413`, `185444` |
| `pid_displacement/` | `fix/pid-stall-displacement`@2d0245a (not merged) | `185617`, `185651`, `185725` |
| `lqr/` | main 5ce3942 (LQR, `q_int` 0) | `190916`, `191518`, `191610`; `191251` and `191348` are **void** (tilt_control halted, board never moved) |
| `lqr_retest/` | main 5ce3942 (same code and config as `lqr/`) | `193140`, `193444`, `193516`: a rerun, because the operator suspected the `lqr/` set |
| `pid_retest/` | main 5ce3942 (PID = `pid_integral/`'s code) | `193834`, `193903`, `193930`: a second set of main's PID |
| `mpc/` | main 5ce3942 (MPC, `v_ref` 0.2) | `192606`, `192638`, `192707` |
| `pid_L2/` | main 5ce3942 (PID, `pid.yaml` unchanged), **level L2** | `195839` (timeout), `200608`, `200944`; `200337` is **void** (tilt_control halted, board never moved). `200944` ran after `i_max` was edited in src, but it was not built: main's 3° was in effect |
| `lqr_L2/` | main 5ce3942 (LQR), **L2** | `204003` (timeout), `204354` (**false goal**: phantom ball), `204630`; `202829` is **void** (CPU overload, ball state 14 Hz), `204522` is **void** (board never moved) |
| `mpc_L2/` | main 5ce3942 (MPC, `v_ref` 0.2), **L2** | `204855`, `205048`, `205247`, `212210`; **void** (board never moved): `205001`, `210656`, `210710` (tilt_control refused: board 1.06° off home), `211802`, `211951` |

- **Naming caveat:** the run folders and labels in `pid_thresholds/` and `pid_displacement/` say
  `robot_pid_integral_L1_*` because the run script's TAG was not changed between branches. The
  `notes` field of each `summary.yaml` (branch@commit) is authoritative; the runs were sorted into
  these folders by it. The original folder names are kept.
- **Void run:** `pid_integral/20261207_184406_robot_pid_integral_L1_1`: the board never moved
  (max tilt_state 0.007°) and the run was ended with Ctrl-C. Most likely the build had not
  finished or the speed slider was low. Kept for the record; not in the figures or the stats.
- `logs/` (`<time>_L1_run<n>.{pid|lqr|mpc,planner,report}.log`) exist for `pid_thresholds/`, `lqr/`, `lqr_retest/`, `pid_retest/`, `mpc/`, `pid_L2/`, `lqr_L2/`, `mpc_L2/` and
  `pid_displacement/` only; the run script started saving them after the `pid_integral` runs.

- **L2 phantom ball:** on L2, `/ball/state` can jump to (−52.7, +53.6) mm (the dark goal cell) when the
  real ball is lost, and run_report then calls the run a goal. Check the end of `states.csv` for any
  L2 "goal": see `docs/real_robot_test_plan.md`, stage 5, L2 notes.
