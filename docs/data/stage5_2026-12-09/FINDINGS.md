# Stage 5 robot runs of 2026-12-09: what we found

Date: 2026-12-12. This page gathers the conclusions of the three analyses of the 20 `*_record` runs
(PID, LQR, MPC on L1 and L2, all reaching the goal) and points to the figures made for the report.
Every number here is copied from the doc named next to it; read that doc for the method and the
caveats. **Measured** means read off the logs, bags or videos. **Inferred** means a reading of those
measurements that no experiment has tested yet.

| Doc | Question |
|---|---|
| [`COMPARISON.md`](COMPARISON.md) | Which controller is better where, and do MPC's theoretical advantages show? |
| [`VIBRATION.md`](VIBRATION.md) | Where does the visible board shake come from? (bags, real-node replay, side video) |
| [`VIBRATION_independent.md`](VIBRATION_independent.md) | The same question, analysed separately, then per joint |

## 1. Controllers (COMPARISON.md)

Measured:

- All three reached the goal in all 20 runs. By median the PID was fastest on both levels (8.61 s on
  L1, 13.6 s on L2). It also had the largest command steps in every run.
- The LQR had the smallest command steps (x axis) and the least time on the tilt limit on L1. It had
  the slowest median on L2 (20.1 s).
- The MPC had the least command power above 2 Hz in every run, but was the furthest from its own
  reference speed (1.45-2.20 times its ideal time, against 0.911-1.40 for the others). It was asked
  for the highest speed (0.20 m/s against 0.15 and 0.10), so the settings were not equal.
- The L1 order belongs to the record session: earlier the same day, with the same MPC config and code,
  the MPC took 7.01-7.67 s on L1 and beat that session's PID in every run.
- Of the seven claims made for MPC, T1-T4 and T6 do not hold on this data, T5 (delay) cannot be told,
  and T7 (real-time cost, a claim against MPC) holds. T3 (walls as constraints) could not work as
  intended: the planner's corridors have been 0 mm wide since 2026-11-19.
- The PID took the most changes tried and dropped (10, against 1 for LQR and 2 for MPC).

Reading: a more complex controller was not better here by itself. Settings, the planner's corridors and
how much tuning each got all differ, so this data does not rank the methods in general.

## 2. Board vibration (VIBRATION.md and VIBRATION_independent.md)

The two analyses were done separately and agree on the main points (`VIBRATION_independent.md`
section 7).

Measured:

- **Two motions are visible.** A slow 1-3 Hz rocking (2-6 deg peak to peak, 1.8-4.2 mm rms at the
  markers) that the ball controllers command and the arm tracks. And a faster shake near 7-9 Hz
  (0.5-1.5 mm rms), peaking at 6.6-7.7 Hz on L2 and 7.3-9.6 Hz on L1 in the side video.
- **The fast shake is mostly past the encoders.** At the board's far corner, the part of the motion
  that the joint angles (FK) do not explain is 15-36 times the part they do in 5-10 Hz. Next to the
  gripper FK explains the board's motion (R^2 0.98-0.99). The overhead camera, analysed separately,
  sees the same band (camera / FK gain 5-8 from 7.8 to 13.7 Hz).
- **The low level does not add it.** Joint velocity commands rebuilt by playing the bags into the real
  `tilt_control` node (correlation 0.91-0.998 on L2, 0.77-0.96 on L1) carry little above 8 Hz.
- **The 6-12 Hz content is already in `tilt_cmd`.** All three controllers put a third to three
  quarters as much tilt rate into 6-12 Hz as into 0.5-3 Hz; PID about twice LQR and MPC.
- **Per joint, two joints amplify that band.** shoulder_pan and wrist_2 move 1.4-1.9 times their
  6-12 Hz command, with extra lag; the tilt joints follow their command. The amplified motion is still
  small at the board on the encoder side (0.10-0.27 mm sideways).

Inferred, not tested:

- A lightly damped mode somewhere in the arm, grip or board sits at 7-9 Hz, and the controllers'
  6-12 Hz command content is the likely thing exciting it. Published first modes of UR5e arms are
  about 6-15 Hz, depending on pose, so the arm itself may take part; shoulder_pan's gain above 1 fits
  that.
- The data cannot tell arm, grip, board or the raised tag mounts apart, and cannot prove the direction
  (command drives the shake, or the shaking board drives the joints).

Not the cause, on this data: high-frequency content added by `tilt_control`, irregular PID `tilt_cmd`
timing, side-camera shake.

## 3. What would settle it

1. Tap test with the arm still: tags or an accelerometer on the gripper body and on the board
   surface (not on the raised blocks). This splits arm, grip and board and gives the mode directly.
2. A/B with a low-pass on the tilt command near 5 Hz. If the 7-9 Hz shake drops, the command drives it.
3. The slow 1-3 Hz rocking is the larger motion and comes from the ball controllers at the walls, so it
   needs its own fix whatever the tap test shows.

`record.sh` now records `/forward_velocity_controller/commands`, so new runs will not need the replay.

## 4. Figures for the report

| Folder | What |
|---|---|
| [`docs/figures/report/`](../../figures/report/) | pipeline and controller logic diagrams |
| [`docs/figures/report/iterations/`](../../figures/report/iterations/) | each controller against its own versions |
| [`docs/figures/report/ball_control/`](../../figures/report/ball_control/) | L2 iterations per controller; sim vs robot with the same code |
| [`docs/figures/report/robot_20261209/`](../../figures/report/robot_20261209/) | paths, speed, time and contacts of the 12/09 runs |
| [`docs/figures/stage5-compare/`](../../figures/stage5-compare/) | the figures of `COMPARISON.md` |
| [`vibration/`](vibration/), [`vibration_independent/`](vibration_independent/) | the vibration figures; the per-joint command vs measured figure is `vibration_independent/fig_replay_joint_compare.png` |
