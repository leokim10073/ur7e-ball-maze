# Board vibration, stage 5 runs of 2026-12-09

PID, LQR and MPC all reach the goal, but from the side the board visibly shakes. This note checks
where the shake comes from, using the 20 recorded runs (`*_record/`), their bags and the 18 side
videos (`bag/Test Video-20261210T073204Z-1-001/`, not in git). Plan:
`docs/superpowers/plans/2026-12-10-board-vibration-analysis.md`.

Bands: L 0.3-2 Hz, M 2-8 Hz, H 8-30 Hz.

## Short answer

- The fast shake you see is mostly **not** in the arm's motion. At the board's far corner, the side
  video shows a wobble peaking at 6.6-7.7 Hz (L2) / 7.3-9.6 Hz (L1). In 5-10 Hz, the part the arm's
  joint angles (FK) don't explain is 15-36x the part they do, and over 800x the same tag's floor while
  the board is still. Next to the gripper, FK explains the board's motion (R^2 0.98-0.99). So something
  between the gripper and the far corner moves: the board, its grip, or the tag mounts (see "Not yet
  ruled out"). Over all of 2-8 Hz the two parts are about equal, since FK has most of its power below 5 Hz.
- The arm amplifies 2-4 Hz a little: from tilt command to measured tilt the gain there is 1.0-1.4
  (coherence 0.78-0.98), for every controller. In 4-8 Hz it is 0.57-1.06.
- The commands carry some 8-30 Hz content (0.2-1 % of their power, most in PID), but the arm barely
  passes it on, so it is not what you see directly. It may still excite the 7-9 Hz wobble; untested.

![far-corner tag vs FK](vibration/video_tag_vs_fk.png)

Top: the far-corner tag's vertical position in the video (red) and the best linear fit of the FK
tilt to it (dashed), 4 s of each run. Bottom: spectra of the fit (dotted) and of video minus fit
(solid), for both tags.

## Tools (in `maze_bringup`)

| Tool | What it gives |
|---|---|
| `vibration_report <dir>` | per run, from `states.csv`: tilt command and measured tilt per band, command step RMS, sign flips, time at the tilt limit, jumps at replans, cross-track per band -> `vibration/vibration.csv`, `*_cmd_psd.png` |
| `bag_vibration <bags>` | per bag: 60 Hz line in joint velocities, FK tilt per band, overhead camera tilt minus FK (after a lag search), tilt_cmd timing -> `vibration/bag_vibration.csv`, `*_qd_psd.png` |
| `replay_tilt_control.sh <bag> <out>` + `replay_check` | rebuilds the joint velocity commands tilt_control sent, by playing the bag into the real node -> `vibration/replay_vibration.csv` |
| `video_shake <movs>` | ArUco tag tracks in the side videos, per band -> `vibration/tag_shake.csv` |
| `vibration/transfer.py` | gain and coherence from tilt command to FK tilt per run (`cmd_to_fk.csv`), and replay coherence per band (`replay_coherence.csv`) |
| `vibration/video_vs_fk.py` | lines each video up with its bag (creation time, then a +-4 s lag search) and splits each tag's motion into the FK part and the rest -> `vibration/video_vs_fk.csv` |
| `vibration/cmd_origin.py` | per bag: command slope reversals, time at the rate limit, 6.5-10 Hz vs 1.5-5 Hz power against a pure triangle with the same turns, wall hits before reversals -> `vibration/cmd_origin.csv` (dead band 0.02 rad/s, 0.3 s window) and `cmd_origin_db0.1_win0.5.csv` |

`record.sh` now also records `/forward_velocity_controller/commands` and the speed scaling, so
future runs need no replay.

### Replay check (the gate for any claim about sent commands)

Rebuilt commands vs measured joint velocity, on the moving joints (1, 2, 3, 5):

| Run | corr | lag |
|---|---|---|
| PID L2 run 1 | 0.984-0.998 | 6 ms |
| LQR L2 run 1 | 0.914-0.983 | 6 ms |
| MPC L2 run 1 | 0.935-0.939 | 6 ms |
| MPC L1 run 1 | 0.948-0.956 | 6 ms |
| PID L1 run 1 | 0.854-0.925 | 6 ms |
| LQR L1 run 1 | 0.768-0.868 | 8 ms |

The L2 replays pass (corr > 0.9, lag 0-20 ms). The two L1 replays are weaker; their logs show no
fault mid-run. Their command numbers are less certain.

Coherence of rebuilt commands with measured joint velocity, per band (`replay_coherence.csv`,
`transfer.py`): L 0.82-0.98, M 0.86-0.98, H 0.54-0.94 (lowest MPC L2 0.54, LQR L1 0.63, MPC L1 0.62).
The rebuilt commands' joint-velocity power (`replay_vibration.csv`, (rad/s)^2 summed over joints):
M 0.006-0.12, H 0.0008-0.010, so H is about a tenth of M.

## Measured

Medians per controller and level; x axis unless noted. deg^2 is band power of the tilt. "Command
step" is the RMS change per 60 Hz sample; it includes normal slewing (at max_rate 0.3-0.4 rad/s one
step is 0.29-0.38 deg), so it is not a noise measure by itself.

| | cmd M | FK M | FK M / cmd M | cmd H | FK H | command step (deg) | sign flips (Hz) | at limit | jumps at replans / all |
|---|---|---|---|---|---|---|---|---|---|
| PID L1 | 0.124 | 0.172 | 1.39 | 0.0156 | 0.0025 | 0.28 | 13.9 | 0.08 | 1 / 17 |
| PID L2 | 0.249 | 0.318 | 1.28 | 0.0128 | 0.0015 | 0.31 | 10.0 | 0.12 | 5 / 28 |
| LQR L1 | 0.076 | 0.102 | 1.34 | 0.0017 | 0.0008 | 0.17 | 7.7 | 0.01 | 0.5 / 8.5 |
| LQR L2 | 0.104 | 0.139 | 1.34 | 0.0028 | 0.0011 | 0.19 | 8.3 | 0.03 | 6 / 23 |
| MPC L1 | 0.068 | 0.092 | 1.35 | 0.0038 | 0.0012 | 0.20 | 6.4 | 0.08 | 1 / 21 |
| MPC L2 | 0.116 | 0.150 | 1.29 | 0.0032 | 0.0010 | 0.22 | 7.0 | 0.07 | 6.5 / 39.5 |

y axis FK M / cmd M: 1.38-1.79 (medians; per run x 1.10-1.62, y 1.18-2.04). A power ratio also counts
FK motion the command did not cause, so the transfer below is the better measure.

Transfer from tilt command to FK tilt (`cmd_to_fk.csv`, per run, mean over the band):

| | gain 2-4 Hz | coherence 2-4 Hz | gain 4-8 Hz | coherence 4-8 Hz |
|---|---|---|---|---|
| x | 1.01-1.26 | 0.85-0.98 | 0.57-0.99 | 0.63-0.85 |
| y | 1.11-1.38 | 0.78-0.97 | 0.62-1.06 | 0.63-0.83 |

PID has the lowest 4-8 Hz gain on L2 (0.57-0.71).

Side videos (`video_vs_fk.csv`), px^2 at about 7 px/deg. "Rest" is video minus the FK fit; the fit can
only remove what lines up with FK, so the rest is a lower bound on motion FK doesn't explain.

| | tag 0 (by gripper): R^2 | tag 0 H: FK / rest | tag 1 (far corner): R^2 | tag 1 M: FK / rest | tag 1 H: FK / rest | tag 1 rest: peak |
|---|---|---|---|---|---|---|
| L1 (9 runs) | 0.980-0.993 | 0.07-0.22 / 0.24-0.72 | 0.85-0.94 | 4.4-14.1 / 5.2-14.4 | 0.09-0.47 / 7.4-23.6 | 7.3-9.6 Hz |
| L2 (9 runs) | 0.983-0.992 | 0.05-0.13 / 0.21-0.49 | 0.90-0.97 | 7.1-19.1 / 6.1-18.0 | 0.08-0.13 / 3.4-6.2 | 6.6-7.7 Hz |

Around the peak, 5-10 Hz (px^2):

| | tag 1: FK / rest / still floor | tag 0: FK / rest / still floor |
|---|---|---|
| L1 | 0.36-1.49 / 8.8-31.3 / 0.004-0.008 | 0.27-0.80 / 0.65-2.20 / 0.004-0.011 |
| L2 | 0.42-0.70 / 9.7-22.3 / 0.003-0.011 | 0.40-0.75 / 0.52-1.57 / 0.005-0.014 |

The still floor is the same tag in the 7-10 s before the bag's first command, board held still.
Tag 1 is no noisier than tag 0 at rest.

Far-corner H not explained by FK, by controller (px^2): L1 PID 11.4-23.6, LQR 7.4-12.6, MPC
7.4-10.5; L2 PID 4.6-6.2, LQR 4.4-5.1, MPC 3.4-6.1.

Other measurements:
- Camera shake: a static wall edge moves 0.002-0.01 px^2 in M on L2 (0.01-0.2 on L1). It is
  negligible next to the tags.
- Overhead camera tilt minus FK (`bag_vibration.csv`), after a 16-18 ms lag fit: M 0.026-0.111
  deg^2, H 0.053-0.178 deg^2. The camera's own floor, measured before the first command, is
  0.4-1.5e-4 deg^2 in M in 16 bags, but 2.2e-3 (LQR L1 run 3) and 5.5e-3 (PID L2 run 1); two bags have
  no still part. H exceeds M in most bags, which fits tag-fit error that grows with motion as well as
  a 7 Hz mode; a still floor can't tell these apart.
- 60 Hz line in the measured joint velocities (PSD at 60 Hz over the 40-90 Hz median): PID 3-14,
  LQR 21-47, MPC 17-34. In the rebuilt commands: 0.8-2.9, except PID L2 run 1 at 7.6.
- tilt_cmd timing: p99 interval 18-24 ms for LQR/MPC and 31-34 ms for PID. PID has 6-13 gaps under
  5 ms per run (bursts); LQR and MPC have none.
- The cross-track and command spectra peak at 0.47 Hz, in L.

## Where the command's 2-10 Hz comes from (`cmd_origin.py`)

Three claims were checked on all 20 bags (`cmd_origin.csv`; the second CSV repeats it with a 0.1 rad/s
dead band and a 0.5 s window, same conclusions).

1. **"The command reverses at 2-5 Hz": partly.** The command PSD peaks at 0.5-1.25 Hz, so most of
   the power is slow. On top of that, the slope changes sign 3.6-15.7 times/s (dead band 0.02 rad/s;
   2.5-13.6 with 0.1 rad/s). PID turns most (7.8-15.7/s), then LQR (5.2-10.0), MPC (3.6-9.5).
   PID spends 24-54 % of command steps at its rate limit, LQR 8-39 %, MPC 17-50 %.
2. **"The sharp turns put power at 7-9 Hz": supported.** Power in 6.5-10 Hz is 0.5-9.5 % of the
   power in 1.5-5 Hz. A pure triangle wave with the same turn times and the rate-limit slope gives
   0.7-8.2 %, run by run within 2x (most within 1.5x). So the command's 6.5-10 Hz is about what a rate-limited
   zigzag with those turns gives. Part of it is the 3rd harmonic of slower turns, part is fast
   turns themselves (PID's turn rate reaches 7.9 cycles/s). PID has 3-4x more 6.5-10 Hz power
   (0.022-0.046 deg^2, x + y) than LQR and MPC (0.006-0.015).
3. **"The turns follow the ball hitting walls": not supported.** A hit = ball within radius + 4 mm
   of a wall and a velocity change over 0.13 s above 0.12 m/s (L2 0.33-1.47 hits/s, L1 0.19-0.82).
   The share of reversals with a hit in the 0.3 s before is the same as with the hit times shifted
   at random: PID 0.20 vs 0.23, LQR 0.10 vs 0.12, MPC 0.15 vs 0.16 (0.5 s window: 0.30 vs 0.32,
   0.19 vs 0.16, 0.23 vs 0.22). Most turns happen away from hits. This does not rule out that a hit
   starts a large swing; it says the turns themselves are not tied to hits. Limits: the hit detector
   uses the tracker's filtered velocity, and L1 has few hits.

**Command vs far-corner shake, across runs.** The command's 6.5-10 Hz power and the far tag's rest
(video minus FK, 5-10 Hz) rank together: Spearman 0.79 (n = 18, p < 0.001); within L1 0.97, within L2
0.87. But within one controller it is weak (PID 0.09, LQR 0.54, MPC 0.31, n = 6 each, not significant).
So the link is mostly PID vs the others. PID has 3-4x the command power but only about 1.5-2x the
shake, and LQR/MPC with low command power still shake 9-19 px^2. So the command's 6.5-10 Hz may add to
the shake, but it does not set its size alone. Cause is still not proven: only the low-pass test can.

## Hypotheses

| | Hypothesis | Verdict | Evidence |
|---|---|---|---|
| H1 | ball-state noise passes through the controller into the command | can't tell (needs the low-pass test below) | cmd H is 0.2-1 % of the command (PID 0.013-0.016 deg^2, LQR/MPC 0.002-0.004), with sign flips 6-14 Hz. The arm passes little of it (FK H 0.0008-0.0025 deg^2). It may excite the 7-9 Hz wobble: PID has the most cmd H and the most far-corner H on L1. |
| H2 | chatter at the rate or tilt limit | can't tell | PID L2 sits at the limit 12 % of the time, MPC 7-8 %, LQR 1-3 %. It follows the same order as everything else, so it can't be separated. |
| H3 | closed-loop limit cycle | ruled out for the fast shake | Cross-track and command peak at 0.47 Hz, in L. The 7-9 Hz wobble is not in the command or FK. |
| H4 | 60 Hz staircase command into the 500 Hz arm loop | ruled out for the visible shake; can't tell beyond | The rebuilt commands have almost no 60 Hz line (0.8-2.9, PID L2 run 1 7.6) while the measured joint velocities have 3-47, so the line is not passed through from the command. It is also stronger for LQR/MPC, while PID shakes most. 60 Hz can't be seen at 60 fps. |
| H5a | the arm's inner loop (tilt_control + UR) amplifies 2-8 Hz | partly supported: 2-4 Hz only | Gain from command to FK tilt is 1.01-1.38 in 2-4 Hz with coherence 0.78-0.98, and 0.57-1.06 in 4-8 Hz. The FK M / cmd M power ratio (1.28-1.79) overstates it, since it also counts motion the command didn't cause. |
| H5b | the board flexes or slips against the gripper | supported (strongest) | Far-corner wobble at 6.6-7.7 Hz (L2) / 7.3-9.6 Hz (L1); in 5-10 Hz it is 15-36x the FK part and over 800x the still floor. Next to the gripper FK explains the motion; the small rest there also peaks near 6-7 Hz. The overhead camera also sees 0.03-0.11 deg^2 of M not in FK, about 300x its noise floor. |
| H6 | uneven tilt_cmd timing | can't tell, low priority | PID's timing is uneven (bursts), but on L2 PID's far-corner H is no larger than LQR's or MPC's. |
| H7 | jumps at replans | ruled out as the main source | Only 0.5-6.5 of 8-40 command jumps per run fall at a replan. |

## Inferred (not measured)

- The board-and-gripper assembly (or the tag mounts) has a mode near 7 Hz (L2 board) and 7-9 Hz
  (L1 board). It is larger far from the gripper, as a rotation about the grip would be. Arm motion
  in 2-8 Hz excites it; the arm's gain above 1 in 2-4 Hz adds a little. PID's command, with more
  8-30 Hz content, may excite it more on L1.
- L1 tends higher than L2 for every controller, which fits two different boards (mass), not the
  controller. The ranges overlap, so this is weak.

## Not yet ruled out

- Tags 0 and 1 sit on raised blocks. If the far-corner block itself wobbles, it would look the same
  in the video. The overhead camera result points to the board, but its pose comes from the same tags.
- The two L1 replays had corr below 0.9.
- 60 Hz gaps over 25 ms (about 10 % of intervals) are filled by interpolation, which lowers H a
  little. The cmd H shares are biased low; ratios between runs are not affected much.
- I did not watch the videos by eye (frame-by-frame notes from the plan). The tag tracks replace them.

## Next experiments

1. **H5b first.** With the arm holding still, tap the far corner and film the side at the highest
   frame rate. Put a flat marker on the board surface next to tag 1. A ring at 7-9 Hz on both markers
   means the board or grip; one only on the tag means the mount. Then check and tighten the grip
   (finger pads, clamp), and repeat one L2 run per controller.
2. **H5a.** Measure tilt_control's closed-loop response from command to FK tilt (a tilt_probe chirp
   or steps, 0.5-10 Hz) to confirm the 2-4 Hz gain of 1.0-1.4 seen here. If it holds, lower `k_pos` or add a command low-pass,
   and check that the 2-4 Hz gain drops to about 1.
3. **H1, if the shake remains.** Low-pass `tilt_cmd` at about 5 Hz, or lower `max_accel`, so less
   energy reaches 7-9 Hz. Rerun one L2 run per controller and compare the far-corner 5-10 Hz rest.
