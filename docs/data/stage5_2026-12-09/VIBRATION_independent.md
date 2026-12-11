# Board vibration on the real UR7e: independent analysis (2026-12-10)

Question: PID, LQR and MPC all reach the goal, but from the side the board visibly vibrates. Is it
high-frequency content in the command to the low level, or something else?

## 0. Signal chain (from the code, before looking at data)

```
ball controller (PID/LQR/MPC) --/board/tilt_cmd 60 Hz--> tilt_control (runs on every /joint_states, ~500 Hz)
  reference: first-order hold over one cmd period -> 12 ms low-pass -> rate (0.5 rad/s) and
             accel (8 rad/s^2) limited reference -> 8 ms low-pass = feed-forward rate + target
  controller: twist = 20 * pose error + ff rate -> DLS IK -> joint accel limit 20 rad/s^2
  --> /forward_velocity_controller/commands (6 joint velocities) --> UR
```

So, per board axis and for small tilts, the commanded tilt rate is about
`w_cmd = 20 * (target - tilt_meas) + ff`. The bags have no velocity command, but they have
everything to rebuild it: tilt_cmd, tilt_state (FK, ~500 Hz) and joint velocities.

## 1. Hypotheses and predicted signatures (written before looking at the data)

| id | hypothesis | what I expect to see if true |
|----|-----------|------------------------------|
| H1 | The ball controller's tilt_cmd (60 Hz) carries high-frequency content (noise from perception / derivative terms / MPC re-solves) and the arm follows it. | tilt_cmd spectrum has real power above ~3 Hz; its step-to-step change is large vs. its range; tilt_state (FK) shows the same band with high coherence to tilt_cmd. Should differ between controllers (PID with D-term on noisy velocity worst?). |
| H2 | tilt_control itself adds high-frequency content (60 Hz staircase/FOH ripple, rate/accel limit chatter, feedback on noisy joint positions). | Rebuilt velocity command and measured joint velocity show peaks at 60 Hz (and multiples) or broadband >20 Hz not present in tilt_cmd; same for all controllers. |
| H3 | A mechanical resonance of arm + gripper + board (grasp compliance, board flex) is excited by the motion. | A fixed-frequency peak (same Hz across controllers and runs) in the video motion of the board, possibly weak or absent in the encoder-based tilt_state (compliance after the encoders). Ringing after fast command changes. |
| H4 | "Vibration" is a low-frequency oscillation of the ball loop itself (limit cycle, 0.5-5 Hz): tilt goes back and forth as the controller corrects the ball. | tilt_cmd and tilt_state oscillate at a clear frequency in 0.5-5 Hz with large amplitude (degrees); ball velocity oscillates at the same frequency; differs between controllers. |
| H5 | The command saturates (max_tilt 5 deg, max_rate 0.5 rad/s, 8 rad/s^2 accel) and the motion becomes bang-bang. | Large share of time with tilt_cmd at +-5 deg or reference rate at its limit; tilt_state rate pinned at 0.5 rad/s; square-ish waveforms. |
| H6 | Irregular tilt_cmd timing (late/early messages) makes the first-order hold's rate jump every message. | Wide spread of tilt_cmd inter-arrival times; rate spikes in the rebuilt reference line up with irregular intervals. |
| H7 | Part of what is seen is a camera artifact (handheld camera shake, rolling shutter). | Static background in the side video moves with the same frequency content as the board. |

Comparisons that separate them: frequency band (H4 low, H1 mid, H2/H3 high), whether a peak is fixed
across controllers (H2/H3) or controller-dependent (H1/H4/H5), encoder vs. video (H3), board vs.
background in the video (H7).

## 2. Data and method

- 20 bags `bag/20261209/{pid,lqr,mpc}_record/` (6 PID, 7 LQR, 7 MPC), 20 record logs
  `{pid,lqr,mpc}_record/*/states.csv`, 18 side videos (matched to bags by `creation_time` - 8 h;
  LQR L1 run 4 and MPC L2 run 4 have no video).
- Scripts and their raw output: `vibration_independent/` and `vibration_independent/results/*.txt`.
  Every number below is a range over runs taken from the named result file.
- Three independent views of the board: (a) FK tilt from the joint encoders (`/board/tilt_state`,
  500 Hz), (b) the overhead camera's PnP board pose (`/perception/board_pose`, 60 Hz, 4 markers),
  (c) markers 0 and 1 in the side video (60 fps), turned into a tilt with a linear map fitted
  to the FK tilt below 3 Hz (fit R2 0.984-0.999).
- The velocity command was not recorded. `rebuild_lowlevel.py` replays `reference.cpp` on the recorded
  tilt_cmd and uses `w = 20 * (ref - tilt_state) + ff` per axis. It leaves out the joint estimator, the
  IK and the joint accel limit, so it is a tilt-space estimate, not the real joint command.

## 3. Measured

### 3.1 What the encoders say the board did (`results/analyze_bags.txt`)

| band | tilt_state rms [deg], both axes, 20 runs |
|------|------|
| 0.5-1 Hz | 0.54-1.47 |
| 1-3 Hz | 0.60-1.89 |
| 3-6 Hz | 0.13-0.34 |
| 6-10 Hz | 0.045-0.12 |
| 10-30 Hz | 0.019-0.045 |
| 30-250 Hz | 0.002-0.010 |

- Swings larger than 0.5 deg: 2.2-4.6 reversals per second, median peak-to-peak 2.1-5.7 deg, median
  half period 0.18-0.46 s. See `fig_cmd_state_ball.png`.
- The arm follows tilt_cmd: gain 1.00-1.04 at 1 Hz, 1.10-1.24 at 2-3 Hz (it overshoots the command a
  little), 0.5-0.85 at 8 Hz, 0.2-0.5 at 12 Hz; lag 34-48 ms (LQR, MPC).
- Share of tilt_cmd steps at the ball controller's own rate limit: LQR 9-40 %, MPC 19-53 %,
  PID 39-67 %. The command is mostly a triangle wave between reversals.
- tilt_cmd period, p1-p99: LQR 15.0-18.6 ms, MPC 10.3-23.8 ms, PID 2.1-33.9 ms.

### 3.2 Rebuilt low-level command (`results/rebuild_lowlevel.txt`, `fig_rebuilt_lowlevel.png`)

| band | rebuilt w_cmd rms [deg/s] | measured d/dt tilt_state rms [deg/s] |
|------|------|------|
| 0.5-3 Hz | 6.4-17.3 | 6.4-16.3 |
| 3-10 Hz | 4.2-9.6 | 3.9-9.3 |
| 10-30 Hz | 1.2-3.3 | 1.5-3.6 |
| 30-55 Hz | 0.17-0.43 | x 0.9-2.3, y 0.3-0.6 |
| 55-65 Hz | 0.08-0.28 | 0.25-0.77 |
| 65-250 Hz | <= 0.08 | 0.3-0.5 (flat floor) |

- The rebuilt command and the measured rate overlap up to ~20 Hz in the time plot, so the rebuild is
  a fair copy in that range.
- Above 30 Hz the rebuilt command holds under 3 % of its rms. The measured rate has more there than
  the rebuild (tilt_x 30-55 Hz), but as an angle that is 0.002-0.010 deg rms (0.01-0.06 mm at 0.35 m).
- A 60 Hz line exists in the measured rate for LQR and MPC; as an angle it is about 0.001 deg.

### 3.3 Where the 1-3 Hz command swings come from

- Ball velocity in the 1.5-10 Hz band: measured 10-35 mm/s rms; the same band predicted from
  tilt_state by rolling (5/7 g sin tilt) is 4-9 mm/s (`results/analyze_bags.txt`). The tilt cannot
  make these velocity swings by rolling alone.
- Same band from states.csv: 25-54 mm/s within 0.25 s of a wall contact (clearance < 2 mm),
  11-19 mm/s away from walls; ball at rest before the run 0.25-0.65 mm/s
  (`results/analyze_states.txt`). On L2 the ball is near a wall 82-96 % of the run, on L1 27-61 %.
- tilt_cmd in that band correlates 0.49-0.76 with minus the ball velocity 50-120 ms earlier, slope
  0.16-0.61 rad/(m/s) (`results/cmd_vs_ball_velocity.txt`). PID's kd is 0.66 rad/(m/s).

### 3.4 What the cameras see and the encoders do not

Overhead camera (`results/camera_vs_fk.txt`, `results/camera_transfer.txt`,
`fig_camera_vs_fk_spectrum.png`, `fig_camera_vs_fk_time.png`):

- Board still, before the run: camera tilt noise 0.011-0.022 deg rms.
- During runs, camera minus FK tilt: tilt_x 0.21-0.37 deg rms in 6-10 Hz and 0.13-0.22 in 10-15 Hz;
  tilt_y 0.07-0.18 and 0.10-0.24. FK itself has 0.045-0.095 deg in 6-10 Hz.
- Transfer FK tilt_x -> camera tilt_x, 20 runs pooled: 1.03-1.06 up to 4 Hz, a dip to 0.7 at 5.9 Hz,
  then 5-8 from 7.8 to 13.7 Hz with coherence 0.7-0.9. Same shape for PID, LQR and MPC.
- In the time plot the camera tilt keeps ringing at ~7 Hz, about +-0.5 deg, while the FK tilt and the
  command are flat (MPC L2 run 1, 3.0-4.4 s).

Side video (`results/video_vs_fk.txt`, `results/video_marker_mm.txt`, `fig_video_vs_fk_spectrum.png`):

- Video tilt_x in 6-10 Hz: 0.30-0.74 deg rms against FK 0.04-0.10; in 10-15 Hz 0.16-0.38 against
  0.015-0.035. Video tilt_y in 6-10 Hz: 0.26-0.56 against 0.07-0.12.
- Transfer FK -> video, 18 videos pooled: tilt_x 1.01-1.02 up to 3.7 Hz, dip to 0.42 at 5.6 Hz, 10-12
  from 7.5 to 11.2 Hz (coherence 0.74-0.87); tilt_y 3-4 at 7.5-9.4 Hz and 6 at 14 Hz.
- Spectral peak of the marker motion: 5.3-9.6 Hz, mostly 6-8 Hz, in all 18 videos.
- Marker displacement in 6-15 Hz: marker 0 0.5-0.9 mm rms (p99 1.5-2.8 mm), marker 1 0.9-1.5 mm rms
  (p99 2.9-5.4 mm). In 0.5-6 Hz: 1.8-4.2 mm rms. (mm from the marker's side in pixels, so a lower
  bound: the view is oblique.)
- Static background patches, expressed as the tilt they would fake: <= 0.004 deg rms above 3 Hz. The
  side camera is not shaking.
- The side-video gain (10-12) is higher than the overhead one (5-8). The side video uses two markers
  on one edge and a rotation-only map, so any bending or translation of that edge is counted as tilt.
  Both agree on the band and on the motion being several times what the encoders show.

## 4. Verdicts

| id | verdict | why |
|----|---------|-----|
| H1 high-frequency content in tilt_cmd | **Ruled out as "high frequency"; supported as the feed of H3.** | Above 10 Hz the command holds 0.03-0.15 deg rms and the arm passes 0.02-0.045 deg of it. But its 6-12 Hz part (0.05-0.2 deg, PID about twice LQR/MPC) sits on the resonance of H3. |
| H2 tilt_control adds high-frequency content | **Ruled out, within the limits of the rebuild.** | Rebuilt command < 3 % of rms above 30 Hz; measured board motion above 30 Hz is 0.002-0.010 deg. Not checked: the real joint command (not recorded). |
| H3 mechanical resonance after the encoders | **Supported.** | Two independent cameras see a 6-12 Hz motion 5-12 times larger than the encoders, same band for all three controllers, ringing while the command is flat, side-camera shake excluded. |
| H4 low-frequency swing of the ball loop | **Supported; it is the largest motion.** | 1-3 Hz, median 2-6 deg peak to peak, commanded by the ball controller and tracked by the arm. |
| H5 saturation / bang-bang | **Partly supported.** | 9-67 % of command steps sit at the ball controller's rate limit (PID most), giving triangle waves. The +-4.58 deg cap is reached in every run. |
| H6 irregular tilt_cmd timing | **Measured, but not a main cause.** | PID's period spreads 2-34 ms, yet its rebuilt command above 30 Hz is still <= 0.43 deg/s. |
| H7 camera artifact | **Ruled out for the side video.** | Background equals <= 0.004 deg above 3 Hz. For the overhead camera alone it could not be excluded; the side video settles it. |

## 5. Inferred (not measured)

- What a person sees from the side is two things on top of each other: a commanded 1-3 Hz rocking of
  2-6 deg (2-4 mm rms at the far markers), and a 6-12 Hz shake of the board on top (about 1 mm rms,
  up to 3-5 mm peaks) that the arm's joints do not make. The second one is what reads as "vibration".
- The 6-12 Hz shake is most likely the board on its one-edge grasp acting as a cantilever: tilt_x
  (rotation about board y, the bending direction of a board held on its -x edge) has the largest
  gain. The data cannot say which part gives: fingers on the handle, the handle, the board, or the
  wrist. It is not the encoders' side of the joints.
- It is excited by the command, not by noise of the low level: the command's own 6-12 Hz content and
  the sharp corners of the rate-limited triangle wave reach the wrist (arm gain 0.5-0.85 at 8 Hz) and
  the resonance multiplies them. PID has the most 6-10 Hz command content and, on average, a somewhat larger shake (video tilt_x 6-10 Hz, mean over runs: PID 0.58, LQR 0.47, MPC 0.47 deg); the spread between runs is as large as that difference.
- The 1-3 Hz rocking is the controllers reacting to ball-velocity swings that happen at the walls
  (bounces, wall riding), through their velocity gain. It is not a rolling limit cycle: at 3 Hz the
  loop gain through rolling is about kd * (5/7 g) / (2 pi f) = 0.66 * 7 / 19 = 0.25.
- The user's suspicion is half right: the low level is not adding high-frequency content, but the
  command it is given has enough 6-12 Hz content to drive a resonance the arm cannot see.

Can't tell from this data:
- Whether the shake feeds back into the command (board shake -> ball/board perception -> velocity ->
  tilt_cmd). Needs the open-loop test below.
- Whether part of the ball-velocity swing near walls is a perception effect rather than real bounces.
  Needs a run with the ball fixed to the board.
- Motion above 30 Hz in the cameras (60 fps). A phone slow-motion clip (240 fps) would cover it.

## 6. Next experiments

1. **H3, find and size the resonance (no ball, 10 minutes).** tilt_control holding level:
   (a) tap the far edge, record `/perception/board_pose` and a 240 fps side clip: ring-down frequency
   and damping; (b) publish a 0.2 deg sine sweep 1-15 Hz on `/board/tilt_cmd` per axis and record
   with `/forward_velocity_controller/commands` in the bag: FK -> camera gain per frequency;
   (c) repeat (a) with a support under the board near the gripper or a tighter/shorter grasp. If the
   peak moves up or shrinks, the grasp is the spring.
2. **H1/H4, cut the excitation (A/B on L2, 3 runs each, same side camera).** A: today's config.
   B: tilt_cmd low-passed below the resonance (for a first try `reference.smoothing_tau` 0.012 -> 0.03,
   or a 7-9 Hz notch) or the ball controllers' `max_rate` 0.3 -> 0.15. Compare the 6-15 Hz marker
   motion from `video_marker_mm.py` and the time to goal. Expect the shake to drop with the command's
   6-12 Hz content; if it does not, the excitation is not the command.

Always add `/forward_velocity_controller/commands` to the recorded topics.

## 7. Comparison with the other analysis

Read only after sections 0-6 were committed (dd268a4): `VIBRATION.md` on branch
`analysis/board-vibration-2026-12-10`. "Theirs" = that doc, "mine" = this one.

### Agree

| point | theirs | mine |
|-------|--------|------|
| The fast shake is a board motion the joint encoders do not show | far-corner tag "rest" peaks at 6.6-9.6 Hz, 15-36x the FK part in 5-10 Hz | video/FK gain 10-12 at 7.5-11 Hz, marker peak mostly 6-8 Hz |
| It grows away from the gripper | tag 0 (by gripper) R2 0.98-0.99, tag 1 (far) 0.85-0.97 | marker 1 moves 0.9-1.5 mm rms in 6-15 Hz, marker 0 0.5-0.9 mm |
| The low level does not add visible high-frequency content | real-node replay: 8-30 Hz command power about a tenth of 2-8 Hz; 60 Hz line not from the command | tilt-space rebuild: < 3 % of rms above 30 Hz; power 10-30 Hz about a tenth of 3-10 Hz |
| A 60 Hz line exists in the measured joint motion, stronger for LQR/MPC, and is not what is seen | PSD ratio 17-47 vs PID 3-14 | visible in LQR/MPC rate spectra, about 0.001 deg |
| The arm overshoots the command slightly at 2-4 Hz | gain 1.01-1.38 | 1.10-1.24 at 2-3 Hz |
| Uneven PID tilt_cmd timing is real but not a main cause | p99 31-34 ms, bursts under 5 ms | p1-p99 2.1-33.9 ms |
| Side camera shake is negligible | 0.002-0.2 px^2 | <= 0.004 deg equivalent above 3 Hz |
| First experiment: tap test, then a command low-pass | yes | yes |

Their replay uses the real tilt_control node at joint level (corr 0.77-0.998 against measured joint
velocity). That is a stronger check of H2 than my small-angle rebuild; both give the same answer.

### Disagree, or different weight

1. **How much of what is seen is the slow, commanded motion.** Theirs treats the 7-9 Hz wobble as
   the shake and rules a limit cycle out because the command peaks at 0.47 Hz. Mine: the 1-3 Hz band
   alone holds 0.6-1.9 deg rms of commanded tilt (median swings 2-6 deg, 2.2-4.6 reversals/s), which
   is 1.8-4.2 mm rms at the markers against 0.5-1.5 mm for the wobble (`results/video_marker_mm.txt`).
   Both are visible. I also traced that band to the controllers answering ball-velocity swings at the
   walls (section 3.3); theirs does not look at where the 2-8 Hz command content comes from. Not a
   contradiction, but fixing the grip alone will leave the larger motion in place.
2. **Time at the limit.** Theirs: 1-12 % "at limit", H2 (chatter at the limit) can't tell. Mine:
   9-67 % of command steps are at the ball controller's *rate* limit. The two numbers measure
   different limits (theirs is far lower, so it is probably the tilt limit or a stricter test; I did
   not check their code). The command is mostly a rate-limited triangle wave; whether its corners
   matter for the wobble is still open in both docs.
3. **The overhead camera.** Theirs: camera-minus-FK power "fits tag-fit error that grows with motion
   as well as a 7 Hz mode; a still floor can't tell these apart". Mine can tell more: the pooled
   transfer FK -> camera is 1.03-1.06 up to 4 Hz, dips at 5.9 Hz, then is 5-8 from 7.8 to 13.7 Hz with
   coherence 0.7-0.9, and the camera tilt rings at ~7 Hz while the FK tilt is flat
   (`results/camera_transfer.txt`, `fig_camera_vs_fk_time.png`). A fit error that grows with motion
   would not give a peak with that shape, nor ring with the arm still. So I count the overhead camera
   as a second, independent sighting of the mode.
4. **Does the command excite the wobble?** Theirs: untested (H1 can't tell). Mine: inferred yes,
   because the wobble is coherent (0.7-0.9) with the small arm-side motion in the same band and the
   arm passes 0.5-0.85 of the command at 8 Hz. That is still not proof of direction: the wobbling
   board could also be shaking the joints. Both docs need the same A/B to settle it.

### What theirs has that mine missed

- **The tags sit on raised blocks.** All my camera evidence (overhead PnP and side video) rests on
  those tags, so a wobbling tag mount would look the same as a wobbling board. I did not consider
  this. It weakens my H3 wording from "the board" to "the board, its grasp, or the tag mounts"; their
  tap test with a flat marker on the board surface is the right way to split them.
- A hint that L1 and L2 boards peak at different frequencies (7.3-9.6 vs 6.6-7.7 Hz). I pooled the
  levels.
- Replans checked and ruled out as a source of command jumps.

### Net

The two analyses agree on the main finding: the fast shake is a ~7-9 Hz mode past the encoders, not
high-frequency content added by tilt_control. The open points are the same in both (what gives
mechanically; whether the command drives it). The one thing I would add to theirs is that the slow
1-3 Hz rocking is the larger motion and comes from the ball controllers, so it needs its own fix.

## 8. Per joint: does any joint's output look odd? (added 2026-12-11)

Question: are the last joints really the source, or is it somewhere else in the arm? Data: the
recorded `/joint_states` only (position, velocity, effort at 500 Hz, 20 runs). The joint commands
were not recorded, so "output" here means what each joint did, not what it was told.
Scripts: `joint_breakdown.py`, `joint_coordination.py`; numbers in `results/joint_*.txt`;
figure `fig_joint_breakdown.png`.

### Measured

1. **Who makes the tilt.** At the home pose shoulder_lift, elbow and wrist_1 have the same axis
   (board y). A tilt_x about the board center needs all three at once, in the ratio
   +0.91 : -0.62 : -1.29 rad/s per rad/s. tilt_y is wrist_3 alone (-1.00). shoulder_pan and wrist_2
   are yaw joints; a tilt needs almost nothing from them (0.02 and 0.05).
   So tilt_x is not a wrist motion: the shoulder and elbow swing 0.74-1.41 and 0.48-0.98 deg rms in
   0.5-3 Hz, and each alone would move the far corner by 15-29 mm and 7-14 mm rms. The three parts
   cancel down to the tilt.
2. **The three tilt_x joints stay in step.** Measured shoulder_lift / wrist_1 velocity gain is
   0.67-0.70 from 0.5 to 12 Hz (needed 0.704); elbow / wrist_1 is 0.47-0.51 (needed 0.479). Phase
   error is under 3.2 deg, under 2 ms. No joint lags the others up to 12 Hz. Above 12 Hz
   shoulder_lift drops to 0.39 (12-20 Hz); the motion there is small (10 mdeg rms).
3. **Board center, from the encoders.** While tilting, the center moves x 0.27-0.57 mm rms in
   0.5-3 Hz, z 0.09-0.20 mm. In 6-12 Hz: z 0.15-0.26 mm, y 0.10-0.27 mm. The y number is larger in
   6-12 Hz than in 0.5-3 Hz (0.04-0.06 mm).
4. **shoulder_pan is the one that looks odd.** Below 6 Hz it moves in the needed ratio to wrist_1
   (0.013-0.016, needed 0.016). In 6-12 Hz it moves 2-3 times more (coherent gain 0.032-0.049, total
   rms ratio 0.046-0.059). Its velocity spectrum peaks at 8.8 Hz (7.3-10.3 over runs) and its effort
   at 9.0 Hz (7.3-10.7). Its 6-12 Hz velocity (2.3-5.8 mrad/s) is as large as its 0.5-3 Hz velocity
   (2.5-5.9). Over the 20 runs its effort peak frequency follows the peak of the overhead camera's
   tilt_y residual (camera minus FK), r = +0.82; against the tilt_x residual r = +0.29.
   wrist_2 shows the same pattern, weaker (total ratio 0.06-0.08 in 6-12 Hz, needed 0.04).
5. **Size of that.** shoulder_pan's 6-12 Hz motion is 4-10 mdeg rms. That is the 0.10-0.27 mm of
   board-center y in item 3. The cameras see 0.5-1.5 mm rms at the far tags in the same band.
6. **Position vs reported velocity.** For shoulder_pan and wrist_2 the derivative of the position is
   1.5-2.2 times the reported velocity in 6-12 Hz (coherence 0.82-0.97). For the four large-motion
   joints the two agree (0.91-1.18).
7. **Above 30 Hz everything is small, with one joint-specific feature.** Every joint's position is
   under 9 mdeg rms above 30 Hz. The 60 Hz line in velocity is 2.5-5.7 times the local floor
   (median), similar on all joints. shoulder_lift alone has a broad velocity hump at about 40-60 Hz
   (14-23 mrad/s rms in 30-100 Hz, more than its 12-30 Hz band, 10-18). As position that is
   1.8-2.9 mdeg, about 0.04-0.06 mm at the far corner.
8. **Camera residual vs joints, 6-12 Hz.** The tilt_x residual is most coherent with the velocity of
   the three tilt_x joints (0.72-0.73) and least with wrist_3 (0.26). The coherence floor for these
   short runs is about 0.1-0.2.

### Verdicts

| Idea | Verdict | Why |
|---|---|---|
| One of the tilt joints lags or overshoots the others | **Ruled out up to 12 Hz** | item 2 |
| The wrist joints alone make the shake | **Ruled out for tilt_x** | item 1: shoulder_lift and elbow carry it too. For tilt_y it is wrist_3 only. |
| A joint has its own high-frequency noise large enough to see | **Ruled out** (encoder side) | item 7: shoulder_lift has a 40-60 Hz hump, but it is about 0.05 mm at the far corner |
| shoulder_pan does something the tilt does not need | **Supported** | item 4, 6 |
| shoulder_pan causes the visible shake | **Can't tell; too small on the encoder side** | item 5. Needs the joint commands and a tap test. |

### Inferred (not measured)

- The guess "the last joints are not the main cause" fits the data for tilt_x: the board is rocked by
  the whole arm, and the wrist only does its share.
- (Corrected in section 9.) shoulder_pan's 9 Hz motion is most likely the base joint being shaken by the arm and board swinging
  sideways (a yaw mode of the long arm), not something it was told to do. Reason: the needed command
  ratio holds below 6 Hz and breaks only in 6-12 Hz, and effort and velocity peak together. Not
  proven: the command was not recorded, and the DLS IK and the 20/s pose feedback can add a little.
- If that is right, the 6-12 Hz mode is not only "the board bends at the grip". Part of it is the arm
  itself, seen at the base joint. This widens H3; it does not replace it.

### Next check

Record `/forward_velocity_controller/commands` (record.sh on the other branch already does) and
compare command vs measured velocity per joint. If shoulder_pan's command has no 9 Hz but its
velocity does, the joint is being back-driven. Then the tap test: tap the board sideways (y) and
down (z) separately and see which one rings shoulder_pan.

## 9. Joint commands from the real node vs measured, per joint (added 2026-12-11)

Section 8 had no commands. This section uses the six replays the other analysis made on 12-10
(`replay_tilt_control.sh`: the recorded `/joint_states` and `/board/tilt_cmd` played into the real
tilt_control node, same source as this branch, `/forward_velocity_controller/commands` recorded).
One run per controller and level. Script `replay_joint_compare.py`, numbers
`results/replay_joint_compare.txt`, figure `fig_replay_joint_compare.png`.

Limits: it is a replay, not what the robot received. The node gets the measured joint states, so
its feedback part already contains whatever the joints did; cause and effect inside the loop cannot
be split from this.

**Replay data problem found.** Five of the six replay bags have all-zero command messages between
the real ones (52-81 % of the messages; 17 % in PID L2). A halted tilt_control from the replay
before was still publishing zeros in the same ROS domain. With the zeros dropped, command and
measured wrist_1 velocity correlate 0.969-0.999 at 6-8 ms lag in all six. With them left in, the
command looks 1.3-2.7 times too small and full of 250 Hz chopping. Numbers in VIBRATION.md that
use the replay bags as they are (command power, correlation 0.77-0.998) are affected.

### Measured (zeros dropped, 6 replays)

1. **The command has little high-frequency content, joint by joint.** wrist_1 command rms:
   192-259 mrad/s in 0.5-3 Hz, 22-37 in 12-30 Hz, 5.3-7.7 in 30-100 Hz. Same shape on the other
   tilt joints. This is the direct answer to "does tilt_control send high frequencies": no.
2. **The four tilt joints follow the command.** Measured / command velocity rms, 0.5-12 Hz:
   shoulder_lift 0.92-1.01, elbow 0.99-1.11, wrist_1 0.99-1.03, wrist_3 0.98-1.00; coherence
   0.99-1.00; phase lag 13-24 deg in 6-12 Hz, which is the 6-8 ms delay.
   Small trend: in 9-12 Hz the elbow does 7-11 % more than told and shoulder_lift 5-8 % less.
3. **shoulder_pan does not.** Below 6 Hz it follows (0.86-1.17). In 6-12 Hz it moves 1.4-1.9 times
   the command and lags it by 40-76 deg, three times the lag of the other joints. Its command also
   has a bump at 9 Hz (1.1-2.7 mrad/s in 9-12 Hz). wrist_2: 1.75-1.90 times in 9-12 Hz.
4. **Above 30 Hz every joint moves more than told** (1.6-10.7 times, coherence 0.2-0.5), so that
   motion is not commanded. It is small: section 8 item 7.

### What changes

- Section 8 guessed shoulder_pan's 9 Hz motion was not commanded. Corrected: more than half of it is
  in the command, and the joint then moves 1.4-1.9 times that with extra lag. Gain above 1 with
  extra phase lag is what a lightly damped resonance looks like. Inferred: the arm swinging about
  the base axis has a mode near 9-12 Hz. Where the command's own 9 Hz comes from (the tilt command
  through the IK, or the feedback reacting to the joint's motion) cannot be told from a replay.
- H2 (tilt_control adds high frequency) is now ruled out at joint level, not only in tilt space.
- "A joint's output is odd": the tilt joints are fine; shoulder_pan and wrist_2 amplify 6-12 Hz.
  Their motion is still small at the board (0.10-0.27 mm of sideways motion from the encoders).

### Next check

Same as before, now sharper: record the real commands on the robot, and A/B with the yaw part of
the command filtered or zeroed above 5 Hz on shoulder_pan and wrist_2. If the side-view shake does
not change, the base-axis mode is a bystander and the board/grip mode stays the main cause.

## 10. The 6-12 Hz content is already in tilt_cmd (added 2026-12-11)

The 9 Hz bump in section 9 is on every joint's command, not only shoulder_pan's, so it comes from
upstream. Checked on `/board/tilt_cmd` itself, 20 runs pooled per controller
(`tilt_cmd_spectrum.py`, `results/tilt_cmd_spectrum.txt`, `fig_tilt_cmd_spectrum.png`; the red band
is where the cameras see 5-12 times the encoder tilt, also drawn on `fig_replay_joint_compare.png`).

Measured, commanded tilt rate in rad/s rms:

| Controller | axis | 0.5-3 Hz | 6-12 Hz | ratio | largest bin in 5-15 Hz |
|---|---|---|---|---|---|
| LQR | x | 0.132 | 0.053 | 0.40 | 5.2 Hz |
| LQR | y | 0.147 | 0.084 | 0.57 | 8.9 Hz |
| MPC | x | 0.161 | 0.053 | 0.33 | 5.2 Hz |
| MPC | y | 0.184 | 0.085 | 0.46 | 8.4 Hz |
| PID | x | 0.202 | 0.112 | 0.55 | 5.2 Hz |
| PID | y | 0.204 | 0.159 | 0.78 | 8.9 Hz |

- The ball controllers put a third to three quarters as much tilt rate into 6-12 Hz as into
  0.5-3 Hz. PID puts in about twice what LQR and MPC do.
- tilt_y has a local peak at 8.4-8.9 Hz for all three. tilt_x has a dip near 6.6 Hz and a rise
  at 8-10 Hz, no clear peak.
- tilt_control passes this on to the joints in the IK ratio and the tilt joints follow it
  (section 9). It does not add to it.

Inferred: this content sits on the 7-9 Hz mode the cameras see, so it is the likely excitation.
Not tested. Also not checked: why tilt_cmd has it (controller gains on a noisy ball velocity, or a
loop through the camera seeing the board and ball shake at the mode).

## 11. Published numbers for UR arm modes (looked up 2026-12-11)

From search-result summaries only; the papers were not read in full. No number for the UR7e found.

- UR5e (Thomsen et al., Universal Robots, time-varying input shaping): the damped natural frequency
  changes with the arm configuration, from about 6 Hz to 15 Hz.
  https://pdfs.semanticscholar.org/0f95/40507ad71464a4943d5f5a7dd35ffeda6fa5.pdf
  https://www.sciencedirect.com/science/article/abs/pii/S0094114X20302925
- UR10 (FEM, two configurations): first six natural frequencies between 4.4 and 41.6 Hz.
  https://www.researchgate.net/publication/368232987_Vibration_Measurements_on_a_Six-Axis_Collaborative_Robotic_Arm-Part_I
- Flexible-joint robots in general: a joint-flexibility resonance at 10-20 Hz is reported.
  https://arxiv.org/pdf/2507.18979

What it means here (inferred): the 6-12 Hz band from our cameras is inside the range of the arm's
own first modes. Our pose is far out (board center 1.05 m from the base) with the gripper and board
as payload, which pushes an arm's modes toward the low end. So the mode may be the arm itself
(joints and links), not only the board bending at the grip. This fits shoulder_pan amplifying
6-12 Hz (section 9). The data still cannot split arm, grip and board; the tap test with a tag or
accelerometer on the gripper body as well as on the board would.
