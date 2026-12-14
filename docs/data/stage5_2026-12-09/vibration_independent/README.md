# Scripts behind ../VIBRATION_independent.md

Run inside the `maze-sim` distrobox (ROS 2 Humble sourced). `W` is any scratch dir.

```
extract_bag.py BAG_DIR W/npz/<ctrl>_<L>_run<i>.npz      # once per bag in bag/20261209/*_record
track_video.py VIDEO.mov W/vid/<L>_<CTRL>_<i>.npz        # once per side video
analyze_bags.py W/npz            > results/analyze_bags.txt
analyze_states.py ..             > results/analyze_states.txt      # record logs (states.csv)
rebuild_lowlevel.py W/npz fig.png > results/rebuild_lowlevel.txt
camera_vs_fk.py W/npz fig.png    > results/camera_vs_fk.txt
camera_transfer.py W             > results/camera_transfer.txt
video_vs_fk.py W/vid W/npz fig.png > results/video_vs_fk.txt
video_marker_mm.py W             > results/video_marker_mm.txt
cmd_vs_ball_velocity.py W        > results/cmd_vs_ball_velocity.txt
plot_timelines.py W/npz .
joint_breakdown.py W fig_joint_breakdown.png > results/joint_breakdown.txt
joint_coordination.py W          > results/joint_coordination.txt
tilt_cmd_spectrum.py W fig_tilt_cmd_spectrum.png > results/tilt_cmd_spectrum.txt
replay_joint_compare.py REPLAYS W fig_replay_joint_compare.png > results/replay_joint_compare.txt   # REPLAYS: out dirs of replay_tilt_control.sh
```
