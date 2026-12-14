#!/usr/bin/env python3
"""Per joint: the velocity command the real tilt_control node gives when the recorded /joint_states and
/board/tilt_cmd are played into it (replay bags from replay_tilt_control.sh) vs the measured velocity.
Usage: replay_joint_compare.py REPLAY_DIR W [fig.png]   (REPLAY_DIR/<ctrl>_<L>_run<i>, W/npz/<same>.npz)"""
import glob, os, sys
import numpy as np
from scipy import signal
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

NAMES = ["sh_pan", "sh_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
FS = 500.0
FB = [(0.5, 3), (3, 6), (6, 9), (9, 12), (12, 30), (30, 100)]


def read_replay(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    cmd, off = [], []
    while r.has_next():
        topic, raw, t_ns = r.read_next()
        if topic == "/forward_velocity_controller/commands":
            cmd.append([t_ns * 1e-9] + list(deserialize_message(raw, types[topic]).data))
        elif topic == "/board/tilt_cmd":
            h = deserialize_message(raw, types[topic]).header
            off.append(t_ns * 1e-9 - (h.stamp.sec + h.stamp.nanosec * 1e-9))
    cmd = np.array(cmd); cmd[:, 0] -= np.median(off)   # replay clock -> the run's clock
    # Five of the six 12-10 replays carry all-zero messages between the real ones (50-67 % of the
    # samples): a halted tilt_control left over from the replay before kept publishing zeros in the
    # same ROS domain. Drop them; a real hold is then bridged by interpolation between ~zero samples.
    zero = np.abs(cmd[:, 1:]).max(axis=1) == 0.0
    return cmd[~zero], zero.mean()


def brms(P, f, a, b):
    return np.sqrt(P[(f >= a) & (f < b)].sum() * (f[1] - f[0]))


out = {}; spec = {}
for rd in sorted(glob.glob(sys.argv[1] + "/*_run*/")):
    name = os.path.basename(rd.rstrip("/"))
    js = np.load("%s/npz/%s.npz" % (sys.argv[2], name))["js"]
    c, zfrac = read_replay(rd)
    mov = np.abs(c[:, 1:]).max(axis=1) > 1e-6            # the node holds zero before/after the run
    t0, t1 = c[mov, 0][0] + 0.5, c[mov, 0][-1] - 0.2
    tu = np.arange(max(t0, js[0, 1]), min(t1, js[-1, 1]), 1 / FS)
    C = np.column_stack([np.interp(tu, c[:, 0], c[:, 1 + i]) for i in range(6)])
    M = np.column_stack([np.interp(tu, js[:, 1], js[:, 8 + i]) for i in range(6)])
    # lag of measured behind command, from wrist_1 (largest motion)
    lags = np.arange(-25, 26); cc = [np.corrcoef(C[25:-25, 3], np.roll(M[:, 3], -l)[25:-25])[0, 1] for l in lags]
    lag = lags[int(np.argmax(cc))]
    print("\n%s: %.1f s, measured lags command by %.0f ms (wrist_1, corr %.3f); all-zero messages dropped: %.1f %%" % (
        name, len(tu) / FS, lag * 2, max(cc), 100 * zfrac))
    print("joint    band Hz:  " + "  ".join("%g-%g" % b for b in FB) + "   (cmd rms mrad/s | measured rms | measured/cmd | coherence)")
    for i in range(6):
        f, Pc = signal.welch(C[:, i], fs=FS, nperseg=1024); _, Pm = signal.welch(M[:, i], fs=FS, nperseg=1024)
        _, Pcm = signal.csd(C[:, i], M[:, i], fs=FS, nperseg=1024)
        row = []
        for a, b in FB:
            m = (f >= a) & (f < b)
            rc, rm = brms(Pc, f, a, b) * 1e3, brms(Pm, f, a, b) * 1e3
            coh = abs(Pcm[m].sum()) ** 2 / (Pc[m].sum() * Pm[m].sum())
            ph = np.degrees(np.angle(Pcm[m].sum()))   # > 0: measured lags the command
            row.append((rc, rm, rm / rc, coh))
            out.setdefault((i, (a, b)), []).append((rc, rm, rm / rc, coh, -ph))
        print("%-8s " % NAMES[i] + "  ".join("%.2f|%.2f|%.2f|%.2f" % r for r in row))
        s = spec.setdefault(i, [0, 0]); s[0] = s[0] + Pc; s[1] = s[1] + Pm

n = len(next(iter(out.values())))
print("\nSummary over %d replays: measured/command velocity rms ratio, median [min-max]; coherence median" % n)
print("joint     " + "  ".join("%9s" % ("%g-%g Hz" % b) for b in FB))
for i in range(6):
    print("%-8s  " % NAMES[i] + "  ".join("%.2f [%.2f-%.2f] c%.2f" % (np.median([r[2] for r in out[(i, b)]]), min(r[2] for r in out[(i, b)]), max(r[2] for r in out[(i, b)]), np.median([r[3] for r in out[(i, b)]])) for b in FB))
print("\nphase lag of measured behind command, deg, median [min-max] (a pure 6-8 ms delay is 13-17 deg at 6 Hz, 26-35 deg at 12 Hz)")
for i in range(6):
    print("%-8s  " % NAMES[i] + "  ".join("%+.0f [%+.0f-%+.0f]" % (np.median([r[4] for r in out[(i, b)]]), min(r[4] for r in out[(i, b)]), max(r[4] for r in out[(i, b)])) for b in FB[:5]))
print("\ncommand rms, mrad/s, median [min-max]")
for i in range(6):
    print("%-8s  " % NAMES[i] + "  ".join("%.2f [%.2f-%.2f]" % (np.median([r[0] for r in out[(i, b)]]), min(r[0] for r in out[(i, b)]), max(r[0] for r in out[(i, b)])) for b in FB))

if len(sys.argv) > 3:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    # main figure stops at 30 Hz (where the board motion is); the _wide one keeps the full 250 Hz
    for fmax, out_png in ((30, sys.argv[3]), (250, sys.argv[3].replace('.png', '_wide.png'))):
        fig, ax = plt.subplots(2, 3, figsize=(13, 6.5), sharex=True)
        for i, a in enumerate(ax.flat):
            a.loglog(f[1:], np.sqrt(spec[i][0][1:] / n), label="command (replay of the real node)")
            a.loglog(f[1:], np.sqrt(spec[i][1][1:] / n), label="measured")
            a.axvspan(6, 12, color="tab:red", alpha=0.10, label="board resonance band, 6-12 Hz")
            a.axvspan(6.3, 9.3, color="tab:red", alpha=0.18, label="resonance peak, 6.3-9.3 Hz")
            a.set(title=NAMES[i], xlim=(0.5, fmax))
            v = np.sqrt(np.concatenate([spec[i][0], spec[i][1]])[np.tile((f >= 0.5) & (f <= fmax), 2)] / n)
            a.set_ylim(v.min() / 1.5, v.max() * 1.5)   # y range from the data in view; a.grid(True, which="both", alpha=0.3)
            if i >= 3: a.set_xlabel("Hz")
            if i % 3 == 0: a.set_ylabel("rad/s per sqrt(Hz)")
        ax[0, 0].legend(fontsize=7, loc='lower left'); fig.suptitle("Joint velocity: command vs measured, mean of %d runs" % n); fig.tight_layout(); fig.savefig(out_png, dpi=110)
        plt.close(fig)
