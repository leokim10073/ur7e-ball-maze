"""Open-loop tilt probe for the lab (docs/real_robot_test_plan.md, stages 1-4) and the sim.

Publishes a tilt profile on /board/tilt_cmd at `rate` Hz, default 500 (tilt_control must be running, no ball controller),
records /board/tilt_state (FK), the ArUco board tilt from /perception/board_pose (if perception runs),
/ball/state, /joint_states and /forward_velocity_controller/commands, then prints and writes the numbers.

    ros2 run maze_bringup tilt_probe --ros-args -p mode:=step -p axis:=x -p amplitude_deg:=3.0
    ros2 run maze_bringup tilt_probe --ros-args -p mode:=sine -p axis:=y -p amplitude_deg:=3.0 -p freq:=0.5
    ros2 run maze_bringup tilt_probe --ros-args -p mode:=hold -p axis:=x -p amplitude_deg:=2.0 -p duration:=1.0
    ros2 run maze_bringup tilt_probe --ros-args -p mode:=level -p duration:=300.0    # grip check at rest

step : 0, +A, 0, -A, 0, each `hold` s (default 2 s). Step numbers on tilt_state; tau/delay fit.
sine : A sin(2 pi f t) for `duration` s (default 10 s), faded in and out over 1 s. Tracking error,
       lag of tilt_state behind the command and of the ArUco tilt behind tilt_state (camera latency).
hold : +A for `duration` s, then level. Ball acceleration vs 5/7 g sin(A) (put the ball at the start).
level: 0 for `duration` s: tilt_state vs ArUco while the arm holds level (grip / calibration offset).

Every mode ends by commanding 0 for 1 s. Amplitudes beyond +-5 deg are refused (Contract 4 limit);
negative ones flip the profile (hold: the ball rolls toward -x / -y).
Add -p use_sim_time:=true in the sim. Output: <out_dir>/<time>_probe_<mode>_<axis>/{summary.yaml,*.csv}.
"""

import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from maze_interfaces.msg import BallState, BoardTilt
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from . import probe_metrics as pm

# 500 Hz, tilt_control's own rate: at 60 Hz a sine reached it as a staircase whose steps came through as
# 60 Hz joint-velocity pulses; at the lab (2026-12-05) a 3 deg 0.5 Hz sine shook the arm and the UR faulted
# (C306A3 wrist 1: joint acceleration failed to pass sanity check). Steps are unaffected.
RATE = 500.0
MAX_DEG = 5.0
BEST_EFFORT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
UR_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]


def _t(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class TiltProbe(Node):
    def __init__(self):
        super().__init__("tilt_probe")
        self.mode = self.declare_parameter("mode", "step").value
        # "y" alone is YAML for true, so -p axis:=y arrives as a bool: take that as y too.
        axis = self.declare_parameter("axis", "x", ParameterDescriptor(dynamic_typing=True)).value
        self.axis = {"x": "x", "tilt_x": "x", "y": "y", "tilt_y": "y", True: "y"}.get(axis, str(axis))
        amp = float(self.declare_parameter("amplitude_deg", 3.0).value)
        self.hold = float(self.declare_parameter("hold", 2.0).value)
        self.freq = float(self.declare_parameter("freq", 0.5).value)
        default_dur = {"sine": 10.0, "hold": 1.0, "level": 60.0}.get(self.mode, 0.0)
        self.duration = float(self.declare_parameter("duration", default_dur).value)
        self.out_dir = self.declare_parameter("out_dir", "runs").value
        self.rate = float(self.declare_parameter("rate", RATE).value)
        if self.mode not in ("step", "sine", "hold", "level") or self.axis not in ("x", "y"):
            raise ValueError(f"mode {self.mode!r} / axis {self.axis!r}: modes step|sine|hold|level, axes x|y")
        if not 1.0 <= self.rate <= 1000.0:
            raise ValueError(f"rate {self.rate}: 1..1000 Hz")
        if not abs(amp) <= MAX_DEG:
            raise ValueError(f"amplitude_deg {amp}: -{MAX_DEG}..{MAX_DEG} (contract 4)")
        self.amp = math.radians(amp)

        self.pub = self.create_publisher(BoardTilt, "/board/tilt_cmd", RELIABLE)
        self.create_subscription(BoardTilt, "/board/tilt_state", self.on_state, BEST_EFFORT)
        self.create_subscription(PoseStamped, "/perception/board_pose", self.on_pose, BEST_EFFORT)
        self.create_subscription(BallState, "/ball/state", self.on_ball, BEST_EFFORT)
        self.create_subscription(JointState, "/joint_states", self.on_joints, BEST_EFFORT)
        self.create_subscription(Float64MultiArray, "/forward_velocity_controller/commands", self.on_qdot_cmd, 10)
        self.cmd, self.state, self.aruco, self.ball, self.joints, self.qdot_cmd = [], [], [], [], [], []
        self._R0 = None
        self.t0 = None
        self.finished = False
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- profile ---
    def profile_end(self):
        if self.mode == "step":
            return 1.0 + 4 * self.hold
        if self.mode == "sine":
            return 1.0 + self.duration
        return 1.0 + self.duration  # hold, level: 1 s level first

    def value(self, s):
        """Commanded tilt on the probed axis at s seconds into the profile."""
        if s < 1.0 or s >= self.profile_end():
            return 0.0
        s -= 1.0
        if self.mode == "step":
            return (0.0, self.amp, 0.0, -self.amp)[min(int(s // self.hold), 3)] if s < 4 * self.hold else 0.0
        if self.mode == "sine":
            fade = min(1.0, s, self.duration - s)
            return self.amp * fade * math.sin(2 * math.pi * self.freq * s)
        if self.mode == "hold":
            return self.amp
        return 0.0

    def tick(self):
        t = self.now()
        if t <= 0.0:
            return  # waiting for /clock
        if self.t0 is None:
            self.t0 = t
            self.get_logger().info(f"{self.mode} on tilt_{self.axis}, {math.degrees(self.amp):.1f} deg, "
                                   f"{self.profile_end() + 1.0:.1f} s")
        s = t - self.t0
        v = self.value(s)
        msg = BoardTilt()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "maze_board"
        msg.tilt_x, msg.tilt_y = (v, 0.0) if self.axis == "x" else (0.0, v)
        self.pub.publish(msg)
        self.cmd.append((t, msg.tilt_x, msg.tilt_y))
        if s > self.profile_end() + 1.0:
            self.finish()

    # --- recording ---
    def on_state(self, m):
        self.state.append((_t(m.header.stamp), m.tilt_x, m.tilt_y))

    def on_pose(self, m):
        st = _t(m.header.stamp)
        q = m.pose.orientation
        R = pm.quat_to_matrix(q.x, q.y, q.z, q.w)
        if self._R0 is None:
            self._R0 = R  # the board as it is at start: level by assumption (the home pose)
        tx, ty = pm.tilt_from_rotation(self._R0, R)
        self.aruco.append((st, tx, ty))

    def on_ball(self, m):
        self.ball.append((_t(m.header.stamp), m.x, m.y, m.vx, m.vy, int(m.tracking_ok)))

    def on_joints(self, m):
        try:
            idx = [m.name.index(j) for j in UR_JOINTS]
        except ValueError:
            return
        if len(m.velocity) >= 6:
            self.joints.append((_t(m.header.stamp), *[m.velocity[i] for i in idx]))

    def on_qdot_cmd(self, m):
        if len(m.data) == 6:
            self.qdot_cmd.append((self.now(), *m.data))

    # --- numbers ---
    def summary(self):
        k = 1 if self.axis == "x" else 2
        out = {"mode": self.mode, "axis": self.axis, "amplitude_deg": math.degrees(self.amp)}
        cmd = np.array(self.cmd)
        st = np.array(self.state)
        if len(st) < 10:
            out["error"] = "no /board/tilt_state: is tilt_control running?"
            return out
        tc, uc = cmd[:, 0], cmd[:, k]
        ts, ys = st[:, 0], st[:, k]
        y_other = st[:, 3 - k]
        out["max_cross_axis_deg"] = float(np.degrees(np.abs(y_other - y_other[0]).max()))  # from where it started
        u_at_s = pm.resample(tc, uc, ts)
        if self.mode == "step":
            t0 = self.t0 + 1.0
            for name, (ts0, a, b) in {
                "step_up": (t0 + self.hold, 0.0, self.amp),
                "step_down": (t0 + 2 * self.hold, self.amp, 0.0),
                "step_neg": (t0 + 3 * self.hold, 0.0, -self.amp),
            }.items():
                w = (ts >= ts0) & (ts < ts0 + self.hold)
                out[name] = pm.step_response(ts[w], ys[w], ts0, a, b)
        if self.mode in ("step", "sine"):
            out["fit"] = pm.first_order_delay_fit(ts, u_at_s, ys)
            out["tracking"] = pm.tracking_error(ts, u_at_s, ys)
            out["lag_state_behind_cmd_ms"] = 1e3 * pm.lag(ts, u_at_s, ys)
        if len(self.aruco) > 10:
            ar = np.array(self.aruco)
            ya = pm.resample(ar[:, 0], ar[:, k], ts)
            w = (ts >= ar[0, 0]) & (ts <= ar[-1, 0])
            d = np.degrees(ya[w] - ys[w])
            # The ArUco tilt is relative to the board as it was at the probe's start, tilt_state to the
            # home pose, so they start apart by however far the board was from home: report that, and
            # the drift from it (the grip check).
            out["aruco_minus_state_deg"] = {"start_offset": float(d[0]), "drift_mean": float(d.mean() - d[0]),
                                            "drift_max_abs": float(np.abs(d - d[0]).max())}
            if self.mode in ("step", "sine"):
                out["lag_aruco_behind_state_ms"] = 1e3 * pm.lag(ts[w], ys[w], ya[w])
            fr = np.diff(ar[:, 0])
            out["board_pose_rate_hz"] = float(1.0 / np.median(fr)) if len(fr) else float("nan")
        if self.mode == "hold" and len(self.ball) > 10:
            b = np.array(self.ball)
            t_on = self.t0 + 1.0
            w = (b[:, 0] >= t_on) & (b[:, 0] <= t_on + self.duration) & (b[:, 5] > 0)
            if w.sum() > 5:
                a = pm.ball_acceleration(b[w, 0], b[w, k])
                out["ball"] = {"accel_m_s2": a, "model_ratio": float(pm.rolling_ratio(a, self.amp)),
                               "moved_mm": float(1e3 * (b[w, k][-1] - b[w, k][0])), "samples": int(w.sum())}
        if len(self.joints) > 10 and len(self.qdot_cmd) > 10:
            jm, jc = np.array(self.joints), np.array(self.qdot_cmd)
            rows = {}
            for j, name in enumerate(UR_JOINTS, start=1):
                c = pm.resample(jc[:, 0], jc[:, j], jm[:, 0])
                w = (jm[:, 0] >= jc[0, 0]) & (jm[:, 0] <= jc[-1, 0])
                if np.abs(c[w]).max() < 1e-3:
                    continue
                rows[name] = {"cmd_peak": float(np.abs(c[w]).max()),
                              "error_rms": float(np.sqrt(np.mean((jm[w, j] - c[w]) ** 2))),
                              "lag_ms": 1e3 * pm.lag(jm[w, 0], c[w], jm[w, j])}
            out["joint_velocity"] = rows
        return out

    def finish(self):
        if self.finished:
            return
        self.finished = True
        s = self.summary()
        out = Path(self.out_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_probe_{self.mode}_{self.axis}"
        out.mkdir(parents=True, exist_ok=True)

        def clean(v):
            if isinstance(v, dict):
                return {k: clean(x) for k, x in v.items()}
            if isinstance(v, (bool, np.bool_)):
                return bool(v)
            if isinstance(v, (int, np.integer)):
                return int(v)
            if isinstance(v, (float, np.floating)):
                return None if math.isnan(v) else round(float(v), 5)
            return v

        (out / "summary.yaml").write_text(yaml.safe_dump(clean(s), sort_keys=False))
        for name, rows, head in (("cmd", self.cmd, ["t", "tilt_x", "tilt_y"]),
                                 ("tilt_state", self.state, ["t", "tilt_x", "tilt_y"]),
                                 ("aruco", self.aruco, ["t", "tilt_x", "tilt_y"]),
                                 ("ball", self.ball, ["t", "x", "y", "vx", "vy", "tracking_ok"]),
                                 ("joint_vel", self.joints, ["t", *UR_JOINTS]),
                                 ("joint_vel_cmd", self.qdot_cmd, ["t", *UR_JOINTS])):
            with open(out / f"{name}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(head)
                w.writerows(rows)
        self.get_logger().info(f"written to {out}:\n{yaml.safe_dump(clean(s), sort_keys=False)}")


def main(args=None):
    rclpy.init(args=args)
    node = TiltProbe()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn("Ctrl-C: commanding level")
        node.finish()
    finally:
        if rclpy.ok():
            zero = BoardTilt()
            zero.header.frame_id = "maze_board"
            node.pub.publish(zero)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
