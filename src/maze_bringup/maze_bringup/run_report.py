"""Numbers for one ball run, in the sim or on the robot (#29, #8, #49; docs/real_robot_test_plan.md).

    ros2 run maze_bringup run_report --ros-args -p use_sim_time:=true -p label:=pid_L1
    ros2 run maze_bringup run_report --ros-args -p timeout:=60.0 -p out_dir:=runs

Start it before the planner's first route, or put the ball back at the start so the planner replans:
the run starts at the first route planned after this node starts and ends when the ball's center is
in the goal pocket, after `timeout` s, or on Ctrl-C. It prints a summary and writes
<out_dir>/<time>_<label>/{summary.yaml,states.csv} (and mpc_solve.csv, see below).

At the start of a run it warns if /ball/state arrived below `min_state_rate` Hz (default 55; 0 = no
check) over the last second: the C922 falls to 30 fps when c922_setup.sh has not run since the
camera started or the image is too dark (stage 5, 2026-12-07: every L2 run was at 30 Hz).

states.csv has one row per /ball/state: the ball state, its cross-track error and wall clearance,
the last /board/tilt_cmd and /board/tilt_state before it (rad), and `plan`, the number of routes so
far (a replan is a step in it). Same columns for every controller.

With the MPC it also writes mpc_solve.csv: one row per QP solve during the run (from /mpc/solve),
with the solve time, the law's mode (ok / fallback / level / late), how far the plan leaves its
corridors, the ball position and the integral's tilt bias; `t` is the clock of states.csv. No file for the PID and the LQR.

Wall contacts use the CAD walls (maze_CAD/scripts, run from the repo root as for maze_cad_map):
a contact starts when the ball's surface comes within 0.5 mm of a wall. `wall_hits` counts them from
/ball/state (perception; sim and robot). With `platform:=sim` the report also follows the sim's true
ball pose (/sim/ball/pose in the /sim/board/pose frame) for `wall_hits_truth` and
`corridor_excursion_max_mm`, and writes truth.csv.

The metadata parameters (platform, controller, controller_config, run, start_offset_mm) go into
summary.yaml as they are, so `batch_summary` can put sim and robot runs into one table (#8, #49).
"""

import csv
import math
import os
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from maze_interfaces.msg import BallState, BoardTilt, MazeMap, PlannedRoute
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Float64MultiArray

from .metrics import MPC_SOLVE_COLUMNS, STATE_COLUMNS, RunRecorder, mpc_solve_row, stamp_rate

BEST_EFFORT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
MPC_SOLVE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=200, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def cad_walls(cad_scripts, level):
    """Every wall of the level as a board-frame rectangle, m (as p6_check reads them)."""
    from maze_cad_map.cad_map import load_cad

    params, levels = load_cad(cad_scripts)
    half = params.P["base"] / 2
    return [((x - half) / 1000, (x + w - half) / 1000, (y - half) / 1000, (y + h - half) / 1000)
            for x, y, w, h in params.wall_rects(levels.LEVELS[level])]


def pose_matrix(pose):
    """4 x 4 homogeneous transform of a geometry_msgs/Pose."""
    q, t = pose.orientation, pose.position
    w, x, y, z = q.w, q.x, q.y, q.z
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def board_xy(ball_pose, board_pose):
    """The ball's center in the board frame (x, y), m, from the two world poses."""
    T = pose_matrix(board_pose)
    p = np.linalg.solve(T, np.r_[ball_pose.position.x, ball_pose.position.y, ball_pose.position.z, 1.0])
    return float(p[0]), float(p[1])


def _plain(v):
    """numpy scalars to Python ones for yaml.safe_dump; NaN to None."""
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        return None if math.isnan(v) else round(float(v), 4)
    return v


class RunReport(Node):
    def __init__(self):
        super().__init__("run_report")
        self.label = self.declare_parameter("label", "run").value
        self.timeout = float(self.declare_parameter("timeout", 60.0).value)
        self.out_dir = self.declare_parameter("out_dir", "runs").value
        self.ball_radius = float(self.declare_parameter("ball_radius", 0.0125).value)
        self.level = self.declare_parameter("level", "L1").value
        self.min_state_rate = float(self.declare_parameter("min_state_rate", 55.0).value)  # Hz; 0 = no check
        self._state_stamps = deque(maxlen=60)  # the last second of /ball/state stamps, for that check
        self.cad_scripts = self.declare_parameter(
            "cad_scripts", os.path.join(os.getcwd(), "maze_CAD", "scripts")).value
        # metadata for the combined table; not used otherwise
        self.meta = {
            "platform": self.declare_parameter("platform", "robot").value,  # sim | robot
            "controller": self.declare_parameter("controller", "").value,
            "controller_config": self.declare_parameter("controller_config", "").value,
            "run": int(self.declare_parameter("run", -1).value),
            "start_offset_mm": list(self.declare_parameter("start_offset_mm", [0.0, 0.0]).value),
            "notes": self.declare_parameter("notes", "").value,
        }
        self.out_path = None
        self._board_pose = None
        self.rec = None
        self.t0 = self._now()
        self._pending_route = None
        self.mpc_solves = []  # MPC_SOLVE_COLUMNS rows of this run
        try:
            self.walls = cad_walls(self.cad_scripts, self.level)
        except (OSError, KeyError, AttributeError) as e:
            self.walls = []
            self.get_logger().warn(f"no CAD walls from {self.cad_scripts} ({e}): wall contacts not counted")

        self.create_subscription(MazeMap, "/maze/map", self.on_map, LATCHED)
        self.create_subscription(PlannedRoute, "/maze/route", self.on_route, LATCHED)
        self.create_subscription(BallState, "/ball/state", self.on_state, BEST_EFFORT)
        self.create_subscription(BoardTilt, "/board/tilt_cmd", self.on_cmd, RELIABLE)
        self.create_subscription(BoardTilt, "/board/tilt_state", self.on_tilt_state, BEST_EFFORT)
        self.create_subscription(Float64MultiArray, "/mpc/solve", self.on_mpc_solve, MPC_SOLVE)
        if self.meta["platform"] == "sim":
            self.create_subscription(PoseStamped, "/sim/board/pose", self.on_board_pose, 10)
            self.create_subscription(PoseStamped, "/sim/ball/pose", self.on_ball_pose, 10)
        self.create_timer(0.1, self.on_timer)
        self.finished = False
        self.get_logger().info("waiting for /maze/map and a new route")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        if self.rec is None:
            self.rec = RunRecorder(goal=(msg.goal.x, msg.goal.y), goal_radius=msg.goal.radius,
                                   ball_radius=self.ball_radius, walls=self.walls)
            self.get_logger().info(f"map {msg.source}: goal ({msg.goal.x:.3f}, {msg.goal.y:.3f}) "
                                   f"r {msg.goal.radius * 1e3:.0f} mm, {len(self.walls)} CAD walls")
            if self._pending_route is not None:
                msg, received = self._pending_route
                self._pending_route = None
                self.on_route(msg, received)

    def on_route(self, msg, received=None):
        # The run's clock is when the route arrives, not its stamp: with use_sim_time the planner can
        # plan before its first /clock and stamp the route 0.
        received = self._now() if received is None else received
        if received <= 0.0:  # use_sim_time and no /clock yet: retried from the timer
            self._pending_route = (msg, None)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if 0.0 < stamp < self.t0 or msg.status != PlannedRoute.STATUS_OK:
            return  # planned before this report started (latched), or no path
        if self.rec is None:
            self._pending_route = (msg, received)
            return
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.path.poses])
        corridors = [(c.x_min, c.x_max, c.y_min, c.y_max) for c in msg.corridors]
        first = self.rec.start_time is None
        self.rec.on_route(received, pts, corridors)
        if first:
            self.get_logger().info(f"run started (plan {msg.plan_id})")
            rate = stamp_rate(self._state_stamps)
            if rate < self.min_state_rate:  # nan (too few states to tell) is not below it
                self.get_logger().warn(
                    f"/ball/state at {rate:.1f} Hz, below {self.min_state_rate:.0f}: the camera is not at 60 fps. "
                    "Rerun c922_setup.sh (or add light) and start again, or this run is at a lower state rate")

    def on_state(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._state_stamps.append(stamp)
        if self.rec is not None and self._now() > 0.0:  # no /clock yet: nothing to time it with
            self.rec.on_state(self._now(), stamp, msg.x, msg.y, msg.vx, msg.vy, msg.tracking_ok)

    def on_board_pose(self, msg):
        self._board_pose = msg.pose

    def on_ball_pose(self, msg):
        if self.rec is not None and self._board_pose is not None and self._now() > 0.0:
            self.rec.on_truth(self._now(), *board_xy(msg.pose, self._board_pose))

    def on_cmd(self, msg):
        if self.rec is not None:
            self.rec.on_tilt_cmd(msg.tilt_x, msg.tilt_y)

    def on_tilt_state(self, msg):
        if self.rec is not None:
            self.rec.on_tilt_state(msg.tilt_x, msg.tilt_y)

    def on_mpc_solve(self, msg):
        if self.rec is not None and self.rec.start_time is not None and not self.finished \
                and len(msg.data) == len(MPC_SOLVE_COLUMNS) - 1:
            self.mpc_solves.append(mpc_solve_row(self._now(), msg.data))

    def on_timer(self):
        if self.rec is not None and self._pending_route is not None and self._now() > 0.0:
            msg, received = self._pending_route
            self._pending_route = None
            self.on_route(msg, received)
        if self.finished or self.rec is None or self.rec.start_time is None:
            return
        if self.rec.done:
            self.finish("goal")
        elif self._now() - self.rec.start_time > self.timeout:
            self.finish("timeout")

    def finish(self, why):
        if self.finished:
            return
        self.finished = True
        if self.rec is None or self.rec.start_time is None:
            self.get_logger().warn(f"{why}: no run was started")
            return
        s = self.rec.summary()
        s["end"] = why
        s["label"] = self.label
        s["level"] = self.level
        s.update(self.meta)
        s["date"] = time.strftime("%Y-%m-%d %H:%M:%S")
        out = Path(self.out_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_{self.label}"
        out.mkdir(parents=True, exist_ok=True)
        self.out_path = out
        clean = {k: _plain(v) for k, v in s.items()}
        clean["start_offset_mm"] = [round(float(v), 3) for v in self.meta["start_offset_mm"]]
        (out / "summary.yaml").write_text(yaml.safe_dump(clean, sort_keys=False))
        with open(out / "states.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(STATE_COLUMNS)
            w.writerows(self.rec.samples)
        if self.mpc_solves:
            with open(out / "mpc_solve.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(MPC_SOLVE_COLUMNS)
                w.writerows(self.mpc_solves)
        if self.rec.truth_samples:
            with open(out / "truth.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "x", "y", "wall_clearance", "corridor_excursion"])
                w.writerows(self.rec.truth_samples)
        lines = [f"  {k}: {v:.3f}" if isinstance(v, float) else f"  {k}: {v}" for k, v in s.items()]
        self.get_logger().info(f"run ended ({why}), written to {out}:\n" + "\n".join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = RunReport()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.finish("ctrl-c")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
