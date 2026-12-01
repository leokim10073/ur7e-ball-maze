"""Numbers for one ball run, in the sim or on the robot (#29, #8, #49; docs/real_robot_test_plan.md).

    ros2 run maze_bringup run_report --ros-args -p use_sim_time:=true -p label:=pid_L1
    ros2 run maze_bringup run_report --ros-args -p timeout:=60.0 -p out_dir:=runs

Start it before the planner's first route, or put the ball back at the start so the planner replans:
the run starts at the first route planned after this node starts and ends when the ball's center is
in the goal pocket, after `timeout` s, or on Ctrl-C. It prints a summary and writes
<out_dir>/<time>_<label>/{summary.yaml,states.csv}.

Wall contacts use the CAD walls (maze_CAD/scripts, run from the repo root as for maze_cad_map):
a contact starts when the ball's surface comes within 0.5 mm of a wall.
"""

import csv
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from maze_interfaces.msg import BallState, BoardTilt, MazeMap, PlannedRoute
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .metrics import RunRecorder

BEST_EFFORT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def cad_walls(cad_scripts, level):
    """Every wall of the level as a board-frame rectangle, m (as p6_check reads them)."""
    from maze_cad_map.cad_map import load_cad

    params, levels = load_cad(cad_scripts)
    half = params.P["base"] / 2
    return [((x - half) / 1000, (x + w - half) / 1000, (y - half) / 1000, (y + h - half) / 1000)
            for x, y, w, h in params.wall_rects(levels.LEVELS[level])]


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
        self.cad_scripts = self.declare_parameter(
            "cad_scripts", os.path.join(os.getcwd(), "maze_CAD", "scripts")).value
        self.rec = None
        self.t0 = self._now()
        self._pending_route = None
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
        first = self.rec.start_time is None
        self.rec.on_route(received, pts)
        if first:
            self.get_logger().info(f"run started (plan {msg.plan_id})")

    def on_state(self, msg):
        if self.rec is not None and self._now() > 0.0:  # no /clock yet: nothing to time it with
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.rec.on_state(self._now(), stamp, msg.x, msg.y, msg.vx, msg.vy, msg.tracking_ok)

    def on_cmd(self, msg):
        if self.rec is not None:
            self.rec.on_tilt_cmd(msg.tilt_x, msg.tilt_y)

    def on_tilt_state(self, msg):
        if self.rec is not None:
            self.rec.on_tilt_state(msg.tilt_x, msg.tilt_y)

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
        out = Path(self.out_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_{self.label}"
        out.mkdir(parents=True, exist_ok=True)
        clean = {k: _plain(v) for k, v in s.items()}
        (out / "summary.yaml").write_text(yaml.safe_dump(clean, sort_keys=False))
        with open(out / "states.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "stamp", "x", "y", "vx", "vy", "tracking_ok", "cross_track", "wall_clearance"])
            w.writerows(self.rec.samples)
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
