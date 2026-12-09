"""ROS 2 node for the MPC controller: the PID node's state input, tilt output,
QoS and watchdog handling, with the planner's full route (contract 3:
/maze/route, path + corridors) instead of /maze/path. Parameters come from
config/mpc.yaml.

It also publishes one message per QP solve on topics.solve (/mpc/solve), so a
slow or failed solve can be laid next to where the ball was: run_report writes
them to mpc_solve.csv in its run folder."""

import numpy as np
from maze_interfaces.msg import PlannedRoute
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

from ..pid.node import PATH_QOS, PidNode, run
from .controller import MpcPathController


# /mpc/solve: reliable, with room for a few seconds of solves.
SOLVE_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=200,
                       reliability=ReliabilityPolicy.RELIABLE)
# The law's modes as numbers, in /mpc/solve (index = code). run_report has the
# same list (maze_bringup/metrics.py, MPC_MODES).
MODES = ('level', 'ok', 'fallback', 'late')
# Float64MultiArray.data of /mpc/solve. solve_ms: wall time of the QP solve;
# solver_ok: 1 = converged and within the limits; mode: index into MODES, after
# this update (fallback also when solver_ok but solve_ms is over solve_budget);
# n_fail: failed solves in a row; slack_max_mm: how far the plan leaves its
# corridors at most; x, y: the ball position the solve started from [m];
# bias_x_deg, bias_y_deg: the integral's tilt bias the solve used.
SOLVE_FIELDS = ('solve_ms', 'solver_ok', 'mode', 'n_fail', 'slack_max_mm', 'x', 'y',
                'bias_x_deg', 'bias_y_deg')


class MpcNode(PidNode):
    NODE_NAME = 'maze_mpc_controller'
    CONTROLLER = MpcPathController
    CONFIG = 'config/mpc.yaml'

    def __init__(self):
        super().__init__()
        self._last_mode = None
        self._last_logged = None
        topic = self.get_parameter_or('topics.solve', None)
        topic = '' if topic is None or topic.value is None else str(topic.value)
        self.solve_pub = self.create_publisher(Float64MultiArray, topic, SOLVE_QOS) \
            if topic else None                 # '' or unset: not published
        self._n_published = 0
        self.create_timer(1.0, self.log_solve_time)

    def _subscribe_path(self, topics):
        self.create_subscription(PlannedRoute, topics['route'], self.on_route,
                                 PATH_QOS)

    def on_route(self, msg):
        if msg.status == PlannedRoute.STATUS_NO_PATH:
            pts, arc, corr, pose_corr = [], [], [], []
        else:
            pts = np.array([(ps.pose.position.x, ps.pose.position.y)
                            for ps in msg.path.poses]).reshape(-1, 2)
            arc = np.array(msg.arc_length, float)
            corr = np.array([(c.x_min, c.x_max, c.y_min, c.y_max)
                             for c in msg.corridors]).reshape(-1, 4)
            pose_corr = np.array(msg.pose_corridor, int)
        if self.ctrl.on_route(pts, arc, corr, pose_corr, msg.plan_id):
            self.get_logger().info(
                f'new route (plan {msg.plan_id}): {len(pts)} points, '
                f'{self.ctrl.tracker.length:.3f} m, {len(corr)} corridors')

    def on_timer(self):
        if not self.context.ok():           # shutting down (Ctrl-C)
            return
        super().on_timer()
        mode = self.ctrl.law.mode
        if mode != self._last_mode:
            text = f'mpc: {mode} (failed solves in a row: {self.ctrl.law.n_fail})'
            # Two call sites: rclpy (Humble) raises ValueError when one call
            # site logs with a different severity than before.
            if mode == 'fallback':
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
            self._last_mode = mode

    def publish_tilt(self, t):
        super().publish_tilt(t)
        law = self.ctrl.law
        if self.solve_pub is None or law.n_solves == self._n_published:
            return                             # this update made no solve
        self._n_published = law.n_solves
        t_solve, ok, slack = law.last_solve
        pos = self.ctrl.pos
        x, y = (float('nan'),) * 2 if pos is None else (float(pos[0]), float(pos[1]))
        self.solve_pub.publish(Float64MultiArray(data=[
            1000.0 * t_solve, float(ok), float(MODES.index(law.mode)), float(law.n_fail),
            1000.0 * slack, x, y, *np.degrees(law.bias).tolist()]))

    def log_solve_time(self):
        t = self.ctrl.law.solve_times
        if t and (len(t), t[-1]) != self._last_logged:   # only after new solves
            self._last_logged = (len(t), t[-1])
            self.get_logger().info(f'solve time: median {1000 * np.median(t):.1f} ms, '
                                    f'max {1000 * max(t):.1f} ms (last {len(t)})')


def main(args=None):
    run(MpcNode, args)


if __name__ == '__main__':
    main()
