"""ROS 2 node for the MPC controller: the PID node's state input, tilt output,
QoS and watchdog handling, with the planner's full route (contract 3:
/maze/route, path + corridors) instead of /maze/path. Parameters come from
config/mpc.yaml.

Solve log (``solve_log_dir``, mpc.yaml): one CSV row per QP solve, so a slow or
failed solve can be laid next to where the ball was (run_report's states.csv
has the same clock in its ``t`` column)."""

import csv
import os
import time

import numpy as np
from maze_interfaces.msg import PlannedRoute

from ..pid.node import PATH_QOS, PidNode, run
from .controller import MpcPathController


# t: this node's clock at the update [s] (run_report's states.csv ``t`` is the same
# clock); solve_ms: wall time of the QP solve; solver_ok: 1 = converged and within
# the limits; mode: ok / fallback / level / late after this update (fallback also
# when solver_ok but solve_ms is over solve_budget); n_fail: failed solves in a
# row; slack_max_mm: how far the plan leaves its corridors at most; x, y: the ball
# position the solve started from [m].
SOLVE_COLUMNS = ('t', 'solve_ms', 'solver_ok', 'mode', 'n_fail', 'slack_max_mm', 'x', 'y')


class MpcNode(PidNode):
    NODE_NAME = 'maze_mpc_controller'
    CONTROLLER = MpcPathController
    CONFIG = 'config/mpc.yaml'

    def __init__(self):
        super().__init__()
        self._last_mode = None
        self._last_logged = None
        self._solve_file, self._solve_csv, self._n_logged = None, None, 0
        self._open_solve_log(self.get_parameter_or('solve_log_dir', None))
        self.create_timer(1.0, self.log_solve_time)

    def _open_solve_log(self, param):
        """Start <solve_log_dir>/mpc_solve_<date>_<time>.csv; '' or unset = no log.
        A directory that cannot be written is a warning, not a reason to stop."""
        folder = '' if param is None or param.value is None else str(param.value)
        if not folder:
            return
        path = os.path.join(os.path.expanduser(folder),
                            time.strftime('mpc_solve_%Y%m%d_%H%M%S.csv'))
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self._solve_file = open(path, 'w', newline='')
        except OSError as e:
            self.get_logger().warn(f'no solve log: {e}')
            return
        self._solve_csv = csv.writer(self._solve_file)
        self._solve_csv.writerow(SOLVE_COLUMNS)
        self.get_logger().info(f'solve log: {path}')

    def _log_solve(self, t):
        """One row for the solve of this update, if it made one."""
        law = self.ctrl.law
        if self._solve_csv is None or law.n_solves == self._n_logged:
            return
        self._n_logged = law.n_solves
        t_solve, ok, slack = law.last_solve
        pos = self.ctrl.pos
        x, y = (float('nan'),) * 2 if pos is None else (float(pos[0]), float(pos[1]))
        self._solve_csv.writerow([f'{t:.6f}', f'{1000 * t_solve:.3f}', int(ok), law.mode,
                                  law.n_fail, f'{1000 * slack:.3f}', f'{x:.5f}', f'{y:.5f}'])

    def publish_tilt(self, t):
        super().publish_tilt(t)
        self._log_solve(t)

    def destroy_node(self):
        if self._solve_file is not None:
            self._solve_file.close()
            self._solve_file = self._solve_csv = None
        super().destroy_node()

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

    def log_solve_time(self):
        t = self.ctrl.law.solve_times
        if t and (len(t), t[-1]) != self._last_logged:   # only after new solves
            self._last_logged = (len(t), t[-1])
            if self._solve_file is not None:
                self._solve_file.flush()
            self.get_logger().info(f'solve time: median {1000 * np.median(t):.1f} ms, '
                                    f'max {1000 * max(t):.1f} ms (last {len(t)})')


def main(args=None):
    run(MpcNode, args)


if __name__ == '__main__':
    main()
