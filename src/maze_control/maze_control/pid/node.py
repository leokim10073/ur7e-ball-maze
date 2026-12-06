"""ROS 2 wrapper around PidPathController. All logic lives in the core modules;
all parameters come from config/pid.yaml (passed in by the launch file)."""

import numpy as np
import rclpy
from maze_interfaces.msg import BallState, BoardTilt
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from ..common.config import unflatten
from .controller import PidPathController

# QoS from docs/interfaces.md.
# Contract 2: /ball/state is best effort, keep last 1. A reliable subscriber
# would be incompatible with it and receive nothing.
STATE_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                       reliability=ReliabilityPolicy.BEST_EFFORT)
# Contract 3: the route is latched, so a restarted controller gets the current path.
PATH_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Contract 4a: /board/tilt_cmd is reliable, keep last 1.
TILT_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE)


class PidNode(Node):
    """Path-following ball controller node. Other controllers (lqr/node.py)
    reuse it with their own node name, controller class and config file."""

    NODE_NAME = 'maze_pid_controller'
    CONTROLLER = PidPathController
    CONFIG = 'config/pid.yaml'
    # With publish_on_state, the timer publishes once the last state's command
    # is this many timer periods old (25 ms at 60 Hz): a 60 fps camera's states
    # never meet it, and between slower states it fills in at its own rate.
    TIMER_AFTER_PERIODS = 1.5

    def __init__(self):
        super().__init__(self.NODE_NAME,
                         automatically_declare_parameters_from_overrides=True)
        flat = {name: p.value for name, p in
                self.get_parameters_by_prefix('').items()}
        params = unflatten(flat)
        try:
            self.ctrl = self.CONTROLLER.from_params(params)
        except KeyError as e:
            raise RuntimeError(f'missing parameter {e}; launch with {self.CONFIG}')
        topics = params['topics']
        self.frame_id = params['frame_id']

        self.create_subscription(BallState, topics['state'], self.on_state,
                                 STATE_QOS)
        self._subscribe_path(topics)
        self.pub = self.create_publisher(BoardTilt, topics['tilt_cmd'], TILT_QOS)
        # publish_on_state (pid.yaml): each ball state is turned into a tilt
        # command when it arrives, not at the next timer tick, which took 0-17 ms
        # (8 ms mean) and, two unsynchronized 60 Hz clocks, now and then used a
        # state twice and skipped the next. The timer still publishes once 1.5
        # periods passed since the last state's command: between the states of a
        # slower camera (as before), and when states stop, so the status still goes to
        # timeout (board level) and stopped. LQR and MPC are designed for a
        # fixed period (dt = 1/rate_hz) and keep the timer.
        self.publish_on_state = bool(params.get('publish_on_state', False))
        period = 1.0 / params['rate_hz']
        self.timer_after = self.TIMER_AFTER_PERIODS * period
        if self.publish_on_state:
            # a state can come up to timer_after + one tick after the last update
            self.ctrl.max_dt = max(self.ctrl.max_dt, self.timer_after + period)
        self._last_state_publish = None
        self.create_timer(period, self.on_timer)
        self._last_status = None

    def _subscribe_path(self, topics):
        """The path input; controllers that read the full route override it."""
        self.create_subscription(Path, topics['path'], self.on_path, PATH_QOS)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        # tracking_ok = false: x, y are only the filter's prediction. Such a
        # state does not feed the watchdog, so after state_timeout (0.2 s,
        # contract 2) without a real detection the board goes level, and
        # after abort_timeout (2 s) the run stops.
        if not msg.tracking_ok:
            return
        # With use_sim_time the clock reads 0 until the first /clock. A state
        # stamped 0 would look 2 s old as soon as sim time arrives, and the
        # watchdog would stop the run before it starts (only a new path would
        # restart it). Wait for the clock.
        if self.now_s() <= 0.0:
            return
        # Receive time drives the watchdog, so camera/robot clock offsets
        # cannot hide a stalled estimator.
        t = self.now_s()
        self.ctrl.on_state(t, (msg.x, msg.y), (msg.vx, msg.vy))
        if self.publish_on_state and self.context.ok():
            self.publish_tilt(t)
            self._last_state_publish = t

    def on_path(self, msg):
        pts = np.array([(ps.pose.position.x, ps.pose.position.y)
                        for ps in msg.poses])
        if self.ctrl.on_path(pts):
            self.get_logger().info(f'new path: {len(pts)} points, '
                                   f'{self.ctrl.tracker.length:.3f} m')

    def on_timer(self):
        # A timer can still fire while Ctrl-C shuts the context down; publishing
        # then raises RCLError (publisher's context is invalid).
        if not self.context.ok():
            return
        t = self.now_s()
        if t <= 0.0:              # use_sim_time, no /clock yet (see on_state)
            return
        if self.publish_on_state and self._last_state_publish is not None \
                and t - self._last_state_publish < self.timer_after:
            return                # a state was just published: not again
        self.publish_tilt(t)

    def publish_tilt(self, t):
        """One controller update at time t (s), published as tilt_cmd."""
        tilt = self.ctrl.update(t)
        out = BoardTilt()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.tilt_x, out.tilt_y = float(tilt[0]), float(tilt[1])
        self.pub.publish(out)
        if self.ctrl.status != self._last_status:
            self.get_logger().info(f'status: {self.ctrl.status}')
            self._last_status = self.ctrl.status


def run(node_cls, args=None):
    rclpy.init(args=args)
    node = node_cls()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    run(PidNode, args)


if __name__ == '__main__':
    main()
