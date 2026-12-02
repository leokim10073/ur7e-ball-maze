"""The level launch argument picks the board, goal and ball start from sim.yaml's levels block."""

import os
import subprocess
import unittest

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from maze_sim_description.config import load_sim_config
from sim_helpers import pose_matrix, sim_launch_description, spin_until, stamp, wait_for_startup

DEFAULT = os.path.join(get_package_share_directory("maze_sim_description"), "config", "sim.yaml")


@pytest.mark.launch_test
def generate_test_description():
    return sim_launch_description(level="L2")


class TestLevel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("maze_level_test")
        wait_for_startup(cls.node)
        cls.ball, cls.board, cls.done = [], [], []
        cls.node.create_subscription(PoseStamped, "/sim/ball/pose", cls.ball.append, 100)
        cls.node.create_subscription(PoseStamped, "/sim/board/pose", cls.board.append, 100)
        cls.node.create_subscription(Empty, "/sim/reset_done", cls.done.append, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_l2_ball_spawns_at_l2_start(self):
        cfg = load_sim_config(DEFAULT, "L2")
        client = self.node.create_client(Trigger, "/sim/reset")
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        n = len(self.done)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=30.0)
        self.assertTrue(future.result().success, future.result().message)
        self.assertTrue(spin_until(self.node, lambda: len(self.done) > n, 5.0), "no /sim/reset_done")
        self.node.destroy_client(client)
        t = stamp(self.ball[-1]) if self.ball else 0.0
        spin_until(self.node, lambda: self.ball and stamp(self.ball[-1]) > t + 0.1, 5.0)
        # ball position in the board frame
        T = pose_matrix(self.board[-1].pose)
        p = self.ball[-1].pose.position
        x, y = (np.linalg.inv(T) @ [p.x, p.y, p.z, 1.0])[:2]
        np.testing.assert_allclose([x, y], cfg.ball.start, atol=2e-3)

    def test_unknown_level_stops_launch(self):
        proc = subprocess.run(
            ["ros2", "launch", "maze_sim_bringup", "sim.launch.py", "level:=L3", "viewer:=false", "camera:=false"],
            capture_output=True, text=True, timeout=60,
        )
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("level 'L3'", proc.stderr + proc.stdout)
        self.assertNotIn("mujoco_ros2_control", proc.stdout)  # nothing was started
