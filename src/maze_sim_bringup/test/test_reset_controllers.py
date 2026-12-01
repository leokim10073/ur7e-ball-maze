"""/sim/reset puts the arm back at initial_joints whichever arm controller is active, and leaves
that controller active (#44)."""

import unittest

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from std_srvs.srv import Trigger

from sim_helpers import (
    UR_JOINTS, controller_states, default_config, sim_launch_description, spin_until, stamp, switch, wait_for_startup,
)

TRAJ = "scaled_joint_trajectory_controller"
VEL = "forward_velocity_controller"
POS = "forward_position_controller"
ARM = {TRAJ, VEL, POS}
TILT = np.deg2rad(2.0)  # on wrist_3, the joint that tilts the board in tilt_control
# At /sim/reset_done every controller has the arm within 2e-4 rad of initial_joints; test at the
# atol test_sim_tools uses. Holding, the velocity loop's integrator starts from zero at the switch
# and the arm sags under the board (~0.008 rad on wrist_1, nothing compensates the payload): the
# issue's 0.01 rad there.
TOL = 2e-3  # rad
HOLD_TOL = {TRAJ: TOL, POS: TOL, VEL: 0.01}


@pytest.mark.launch_test
def generate_test_description():
    return sim_launch_description()


class TestResetControllers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("maze_sim_reset_controllers_test")
        cls.cfg = default_config()
        cls.states, cls.done = [], []
        cls.node.create_subscription(JointState, "/joint_states", cls.states.append, 1000)
        cls.node.create_subscription(Empty, "/sim/reset_done", cls.done.append, 10)  # volatile: new resets only
        cls.vel_pub = cls.node.create_publisher(Float64MultiArray, f"/{VEL}/commands", 10)
        cls.pos_pub = cls.node.create_publisher(Float64MultiArray, f"/{POS}/commands", 10)
        wait_for_startup(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    # helpers -------------------------------------------------------------------------------

    def use(self, controller):
        active = {k for k, v in controller_states(self.node).items() if v == "active"} & ARM
        if active != {controller}:
            self.assertTrue(switch(self.node, [controller], sorted(active - {controller})), controller)

    def q(self):
        spin_until(self.node, lambda: self.states, 5.0)
        m = self.states[-1]
        return np.array([m.position[m.name.index(j)] for j in UR_JOINTS])

    def wait_sim(self, seconds):
        spin_until(self.node, lambda: self.states, 5.0)
        t0 = stamp(self.states[-1])
        spin_until(self.node, lambda: stamp(self.states[-1]) - t0 >= seconds, 10.0 * seconds + 10.0)

    def reset(self):
        client = self.node.create_client(Trigger, "/sim/reset")
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        n = len(self.done)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=30.0)
        self.assertTrue(future.result().success, future.result().message)
        self.assertTrue(spin_until(self.node, lambda: len(self.done) > n, 5.0), "no /sim/reset_done")
        self.node.destroy_client(client)

    def tilt(self):
        """Move the arm TILT away from initial_joints with the position controller."""
        self.use(POS)
        target = np.array(self.cfg.robot.initial_joints)
        target[UR_JOINTS.index("wrist_3_joint")] += TILT
        self.pos_pub.publish(Float64MultiArray(data=list(target)))
        self.wait_sim(2.0)
        self.assertLess(np.max(np.abs(self.q() - target)), TOL, "tilt not reached")

    def check_reset(self, controller):
        self.reset()
        q0 = np.array(self.cfg.robot.initial_joints)
        err = np.abs(self.q() - q0)
        self.assertLess(err.max(), TOL, f"at /sim/reset_done with {controller}: {err.round(4)}")
        active = {k for k, v in controller_states(self.node).items() if v == "active"} & ARM
        self.assertEqual(active, {controller})
        if controller == VEL:
            self.vel_pub.publish(Float64MultiArray(data=[0.0] * 6))
        self.wait_sim(2.0)  # the controller left active must keep the arm there
        err = np.abs(self.q() - q0)
        self.assertLess(err.max(), HOLD_TOL[controller], f"2 s after reset with {controller}: {err.round(4)}")

    # tests ---------------------------------------------------------------------------------

    def test_1_velocity_controller(self):
        self.tilt()
        self.use(VEL)
        self.vel_pub.publish(Float64MultiArray(data=[0.0] * 6))
        self.wait_sim(0.5)
        self.check_reset(VEL)

    def test_2_position_controller(self):
        self.tilt()
        self.check_reset(POS)

    def test_3_trajectory_controller(self):
        self.tilt()
        self.use(TRAJ)
        self.wait_sim(0.5)
        self.check_reset(TRAJ)
