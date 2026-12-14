#!/usr/bin/env python3
"""A stand-in controller manager for replaying a bag into tilt_control (replay_tilt_control.sh).

Serves /controller_manager/list_controllers and /controller_manager/switch_controller (every switch
succeeds) and publishes /speed_scaling_state_broadcaster/speed_scaling = 100.0 at 50 Hz, so a real
tilt_control reaches "running" without the arm. Nothing moves: the joint states come from the bag.
"""
import rclpy
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from std_msgs.msg import Float64


class FakeControllerManager(Node):
    def __init__(self):
        super().__init__("fake_controller_manager")
        self.states = {"scaled_joint_trajectory_controller": "active", "forward_velocity_controller": "inactive",
                       "forward_position_controller": "inactive", "freedrive_mode_controller": "inactive"}
        self.create_service(ListControllers, "/controller_manager/list_controllers", self.on_list)
        self.create_service(SwitchController, "/controller_manager/switch_controller", self.on_switch)
        self.pub = self.create_publisher(Float64, "/speed_scaling_state_broadcaster/speed_scaling", 10)
        self.create_timer(0.02, lambda: self.pub.publish(Float64(data=100.0)))

    def on_list(self, _req, res):
        res.controller = [ControllerState(name=n, state=s) for n, s in self.states.items()]
        return res

    def on_switch(self, req, res):
        for n in req.deactivate_controllers:
            self.states[n] = "inactive"
        for n in req.activate_controllers:
            self.states[n] = "active"
        self.get_logger().info(f"switch: on {list(req.activate_controllers)}, off {list(req.deactivate_controllers)}")
        res.ok = True
        return res


def main():
    rclpy.init()
    rclpy.spin(FakeControllerManager())


if __name__ == "__main__":
    main()
