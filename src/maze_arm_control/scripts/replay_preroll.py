#!/usr/bin/env python3
"""replay_preroll.py <bag> [seconds]: publish the bag's first /joint_states at 500 Hz for a while before
`ros2 bag play`, so tilt_control passes its home check and is running before the bag's first tilt_cmd
(that comes as soon as 0.45 s into some 12-09 bags). Stamps count up to the bag's first stamp."""
import sys
import time

import rclpy
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState


def first_joint_state(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/joint_states"]))
    return deserialize_message(r.read_next()[1], JointState)


def main():
    bag, seconds = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
    msg = first_joint_state(bag)
    t_end = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    msg.velocity = [0.0] * len(msg.velocity)
    rclpy.init()
    node = rclpy.create_node("replay_preroll")
    pub = node.create_publisher(JointState, "/joint_states", 10)
    n = int(seconds * 500)
    start = time.monotonic()
    for i in range(n):
        t = t_end - (n - i) * 0.002
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 10**9
        pub.publish(msg)
        time.sleep(max(0.0, start + (i + 1) * 0.002 - time.monotonic()))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
