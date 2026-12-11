#!/usr/bin/env python3
"""Bag -> npz with the signals the vibration analysis needs. Usage: extract_bag.py BAG_DIR OUT.npz"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

UR = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
WANT = ["/joint_states", "/board/tilt_cmd", "/board/tilt_state", "/perception/board_pose", "/ball/state"]


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def main(bag, out):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in WANT}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    d = {k: [] for k in ["js", "cmd", "st", "bp", "ball"]}
    while r.has_next():
        topic, raw, t_ns = r.read_next()
        m = deserialize_message(raw, types[topic])
        tb = t_ns * 1e-9
        if topic == "/joint_states":
            idx = [m.name.index(n) for n in UR]
            eff = [m.effort[i] for i in idx] if len(m.effort) else [np.nan] * 6
            d["js"].append([tb, stamp(m.header)] + [m.position[i] for i in idx] + [m.velocity[i] for i in idx] + eff)
        elif topic == "/board/tilt_cmd":
            d["cmd"].append([tb, stamp(m.header), m.tilt_x, m.tilt_y])
        elif topic == "/board/tilt_state":
            d["st"].append([tb, stamp(m.header), m.tilt_x, m.tilt_y])
        elif topic == "/perception/board_pose":
            p, q = m.pose.position, m.pose.orientation
            d["bp"].append([tb, stamp(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        elif topic == "/ball/state":
            d["ball"].append([tb, stamp(m.header), m.x, m.y, m.vx, m.vy, float(m.tracking_ok)])
    np.savez(out, **{k: np.array(v, dtype=float) for k, v in d.items()})
    print(out, {k: len(v) for k, v in d.items()})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
