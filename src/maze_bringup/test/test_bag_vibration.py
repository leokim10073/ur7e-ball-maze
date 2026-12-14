"""bag_vibration: joint-rate spectra, camera vs FK tilt and command timing from a recorded bag."""
import math

import numpy as np
import pytest

rosbag2_py = pytest.importorskip("rosbag2_py")
from rclpy.serialization import serialize_message  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from maze_interfaces.msg import BoardTilt  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

from maze_bringup.bag_vibration import bag_metrics, read_bag  # noqa: E402

T0 = 1_800_000_000 * 10**9
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]


def _stamp(ns):
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def _write_bag(path, seconds=4.0, qd60=0.0, cam_wobble_hz=None, cam_delay=0.0):
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    for name, typ in (("/joint_states", "sensor_msgs/msg/JointState"), ("/board/tilt_cmd", "maze_interfaces/msg/BoardTilt"),
                      ("/board/tilt_state", "maze_interfaces/msg/BoardTilt")) + (
            (("/perception/board_pose", "geometry_msgs/msg/PoseStamped"),) if cam_wobble_hz is not None else ()):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format="cdr"))
    for i in range(int(seconds * 500)):
        ns = T0 + i * 2_000_000
        t = i / 500
        js = JointState(name=JOINTS, position=[0.0] * 6, velocity=[qd60 * math.sin(2 * math.pi * 60 * t)] + [0.0] * 5)
        js.header.stamp = _stamp(ns)
        w.write("/joint_states", serialize_message(js), ns)
        st = BoardTilt(tilt_x=0.02 * math.sin(2 * math.pi * (0.5 * t + (1.5 * t) ** 2 / 3)), tilt_y=0.0)
        st.header.stamp = _stamp(ns)
        w.write("/board/tilt_state", serialize_message(st), ns)
    for i in range(int(seconds * 60)):
        ns = T0 + 1_000_000_000 + round(i * 1e9 / 60)
        if ns > T0 + seconds * 1e9:
            break
        w.write("/board/tilt_cmd", serialize_message(BoardTilt(tilt_x=0.0, tilt_y=0.0)), ns)
    if cam_wobble_hz is not None:
        for i in range(int(seconds * 60)):
            ns = T0 + round(i * 1e9 / 60)
            t = i / 60
            ang = 0.02 * math.sin(2 * math.pi * (0.5 * (t - cam_delay) + (1.5 * (t - cam_delay)) ** 2 / 3)) + (math.radians(0.3) * math.sin(2 * math.pi * cam_wobble_hz * t)
                                                            if cam_wobble_hz else 0.0)
            p = PoseStamped()
            p.header.stamp = _stamp(ns)
            p.pose.orientation.x = math.sin(ang / 2)  # rotation about the camera x axis
            p.pose.orientation.w = math.cos(ang / 2)
            w.write("/perception/board_pose", serialize_message(p), ns)
    del w
    return path


def test_read_bag_shapes(tmp_path):
    d = read_bag(_write_bag(tmp_path / "b"), ["/joint_states", "/board/tilt_cmd"])
    assert d["/joint_states"]["qd"].shape == (2000, 6)
    assert len(d["/board/tilt_cmd"]["x"]) == len(d["/board/tilt_cmd"]["t"]) > 100


def test_bag_metrics_sees_60hz_line(tmp_path):
    assert bag_metrics(_write_bag(tmp_path / "b", qd60=0.01))["qd_line_60hz"] > 10


def test_bag_metrics_no_60hz_line_without_it(tmp_path):
    m = bag_metrics(_write_bag(tmp_path / "c", qd60=0.0))
    assert not (m["qd_line_60hz"] > 10)


def test_bag_metrics_without_board_pose(tmp_path):
    m = bag_metrics(_write_bag(tmp_path / "b"))
    assert math.isnan(m["cam_minus_fk_M_deg2"]) and math.isnan(m["cam_minus_fk_H_deg2"])


def test_bag_metrics_cam_wobble_shows_in_cam_minus_fk(tmp_path):
    wob = bag_metrics(_write_bag(tmp_path / "w", cam_wobble_hz=5.0))
    still = bag_metrics(_write_bag(tmp_path / "s", cam_wobble_hz=0.0))
    assert wob["cam_minus_fk_M_deg2"] > 100 * max(still["cam_minus_fk_M_deg2"], 1e-12)


def test_bag_metrics_cmd_timing(tmp_path):
    m = bag_metrics(_write_bag(tmp_path / "b"))
    assert m["cmd_dt_p99_ms"] == pytest.approx(16.7, abs=1.0)
    assert m["cmd_bursts"] == 0


def test_bag_metrics_cam_delay_is_not_a_wobble(tmp_path):
    # the camera pose stamped 30 ms late, no wobble: aligned, the residual stays near the no-delay case
    late = bag_metrics(_write_bag(tmp_path / "d", cam_wobble_hz=0.0, cam_delay=0.03))
    wob = bag_metrics(_write_bag(tmp_path / "w", cam_wobble_hz=5.0))
    assert late["cam_minus_fk_M_deg2"] < 0.01 * wob["cam_minus_fk_M_deg2"]
    assert late["cam_lag_ms"] == pytest.approx(30, abs=4)
