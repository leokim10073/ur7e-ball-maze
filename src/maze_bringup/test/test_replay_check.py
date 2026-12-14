"""replay_check: a replayed tilt_control's velocity commands vs the measured joint velocities."""
import math

import pytest

rosbag2_py = pytest.importorskip("rosbag2_py")
from rclpy.serialization import serialize_message  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402
from maze_interfaces.msg import BoardTilt  # noqa: E402

from maze_bringup.replay_check import replay_check  # noqa: E402

T0 = 1_800_000_000 * 10**9
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]


def _qd(t):
    return [0.1 * math.sin(2 * math.pi * 2 * t), 0.05 * math.sin(2 * math.pi * 1.3 * t), 0, 0, 0, 0]


def _bag(path, topic, typ, make, shift=0.0, seconds=3.0, lead=0.0, cmd_at=None):
    """500 Hz of topic; the bag starts `lead` s before the signal's t = 0; one /board/tilt_cmd at t = cmd_at."""
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    w.create_topic(rosbag2_py.TopicMetadata(name=topic, type=typ, serialization_format="cdr"))
    if cmd_at is not None:
        w.create_topic(rosbag2_py.TopicMetadata(name="/board/tilt_cmd", type="maze_interfaces/msg/BoardTilt",
                                                serialization_format="cdr"))
        w.write("/board/tilt_cmd", serialize_message(BoardTilt()), T0 + int((lead + cmd_at) * 1e9))
    for i in range(int((seconds + lead) * 500)):
        ns = T0 + i * 2_000_000
        w.write(topic, serialize_message(make(ns, i / 500 - lead - shift)), ns)
    del w
    return path


def _js(ns, t):
    m = JointState(name=JOINTS, position=[0.0] * 6, velocity=_qd(t))
    m.header.stamp = Time(sec=ns // 10**9, nanosec=ns % 10**9)
    return m


def _cmd(ns, t):
    return Float64MultiArray(data=_qd(t))


def test_replay_check_finds_a_5ms_lag(tmp_path):
    # measured joint velocity follows the command 5 ms later
    orig = _bag(tmp_path / "orig", "/joint_states", "sensor_msgs/msg/JointState", _js, shift=0.005)
    rep = _bag(tmp_path / "rep", "/forward_velocity_controller/commands", "std_msgs/msg/Float64MultiArray", _cmd)
    r = replay_check(orig, rep)
    assert abs(r["lag_ms"] - 5) < 2.5
    assert r["corr"][0] > 0.99 and r["corr"][1] > 0.99


def test_replay_check_without_commands_raises(tmp_path):
    orig = _bag(tmp_path / "orig", "/joint_states", "sensor_msgs/msg/JointState", _js)
    with pytest.raises(ValueError):
        replay_check(orig, orig)


def test_replay_check_aligns_on_the_first_tilt_cmd(tmp_path):
    # the replay bag starts 2 s earlier (the preroll); both have the same first tilt_cmd at t = 0.5 s
    orig = _bag(tmp_path / "orig", "/joint_states", "sensor_msgs/msg/JointState", _js, shift=0.005, cmd_at=0.5)
    rep = _bag(tmp_path / "rep", "/forward_velocity_controller/commands", "std_msgs/msg/Float64MultiArray", _cmd,
               lead=2.0, cmd_at=0.5)
    r = replay_check(orig, rep)
    assert abs(r["lag_ms"] - 5) < 2.5
    assert r["corr"][0] > 0.99
