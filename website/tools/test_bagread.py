import os
import sqlite3
import struct

import numpy as np
import pytest

import bagread

BAG_DIR = os.path.expanduser("~/Downloads/20261209")
PID_L2_1 = os.path.join(BAG_DIR, "pid_record/L2_run1_20261209_170741/L2_run1_20261209_170741_0.db3")


class Cdr:
    """Little-endian CDR writer for test messages (alignment relative to the end of the 4-byte header)."""

    def __init__(self):
        self.b = bytearray()

    def _align(self, n):
        while len(self.b) % n:
            self.b.append(0)

    def u32(self, v):
        self._align(4)
        self.b += struct.pack("<I", v)

    def i32(self, v):
        self._align(4)
        self.b += struct.pack("<i", v)

    def f64(self, v):
        self._align(8)
        self.b += struct.pack("<d", v)

    def string(self, s):
        raw = s.encode() + b"\0"
        self.u32(len(raw))
        self.b += raw

    def header(self, sec, nsec, frame):
        self.i32(sec)
        self.u32(nsec)
        self.string(frame)

    def bytes(self):
        return b"\x00\x01\x00\x00" + bytes(self.b)


def make_bag(path, rows):
    con = sqlite3.connect(path)
    con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
    con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
    con.execute("INSERT INTO topics VALUES(1,'/a','x','cdr','')")
    for i, (ts, data) in enumerate(rows):
        con.execute("INSERT INTO messages VALUES(?,?,?,?)", (i + 1, 1, ts, data))
    con.commit()
    con.close()


def test_read_topic_orders_by_time(tmp_path):
    p = str(tmp_path / "b.db3")
    make_bag(p, [(20, b"second"), (10, b"first")])
    assert bagread.read_topic(p, "/a") == [(10, b"first"), (20, b"second")]


def test_parse_compressed_image_roundtrip():
    w = Cdr()
    w.header(12, 500000000, "cam")
    w.string("jpeg")
    data = b"\xff\xd8xyz"
    w.u32(len(data))
    w.b += data
    assert bagread.parse_compressed_image(w.bytes()) == (12.5, data)


def test_parse_pose_stamped():
    w = Cdr()
    w.header(3, 250000000, "camera")
    for v in (0.1, 0.2, 0.9, 0.0, 0.0, 0.0, 1.0):
        w.f64(v)
    t, xyz, q = bagread.parse_pose_stamped(w.bytes())
    assert t == 3.25
    assert np.allclose(xyz, [0.1, 0.2, 0.9])
    assert np.allclose(q, [0, 0, 0, 1])


def test_parse_path_two_poses():
    w = Cdr()
    w.header(1, 0, "board")
    w.u32(2)
    for x, y in ((0.1, 0.2), (0.3, 0.4)):
        w.header(1, 0, "board")
        for v in (x, y, 0.0, 0.0, 0.0, 0.0, 1.0):
            w.f64(v)
    assert np.allclose(bagread.parse_path(w.bytes()), [[0.1, 0.2], [0.3, 0.4]])


def test_parse_camera_info():
    w = Cdr()
    w.header(1, 0, "camera")
    w.u32(720)
    w.u32(1280)
    w.string("plumb_bob")
    w.u32(5)
    for v in (0.1, -0.2, 0.0, 0.0, 0.05):
        w.f64(v)
    for v in (1000, 0, 640, 0, 1000, 360, 0, 0, 1):
        w.f64(v)
    width, height, K, D = bagread.parse_camera_info(w.bytes())
    assert (width, height) == (1280, 720)
    assert np.allclose(K, [[1000, 0, 640], [0, 1000, 360], [0, 0, 1]])
    assert np.allclose(D, [0.1, -0.2, 0, 0, 0.05])


@pytest.mark.skipif(not os.path.exists(PID_L2_1), reason="12/09 bags not on this machine")
def test_real_bag_counts():
    assert len(bagread.read_topic(PID_L2_1, "/camera/image_raw/compressed")) == 1035
