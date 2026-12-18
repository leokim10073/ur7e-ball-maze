"""Read rosbag2 .db3 files and decode the few CDR messages the website needs, without ROS."""
import sqlite3
import struct

import numpy as np


def read_topic(db3_path, topic):
    """All messages on `topic` as (receive time ns, CDR bytes), in time order."""
    con = sqlite3.connect(f"file:{db3_path}?mode=ro", uri=True)
    try:
        rows = con.execute(
            "SELECT m.timestamp, m.data FROM messages m JOIN topics t ON m.topic_id = t.id "
            "WHERE t.name = ? ORDER BY m.timestamp",
            (topic,),
        ).fetchall()
    finally:
        con.close()
    return [(int(ts), bytes(data)) for ts, data in rows]


class _Reader:
    def __init__(self, cdr):
        self.b = memoryview(cdr)[4:]  # skip the encapsulation header; alignment counts from here
        self.o = 0

    def _align(self, n):
        self.o += (-self.o) % n

    def _unpack(self, fmt, size):
        self._align(size)
        v = struct.unpack_from("<" + fmt, self.b, self.o)[0]
        self.o += size
        return v

    def u32(self):
        return self._unpack("I", 4)

    def i32(self):
        return self._unpack("i", 4)

    def f64(self):
        return self._unpack("d", 8)

    def f64s(self, n):
        return np.array([self.f64() for _ in range(n)])

    def string(self):
        n = self.u32()
        s = bytes(self.b[self.o:self.o + n - 1]).decode()
        self.o += n
        return s

    def octets(self):
        n = self.u32()
        out = bytes(self.b[self.o:self.o + n])
        self.o += n
        return out

    def header(self):
        sec = self.i32()
        nsec = self.u32()
        self.string()
        return sec + nsec * 1e-9


def parse_compressed_image(cdr):
    """sensor_msgs/CompressedImage -> (stamp s, image bytes)."""
    r = _Reader(cdr)
    t = r.header()
    r.string()  # format
    return t, r.octets()


def _pose(r):
    return r.f64s(3), r.f64s(4)


def parse_pose_stamped(cdr):
    """geometry_msgs/PoseStamped -> (stamp s, xyz (3,), quaternion xyzw (4,))."""
    r = _Reader(cdr)
    t = r.header()
    xyz, q = _pose(r)
    return t, xyz, q


def parse_path(cdr):
    """nav_msgs/Path -> N x 2 array of xy (m)."""
    r = _Reader(cdr)
    r.header()
    pts = []
    for _ in range(r.u32()):
        r.header()
        xyz, _ = _pose(r)
        pts.append(xyz[:2])
    return np.array(pts).reshape(-1, 2)


def parse_camera_info(cdr):
    """sensor_msgs/CameraInfo -> (width, height, K 3x3, D)."""
    r = _Reader(cdr)
    r.header()
    height = r.u32()
    width = r.u32()
    r.string()  # distortion model
    D = r.f64s(r.u32())
    K = r.f64s(9).reshape(3, 3)
    return width, height, K, D
