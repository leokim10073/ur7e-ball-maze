"""Pull the route and the full-rate tilt command out of the stage 5 bags.

Reads each bag once and writes small CSVs, so later steps need no bags.

    python3 compare_extract.py <bag_root> <data_root> <out_dir>

Output:
    <out_dir>/routes/<level>.csv           x,y   (first /maze/path of PID run 1)
    <out_dir>/tilt_cmd/<ctrl>_<level>_<n>.csv   t,tilt_x,tilt_y
"""
import csv
import math
import os
import re
import sys
from datetime import datetime

MAX_GAP_S = 90.0
SKIP_ARC_M = 0.020
BAG_RE = re.compile(r"^(L\d)_run(\d+)_(\d{8}_\d{6})$")
RUN_RE = re.compile(r"^(\d{8}_\d{6})_robot_(\w+?)_record_(L\d)_(\d+)$")
STAMP = "%Y%m%d_%H%M%S"


def _stamp(s):
    return datetime.strptime(s, STAMP)


def _ctrl_dirs(root):
    for d in sorted(os.listdir(root)):
        if d.endswith("_record") and os.path.isdir(os.path.join(root, d)):
            yield d[: -len("_record")], os.path.join(root, d)


def match_runs(bag_root, data_root):
    """Pair each bag with its run_report folder. Raises ValueError on a miss."""
    bags = {}
    for ctrl, d in _ctrl_dirs(bag_root):
        for name in sorted(os.listdir(d)):
            m = BAG_RE.match(name)
            if m and os.path.isdir(os.path.join(d, name)):
                key = (ctrl, m.group(1), int(m.group(2)))
                bags[key] = (os.path.join(d, name), _stamp(m.group(3)))
    runs = {}
    for ctrl, d in _ctrl_dirs(data_root):
        for name in sorted(os.listdir(d)):
            m = RUN_RE.match(name)
            if m and m.group(2) == ctrl:
                key = (ctrl, m.group(3), int(m.group(4)))
                runs[key] = (os.path.join(d, name), _stamp(m.group(1)))
    out = []
    for key in sorted(bags):
        label = "%s %s %d" % key
        if key not in runs:
            raise ValueError("no run folder for bag %s" % label)
        gap = (runs[key][1] - bags[key][1]).total_seconds()
        if not 0 <= gap <= MAX_GAP_S:
            raise ValueError(
                "run folder for %s is %.0f s after the bag (want 0-%d s)"
                % (label, gap, MAX_GAP_S))
        out.append({"ctrl": key[0], "level": key[1], "n": key[2],
                    "bag": bags[key][0], "run": runs[key][0]})
    for key in sorted(runs):
        if key not in bags:
            raise ValueError("no bag for run folder %s %s %d" % key)
    return out


def read_bag(bag_dir):
    """Return (tilt rows [(t, tilt_x, tilt_y)], first path [(x, y)] or None)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {"/board/tilt_cmd", "/maze/path"}
    classes = {n: get_message(types[n]) for n in wanted if n in types}
    tilt, path = [], None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in classes:
            continue
        msg = deserialize_message(data, classes[topic])
        if topic == "/board/tilt_cmd":
            tilt.append((t_ns * 1e-9, msg.tilt_x, msg.tilt_y))
        elif path is None:
            path = [(p.pose.position.x, p.pose.position.y)
                    for p in msg.poses]
    return tilt, path


def write_csv(path, header, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def read_route(path):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [(float(x), float(y)) for x, y in r]


def _seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, (
        (p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)


def route_gap(path, route, skip=SKIP_ARC_M):
    """Largest distance from path points to the route polyline, in metres.

    Points within `skip` of arc length from the path start are ignored:
    the path starts at the ball, which starts a few mm off each run.
    """
    gap, arc = 0.0, 0.0
    for i, p in enumerate(path):
        if i:
            arc += math.hypot(p[0] - path[i - 1][0], p[1] - path[i - 1][1])
        if arc <= skip:
            continue
        gap = max(gap, min(_seg_dist(p, route[j], route[j + 1])
                           for j in range(len(route) - 1)))
    return gap


def start_offset(path, route):
    return math.hypot(path[0][0] - route[0][0], path[0][1] - route[0][1])


def main(bag_root, data_root, out_dir):
    runs = match_runs(bag_root, data_root)
    reads = {}
    for r in runs:
        reads[(r["ctrl"], r["level"], r["n"])] = read_bag(r["bag"])
    for level in sorted({r["level"] for r in runs}):
        path = reads[("pid", level, 1)][1]
        if not path:
            raise ValueError("no /maze/path in pid %s 1" % level)
        write_csv(os.path.join(out_dir, "routes", level + ".csv"),
                  ["x", "y"], path)
    for r in runs:
        key = (r["ctrl"], r["level"], r["n"])
        tilt, path = reads[key]
        write_csv(os.path.join(out_dir, "tilt_cmd", "%s_%s_%d.csv" % key),
                  ["t", "tilt_x", "tilt_y"], tilt)
        dur = tilt[-1][0] - tilt[0][0] if len(tilt) > 1 else 0.0
        rate = (len(tilt) - 1) / dur if dur > 0 else 0.0
        if path:
            route = read_route(os.path.join(out_dir, "routes",
                                            r["level"] + ".csv"))
            gap = "%.2f mm (start offset %.1f mm)" % (
                1000 * route_gap(path, route),
                1000 * start_offset(path, route))
        else:
            gap = "no path"
        print("%s %s %d: %d msgs, %.1f Hz, route gap %s"
              % (r["ctrl"], r["level"], r["n"], len(tilt), rate, gap))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: compare_extract.py <bag_root> <data_root> <out_dir>")
    main(*sys.argv[1:])
