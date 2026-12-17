import sys, glob, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.signal import welch
sys.path.insert(0, "src/maze_bringup"); from maze_bringup import probe_metrics as pm
B = [(2,3),(3,4),(4,5),(5,6),(6,7),(7,8),(8,10),(10,12)]
def series(run, bag):
    st = np.genfromtxt(f"{run}/states.csv", delimiter=",", names=True); a, z = st["stamp"][0], st["stamp"][-1]
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr","cdr"))
    ty = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}; ts = lambda m: m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    out = {"aruco": [], "state": [], "cmd": [], "aruco_y": []}; R0 = None
    while r.has_next():
        n, d, _ = r.read_next()
        if n == "/perception/board_pose":
            m = deserialize_message(d, ty[n]); q = m.pose.orientation; R = pm.quat_to_matrix(q.x,q.y,q.z,q.w); R0 = R if R0 is None else R0
            tx, tyy = pm.tilt_from_rotation(R0, R); out["aruco"].append((ts(m), tx)); out["aruco_y"].append((ts(m), tyy))
        elif n in ("/board/tilt_state", "/board/tilt_cmd"):
            m = deserialize_message(d, ty[n]); out["state" if "state" in n else "cmd"].append((ts(m), m.tilt_x))
    res = {}
    for k, v in out.items():
        v = np.array(v); v = v[(v[:,0] >= a) & (v[:,0] <= z)]
        tt = np.arange(v[0,0], v[-1,0], 1/60); y = np.interp(tt, v[:,0], v[:,1])
        f, p = welch(y - y.mean(), fs=60, nperseg=256); df = f[1]-f[0]
        res[k] = [np.degrees(np.sqrt(p[(f>=lo)&(f<hi)].sum()*df)) for lo, hi in B]
    return res
print("RMS per band (deg):        ", "  ".join(f"{lo}-{hi}" for lo, hi in B))
for tag in sys.argv[1:] or ("notchoff", "notchon", "notch2"):
    for run in sorted(glob.glob(f"runs/robot_20261216/pid_{tag}/2026*")):
        n = run[-1]; bag = [g for g in glob.glob(f"bags/20261216/pid_{tag}/L1_run{n}_*") if not g.endswith(".mp4")][0]; r = series(run, bag)
        s = __import__("yaml").safe_load(open(f"{run}/summary.yaml"))
        print(f"{tag:8} run{n}  {s['end']} {s['time_to_goal_s']:.1f} s, walls {s['wall_hits']}")
        for k in ("aruco", "state", "cmd"):
            print(f"{'':14}{k:5} x " + " ".join(f"{x:6.3f}" for x in r[k]))
        print(f"{'':14}aruco y 6-12 {r['aruco_y'][-1]:.3f}")
