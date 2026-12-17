import sys, glob, numpy as np, cv2, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
sys.path.insert(0, "src/maze_bringup/scripts"); import vibration_sweep as v
bag = sys.argv[1]; O = "runs/robot_20261216/vibration_rerun/"
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr","cdr"))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
P, I = [], []
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec*1e-9
while r.has_next():
    n, d, t = r.read_next()
    if n == "/perception/board_pose": P.append(deserialize_message(d, types[n]))
    elif n == "/camera/image_raw/compressed": I.append(deserialize_message(d, types[n]))
def R_of(q):
    x,y,z,w = q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
tp = np.array([st(m) for m in P]); pos = np.array([[m.pose.position.x,m.pose.position.y,m.pose.position.z] for m in P])
Rs = np.array([R_of(m.pose.orientation) for m in P]); R0 = Rs[:200].mean(0); U,_,Vt = np.linalg.svd(R0); R0 = U@Vt
rot = np.array([cv2.Rodrigues(R0.T @ R)[0].ravel() for R in Rs])   # small rotation in the board frame
pb = (pos - pos[:200].mean(0)) @ R0                                 # translation in board axes
# ArUco marker centroids from the images
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50); det = cv2.aruco.ArucoDetector(dic, cv2.aruco.DetectorParameters())
ti = np.array([st(m) for m in I]); cen = {}
for k, m in enumerate(I):
    g = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_GRAYSCALE)
    c, ids, _ = det.detectMarkers(g)
    if ids is None: continue
    for cc, i in zip(c, ids.ravel()):
        cen.setdefault(int(i), []).append((ti[k], *cc.reshape(4,2).mean(0)))
cen = {i: np.array(a) for i, a in cen.items() if len(a) > 0.8*len(I)}
for line in open(O+"sweep_index.txt"):
    ax, f, amp, run = line.split(); f = float(f); d = run
    c = v.load(d, "cmd"); t0 = v.t_start(c, "x")
    m = (tp-t0 >= 2) & (tp-t0 <= 4.9); tt = tp[m]-t0
    A = lambda y: v.fit_sine(tt, y[m], f)
    rx, ry, rz = [A(rot[:,k]) for k in range(3)]; px, py, pz = [A(pb[:,k]) for k in range(3)]
    ref = rx[1]
    ph = lambda a: (np.degrees(a[1]-ref)+180)%360-180
    print(f"x {f:4.1f} Hz | rot board x {np.degrees(rx[0]):.3f} deg  y {np.degrees(ry[0]):.3f} (ph {ph(ry):+.0f})  z {np.degrees(rz[0]):.3f} (ph {ph(rz):+.0f}) | "
          f"trans board x {px[0]*1e3:.3f} mm (ph {ph(px):+.0f})  y {py[0]*1e3:.3f} mm (ph {ph(py):+.0f})  z {pz[0]*1e3:.3f} mm (ph {ph(pz):+.0f})")
    for i, a in sorted(cen.items()):
        mm = (a[:,0]-t0 >= 2) & (a[:,0]-t0 <= 4.9); t2 = a[mm,0]-t0
        fu, fv = v.fit_sine(t2, a[mm,1], f), v.fit_sine(t2, a[mm,2], f)
        print(f"     marker {i} at ({a[mm,1].mean():5.0f},{a[mm,2].mean():4.0f}) px: du {fu[0]:.2f} px (ph {np.degrees(fu[1]-ref):+5.0f})  dv {fv[0]:.2f} px (ph {np.degrees(fv[1]-ref):+5.0f})")
