import sys, numpy as np
d, f, ax = sys.argv[1], float(sys.argv[2]), sys.argv[3]
def fit(name):
    a = np.genfromtxt(f"{d}/{name}.csv", delimiter=",", names=True)
    c = np.genfromtxt(f"{d}/cmd.csv", delimiter=",", names=True)
    t0 = c["t"][np.argmax(np.abs(c[f"tilt_{ax}"]) > 0)]
    m = (a["t"] > t0 + 1.2) & (a["t"] < t0 + 4.8)
    t, y = a["t"][m] - t0, a[f"tilt_{ax}"][m]
    A = np.column_stack([np.sin(2*np.pi*f*t), np.cos(2*np.pi*f*t), np.ones_like(t)])
    s, co, _ = np.linalg.lstsq(A, y, rcond=None)[0]
    res = y - A @ [s, co, _]
    return np.degrees(np.hypot(s, co)), np.degrees(np.arctan2(co, s)), np.degrees(res.std())
cA, cP, _ = fit("cmd"); sA, sP, sR = fit("tilt_state"); aA, aP, aR = fit("aruco")
wrap = lambda p: (p + 180) % 360 - 180
print(f"{ax} {f:4.1f} Hz | cmd {cA:.3f} deg | state {sA:.3f} ({sA/cA:.2f}x, {wrap(sP-cP):+6.1f} deg, resid {sR:.3f}) | aruco {aA:.3f} ({aA/cA:.2f}x, {wrap(aP-cP):+6.1f} deg, resid {aR:.3f})")
