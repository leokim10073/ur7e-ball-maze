import sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
img = plt.imread(sys.argv[1])
fig = plt.figure(figsize=(12, 7.9))
ax = fig.add_axes([0.07, 0.02, 0.92, 0.9]); ax.imshow(img); ax.axis("off")
h, w = img.shape[:2]
for i, (n, c, d) in enumerate([("PID", "#257de0", "13.6 s"), ("LQR", "#f47230", "21.4 s"), ("MPC", "#00b894", "16.6 s")]):
    fig.text(0.035, 0.92 - (i + 0.5) * 0.3, f"{n}\n{d}", ha="center", va="center", fontsize=12, weight="bold", color="#191919")
    fig.add_artist(plt.Line2D([0.065, 0.065], [0.92 - i * 0.3 - 0.02, 0.92 - (i + 1) * 0.3 + 0.02], color=c, lw=5))
for k, lab in enumerate(["start", "25 %", "50 %", "75 %", "goal"]):
    fig.text(0.07 + (k + 0.5) * 0.92 / 5, 0.94, lab, ha="center", fontsize=11, color="#666666")
fig.text(0.07, 0.985, "L2 on the robot, median run of each controller: camera image with the planned path (cyan) and the "
         "ball's last 2 s (yellow)", fontsize=10.5, color="#191919", va="top")
fig.savefig(sys.argv[2], dpi=170, facecolor="white")
