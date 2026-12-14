"""Report figures: the logic of the PID, LQR and MPC ball controllers.

One figure per controller: the control loop (top), the policy / cost
function (bottom left) and a sketch with the key parameters (bottom right).
Values are those of src/maze_control/config/{pid,lqr,mpc}.yaml.

    uv run --no-project --with matplotlib python plot_controller_logic.py docs/figures/report
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402

plt.rcParams["font.family"] = "DejaVu Sans"
plt.rcParams["mathtext.fontset"] = "dejavusans"

INK = "#1f2933"
MUTED = "#52606d"
GRID = "#cbd2d9"
REF = ("#efe9f7", "#6b4fa0")      # reference (planner + speed profile)
PER = ("#e9ecf2", "#34495e")      # perception feedback
PLANT = ("#eef1f4", "#52606d")    # arm + ball
LIM = ("#fbeaea", "#b23b3b")      # limits
# the slide deck's controller colours
ACCENT = {"pid": ("#e6f0fc", "#257de0"),
          "lqr": ("#fdeee6", "#f47230"),
          "mpc": ("#e0f6f0", "#00b894")}


def new_fig():
    fig, ax = plt.subplots(figsize=(16, 9.4))
    ax.set_xlim(0, 160)
    ax.set_ylim(0, 94)
    ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, colors, title, lines=(), fs=9.6, tfs=11.5):
    fc, ec = colors
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.25,rounding_size=1.2",
                                fc=fc, ec=ec, lw=1.7))
    n = len(lines)
    top = y + h / 2 + (n * 3.1) / 2 + 1.4
    ax.text(x + w / 2, top, title, ha="center", va="center", fontsize=tfs, weight="bold", color=ec)
    for i, t in enumerate(lines):
        ax.text(x + w / 2, top - 3.6 - i * 3.1, t, ha="center", va="center", fontsize=fs, color=INK)


def arrow(ax, p, q, label=None, lpos=None, color=INK, lw=1.6, fs=8.8, ha="center", va="bottom",
          ls="-", rad=0.0):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=14, color=color, lw=lw,
                                 linestyle=ls, connectionstyle=f"arc3,rad={rad}", shrinkA=0, shrinkB=0))
    if label:
        x, y = lpos if lpos else ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + 0.8)
        ax.text(x, y, label, ha=ha, va=va, fontsize=fs, color=color)


def panel(ax, x, y, w, h, title, color):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.2,rounding_size=1.0",
                                fc="white", ec=GRID, lw=1.2))
    ax.add_patch(Rectangle((x, y + h - 0.6), w, 0.6, fc=color, ec="none"))
    ax.text(x + 1.8, y + h - 2.6, title, ha="left", va="top", fontsize=12, weight="bold", color=color)


def eq(ax, x, y, s, fs=13, color=INK, **kw):
    ax.text(x, y, s, ha="left", va="center", fontsize=fs, color=color, **kw)


def note(ax, x, y, s, fs=9.6, color=MUTED, **kw):
    ax.text(x, y, s, ha="left", va="center", fontsize=fs, color=color, **kw)


def loop(ax, ctl_blocks, accent, ref_lines, out_label=r"$u=(\theta_x,\theta_y)$"):
    """Top row: reference -> controller blocks -> limits -> arm + ball, perception feedback."""
    y, h = 69, 18
    box(ax, 1, y, 21, h, REF, "Reference", ref_lines)
    x = 29
    xs = []
    for w, title, lines in ctl_blocks:
        box(ax, x, y, w, h, accent, title, lines)
        xs.append((x, w))
        x += w + 6
    box(ax, x, y, 19, h, LIM, "Limits", [r"$|u|\leq 4.6^\circ$", "rate limit", "per axis"])
    xl = x
    x += 19 + 12
    box(ax, x, y, 160 - x - 1, h, PLANT, "Arm + ball", ["tilt_control 500 Hz", r"$\ddot p=\frac{5}{7}g\,\sin\theta$"])
    xp = x
    mid = y + h / 2
    arrow(ax, (22.3, mid), (28.7, mid))
    for (x0, w0), (x1, _) in zip(xs, xs[1:] + [(xl, 0)]):
        arrow(ax, (x0 + w0 + 0.3, mid), (x1 - 0.3, mid))
    arrow(ax, (xl + 19.3, mid), (xp - 0.3, mid), out_label, (xl + 19 + 6, mid - 1.2), fs=9.5, va="top")
    # feedback underneath
    yb = y - 4.2
    xc = (xp + 159) / 2
    ax.plot([xc, xc], [y - 0.3, yb], color=PER[1], lw=1.5)
    ax.plot([xc, xs[0][0] + xs[0][1] / 2], [yb, yb], color=PER[1], lw=1.5)
    arrow(ax, (xs[0][0] + xs[0][1] / 2, yb), (xs[0][0] + xs[0][1] / 2, y - 0.3), color=PER[1], lw=1.5)
    ax.text((xc + xs[0][0]) / 2 + 10, yb + 0.7,
            "camera 60 Hz  →  ArUco + ball finder + Kalman filter  →  /ball/state  (p, v)",
            ha="center", va="bottom", fontsize=9.6, color=PER[1])


def title(ax, name, sub, color):
    ax.text(1, 93.5, name, ha="left", va="top", fontsize=17, weight="bold", color=color)
    ax.text(1 + len(name) * 2.9 + 1.5, 92.9, sub, ha="left", va="top", fontsize=11.5, color=MUTED)


def path_sketch(ax, x0, y0, s=1.0):
    """An L-shaped path piece in a box at (x0, y0); returns the polyline."""
    pts = np.array([[0, 0], [22, 0], [22, 16]]) * s + [x0, y0]
    ax.plot(pts[:, 0], pts[:, 1], color=REF[1], lw=2.2, solid_capstyle="round")
    return pts


# ---------------------------------------------------------------- PID
def fig_pid(out):
    fig, ax = new_fig()
    acc = ACCENT["pid"]
    title(ax, "PID", "speed mode: error split along and across the path", acc[1])
    loop(ax, [(29, "Split the error", ["t: along the path", "n: across the path", r"$e=p_{target}-p$"]),
              (32, "Two loops + integrators", ["along: track speed v_ref(s)", "across: PD back to the path",
                                               "stall + slope integrators"])],
         acc, ["A* path", "speed profile", r"$v_{ref}(s)$"])

    panel(ax, 1, 1, 98, 57, "Policy  (no cost function: gains tuned by hand)", acc[1])
    eq(ax, 4, 49.5, r"$u \;=\; u_\parallel\,\mathbf{t} \;+\; u_\perp\,\mathbf{n}$", fs=15)
    eq(ax, 4, 41.5, r"along:   $u_\parallel = k_v\,(v_{ref}(s)-v_t) \;+\; u_{loss} \;+\; k_i\!\int e_t\,dt$", fs=13.5)
    note(ax, 9, 36.6, "follow the speed profile; u_loss cancels the rolling loss; ∫ only while the ball is stalled")
    eq(ax, 4, 29.5, r"across:  $u_\perp = k_p\,e_n \;-\; k_d\,v_n \;+\; k_{i,n}\!\int x_t\,dt$", fs=13.5)
    note(ax, 9, 24.6, "PD pulls the ball back to the path; the cross-track integral learns the floor slope")
    eq(ax, 4, 17.5, r"last 5 cm:  $u = k_p\,(p_{L}-p) - k_d\,v$", fs=13.5)
    note(ax, 9, 12.6, "chase a point L = 3 cm ahead on the path and stop in the goal pocket")
    eq(ax, 4, 5.5, r"then  $u \leftarrow \mathrm{clip}(u,\pm 4.6^\circ)$,  $|\Delta u| \leq 0.4\ \mathrm{rad/s}\cdot dt$", fs=12.5)

    panel(ax, 101, 1, 58, 57, "Geometry and gains", acc[1])
    path_sketch(ax, 108, 33, 1.25)
    ax.text(137.5, 50, "path", fontsize=9.5, color=REF[1], ha="left")
    ball = np.array([118.0, 39.0])
    foot = np.array([118.0, 33.0])
    ax.plot([ball[0], foot[0]], [ball[1] - 1.7, foot[1]], color=MUTED, lw=1.2, ls=":")
    ax.add_patch(Circle(ball, 1.7, fc="#9fb3c8", ec=INK, lw=1.2, zorder=5))
    ax.text(119.2, 36.0, r"$e_n$", fontsize=12, color=MUTED, ha="left", va="center")
    arrow(ax, tuple(foot), (126.5, 33.0), color=acc[1], lw=2.2)
    ax.text(127.0, 31.2, r"$\mathbf{t}$", fontsize=13, color=acc[1], va="center")
    arrow(ax, tuple(foot), (118.0, 40.5 - 13), color=PER[1], lw=2.2)
    ax.text(116.4, 27.5, r"$\mathbf{n}$", fontsize=13, color=PER[1], va="center", ha="right")
    ax.text(114.5, 39, "ball", fontsize=9.5, color=INK, ha="right", va="center")
    rows = [("k_p, k_d", "2.0 rad/m,  0.66 rad/(m/s)"),
            ("k_v, u_loss", "0.9 rad/(m/s),  0.7°"),
            ("k_i (stall)", "1.0, cap 3°: |v| < 1 cm/s or stuck"),
            ("k_i,n (slope)", "4.0, cap 2°"),
            ("v_ref, v_turn", "0.15 m/s,  0.06 m/s at 90°")]
    for i, (k, v) in enumerate(rows):
        ax.text(104, 21 - i * 4.1, k, fontsize=9.8, color=INK, weight="bold")
        ax.text(124, 21 - i * 4.1, v, fontsize=9.8, color=INK)
    fig.savefig(out / "controller_pid.png", dpi=200, bbox_inches="tight", facecolor="white")
    fig.savefig(out / "controller_pid.pdf", bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- LQR
def fig_lqr(out):
    fig, ax = new_fig()
    acc = ACCENT["lqr"]
    title(ax, "LQR", "linear model + Riccati gain, tracking a reference that moves along the path", acc[1])
    loop(ax, [(28, "Predict 60 ms", ["Smith predictor:", "commands in flight", r"$\hat\theta$ from the lag model"]),
              (33, "State feedback", [r"$x=[\,p-p_{ref},\ v-v_{ref},\ \theta-u_{ref}\,]$",
                                      r"$u = u_{ref}-K\,\hat x$", "+ stall integrator"])],
         acc, ["moving p_ref(t)", "along the path", r"at $v_{ref}(s)$"])

    panel(ax, 1, 1, 98, 57, "Model, cost function and policy  (per axis, x and y decoupled)", acc[1])
    eq(ax, 4, 50, r"model:  $\dot p = v,\quad \dot v = \frac{5}{7}g\,\theta - c\,v,\quad "
                  r"\dot\theta = \frac{u(t-d)-\theta}{\tau}$", fs=13.5)
    note(ax, 9, 45.2, "τ = 10 ms arm lag, d = 60 ms dead time (camera + filter + arm), discretized at 60 Hz")
    eq(ax, 4, 37, r"cost:  $J=\sum_{k=0}^{\infty}\; x_k^T Q\, x_k \;+\; r\,(u_k-u_{ref})^2 \;+\; r_{\Delta u}\,(u_k-u_{k-1})^2$",
       fs=13.5)
    note(ax, 9, 31.8, "Q = diag(1/(2 cm)², 1/(0.1 m/s)², 0),  r = 1/(4.6°)²:  2 cm of error costs as much as a full tilt")
    eq(ax, 4, 24, r"policy:  $u_k = u_{ref} - K\,\hat x_{k+d} \;+\; K_z\,z_k$", fs=14)
    note(ax, 9, 19, "K: discrete Riccati equation, solved once;  "
                    r"$u_{ref}=c\,v_{ref}/(\frac{5}{7}g)$ holds the reference speed")
    eq(ax, 4, 11.5, r"stall integrator:  $z_{k+1}=z_k+e_k\,dt$  only while $|v|<5$ cm/s", fs=12.5)
    note(ax, 9, 6.5, "held up to 10 cm/s, fades (0.3 s) above;  cap 3°;  a moving ball sees the plain LQR gains")

    panel(ax, 101, 1, 58, 57, "Reference and prediction", acc[1])
    pts = path_sketch(ax, 107, 31, 1.3)
    ball = np.array([112.5, 33.5])
    pred = np.array([120.5, 32.4])
    pref = np.array([128.6, 31.0])
    ax.add_patch(Circle(ball, 1.7, fc="#9fb3c8", ec=INK, lw=1.2, zorder=5))
    ax.add_patch(Circle(pred, 1.7, fc="none", ec=acc[1], lw=1.4, ls="--", zorder=5))
    ax.plot(*pref, marker="D", color=REF[1], ms=8, zorder=6)
    arrow(ax, (ball[0] + 1.8, ball[1] - 0.2), (pred[0] - 1.9, pred[1] + 0.2), color=acc[1], lw=1.3, ls="--")
    arrow(ax, (pred[0] + 1.8, pred[1] - 0.2), (pref[0] - 0.9, pref[1] + 0.1), color=INK, lw=1.4)
    ax.text(ball[0], ball[1] + 3, "ball now", fontsize=9, ha="center", color=INK)
    ax.text(pred[0], pred[1] - 4.2, "predicted\n+60 ms", fontsize=9, ha="center", color=acc[1], va="top")
    ax.text(pref[0] + 1.6, pref[1] + 2.2, r"$p_{ref}$", fontsize=11.5, color=REF[1])
    ax.text(124.5, 33.6, r"$e$", fontsize=11.5, color=INK)
    rows = [("q_pos, q_vel", "2500, 100"),
            ("r, r_Δu", "156, 1e4"),
            ("q_int (stall)", "1e4, cap 3°"),
            ("v_ref, v_turn", "0.10 m/s, 0.04 m/s at 90°"),
            ("look-ahead", "2 cm past the progress")]
    for i, (k, v) in enumerate(rows):
        ax.text(104, 21 - i * 4.1, k, fontsize=9.8, color=INK, weight="bold")
        ax.text(124, 21 - i * 4.1, v, fontsize=9.8, color=INK)
    fig.savefig(out / "controller_lqr.png", dpi=200, bbox_inches="tight", facecolor="white")
    fig.savefig(out / "controller_lqr.pdf", bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- MPC
def fig_mpc(out):
    fig, ax = new_fig()
    acc = ACCENT["mpc"]
    title(ax, "MPC", "constrained finite-horizon QP, re-solved every control period (receding horizon)", acc[1])
    loop(ax, [(28, "Predict 60 ms", ["Smith predictor", "+ tilt bias b", "(stall integrator)"]),
              (33, "QP over N = 30 steps", ["0.5 s horizon, OSQP", "apply only the first input", r"$u_0^*$, re-solve at 60 Hz"])],
         acc, ["path R_k, speed V_k", "safe corridors", "from the planner"], out_label=r"$u_0^*$")

    panel(ax, 1, 1, 98, 57, "Cost function and constraints  (both axes in one QP)", acc[1])
    eq(ax, 4, 48.5, r"$\min_{u_0..u_{N-1}}\ \sum_{k=0}^{N-1}\ q_p\|p_{k+1}-R_k\|^2 + q_v\|v_{k+1}-V_k\|^2"
                    r" + r\|u_k-u_{ss,k}\|^2 + r_{\Delta u}\|u_k-u_{k-1}\|^2$", fs=12.6)
    eq(ax, 12, 42, r"$+\ \rho_{lin}\sum S_k + \rho_{quad}\|S_k\|^2 \;+\; (x_N-x_{ref})^T P\,(x_N-x_{ref})$", fs=12.6)
    note(ax, 12, 37.2, "track the path and the speed profile, smooth the tilt, pay for leaving a corridor")
    note(ax, 12, 34.0, "terminal cost: P = the LQR's Riccati matrix")
    eq(ax, 4, 27, r"s.t.  $x_{k+1} = A\,x_k + B\,u_k + E\,b$", fs=13)
    note(ax, 62, 27, "model as the LQR;  b = tilt bias")
    eq(ax, 9.3, 21, r"$|u_k| \leq 4.6^\circ,\quad |u_k-u_{k-1}| \leq 0.3\ \mathrm{rad/s}\cdot dt$", fs=13)
    note(ax, 62, 21, "hard limits: tilt and tilt rate")
    eq(ax, 9.3, 15, r"$lo_k - S_k \;\leq\; p_{k+1} \;\leq\; hi_k + S_k,\quad S_k \geq 0$", fs=13)
    note(ax, 62, 15, "inside the corridors (soft)")
    eq(ax, 4, 7.5, r"policy:  apply $u_0^*$, re-solve next period", fs=13)
    note(ax, 9, 3.6, "solve > 12 ms or failed: play the next step of the last plan;  5 in a row: level the board")

    panel(ax, 101, 1, 58, 57, "Prediction inside the corridors", acc[1])
    # corridors
    for (x, y, w, h) in [(105, 27, 25, 8), (124, 27, 8, 24)]:
        ax.add_patch(Rectangle((x, y), w, h, fc=REF[0], ec=REF[1], lw=1.2, alpha=0.7))
    ax.plot([106, 128, 128], [31, 31, 50], color=REF[1], lw=2)
    t = np.linspace(0, 1, 16)
    px = 109 + 19 * np.sin(t * np.pi / 2) ** 1.2
    py = 31.6 + 16.5 * (1 - np.cos(t * np.pi / 2)) ** 1.4
    ax.plot(px, py, color=acc[1], lw=1.4, ls="--")
    ax.scatter(px, py, s=16, color=acc[1], zorder=6)
    ax.add_patch(Circle((px[0], py[0]), 1.6, fc="#9fb3c8", ec=INK, lw=1.2, zorder=7))
    ax.text(px[0] - 1, py[0] + 4.6, "ball", fontsize=9, color=INK, ha="center")
    ax.text(133, 41, "predicted\np_1 … p_N", fontsize=9, color=acc[1], va="center")
    ax.text(106, 24.5, "corridor k (box, from the planner)", fontsize=8.8, color=REF[1])
    rows = [("q_pos, q_vel", "2500, 100  (as LQR)"),
            ("r, r_Δu", "156, 2e4"),
            ("ρ_lin, ρ_quad", "1e3, 1e4"),
            ("v_ref, v_turn", "0.20 m/s, 0.08 m/s at 90°"),
            ("k_int (bias b)", "2.0, cap 3°, builds < 3 cm/s")]
    for i, (k, v) in enumerate(rows):
        ax.text(104, 19 - i * 3.8, k, fontsize=9.8, color=INK, weight="bold")
        ax.text(124, 19 - i * 3.8, v, fontsize=9.8, color=INK)
    fig.savefig(out / "controller_mpc.png", dpi=200, bbox_inches="tight", facecolor="white")
    fig.savefig(out / "controller_mpc.pdf", bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
    out.mkdir(parents=True, exist_ok=True)
    fig_pid(out)
    fig_lqr(out)
    fig_mpc(out)
    print("wrote", out)
