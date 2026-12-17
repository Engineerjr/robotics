"""
Interactive PneuNet Bending & Force Simulator
---------------------------------------------
Requires: numpy, matplotlib   (pip install numpy matplotlib)
Run:      python pneunet_simulator.py

A reduced-order (constant-curvature) model of a pneumatic-network soft actuator.
The numbers are calibrated for plausible behaviour, NOT for quantitative design.
Replace `compute()` with FEA / Euler-Bernoulli / hyperelastic models as needed.
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.widgets import Slider, CheckButtons

# ----------------------------- fixed geometry (mm) -----------------------------
CH_WIDTH = 9.0      # chamber width along the finger axis
CH_GAP = 2.0        # gap between neighbouring chambers
BASE_T = 2.0        # strain-limiting layer thickness
DEPTH = 15.0        # out-of-plane depth of the finger
P_MAX = 80.0        # kPa, upper end of the pressure slider


# ----------------------------- reduced-order model -----------------------------
def compute(P, n, t, h, E, blocked=False):
    """Return dict with wall strain, curvature, tip angle, blocked force."""
    L = n * (CH_WIDTH + CH_GAP)                      # finger length (mm)

    # Thin-wall expansion of the chamber side walls (saturating nonlinearity)
    x = 0.135 * P * h / (E * t)
    eps = x / (1.0 + 0.2 * x)

    # Each chamber's wall growth opens a wedge against the strain-limiting layer
    theta = 0.65 * n * eps * h / (h + BASE_T)        # free tip angle (rad)
    theta = min(theta, 2 * np.pi * 0.95)
    kappa = theta / L                                # 1/mm

    # Blocked-tip force: actuation moment / lever arm, with stiff walls wasting work
    eff = 0.36 / (1.0 + (E * t) / (150.0 * 1.9))
    M = n * (P * 1e3) * (h * 1e-3) * (DEPTH * 1e-3) * ((h + BASE_T) / 2 * 1e-3) * eff
    F = M / (L * 1e-3)

    return dict(L=L, eps=eps, theta=theta, kappa=kappa, F=F,
                kappa_draw=0.0 if blocked else kappa)


def point(s, r, kappa):
    """Map (arc length s, offset r from strain-limiting layer) to x, y."""
    s, r = np.asarray(s, float), np.asarray(r, float)
    if kappa < 1e-7:
        return s + 0 * r, r + 0 * s
    R = 1.0 / kappa
    phi = kappa * s
    return (R + r) * np.sin(phi), -R + (R + r) * np.cos(phi)


# ----------------------------- figure & widgets -----------------------------
fig = plt.figure(figsize=(10, 9), facecolor="#f6f7f9")
ax = fig.add_axes([0.06, 0.40, 0.88, 0.57])
ax.set_aspect("equal")
ax.grid(True, color="#e3e6ea", lw=0.6)
for sp in ax.spines.values():
    sp.set_visible(False)

TXT = dict(ha="center", fontsize=11, color="#444")
metrics = {
    "Tip angle": fig.text(0.20, 0.355, "", fontweight="bold", **TXT),
    "Blocked force": fig.text(0.50, 0.355, "", fontweight="bold", **TXT),
    "Wall expansion": fig.text(0.80, 0.355, "", fontweight="bold", **TXT),
}
for name, x in zip(metrics, (0.20, 0.50, 0.80)):
    fig.text(x, 0.378, name, **TXT)

def mk_slider(rect, label, lo, hi, init, fmt, step=None):
    s = Slider(fig.add_axes(rect), label, lo, hi, valinit=init,
               valstep=step, valfmt=fmt, color="#1d4ed8")
    s.label.set_fontsize(10)
    return s

sl_P = mk_slider([0.14, 0.28, 0.30, 0.025], "Internal pressure", 0, P_MAX, 39, "%.0f kPa")
sl_t = mk_slider([0.14, 0.20, 0.30, 0.025], "Wall thickness", 0.8, 3.0, 1.9, "%.1f mm")
sl_E = mk_slider([0.14, 0.12, 0.30, 0.025], "Elastomer stiffness", 50, 500, 150, "%.0f kPa")
sl_n = mk_slider([0.64, 0.28, 0.30, 0.025], "Chamber count", 4, 16, 10, "%d", step=1)
sl_h = mk_slider([0.64, 0.20, 0.30, 0.025], "Chamber height", 6, 20, 14, "%.0f mm", step=1)
chk = CheckButtons(fig.add_axes([0.60, 0.10, 0.34, 0.06], facecolor="#f6f7f9"),
                   ["Blocked tip constraint"], [False])
chk.ax.set_frame_on(False)


# ----------------------------- drawing -----------------------------
def redraw(_=None):
    P, t, E = sl_P.val, sl_t.val, sl_E.val
    n, h = int(sl_n.val), sl_h.val
    blocked = chk.get_status()[0]
    m = compute(P, n, t, h, E, blocked)
    k, L = m["kappa_draw"], m["L"]

    ax.clear()
    ax.set_aspect("equal")
    ax.grid(True, color="#e3e6ea", lw=0.6)
    for sp in ax.spines.values():
        sp.set_visible(False)

    ax.tick_params(labelbottom=False, labelleft=False, length=0)

    # Tip trajectory over the whole pressure range (dashed grey)
    traj = []
    for p in np.linspace(0, P_MAX, 60):
        mm = compute(p, n, t, h, E, False)
        traj.append(point(L, 0, mm["kappa"]))
    traj = np.array(traj)
    ax.plot(traj[:, 0], traj[:, 1], ls=":", color="#9aa3ad", lw=1.2, label="Tip trajectory")

    # Chambers
    inflate = 1.0 + 0.5 * m["eps"]
    for i in range(n):
        s0 = i * (CH_WIDTH + CH_GAP) + CH_GAP / 2
        s1 = s0 + CH_WIDTH
        outer = [(s0, 0), (s0, h), (s1, h), (s1, 0)]
        pts = [point(s, r, k) for s, r in outer]
        ax.add_patch(Polygon(pts, closed=True, fc="#a6d4d6", ec="#0f7f85", lw=1.4))
        # inner air cavity (inset by wall thickness, grows with pressure)
        c = (s0 + s1) / 2
        hw = max(CH_WIDTH / 2 - t * 0.6, 0.5) * inflate
        cav = [(c - hw, t), (c - hw, h - t), (c + hw, h - t), (c + hw, t)]
        pts = [point(s, r, k) for s, r in cav]
        ax.add_patch(Polygon(pts, closed=True, fc="#5b8def", ec="#3b6fd4", lw=1, alpha=0.85))

    # Strain-limiting layer
    ss = np.linspace(0, L, 120)
    bx, by = point(ss, 0, k)
    tx, ty = point(ss, -BASE_T, k)
    ax.fill(np.r_[bx, tx[::-1]], np.r_[by, ty[::-1]], fc="#7c5cd6", ec="#4c2fa8", lw=1)

    # Fixed support
    ax.add_patch(Polygon([(-8, -12), (-4, -12), (-4, h + 6), (-8, h + 6)], fc="#d9dde2", ec="#555"))

    # Tip point + radius / angle visualisation
    tipx, tipy = point(L, 0, k)
    ax.plot(tipx, tipy, "o", color="#d9480f", ms=6)
    if k > 1e-7:
        ax.plot([tipx, 0], [tipy, -1 / k], ls="--", color="#e8590c", lw=1)
        ax.plot([0, 0 + 0], [0, -1 / k], ls="--", color="#e8590c", lw=1)
        ax.plot(0, -1 / k, "o", color="#d9480f", ms=4)

    # Blocked tip wall and force arrow
    if blocked:
        ax.add_patch(Polygon([(L + 4, -30), (L + 8, -30), (L + 8, h + 20), (L + 4, h + 20)],
                             fc="#c9ced4", ec="#555"))
        ax.annotate("", xy=(L + 3, h / 2), xytext=(L - 18, h / 2),
                    arrowprops=dict(arrowstyle="-|>", color="#d9480f", lw=2))
        ax.text(L - 18, h / 2 + 4, f"F = {m['F']:.2f} N", color="#d9480f", fontsize=9)

    # Pressure inlet arrow
    ax.annotate("", xy=(-4, -BASE_T / 2), xytext=(-18, -BASE_T / 2),
                arrowprops=dict(arrowstyle="-|>", color="#1d4ed8", lw=2))
    ax.text(-4, h + 8, "Air chambers", fontsize=9, color="#555")
    ax.text(2, -BASE_T - 6, "Strain-limiting layer", fontsize=9, color="#555")

    ax.set_xlim(-25, L + 25)
    ax.set_ylim(-L * 0.95, h + 25)

    # Metrics
    metrics["Tip angle"].set_text(f"{np.degrees(m['theta']) if not blocked else 0.0:.1f}°")
    metrics["Blocked force"].set_text(f"{m['F']:.2f} N")
    metrics["Wall expansion"].set_text(f"{m['eps'] * 100:.0f}%")
    fig.canvas.draw_idle()


for w in (sl_P, sl_t, sl_E, sl_n, sl_h):
    w.on_changed(redraw)
chk.on_clicked(redraw)
redraw()

if __name__ == "__main__":
    plt.show()