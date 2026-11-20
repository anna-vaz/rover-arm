"""Step 5 -- dimensioned guide figure, drawn from the concept layout in
cad_layout.py (so figure, guide table and checker agree).

Front view (SOLIDWORKS Front plane: X right, Y up) and Top view (as SOLIDWORKS
shows it: X right, +Z down the page), home pose q = 0, mm, coloured by link.

Run:  .venv/Scripts/python.exe cad_guide_fig.py
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, FancyArrowPatch
from cad_layout import PARTS, LINK_ASM, D1, A2, D4, D6, Z_UP

FIG = Path(__file__).parent / "figures"
COL = ["tab:blue", "tab:orange", "tab:green", "tab:purple", "tab:red", "tab:brown", "tab:gray", "gold"]


def teardrop(cx, cy, R, bx, Rb, n=60):
    """Outline of two circles joined by tangent lines (cy common)."""
    s = np.sign(bx - cx)
    a = np.linspace(np.pi / 2, 3 * np.pi / 2, n) if s > 0 else np.linspace(-np.pi / 2, np.pi / 2, n)
    p1 = np.c_[cx + R * np.cos(a), cy + R * np.sin(a)]
    b = a + np.pi
    p2 = np.c_[bx + Rb * np.cos(b), cy + Rb * np.sin(b)]
    return np.vstack([p1, p2])


def draw(ax, view, prim, col):
    k = prim[0]
    kw = dict(fc=col, ec="k", alpha=0.45, lw=0.7)
    if k in ("cylX", "cylY", "cylZ"):
        _, (a0, a1), (c1, c2), R, Ri = prim[:5]
        if k == "cylX":
            h = c1 if view == "front" else c2
            ax.add_patch(Rectangle((a0, h - R), a1 - a0, 2 * R, **kw))
        elif k == "cylY":
            if view == "front":
                ax.add_patch(Rectangle((c1 - R, a0), 2 * R, a1 - a0, **kw))
            else:
                ax.add_patch(Circle((c1, c2), R, **kw))
        else:
            if view == "front":
                ax.add_patch(Circle((c1, c2), R, **kw))
            else:
                ax.add_patch(Rectangle((c1 - R, a0), 2 * R, a1 - a0, **kw))
    elif k == "box":
        _, (x0, x1), (y0, y1), (z0, z1) = prim
        lo, hi = ((y0, y1) if view == "front" else (z0, z1))
        ax.add_patch(Rectangle((x0, lo), x1 - x0, hi - lo, **kw))
    elif k == "lug":
        _, (z0, z1), (cx, cy), R, bx, Rb, mode = prim[:7]
        if view == "front":
            if mode == "up":
                pts = np.vstack([[[cx - R, 55], [cx + R, 55]],
                                 np.c_[cx + R * np.cos(np.linspace(0, np.pi, 40)),
                                       cy + R * np.sin(np.linspace(0, np.pi, 40))]])
            else:
                pts = teardrop(cx, cy, R, bx, Rb)
            ax.add_patch(Polygon(pts, closed=True, **kw))
        else:
            if mode == "up":
                x0, x1 = cx - R, cx + R
            elif bx > cx:
                x0, x1 = cx - R, bx + Rb
            else:
                x0, x1 = bx - Rb, cx + R
            ax.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, **kw))


def dim(ax, p0, p1, text, off=(0, 0)):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="<->", mutation_scale=10, color="k"))
    ax.text((p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1], text,
            ha="center", va="center", fontsize=9, backgroundcolor="w")


fig, ax = plt.subplots(2, 1, figsize=(15, 11.5))
for view, a in zip(("front", "top"), ax):
    for name, link, mat, prims, note in PARTS:
        for p in prims:
            draw(a, view, p, COL[link])
    a.set_aspect("equal"), a.grid(alpha=0.2)
f, t = ax
f.add_patch(Rectangle((-250, -40), 400, 40, fc="0.85", ec="k"))
f.text(-60, -22, "Talos deck: Top plane = mount face", ha="center", fontsize=8)
for x in (0, A2, A2 + D4):
    f.plot(x, D1, "k+", ms=14, mew=2)
f.text(0, D1 + 70, "J2 (axis Z)", ha="center", fontsize=8)
f.text(A2, D1 + 70, "J3 (axis Z)", ha="center", fontsize=8)
f.text(A2 + D4, D1 + 70, "J5 (axis Z)", ha="center", fontsize=8)
f.plot([0, 0], [-40, D1 + 120], "k-.", lw=0.8)
f.text(6, D1 + 112, "J1 axis (Y)", fontsize=8)
f.plot([A2, A2 + D4 + D6 + 40], [D1, D1], "k-.", lw=0.6)
f.text(A2 + 205, D1 + 52, "J4 / J6 axis (X) at Y 120, Z 0", ha="center", fontsize=8)
f.plot(A2 + D4 + D6, D1, "r*", ms=14)
f.text(A2 + D4 + D6 + 8, D1 + 40, "TCP\n(970, 120, 0)", fontsize=8, color="r")
dim(f, (-120, 0), (-120, D1), f"d1 = {D1:.0f}", off=(-35, 0))
dim(f, (0, -75), (A2, -75), f"a2 = {A2:.0f}")
dim(f, (A2, -75), (A2 + D4, -75), f"d4 = {D4:.0f}")
dim(f, (A2 + D4, -75), (A2 + D4 + D6, -75), f"d6 = {D6:.0f}")
f.set_xlim(-260, 1060), f.set_ylim(-110, 270)
f.set_title("FRONT view (X right, Y up), home pose q = 0, all mm; colours = link sub-assemblies",
            fontsize=10)
t.plot([-60, 1060], [0, 0], "k-.", lw=0.6)
t.plot([-60, 420], [Z_UP, Z_UP], "k:", lw=0.8)
t.text(200, Z_UP + 52, f"upper-arm tube centre Z = +{Z_UP:.0f}: sideways offset so the forearm "
       "(Z = 0) folds past it (elbow needs up to 148 deg)", ha="center", fontsize=8)
for x, lab in ((0, "J2"), (A2, "J3"), (A2 + D4, "J5")):
    t.plot([x, x], [-60, 60], "k-.", lw=0.6)
    t.text(x, -66, lab + " axis", ha="center", fontsize=8)
t.text(-240, -80, "+Z points DOWN the page (as in the SOLIDWORKS Top view)", fontsize=8)
t.set_xlim(-260, 1060), t.set_ylim(150, -95)
t.set_title("TOP view (X right, +Z down), mm", fontsize=10)
for i in range(8):
    t.add_patch(Rectangle((0, 0), 0, 0, fc=COL[i], alpha=0.45, label=LINK_ASM[i]))
t.legend(loc="upper left", ncol=8, fontsize=8, bbox_to_anchor=(0.0, -0.08))
fig.tight_layout()
fig.savefig(FIG / "step5_cad_guide.png", dpi=130)
print("written", FIG / "step5_cad_guide.png")
