"""Step 5 -- self-collision check of the concept layout over every task pose.

Independent of SOLIDWORKS: each layout primitive is filled with sample
points (4 mm grid, shrunk 0.6 mm so touching faces do not count), moved with
the forward kinematics of its link, and tested for containment in every
primitive of the other links. Poses: home, the step-2/3 task solutions the
planner picks for all 547 targets, and the stow pose.

Run:  .venv/Scripts/python.exe step5_layout_clash.py > step5_clash_output.txt   (~1 min)
"""
from collections import Counter
import numpy as np

from kinematics import Arm
from planning import TARGETS, best_in_cone, CONE
from cad_layout import PARTS, LINK_ASM

arm = Arm()
SW2M = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
SHRINK = 0.6
F0inv = [np.linalg.inv(F) for F in arm.frames(np.zeros(6))]


def inside(prim, P, s=SHRINK):
    """Boolean mask: points P (n,3, SW mm) strictly inside primitive (shrunk by s)."""
    k = prim[0]
    x, y, z = P.T
    if k in ("cylX", "cylY", "cylZ"):
        _, (a0, a1), (c1, c2), R, Ri = prim[:5]
        ax, u, v = {"cylX": (x, y, z), "cylY": (y, x, z), "cylZ": (z, x, y)}[k]
        r = np.hypot(u - c1, v - c2)
        m = (ax > a0 + s) & (ax < a1 - s) & (r < R - s) & (r > (Ri + s if Ri else -1))
        return m & (z < prim[5] - s) if len(prim) > 5 else m       # optional zmax (trimmed disc)
    if k == "box":
        _, (x0, x1), (y0, y1), (z0, z1) = prim
        return ((x > x0 + s) & (x < x1 - s) & (y > y0 + s) & (y < y1 - s) & (z > z0 + s) & (z < z1 - s))
    _, (z0, z1), (cx, cy), R, bx, Rb, mode = prim[:7]
    inz = (z > z0 + s) & (z < z1 - s)
    if mode == "up":
        a = (np.abs(x - cx) < R - s) & (y > 55 + s) & (y <= cy)
        b = (np.hypot(x - cx, y - cy) < R - s) & (y > cy)
        return inz & (a | b)
    lo, hi = min(cx, bx), max(cx, bx)
    tpar = np.clip((x - cx) / (bx - cx), 0, 1)
    half = R + (Rb - R) * tpar
    band = (x >= lo) & (x <= hi) & (np.abs(y - cy) < half - s)
    c1 = np.hypot(x - cx, y - cy) < R - s
    c2 = np.hypot(x - bx, y - cy) < Rb - s
    return inz & (band | c1 | c2)


def bbox(prim):
    k = prim[0]
    if k in ("cylX", "cylY", "cylZ"):
        _, (a0, a1), (c1, c2), R, _ = prim[:5]
        lo = {"cylX": (a0, c1 - R, c2 - R), "cylY": (c1 - R, a0, c2 - R), "cylZ": (c1 - R, c2 - R, a0)}[k]
        hi = list({"cylX": (a1, c1 + R, c2 + R), "cylY": (c1 + R, a1, c2 + R), "cylZ": (c1 + R, c2 + R, a1)}[k])
        if len(prim) > 5:
            hi[2] = min(hi[2], prim[5])
        return np.array(lo), np.array(hi)
    if k == "box":
        _, (x0, x1), (y0, y1), (z0, z1) = prim
        return np.array([x0, y0, z0]), np.array([x1, y1, z1])
    _, (z0, z1), (cx, cy), R, bx, Rb, mode = prim[:7]
    if mode == "up":
        return np.array([cx - R, 55, z0]), np.array([cx + R, cy + R, z1])
    return (np.array([min(cx - R, bx - Rb), cy - max(R, Rb), z0]),
            np.array([max(cx + R, bx + Rb), cy + max(R, Rb), z1]))


# sample points per part (SW frame, home pose)
SAMPLES = []
for name, link, mat, prims, note in PARTS:
    pts = []
    for p in prims:
        lo, hi = bbox(p)
        g = [np.arange(l + 1.0, h, 4.0) for l, h in zip(lo, hi)]
        G = np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3)
        pts.append(G[inside(p, G)])
    SAMPLES.append(np.vstack(pts))
LINK = [min(e[1], 6) for e in PARTS]                  # payload moves with the gripper


def move(P_sw, link, q):
    """Points of `link` at home (SW mm) -> pose q (SW mm)."""
    Fq = arm.frames(q)
    T = Fq[link] @ F0inv[link]
    pm = (SW2M @ P_sw.T) / 1e3
    pm = T[:3, :3] @ pm + T[:3, 3:4]
    return (SW2M.T @ pm).T * 1e3


def clashes(q):
    moved = [move(P, L, q) for P, L in zip(SAMPLES, LINK)]
    hits = []
    for i, (Pi, Li) in enumerate(zip(moved, LINK)):
        for j, e in enumerate(PARTS):
            Lj = LINK[j]
            if Lj == Li or {PARTS[i][0], e[0]} == {"payload_2kg", "gripper"}:
                continue
            # bring the points into link Lj's home frame and test against its primitives
            Fq = arm.frames(q)
            T = Fq[Lj] @ F0inv[Lj]
            pm = (SW2M @ Pi.T) / 1e3
            pm = np.linalg.solve(T[:3, :3], pm - T[:3, 3:4])
            ph = (SW2M.T @ pm).T * 1e3
            n = sum(int(inside(p, ph).sum()) for p in e[3])
            if n:
                hits.append((PARTS[i][0], e[0], n))
    return hits


if __name__ == "__main__":
    print(f"sample points: {sum(len(s) for s in SAMPLES)} in {len(PARTS)} parts")
    # positive controls: poses that MUST clash (proves the test can see a clash)
    for nm, qd in (("elbow folded 175 deg", (0, 0, 175, 0, 0, 0)),
                   ("wrist folded 170 deg", (0, 0, 0, 0, 170, 0)),
                   ("shoulder down -100 deg (tube into the base)", (0, -100, 0, 0, 0, 0))):
        h = clashes(np.radians(qd))
        print(f"control '{nm}': {len(h)} clashing part pairs, e.g. "
              + ", ".join(f"{a} x {b}" for a, b, _ in h[:3]))
        assert h, "positive control found no clash -- the test is blind"
    # parts on the SAME link never move relative to each other: check them once at home
    # (touching faces are allowed by the 0.6 mm shrink; payload/gripper overlap is intended)
    same = []
    for i, (Pi, Li) in enumerate(zip(SAMPLES, LINK)):
        for j, e in enumerate(PARTS):
            if j == i or LINK[j] != Li or {PARTS[i][0], e[0]} == {"payload_2kg", "gripper"}:
                continue
            n = sum(int(inside(p, Pi).sum()) for p in e[3])
            if n:
                same.append((PARTS[i][0], e[0], n))
    print(f"same-link overlaps at home: {len(same)}" +
          ("" if not same else " -> " + ", ".join(f"{a} in {b} ({n} pts)" for a, b, n in same)))
    poses = {"home": np.zeros(6)}
    for name, Ts in TARGETS.items():
        for k, T in enumerate(Ts):
            q = best_in_cone(arm, T, CONE[name])[0]
            if q is not None:
                poses[f"{name} #{k}"] = q
    print(f"poses checked: {len(poses)}")
    bad = Counter()
    worst = {}
    nbad = 0
    for nm, q in poses.items():
        h = clashes(q)
        if h:
            nbad += 1
            for a, b, n in h:
                key = tuple(sorted((a, b)))
                bad[key] += 1
                if n > worst.get(key, (0, ""))[0]:
                    worst[key] = (n, nm, np.round(np.degrees(q), 0))
    print(f"poses with a clash: {nbad} / {len(poses)}")
    for key, cnt in bad.most_common():
        n, nm, qd = worst[key]
        print(f"  {key[0]} x {key[1]}: {cnt} poses; worst {n} points at '{nm}' q = {qd}")
    if nbad == 0:
        print("layout is clash-free at home and at every task pose the planner uses")
