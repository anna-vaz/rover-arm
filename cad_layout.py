"""Step 5 -- concept CAD layout of the arm (single source for the guide,
the guide figure and the CAD checker's expected values).

All coordinates are in the SOLIDWORKS assembly frame at the HOME pose
(q = 0, arm straight forward): X forward, Y up, Z sideways (Z_sw = -y of the
DH model). Units mm. Every part is modelled IN PLACE: its part origin is the
assembly origin, so inserting it origin-to-origin puts it in the right place.

Neck boxes stop at the tube wall (the real necks also fill the sides of the
socket, so the real lugs are ~80 g heavier than these primitives; the CAD masses
govern). Primitive bodies (simple envelopes; drive modules are envelopes with a mass
override = catalogue/budget mass, structure is real geometry in 6061-T6):
  cylX/cylY/cylZ: cylinder along that axis, (a0, a1) range along the axis,
                  (c1, c2) centre in the other two coordinates (in X,Y,Z order),
                  R outer, Ri inner (0 = solid)
  box:            x0..x1, y0..y1, z0..z1
  lug:            flat plate z0..z1: circle R about (cx, cy) joined to a
                  circle Rb about (bx, cy) by tangent lines (teardrop)

Run:  .venv/Scripts/python.exe cad_layout.py   (prints the part table + link
      mass/CoM predictions and writes cad/cad_layout.json)
"""
import json
import os
from pathlib import Path
import numpy as np

RHO_AL = 2700.0
D1, A2, D4, D6 = 120.0, 390.0, 400.0, 180.0
Z_UP = float(os.environ.get("RA_Z_UP", 80.0))   # lateral offset of the upper-arm tube (fold clearance)
KEEP = 0.6                         # lugs: 40 % of the plate area removed by lightening pockets

# (part, link, material or override kg, [primitives], note)
PARTS = [
    ("J1_module", 0, 1.030, [("cylY", (0, 45), (0, 0), 44, 0), ("cylY", (0, 6), (0, 0), 60, 0)],
     "CSF-20 + crossed-roller bearing; NEMA17 + brake beside it on a 1:1 belt (envelope only)"),
    # rev C (step 6d): disc trimmed at Z +25, centre hole D36, base tab under the whole cheek root,
    # 2 x 2 gussets (X +-42 to Y 85, X +-28 to Y 75) reaching Z +20 (staircase boxes)
    ("turntable", 1, "Al", [("cylY", (45, 55), (0, 0), 50, 18, 25),
                            ("box", (-50, 50), (45, 55), (-41, -15)),
                            ("lug", (-41, -35), (0, D1), 50, None, None, "up"),
                            ("box", (39.5, 44.5), (55, 65), (-35, 20)), ("box", (39.5, 44.5), (65, 85), (-35, -5)),
                            ("box", (-44.5, -39.5), (55, 65), (-35, 20)), ("box", (-44.5, -39.5), (65, 85), (-35, -5)),
                            ("box", (25.5, 30.5), (55, 65), (-35, 0)), ("box", (25.5, 30.5), (65, 75), (-35, -20)),
                            ("box", (-30.5, -25.5), (55, 65), (-35, 0)), ("box", (-30.5, -25.5), (65, 75), (-35, -20))],
     "disc D100 on the J1 output + cheek plate carrying the J2 stator + 2 gussets (rev B)"),
    ("J2_module", 1, 1.340, [("cylZ", (-35, 35), (0, D1), 50, 0)],
     "CSF-25 + NEMA17 brake + 2:1 belt; stator on the cheek (-Z face), output on +Z face"),
    # rev C (step 6c stiffness fix): no plate window (keep 0.86 = bore only), socket + neck X 65..110,
    # neck Y 84..156 = full socket width, two 6 mm gussets 55 mm onto the plate (staircase boxes here)
    ("lug_J2", 2, "Al", [("lug", (35, 41), (0, D1), 50, 80, 39, "x", 0.86),
                         ("cylX", (65, 110), (D1, Z_UP), 39, 35),
                         ("box", (65, 110), (84, 102), (41, 50)), ("box", (65, 110), (138, 156), (41, 50)),
                         ("box", (65, 110), (102, 138), (41, 45)),
                         ("box", (10, 40), (84, 90), (41, 52)), ("box", (40, 65), (84, 90), (41, 66)),
                         ("box", (10, 40), (150, 156), (41, 52)), ("box", (40, 65), (150, 156), (41, 66))],
     "bolted to the J2 output face; socket for the upper tube"),
    ("upper_tube", 2, "Al", [("cylX", (70, 330), (D1, Z_UP), 35, 33)], "6061-T6 tube 70 x 2"),
    ("harness_upper", 2, 0.150, [("cylX", (70, 330), (D1, Z_UP), 7.5, 0)], "cable bundle inside the tube"),
    ("mount_J3", 2, "Al", [("lug", (35, 41), (A2, D1), 50, 320, 39, "x", 0.85),
                           ("cylX", (290, 335), (D1, Z_UP), 39, 35),
                           ("box", (290, 335), (84, 102), (41, 50)), ("box", (290, 335), (138, 156), (41, 50)),
                         ("box", (290, 335), (102, 138), (41, 45)),
                           ("box", (360, 390), (84, 90), (41, 52)), ("box", (335, 360), (84, 90), (41, 66)),
                           ("box", (360, 390), (150, 156), (41, 52)), ("box", (335, 360), (150, 156), (41, 66))],
     "upper-tube socket; carries the J3 stator on its -Z face"),
    ("J3_module", 2, 1.150, [("cylZ", (-35, 35), (A2, D1), 45, 0)],
     "CSF-20 + NEMA17 brake + 2:1 belt; stator +Z face, output -Z face (Z -35: clears the forearm tube)"),
    ("lug_J3", 3, "Al", [("lug", (-41, -35), (A2, D1), 45, 460, 34, "x"),
                         ("cylX", (445, 475), (D1, 0), 34, 30),
                         ("box", (445, 475), (98, 142), (-35, -30))],
     "bolted to the J3 output face; socket for the forearm tube"),
    ("fore_tube", 3, "Al", [("cylX", (450, 650), (D1, 0), 30, 28)], "6061-T6 tube 60 x 2"),
    ("harness_fore", 3, 0.150, [("cylX", (450, 650), (D1, 0), 7.5, 0)], "cable bundle inside the tube"),
    ("mount_J4", 3, "Al", [("cylX", (640, 650), (D1, 0), 34, 30), ("cylX", (650, 654), (D1, 0), 34, 10),
                           ("cylX", (654, 660), (D1, 0), 40, 10)],
     "forearm socket + flange for the J4 stator"),
    ("J4_module", 3, 0.750, [("cylX", (660, 720), (D1, 0), 35, 0)], "cycloid 25:1 + NEMA17 brake (roll)"),
    ("wrist_yoke", 4, "Al", [("cylX", (720, 730), (D1, 0), 35, 10),
                             ("lug", (-36, -30), (A2 + D4, D1), 40, 755, 35, "x"),
                             ("box", (720, 734), (95, 145), (-30, -15))],
     "disc on the J4 output + web + side plate carrying the J5 stator (rev B: web added, plate reaches X 720)"),
    ("J5_module", 4, 0.750, [("cylZ", (-30, 30), (A2 + D4, D1), 35, 0)],
     "cycloid 25:1 + NEMA17 brake (wrist pitch); stator -Z face, output +Z face"),
    ("J6_bracket", 5, "Al", [("lug", (30, 36), (A2 + D4, D1), 35, 829, 35, "x"),
                             ("box", (826, 832), (88, 152), (-30, 36))],
     "on the J5 output; flange carries the AK45-36"),
    ("J6_module", 5, 0.399, [("cylX", (832, 888.5), (D1, 0), 27.5, 0)], "CubeMars AK45-36"),
    ("gripper", 6, 0.800, [("cylX", (888.5, 892.5), (D1, 0), 27.5, 0),
                           ("box", (892.5, 940), (80, 160), (-40, 40)),
                           ("box", (940, 980), (150, 165), (-10, 10)),
                           ("box", (940, 980), (75, 90), (-10, 10))],
     "envelope of a 2-finger gripper (own motor inside); fingers open along Y"),
    ("payload_2kg", 7, 2.000, [("box", (940, 1000), (90, 150), (-30, 30))],
     "Motion-Study payload at the TCP (top level, locked to the gripper; suppress for FEA)"),
]
LINK_ASM = ["L0_base", "L1_shoulder", "L2_upper_arm", "L3_forearm", "L4_wrist", "L5_tool_roll",
            "L6_gripper", "payload_2kg"]


def prim_volume_com(p):
    """Volume [mm^3] and centroid [mm] of one primitive (lug: union of the two
    circles and the tangent band, approximated by circles + rectangle)."""
    k = p[0]
    if k in ("cylX", "cylY", "cylZ"):
        _, (a0, a1), (c1, c2), R, Ri = p[:5]
        V = np.pi * (R**2 - Ri**2) * (a1 - a0)
        m = (a0 + a1) / 2
        com = {"cylX": (m, c1, c2), "cylY": (c1, m, c2), "cylZ": (c1, c2, m)}[k]
        if len(p) > 5 and k == "cylY":                 # trimmed at z = zmax: numeric area/centroid
            g = np.linspace(-R, R, 801); X, Z = np.meshgrid(g + c1, g + c2)
            r = np.hypot(X - c1, Z - c2); inn = (r < R) & (r > Ri) & (Z < p[5])
            frac = inn.mean() * (2 * R) ** 2 / (np.pi * (R**2 - Ri**2))
            return V * frac, np.array([X[inn].mean(), m, Z[inn].mean()])
        return V, np.array(com, float)
    if k == "box":
        _, (x0, x1), (y0, y1), (z0, z1) = p
        return (x1 - x0) * (y1 - y0) * (z1 - z0), np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    if k == "lug":
        _, (z0, z1), (cx, cy), R, bx, Rb, mode = p[:7]
        keep = p[7] if len(p) > 7 else KEEP
        t = z1 - z0
        zc = (z0 + z1) / 2
        if mode == "up":                   # cheek: rectangle from the disc down to the turntable
            Vr = 2 * R * (cy - R - 55 + R) * t     # x -R..R, y 55..cy
            Vc = np.pi * R**2 / 2 * t
            V = Vr + Vc
            com = (Vr * np.array([cx, (55 + cy) / 2, zc]) +
                   Vc * np.array([cx, cy + 4 * R / (3 * np.pi), zc])) / V
            return KEEP * V, com
        L = abs(bx - cx)
        A_c, A_b = np.pi * R**2 / 2, np.pi * Rb**2 / 2
        A_t = L * (R + Rb)
        A = A_c + A_b + A_t
        xm = (A_c * (cx - np.sign(bx - cx) * 4 * R / (3 * np.pi)) +
              A_b * (bx + np.sign(bx - cx) * 4 * Rb / (3 * np.pi)) + A_t * (cx + bx) / 2) / A
        return keep * A * t, np.array([xm, cy, zc])
    raise ValueError(k)


def part_mass_com(entry):
    _, _, mat, prims, _ = entry
    Vs, Cs = zip(*[prim_volume_com(p) for p in prims])
    V = sum(Vs)
    com = sum(v * c for v, c in zip(Vs, Cs)) / V
    m = RHO_AL * V * 1e-9 if mat == "Al" else float(mat)
    return m, com


def link_table():
    out = {}
    for e in PARTS:
        m, c = part_mass_com(e)
        L = e[1]
        o = out.setdefault(L, [0.0, np.zeros(3)])
        o[0] += m
        o[1] = o[1] + m * c
    return {L: (m, c / m) for L, (m, c) in out.items()}


if __name__ == "__main__":
    print(f"{'part':15s} {'link':>4s} {'material':>9s} {'mass kg':>8s}   CoM (X, Y, Z) mm")
    rows = []
    for e in PARTS:
        m, c = part_mass_com(e)
        mat = "6061-T6" if e[2] == "Al" else "override"
        rows.append(dict(part=e[0], link=e[1], material=mat, mass_kg=round(m, 4),
                         com_mm=np.round(c, 1).tolist(), note=e[4]))
        print(f"{e[0]:15s} {e[1]:4d} {mat:>9s} {m:8.3f}   ({c[0]:6.1f}, {c[1]:6.1f}, {c[2]:6.1f})")
    lt = link_table()
    print("\nlink totals (layout prediction):")
    tot = 0.0
    for L, (m, c) in sorted(lt.items()):
        print(f"  {LINK_ASM[L]:13s} {m:6.3f} kg   CoM ({c[0]:6.1f}, {c[1]:6.1f}, {c[2]:6.1f}) mm")
        tot += m if L < 7 else 0
    print(f"  arm total (no payload) {tot:.3f} kg")
    json.dump(dict(parts=rows, links={LINK_ASM[L]: dict(mass_kg=round(m, 4), com_mm=np.round(c, 1).tolist())
                                      for L, (m, c) in lt.items()},
                   arm_total_kg=round(tot, 4), z_upper_tube_mm=Z_UP),
              open(Path(__file__).parent / "cad" / "cad_layout.json", "w"), indent=2)
