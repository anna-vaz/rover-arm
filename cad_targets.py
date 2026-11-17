"""Step 5 helper -- CAD targets for Anna's SOLIDWORKS model.

Writes cad/cad_targets.json and prints the table used in docs/05_cad_guide.md:
for every CAD component (layout A, step-4 parts) its mass, the joint it
belongs to (link), and its centre of mass in the ASSEMBLY frame at the
home pose q = 0 (arm straight along +X, shoulder axis at height d1 above
the base mount, Z up). The checker (check_cad.py) compares the real model
against this file.

Run:  .venv/Scripts/python.exe cad_targets.py
"""
import json
from pathlib import Path
import numpy as np

from spec import ARM
from kinematics import Arm
from mass_model import MassModel, tube_mass_per_m

arm = Arm()
OUT = Path(__file__).parent / "cad"
OUT.mkdir(exist_ok=True)

from design import DRIVES as SEL, M_DRIVE as m_drive, TUBES
mm = MassModel(layout="A_at_joints", payload=0.0, m_drive=m_drive, m_motor=m_drive * 0,
               upper_tube=TUBES["upper"], fore_tube=TUBES["fore"])

# CAD components (names Anna will use) -> mass model component names
CAD = [
    ("base_J1_drive", ["J1 drive"]),
    ("turntable_J2_drive", ["base bracket", "J2 drive"]),
    ("upper_arm", ["upper tube", "upper fittings", "cables upper"]),
    ("elbow_J3_drive", ["J3 drive"]),
    ("forearm", ["fore tube", "fore fittings", "cables fore"]),
    ("J4_roll_drive", ["J4 drive"]),
    ("wrist_J5_drive", ["J5 drive"]),
    ("J6_tool_roll", ["J6 drive"]),
    ("gripper", ["gripper"]),
]
comps = {c.name: c for c in mm.components()}
rows = []
for cad_name, names in CAD:
    cs = [comps[n] for n in names]
    m = sum(c.m for c in cs)
    x = sum(c.m * c.x for c in cs) / m
    z = sum(c.m * c.z for c in cs) / m
    rows.append(dict(name=cad_name, mass_kg=round(m, 3), link=int(cs[0].link),
                     com_home_m=[round(x, 4), 0.0, round(z, 4)]))
total = sum(r["mass_kg"] for r in rows)
geom = dict(d1=arm.d1, a2=arm.a2, d4=arm.d4, d6=arm.d6,
            joint_limits_deg=dict(zip([f"J{i}" for i in range(1, 7)],
                                      [[float(a), float(b)] for a, b in
                                       zip(np.degrees(arm.qmin), np.degrees(arm.qmax))])),
            axes_home=dict(J1=[0, 0, 0, "Z"], J2=[0, 0, arm.d1, "Y"],
                           J3=[arm.a2, 0, arm.d1, "Y"], J4=[arm.a2, 0, arm.d1, "X"],
                           J5=[arm.a2 + arm.d4, 0, arm.d1, "Y"],
                           J6=[arm.a2 + arm.d4, 0, arm.d1, "X"]),
            tcp_home=[arm.a2 + arm.d4 + arm.d6, 0, arm.d1],
            solidworks_frame="X_sw = x, Y_sw = z (up), Z_sw = -y; positive joint rotation is "
                             "right-handed about: J1 +Y_sw, J2 +Z_sw, J3 +Z_sw, J4 +X_sw, J5 +Z_sw, "
                             "J6 +X_sw (J2/J3/J5 positive = raises the TCP at home)",
            tool_x_home="+Z model = +Y_sw (gripper fingers open/close along this direction)")
json.dump(dict(components=rows, total_mass_kg=round(total, 3), geometry=geom,
               selection=SEL, tubes=dict(upper=mm.upper_tube, fore=mm.fore_tube),
               tube_mass_per_m=dict(upper=tube_mass_per_m(*mm.upper_tube),
                                    fore=tube_mass_per_m(*mm.fore_tube)),
               com_home_solidworks_mm={r["name"]: [round(r["com_home_m"][0] * 1e3, 1),
                                                   round(r["com_home_m"][2] * 1e3, 1),
                                                   round(-r["com_home_m"][1] * 1e3, 1)]
                                       for r in rows}),
          open(OUT / "cad_targets.json", "w"), indent=2)

print(f"{'component':22s} {'link':>4s} {'mass kg':>8s}   CoM at home, SOLIDWORKS frame (X, Y up, Z) [mm]")
for r in rows:
    c = r["com_home_m"]
    print(f"{r['name']:22s} {r['link']:4d} {r['mass_kg']:8.3f}   "
          f"({c[0]*1e3:6.0f}, {c[2]*1e3:5.0f}, {-c[1]*1e3 + 0.0:4.0f})")
print(f"{'TOTAL':22s} {'':4s} {total:8.3f}   (mass model: {mm.arm_mass():.3f})")
SWAX = {"X": "X", "Y": "Z", "Z": "Y"}
print("joint axes at home, SOLIDWORKS frame [mm]:")
for k, v in geom["axes_home"].items():
    print(f"  {k}: through ({v[0]*1e3:.0f}, {v[2]*1e3:.0f}, {-v[1]*1e3:.0f}) along {SWAX[v[3]]}")
print(f"TCP at home: ({(arm.a2+arm.d4+arm.d6)*1e3:.0f}, {arm.d1*1e3:.0f}, 0) mm")
print(f"tubes: upper {TUBES['upper'][0]*1e3:.0f} x {TUBES['upper'][1]*1e3:.1f}, "
      f"fore {TUBES['fore'][0]*1e3:.0f} x {TUBES['fore'][1]*1e3:.1f} mm ({TUBES['mat']} 6061-T6)")
