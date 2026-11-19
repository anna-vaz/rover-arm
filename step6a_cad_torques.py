"""Step 6a -- worst-case joint torques with the CAD mass properties.

Same load cases and the same search as steps 3/4 (loads.static_worst: any pose
within the joint limits, rover tilt <= 30 deg in any direction, 2 kg payload;
panel push 50 N + 3 N m without payload) and the same dynamic-peak case
(step 4 E: fastest joint move from home at the speed/acceleration limits),
but every link's mass, CoM and inertia now comes from the SOLIDWORKS model
(results/cad_link_params.json, written by check_cad.py).

Independent checks
  1. RNEA gravity at home == sum m g x over the CAD links (statics by hand).
  2. Straight-arm hand formulas for the worst carry case: J2, J3, J5 =
     g * sum m (x - x_joint), J1 = sin(30 deg) * g * sum m x  (arm horizontal,
     tilt about the arm's axis... see the note in the output).
  3. The search must never return LESS than the hand value (it includes
     the straight-arm poses).

Run:  .venv/Scripts/python.exe step6a_cad_torques.py > step6a_output.txt   (~2 min)
"""
import json
from pathlib import Path
import numpy as np

from spec import ARM, G
from kinematics import Arm
from loads import static_worst, gvec, TILT
from step6_verify import dynamics_from

ROOT = Path(__file__).parent
arm = Arm()
JN = ["J1 base yaw", "J2 shoulder", "J3 elbow", "J4 fore roll", "J5 wrist pitch", "J6 tool roll"]
V_MAX = np.radians([30, 30, 30, 60, 60, 60.0])
A_MAX = 2 * V_MAX
I_ROT = np.array([100, 100, 100, 50, 50, 50.0]) ** 2 * np.array([3e-5] * 3 + [5e-6] * 3)   # as step 4
SW2M = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])

# selected parts (step 4): continuous / repeated-peak output torque, power-off hold torque
PARTS = [
    ("Harmonic CSF-20-100", 40, 82, 0.50 * 100 * 1),    # NEMA17 brake 0.5 N m x 100, direct
    ("Harmonic CSF-25-100", 67, 108, 0.50 * 100 * 2),   # x 2:1 belt; peak = avg-torque limit
    ("Harmonic CSF-20-100", 40, 82, 0.50 * 100 * 2),
    ("cycloid 25:1 (custom)", 10, 20, 0.50 * 25),
    ("cycloid 25:1 (custom)", 10, 20, 0.50 * 25),
    ("CubeMars AK45-36", 8, 24, 0.8),                   # back-drive torque, no brake
]
HOLD_REQUIRED = [True, True, True, False, False, False]
STEP4 = dict(S=[22.1, 44.1, 26.6, 4.3, 4.3, 3.0], P=[26.2, 51.1, 30.6, 4.4, 5.2, 3.0])


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


params = json.load(open(ROOT / "results" / "cad_link_params.json"))
no_pay = {k: v for k, v in params.items() if not k.startswith("payload")}
dy = dynamics_from(params)                     # payload merged into link 6
dy_np = dynamics_from(no_pay)
for d in (dy, dy_np):
    d.I_rotor = I_ROT

header("Inputs: CAD link mass properties")
tot = 0.0
for k, v in params.items():
    c = SW2M.T @ np.array(v["com_model_m"]) * 1e3
    print(f"  {k:14s} {v['mass']:6.3f} kg  CoM SW ({c[0]:6.1f}, {c[1]:6.1f}, {c[2]:6.1f}) mm")
    tot += v["mass"] if not k.startswith("payload") else 0
print(f"  arm {tot:.3f} kg + payload {params['payload_2kg']['mass']:.3f} kg")

header("Check 1: gravity at home, RNEA vs hand statics (sum m g x)")
tau0 = dy.rnea(np.zeros(6), np.zeros(6), np.zeros(6))
xs = {k: np.array(v["com_model_m"])[0] for k, v in params.items()}
L = {k: v["link"] for k, v in params.items()}
hand = {}
for j, x_j in ((1, 0.0), (2, arm.a2), (4, arm.a2 + arm.d4)):
    hand[j] = G * sum(params[k]["mass"] * (xs[k] - x_j) for k in params if L[k] > j)
    print(f"  {JN[j]:15s} RNEA {tau0[j]:8.3f}  hand {hand[j]:8.3f} N m  diff {abs(tau0[j]-hand[j]):.1e}")
h1 = np.sin(TILT) * G * sum(params[k]["mass"] * xs[k] for k in params if L[k] >= 1)
print(f"  J1 hand (arm straight, 30 deg roll of the rover about the arm-normal axis): "
      f"sin30 g sum m x = {h1:.3f} N m")

header("Worst-case static search (same as steps 3/4, CAD masses)")
carry, push, arg = static_worst(dy, np.eye(6), n=5000, rng=np.random.default_rng(6), dyn_push=dy_np)
S = np.maximum(carry, push)
print("joint            carry   push   worst  | hand (straight arm)")
for j in range(6):
    hv = {0: h1, 1: hand[1], 2: hand[2], 4: hand[4]}.get(j)
    print(f"  {JN[j]:15s} {carry[j]:6.2f} {push[j]:6.2f} {S[j]:7.2f}  | "
          + (f"{hv:6.2f}  search/hand {carry[j]/hv:.4f}" if hv else "-"))
    if hv:
        assert carry[j] >= hv - 1e-6, "search found less than the straight-arm hand value"

header("Dynamic peak (step 4 E case: J1 at speed/accel limits, 30 deg tilt, home pose)")
q0 = np.zeros(6)
tw = np.abs(dy.rnea(q0, V_MAX * np.eye(6)[0], A_MAX, gvec(TILT, np.pi / 2)))
ts = np.abs(dy.rnea(q0, np.zeros(6), np.zeros(6), gvec(TILT, np.pi / 2)))
P = S + (tw - ts)
print("  inertial increment [N m] " + " ".join(f"{x:5.2f}" for x in tw - ts))

header("Margins of the selected parts (criteria as in step 4)")
print("joint            part                    S CAD  (step4)  P CAD | cont/S  peak/1.5P  hold/S")
fail = False
rows = []
for j, (nm, Tc, Tp, Th) in enumerate(PARTS):
    mc, mp, mh = Tc / S[j], Tp / (1.5 * P[j]), Th / S[j]
    bad = mc < 1 or mp < 1 or (HOLD_REQUIRED[j] and mh < 1.2)
    fail |= bad
    rows.append(dict(joint=JN[j], part=nm, S=S[j], P=P[j], S_step4=STEP4["S"][j],
                     cont_over_S=mc, peak_over_1p5P=mp, hold_over_S=mh))
    print(f"  {JN[j]:15s} {nm:22s} {S[j]:6.2f} ({STEP4['S'][j]:5.1f}) {P[j]:6.2f} | {mc:6.2f}  {mp:9.2f}  {mh:6.2f}"
          + ("  <-- FAIL" if bad else ""))
print("\nverdict: " + ("a margin is below its limit" if fail else
                       "all parts pass (cont >= S, peak >= 1.5 P, hold >= 1.2 S on J1-J3)"))
json.dump(dict(S=S.tolist(), P=P.tolist(), margins=rows, arm_mass=tot),
          open(ROOT / "results" / "step6a_cad_torques.json", "w"), indent=2)
