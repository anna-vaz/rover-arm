"""Step 4 -- drivetrain trade study per joint and catalogue selection.

  A. Mechanism-level physics checks (independent hand calculations):
     lead-screw self-locking and range of a linear actuator across a joint;
     worm static irreversibility from catalogue efficiency; parallelogram
     elbow singularity -> can every task be done on ONE elbow branch?
  B. Every gear family x every joint: torque, peak, speed, range, power-off
     hold, lightest motor + pre-stage -> feasible / mass.
  C. Weighted trade matrix (precision, hold, mass, range, efficiency, cost,
     buildability/lead time) for big joints and wrist.
  D. Selection, TCP error budget (lost motion x lever arm, vs R-12 2 mm).
  E. Closure: put the REAL part masses back into the step-3 dynamics,
     recompute worst-case static + peak torques, re-check every margin.

Run:  .venv/Scripts/python.exe step4_drivetrain.py > step4_output.txt   (~3 min)
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from spec import ARM, G
from kinematics import Arm, D2R
from mass_model import MassModel
from dynamics import ArmDynamics
from drivetrain import (GEARS, NEMA17_BRK, ARCMIN, evaluate, lead_screw_self_locking,
                        linear_actuator_range)
from planning import TARGETS, feasible_solutions, best_in_cone, CONE
from loads import TMAP, static_worst, gvec, TILT

FIG = Path(__file__).parent / "figures"
rng = np.random.default_rng(4)
arm = Arm()
JN = ["J1 base yaw", "J2 shoulder", "J3 elbow", "J4 fore roll", "J5 wrist pitch", "J6 tool roll"]
V_MAX = np.radians([30, 30, 30, 60, 60, 60.0])
A_MAX = 2 * V_MAX
I_ROT = np.array([100, 100, 100, 50, 50, 50.0]) ** 2 * np.array([3e-5] * 3 + [5e-6] * 3)


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


# step-3 requirements (step3_output.txt): worst static S = max(carry, push),
# peak P = S + inertial increment, max task speed [rpm]
REQ = {
    "A_at_joints": dict(S=[22.1, 44.1, 26.6, 4.3, 4.3, 3.0], P=[26.2, 51.1, 30.6, 4.4, 5.2, 3.0],
                        rpm=[5.00, 3.26, 4.38, 2.56, 8.85, 0.89]),
    "C_parallelogram": dict(S=[19.7, 32.0, 25.1, 4.2, 4.2, 3.0], P=[23.4, 34.7, 28.8, 4.3, 5.1, 3.0],
                            rpm=[5.00, 3.26, 7.65, 2.56, 8.85, 0.89]),
}
RPM_SPEC = np.array([5, 5, 5, 10, 10, 10.0])          # step-1 R-08 minimum speeds
RANGE = {"A_at_joints": [360, 150, 294, 360, 233, 360],   # step-2 joint ranges used
         "C_parallelogram": [360, 150, 145, 360, 233, 360]}
HOLD_REQUIRED = [True, True, True, False, False, False]   # R-09 (+J1 on a 30 deg slope)

# ============================================================ A. physics checks
header("A1. Lead screw Tr12x3: self-locking and efficiency (power-screw formulas)")
lam, phi, eta = lead_screw_self_locking()
print(f"lead angle {lam:.2f} deg < friction angle {phi:.2f} deg (mu 0.10, 30 deg thread) "
      f"-> self-locking; forward efficiency {eta:.2f} (igus: 20-48 % dry)")
header("A2. Linear actuator across a joint: achievable range")
for ratio in (1.5, 1.8, 2.0):
    rng_deg, thmin = linear_actuator_range(ratio)
    print(f"extended/retracted length {ratio:.1f}: theta {thmin:5.1f}..150 deg -> range "
          f"{rng_deg:5.1f} deg; moment arm at 150 deg = cos(75) = 0.26 x pin distance")
print("-> J2 needs 150 deg, J3 294 deg (step 2): linear actuators cannot cover them")
header("A3. Worm NMRV030 i=50: static irreversibility (catalogue mesh data)")
print("lead angle 3 deg 12', eta_dynamic 0.56, eta_static 0.31 < 0.5 -> statically "
      "irreversible (holds without power); NOT guaranteed under vibration/shock")
print("back-driving check: eta_back ~ 2 - 1/eta_s = "
      f"{2 - 1/0.31:.2f} < 0 -> load cannot drive the worm")
header("A4. Parallelogram elbow (layout C): can all tasks use ONE elbow branch?")
for lo, hi in ((15, 160), (-160, -15)):
    a2 = Arm(qmin=arm.qmin.copy(), qmax=arm.qmax.copy())
    a2.qmin[2], a2.qmax[2] = lo * D2R, hi * D2R
    bad = {}
    for name, Ts in TARGETS.items():
        for T in Ts:
            if len(feasible_solutions(a2, T)) == 0 and best_in_cone(a2, T, CONE[name])[0] is None:
                bad[name] = bad.get(name, 0) + 1
    print(f"q3 in [{lo}, {hi}] deg: unreachable targets {sum(bad.values())} {bad}")

# ============================================================ B. feasibility
header("B. Every gear family x every joint (lightest feasible motor/pre-stage)")
EVAL = {}
for layout, req in REQ.items():
    print(f"\n--- layout {layout}")
    for j in range(6):
        rpm = max(req["rpm"][j], RPM_SPEC[j])
        row = []
        for g in GEARS:
            r = evaluate(g, req["S"][j], req["P"][j], rpm, RANGE[layout][j])
            if HOLD_REQUIRED[j] and not r["hold"]:
                r["fails"] = r["fails"] + ["no power-off hold"]
            EVAL[(layout, j, g.name)] = r
            row.append(r)
        ok = [r for r in row if not r["fails"]]
        print(f"{JN[j]:15s} S {req['S'][j]:5.1f} P {req['P'][j]:5.1f} rpm {rpm:4.1f}: "
              + ("; ".join(f"{r['gear'].family} {r['mass']:.2f} kg"
                           + (f" ({r['motor'].name.split()[0]} x{r['k']})" if r.get('motor') else "")
                           for r in ok) or "NONE"))
        for r in row:
            if r["fails"]:
                print(f"     x {r['gear'].name[:38]:38s} " + ", ".join(r["fails"]))

# ============================================================ C. trade matrix
header("C. Weighted trade matrix")
LEVER = np.array([0.97, 0.97, 0.58, 0.18, 0.18, 0.0])   # TCP lever arm at full reach [m]
W = dict(precision=0.25, hold=0.15, mass=0.15, range=0.15, efficiency=0.05,
         cost=0.10, buildability=0.15)
COST = dict(HD=1, PL=4, WG=5, CY=3, AK=4, LS=5)          # 5 = cheapest (ASSUMED, relative)
BUILD = dict(HD=2, PL=5, WG=4, CY=2, AK=5, LS=4)         # HD: >12-week lead time [17]; CY: machining


def score_family(layout, j, gears):
    rows = []
    for g in gears:
        r = EVAL[(layout, j, g.name)]
        tcp_mm = g.lost_motion * LEVER[j] * 1e3
        rows.append(dict(name=g.name, fam=g.family, mass=r["mass"], tcp=tcp_mm,
                         hold=5 if g.self_locking else (5 if r["hold"] else 1),
                         range=5 if g.range_deg >= RANGE[layout][j] else 1,
                         eff=g.eta, cost=COST[g.family], build=BUILD[g.family],
                         feasible=not [f for f in r["fails"] if "range" not in f and "hold" not in f]))
    m = np.array([r["mass"] for r in rows], float)
    m = np.where(np.isnan(m), np.nanmax(m), m)
    for r, mi in zip(rows, m):
        lin = lambda x, lo, hi: 1 + 4 * (hi - x) / (hi - lo) if hi > lo else 5
        r["s_mass"] = lin(mi, m.min(), m.max())
        r["s_prec"] = 5 if r["tcp"] <= 0.5 else 4 if r["tcp"] <= 1 else 3 if r["tcp"] <= 2 \
            else 2 if r["tcp"] <= 5 else 1
        r["s_eff"] = 1 + 4 * (r["eff"] - 0.4) / 0.45
        r["total"] = (W["precision"] * r["s_prec"] + W["hold"] * r["hold"] + W["mass"] * r["s_mass"]
                      + W["range"] * r["range"] + W["efficiency"] * r["s_eff"]
                      + W["cost"] * r["cost"] + W["buildability"] * r["build"])
    return rows


big = [g for g in GEARS if g.name.endswith("big joints") or g.family in ("HD", "PL", "WG", "LS")
       or g.name.startswith("CubeMars AK80")]
wrist = [g for g in GEARS if g.name.endswith("wrist") or g.family in ("PL", "WG")
         or g.name.startswith("CubeMars AK45")]
MATRIX = {}
for title, layout, j, gears in (("big joints (J2, layout A)", "A_at_joints", 1, big),
                                ("wrist (J5)", "A_at_joints", 4, wrist)):
    rows = score_family(layout, j, gears)
    MATRIX[title] = rows
    print(f"\n{title}: weights {W}")
    print(f"{'option':48s} feas  mass  TCP mm  prec hold mass rng  eff cost bld  TOTAL")
    for r in sorted(rows, key=lambda r: -r["total"]):
        print(f"{r['name'][:48]:48s} {'yes' if r['feasible'] else 'NO ':3s} "
              f"{r['mass']:5.2f} {r['tcp']:7.2f}  {r['s_prec']:4.0f} {r['hold']:4.0f} "
              f"{r['s_mass']:4.1f} {r['range']:3.0f} {r['s_eff']:4.1f} {r['cost']:4.0f} "
              f"{r['build']:3.0f}  {r['total']:5.2f}")

# ============================================================ D. selection
header("D. Selection per joint (feasible + required hold, best score, then lightest)")


def select(layout):
    sel = []
    for j in range(6):
        cands = []
        for g in GEARS:
            r = EVAL[(layout, j, g.name)]
            if r["fails"]:
                continue
            rows = score_family(layout, j, [x for x in GEARS])
            s = [x for x in rows if x["name"] == g.name][0]["total"]
            cands.append((round(s, 2), -r["mass"], r))
        cands.sort(key=lambda c: (c[0], c[1]), reverse=True)
        sel.append(cands[0][2])
    return sel


SEL = {lay: select(lay) for lay in REQ}
for lay, sel in SEL.items():
    print(f"\n--- {lay}")
    for j, r in enumerate(sel):
        g = r["gear"]
        mot = f" + {r['motor'].name} x{r['k']} pre-stage" if r.get("motor") else ""
        print(f"{JN[j]:15s} {g.name}{mot} | {r['mass']:.2f} kg"
              + (f" | motor needs {r['T_motor_need']:.2f} N m at {r['n_in']:.0f} rpm"
                 if r.get("T_motor_need") else ""))
    tcp = np.array([r["gear"].lost_motion for r in sel]) * LEVER * 1e3
    print(f"TCP lost-motion budget [mm] per joint {np.round(tcp, 2)}: linear sum "
          f"{tcp.sum():.2f}, RSS {np.sqrt((tcp**2).sum()):.2f} (R-12: 2 mm)")
enc_bits = 14
print(f"encoder: {enc_bits}-bit output encoder at 0.97 m -> "
      f"{2*np.pi/2**enc_bits*0.97*1e3:.2f} mm per count; 18-bit (Scorpio) "
      f"{2*np.pi/2**18*0.97*1e3:.3f} mm")

# ============================================================ E. closure
header("E. Closure: real part masses -> step-3 dynamics -> re-check margins")
MOTOR_POS = {}
RESULT = {}
for lay, sel in SEL.items():
    m_drive = np.array([r["mass"] for r in sel])
    m_motor = np.array([r["m_motor"] for r in sel])
    mm = MassModel(layout=lay, payload=ARM.payload, m_drive=m_drive, m_motor=m_motor)
    dy = ArmDynamics(arm, mm, I_ROT)
    carry, push, _ = static_worst(dy, TMAP[lay], n=3000, rng=rng)
    S = np.maximum(carry, push)
    Tm = TMAP[lay]
    q0 = np.zeros(6)
    tw = np.abs(Tm @ dy.rnea(q0, V_MAX * np.eye(6)[0], A_MAX, gvec(TILT, np.pi / 2)))
    ts = np.abs(Tm @ dy.rnea(q0, np.zeros(6), np.zeros(6), gvec(TILT, np.pi / 2)))
    P = S + (tw - ts)
    print(f"\n--- {lay}: arm mass with real parts {mm.arm_mass():.2f} kg "
          f"(step 3 law estimate {'7.06' if lay[0]=='A' else '7.21'} kg; target 8, max 9)")
    print(f"{'joint':15s} {'S new':>6s} {'P new':>6s} | {'cont':>5s} {'peak':>5s} | margin "
          f"cont/S  peak/(1.5P)  hold/S")
    rows = []
    for j, r in enumerate(sel):
        g = r["gear"]
        if r.get("motor"):
            hold = np.inf if g.self_locking else r["motor"].brake * g.N * r["k"]
        elif g.family == "PL":
            hold = 2.0 * g.N
        else:
            hold = g.backdrive_T or 0.0
        mc, mp, mh = g.T_cont / S[j], g.T_peak / (1.5 * P[j]), hold / max(S[j], 1e-9)
        rows.append((mc, mp, mh))
        print(f"{JN[j]:15s} {S[j]:6.1f} {P[j]:6.1f} | {g.T_cont:5.1f} {g.T_peak:5.1f} | "
              f"{mc:6.2f}  {mp:10.2f}  {mh:8.2f}"
              + ("  <-- FAIL" if (mc < 1 or mp < 1 or (HOLD_REQUIRED[j] and mh < 1)) else ""))
    RESULT[lay] = dict(mass=mm.arm_mass(), S=S, P=P, margins=np.array(rows), sel=sel)

# plan B: no harmonic drives (cost / >12-week lead time) -> custom cycloids J1-J3
cy_big = [g for g in GEARS if g.name.endswith("big joints")][0]
selB = list(SEL["A_at_joints"])
for j in range(3):
    selB[j] = EVAL[("A_at_joints", j, cy_big.name)]
mmB = MassModel(layout="A_at_joints", payload=ARM.payload,
                m_drive=np.array([r["mass"] for r in selB]),
                m_motor=np.array([r["m_motor"] for r in selB]))
dyB = ArmDynamics(arm, mmB, I_ROT)
cB, pB, _ = static_worst(dyB, np.eye(6), n=3000, rng=rng)
SB = np.maximum(cB, pB)
print(f"\n--- plan B (layout A, custom cycloids on J1-J3): arm {mmB.arm_mass():.2f} kg "
      f"(max {ARM.mass_max}) | static J1-J3 {np.round(SB[:3], 1)} vs cycloid rating "
      f"{cy_big.T_cont} N m | TCP RSS "
      f"{np.sqrt(((np.array([r['gear'].lost_motion for r in selB]) * LEVER * 1e3)**2).sum()):.2f} mm")

# ============================================================ figures
fig, ax = plt.subplots(1, 2, figsize=(17, 5.0), gridspec_kw=dict(wspace=0.75))
for a_, (title, rows) in zip(ax, MATRIX.items()):
    rows = sorted(rows, key=lambda r: r["total"])
    crit = ["s_prec", "hold", "s_mass", "range", "s_eff", "cost", "build"]
    M = np.array([[r[c] for c in crit] for r in rows])
    im = a_.imshow(M, cmap="RdYlGn", vmin=1, vmax=5, aspect="auto")
    a_.set_xticks(range(len(crit)), ["precision\n0.25", "hold\n0.15", "mass\n0.15", "range\n0.15",
                                     "effic.\n0.05", "cost\n0.10", "build\n0.15"], fontsize=8)
    a_.set_yticks(range(len(rows)), [f"{r['name'][:34]}  [{r['total']:.2f}]"
                                     + ("" if r["feasible"] else " (fails torque)") for r in rows],
                  fontsize=7)
    for (i, k), v in np.ndenumerate(M):
        a_.text(k, i, f"{v:.0f}" if v == int(v) else f"{v:.1f}", ha="center", va="center", fontsize=7)
    a_.set_title(f"Trade matrix: {title}")
fig.colorbar(im, ax=ax, shrink=0.8, label="score (5 = best)")
fig.savefig(FIG / "step4_trade_matrix.png", dpi=130, bbox_inches="tight")

fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
x = np.arange(6)
for k, (lay, R) in enumerate(RESULT.items()):
    ax[0].bar(x + (k - 0.5) * 0.38, np.minimum(R["margins"][:, 0], 4), 0.36,
              label=f"{lay}: continuous / static")
    ax[0].plot(x + (k - 0.5) * 0.38, np.minimum(R["margins"][:, 1], 4), "k_", ms=14, mew=2,
               label="peak / (1.5 x peak load)" if k == 0 else None)
ax[0].axhline(1, color="r", ls="--")
ax[0].set_xticks(x, [j.split()[0] for j in JN]), ax[0].set_ylabel("margin (capped at 4)")
ax[0].set_title("Selected parts with their own mass: torque margins"), ax[0].legend(fontsize=8)
# TCP error budget for three drivetrain philosophies
phil = {"all planetary geared steppers (1.6 deg)": [1.6 * 60] * 3 + [60] * 3,
        "worm J1-J3 (30') + AK wrist (12')": [30] * 3 + [12] * 3,
        "harmonic J1-J3 (1.5') + AK wrist (12')": [1.5] * 3 + [12] * 3}
for k, (nm, am) in enumerate(phil.items()):
    e = np.array(am) * ARCMIN * LEVER * 1e3
    ax[1].bar(k, np.sqrt((e**2).sum()), color=["tab:red", "tab:orange", "tab:green"][k])
    ax[1].text(k, np.sqrt((e**2).sum()) * 1.05, f"{np.sqrt((e**2).sum()):.1f} mm", ha="center")
ax[1].axhline(2, color="k", ls="--", label="R-12 repeatability 2 mm")
ax[1].set_yscale("log"), ax[1].set_ylabel("TCP error from lost motion, RSS [mm]")
ax[1].set_xticks(range(3), [p.replace(" + ", "\n+ ") for p in phil], fontsize=8)
ax[1].set_title("Why backlash decides the gear type"), ax[1].legend()
fig.tight_layout(), fig.savefig(FIG / "step4_margins_precision.png", dpi=130)
print(f"\nfigures in {FIG}")
