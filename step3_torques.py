"""Step 3 -- joint torques and mass budget; motors at the joints vs moved back.

  A. Drive-mass law: fit m = c T^b to catalogue actuators (CubeMars AK/AKH).
  B. Verify the dynamics code with independent constructions:
       mass matrix from RNEA (unit accelerations) vs sum of m Jv'Jv + Jw'IJw,
       gravity torque from RNEA vs numerical gradient of potential energy,
       tool wrench through RNEA vs J^T [F; M],
       power balance  int(tau . qd) dt = dT + dV  along a real task motion.
  C. Worst-case STATIC torques (rover tilted up to 30 deg in any direction,
     2 kg payload anywhere in the joint range; and 50 N / 3 N m tool wrench
     at every panel pose) + hand calculations.
  D. Size the drives: required rated torque = 1.5 x worst static, drive mass
     from the law -> masses change torques -> iterate to a fixed point.
     Done for layout A (drives at joints), B (motors moved back, gearboxes
     at the joints) and C (complete elbow drive at the shoulder driving the
     forearm through a parallelogram rod).
  E. Dynamic torques along task motions (quintic joint moves at the step-1
     speed limits) and a worst "full reach, max acceleration" case.
  F. Plausibility vs the published Scorpio torques (same model, their
     geometry and payload).
  Outputs: figures/step3_*.png, results/step3_pick_stow_{A,B}.csv (for the
  SOLIDWORKS Motion comparison in step 6), step3_output.txt.

Run:  .venv/Scripts/python.exe step3_torques.py > step3_output.txt   (~7 min)
"""
from pathlib import Path
import csv
import numpy as np
from scipy.optimize import minimize
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from spec import ARM, ROVER, G
from kinematics import Arm, tool_frame, D2R
from mass_model import (MassModel, CUBEMARS, C_LAW, B_LAW, SCATTER, drive_mass,
                        tube_mass_per_m)
from dynamics import ArmDynamics
from planning import TARGETS, best_in_cone, CONE, DECK

ROOT = Path(__file__).parent
FIG, RES = ROOT / "figures", ROOT / "results"
RES.mkdir(exist_ok=True)
rng = np.random.default_rng(3)
arm = Arm()
TILT = np.radians(ROVER.max_tilt_deg)
SF = ARM.torque_safety_factor
V_MAX = np.radians([30, 30, 30, 60, 60, 60.0])        # step-1 R-08
A_MAX = 2 * V_MAX                                     # reach v_max in 0.5 s
N_GEAR = np.array([100, 100, 100, 50, 50, 50.0])      # ASSUMED (step 4 fixes)
J_ROTOR = np.array([3e-5, 3e-5, 3e-5, 5e-6, 5e-6, 5e-6])   # ASSUMED kg m^2
I_ROT = N_GEAR**2 * J_ROTOR


# actuator torques tau_act = TMAP @ tau_joint. Parallelogram (layout C): the
# elbow actuator drives the absolute forearm angle p3 = q2 + q3, so
# tau_p2 = tau_q2 - tau_q3 and tau_p3 = tau_q3; actuator speed p3' = q2' + q3'.
TMAP = {"A_at_joints": np.eye(6), "B_motors_back": np.eye(6),
        "C_parallelogram": np.eye(6) + np.diag([0, -1, 0, 0, 0], 1)}
PMAP = {k: np.linalg.inv(v).T for k, v in TMAP.items()}   # p' = PMAP q'


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


def gvec(alpha, phi):
    return -G * np.array([np.sin(alpha) * np.cos(phi), np.sin(alpha) * np.sin(phi),
                          np.cos(alpha)])


# =========================================================== A. drive law
header("A. Drive-mass law from catalogue actuators")
print(f"m = {C_LAW:.3f} * T_rated^{B_LAW:.3f}  [kg, N m]; scatter x/ {SCATTER:.2f} "
      f"(1 sigma), {len(CUBEMARS)} actuators 1.3-74 N m")
for T in (5, 20, 50, 100):
    print(f"  {T:4d} N m -> {drive_mass(T):.2f} kg")

# =========================================================== B. checks
header("B. Dynamics code vs independent constructions (layout A, 2 kg payload)")
dyn = ArmDynamics(arm, MassModel(payload=ARM.payload), I_rotor=I_ROT)
eM = eG = eW = 0.0
for _ in range(200):
    q = rng.uniform(-np.pi, np.pi, 6)
    M = dyn.mass_matrix(q)
    Mr = np.column_stack([dyn.rnea(q, np.zeros(6), e, (0, 0, 0)) for e in np.eye(6)])
    eM = max(eM, np.abs(M - Mr).max() / np.abs(M).max())
    h = 1e-6
    gV = np.array([(dyn.potential(q + h * e) - dyn.potential(q - h * e)) / (2 * h)
                   for e in np.eye(6)])
    eG = max(eG, np.abs(dyn.gravity(q) - gV).max())
    F, Mo = rng.normal(size=3) * 50, rng.normal(size=3) * 3
    tw = dyn.rnea(q, np.zeros(6), np.zeros(6), (0, 0, 0), F, Mo)
    eW = max(eW, np.abs(tw - arm.jacobian(q).T @ np.r_[F, Mo]).max())
print(f"M from RNEA vs from Jacobians (200 q): max rel. error {eM:.1e}")
print(f"gravity RNEA vs -dV/dq finite diff:     max error {eG:.1e} N m")
print(f"tool wrench RNEA vs J^T [F; M]:          max error {eW:.1e} N m")


# =========================================================== motions
def quintic_move(q0, q1, dt=0.002):
    """Synchronised quintic joint move, as fast as the speed/accel limits allow."""
    D = np.abs(q1 - q0)
    T = max(np.max(1.875 * D / V_MAX), np.max(np.sqrt(5.7735 * D / A_MAX)), 0.5)
    t = np.arange(0, T + dt / 2, dt)
    s = t / T
    p = 10 * s**3 - 15 * s**4 + 6 * s**5
    pd = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
    pdd = (60 * s - 180 * s**2 + 120 * s**3) / T**2
    dq = q1 - q0
    return t, q0 + np.outer(p, dq), np.outer(pd, dq), np.outer(pdd, dq)


def wrap_near(q, ref):
    return ref + (q - ref + np.pi) % (2 * np.pi) - np.pi


def task_q(name, idx):
    q, _, _ = best_in_cone(arm, TARGETS[name][idx], CONE[name])
    return q


i_far = int(np.argmax([T[0, 3] for T in TARGETS["ground pick"]]))
q_pick = task_q("ground pick", i_far)
q_box = wrap_near(task_q("container", 1), q_pick)
panel_T = TARGETS["panel (45-90 deg)"]
q_pan0, q_pan1 = task_q("panel (45-90 deg)", 0), task_q("panel (45-90 deg)", 69)
q_pan1 = wrap_near(q_pan1, q_pan0)
MOVES = {"pick -> stow (2 kg)": (q_pick, q_box, ARM.payload),
         "stow -> pick (empty)": (q_box, q_pick, 0.0),
         "panel corner->corner": (q_pan0, q_pan1, 0.0)}


def run_move(dyn, q0, q1):
    t, Q, Qd, Qdd = quintic_move(q0, q1)
    tau = np.array([dyn.rnea(*x) for x in zip(Q, Qd, Qdd)])
    tau_g = np.array([dyn.gravity(x) for x in Q])
    return t, Q, Qd, Qdd, tau, tau_g


# power balance on the pick -> stow move
t, Q, Qd, Qdd, tau, _ = run_move(dyn, q_pick, q_box)
P = np.einsum("ij,ij->i", tau, Qd)
W = np.sum(0.5 * (P[1:] + P[:-1]) * np.diff(t))
dE = (dyn.kinetic(Q[-1], Qd[-1]) + dyn.potential(Q[-1])
      - dyn.kinetic(Q[0], Qd[0]) - dyn.potential(Q[0]))
print(f"power balance pick->stow ({t[-1]:.2f} s): work {W:.4f} J vs dT+dV {dE:.4f} J "
      f"(diff {abs(W-dE):.1e} J, trapezoid quadrature on a 2 ms grid)")


# =========================================================== C. static worst case
def static_worst(dyn, Tm=np.eye(6), n=5000):
    """Max |tau_i| over: (carry) any q within limits, rover tilt <= 30 deg any
    direction, payload as set in dyn; (push) every panel pose, no payload,
    +-50 N along the tool, +-3 N m about it, tilt <= 30 deg."""
    lo, hi = arm.qmin.copy(), arm.qmax.copy()
    phis = np.linspace(0, 2 * np.pi, 36, endpoint=False)
    gdirs = np.array([gvec(TILT, p) for p in phis] + [gvec(0, 0)])

    def tau_all(q):                       # (n_dirs, 6) torques for all tilts
        B = np.array([dyn.rnea(q, np.zeros(6), np.zeros(6), e) for e in np.eye(3)])
        return gdirs @ B @ Tm.T

    worst = np.zeros(6); arg = [None] * 6
    samples = rng.uniform(lo, hi, (n, 6)); samples[:, 0] = 0.0
    straight = np.array([[0, q2, 0, 0, q5, 0] for q2 in np.radians(np.arange(-45, 136, 15))
                         for q5 in np.radians([-90, 0, 90])])
    for q in np.vstack([samples, straight]):
        Tq = np.abs(tau_all(q)).max(0)
        for j in range(6):
            if Tq[j] > worst[j]:
                worst[j], arg[j] = Tq[j], q.copy()
    # local refinement (Nelder-Mead over q2..q6 and the tilt azimuth)
    for j in range(6):
        def f(x):
            q = np.clip(np.r_[0, x[:5]], lo, hi)
            Bq = np.array([dyn.rnea(q, np.zeros(6), np.zeros(6), e) for e in np.eye(3)])
            return -abs((gvec(TILT, x[5]) @ Bq @ Tm.T)[j])
        x0 = np.r_[arg[j][1:], 0.0]
        best = min((minimize(f, np.r_[arg[j][1:], p], method="Nelder-Mead",
                             options=dict(xatol=1e-4, fatol=1e-6, maxiter=800))
                    for p in (0, np.pi / 2, np.pi, 3 * np.pi / 2)), key=lambda r: r.fun)
        if -best.fun > worst[j]:
            worst[j], arg[j] = -best.fun, np.clip(np.r_[0, best.x[:5]], lo, hi)
    carry = worst.copy()
    # push case: panel poses, no payload
    pay = dyn.mm.payload
    dyn_np = ArmDynamics(arm, MassModel(**{**dyn.mm.__dict__, "payload": 0.0}),
                         dyn.I_rotor)
    push = np.zeros(6)
    for T in panel_T[::3]:
        q = best_in_cone(arm, T, 0)[0]
        z = T[:3, 2]
        B = np.array([dyn_np.rnea(q, np.zeros(6), np.zeros(6), e) for e in np.eye(3)])
        g_part = np.abs(gdirs @ B @ Tm.T).max(0)
        J = arm.jacobian(q)
        w_part = np.abs(Tm @ J.T @ np.r_[ARM.tip_force * z, 0, 0, 0]) + \
            np.abs(Tm @ J.T @ np.r_[0, 0, 0, ARM.tip_torque * z])
        push = np.maximum(push, g_part + w_part)
    return carry, push, arg


def hand_static(mm):
    """Straight horizontal arm from the component list (independent of RNEA)."""
    C = [c for c in mm.components() if c.link >= 2]
    t2 = G * sum(c.m * c.x for c in C)
    t3 = G * sum(c.m * (c.x - mm.a2) for c in C if c.link >= 3)
    t5 = G * sum(c.m * (c.x - mm.a2 - mm.d4) for c in C if c.link >= 5)
    t1 = np.sin(TILT) * G * sum(c.m * c.x for c in mm.components() if c.link >= 1)
    if mm.layout == "C_parallelogram":      # forearm weight acts at the elbow
        t2 = G * (sum(c.m * c.x for c in C if c.link == 2)
                  + mm.a2 * sum(c.m for c in C if c.link >= 3))
    return t1, t2, t3, t5


# =========================================================== D. sizing loop
def size_layout(layout, a2=arm.a2, d4=arm.d4, d6=arm.d6, payload=ARM.payload,
                tube_kw=None, verbose=True, the_arm=None):
    the_arm = the_arm or arm
    T_drive = np.array([30, 60, 30, 5, 5, 3.0])
    for it in range(12):
        mm = MassModel(layout=layout, a2=a2, d4=d4, tcp=d6, payload=payload,
                       T_drive=T_drive, **(tube_kw or {}))
        dy = ArmDynamics(the_arm, mm, I_rotor=I_ROT)
        carry, push, arg = static_worst(dy, TMAP[layout], n=1500 if it < 11 else 5000)
        need = SF * np.maximum(carry, push)
        need = np.maximum(need, 1.0)
        if verbose:
            print(f"  it {it}: arm {mm.arm_mass():.3f} kg | rated torque needed "
                  + " ".join(f"{x:6.1f}" for x in need))
        if np.abs(need - T_drive).max() < 0.02:
            break
        T_drive = need
    return mm, dy, carry, push, arg, need


results = {}
for layout in ("A_at_joints", "B_motors_back", "C_parallelogram"):
    header(f"C/D. Static worst case + drive sizing, layout {layout}")
    mm, dy, carry, push, arg, need = size_layout(layout)
    t1, t2, t3, t5 = hand_static(mm)
    print("worst static |tau| [N m]   J1     J2     J3     J4     J5     J6")
    print("  carry 2 kg, tilt 30  " + " ".join(f"{x:6.1f}" for x in carry))
    print("  push 50 N / 3 N m    " + " ".join(f"{x:6.1f}" for x in push))
    print(f"hand calc (straight horizontal arm): J1 = sin30*g*sum(m x) = {t1:.1f}, "
          f"J2 = {t2:.1f}, J3 = {t3:.1f}, J5 = {t5:.1f} N m"
          + ("  [C: J2 = g(sum_link2 m x + a2 sum_forearm m)]" if layout[0] == "C" else ""))
    print(f"  search/hand: J1 {carry[0]/t1:.4f}, J2 {carry[1]/t2:.4f}, "
          f"J3 {carry[2]/t3:.4f}, J5 {carry[4]/t5:.4f}")
    print(f"  worst J2 pose q = {np.round(np.degrees(arg[1]), 1)} deg")
    comps = mm.components()
    print(f"mass budget ({layout}):")
    groups = {}
    for c in comps:
        if c.name == "payload":
            continue
        k = ("drives" if ("drive" in c.name or "motor" in c.name or "gearbox" in c.name)
             else "structure" if ("tube" in c.name or "fitting" in c.name or "bracket" in c.name)
             else "transmission" if ("belt" in c.name or "shaft" in c.name)
             else c.name)
        groups[k] = groups.get(k, 0) + c.m
    for k, v in groups.items():
        print(f"  {k:14s} {v:6.2f} kg")
    print(f"  TOTAL arm      {mm.arm_mass():6.2f} kg   (target {ARM.mass_target}, "
          f"max {ARM.mass_max}; law scatter x/{SCATTER:.2f} -> "
          f"{mm.arm_mass() - sum(c.m for c in comps if 'drive' in c.name or 'motor' in c.name or 'gearbox' in c.name)*(1-1/SCATTER):.2f}"
          f"..{mm.arm_mass() + sum(c.m for c in comps if 'drive' in c.name or 'motor' in c.name or 'gearbox' in c.name)*(SCATTER-1):.2f} kg)")
    print("  drive masses [kg]: " + " ".join(f"{drive_mass(T):.2f}" for T in need))
    results[layout] = dict(mm=mm, dy=dy, carry=carry, push=push, need=need,
                           groups=groups)

# =========================================================== E. dynamics
for layout, r in results.items():
    header(f"E. Dynamic torques, layout {layout}")
    mm0 = r["mm"]
    Tm, Pm = TMAP[layout], PMAP[layout]
    peak_dyn = np.zeros(6); peak_tot = np.zeros(6); vmax = np.zeros(6)
    for name, (q0, q1, pay) in MOVES.items():
        dy = ArmDynamics(arm, MassModel(**{**mm0.__dict__, "payload": pay}), I_ROT)
        t, Q, Qd, Qdd, tau, tau_g = run_move(dy, q0, q1)
        tau, tau_g, Pd = tau @ Tm.T, tau_g @ Tm.T, Qd @ Pm.T
        d = np.abs(tau - tau_g).max(0)
        peak_dyn = np.maximum(peak_dyn, d)
        peak_tot = np.maximum(peak_tot, np.abs(tau).max(0))
        vmax = np.maximum(vmax, np.abs(Pd).max(0))
        print(f"{name:22s} {t[-1]:5.2f} s | max |tau| " +
              " ".join(f"{x:6.1f}" for x in np.abs(tau).max(0)) +
              " | inertial part " + " ".join(f"{x:5.2f}" for x in d))
        if name.startswith("pick"):
            r["traj"] = (t, Q, Qd, Qdd, tau, tau_g)
            with open(RES / f"step3_pick_stow_{layout[0]}.csv", "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["t_s"] + [f"q{i}_deg" for i in range(1, 7)]
                           + [f"tau{i}_Nm" for i in range(1, 7)])
                for k in range(0, len(t), 5):
                    w.writerow([f"{t[k]:.3f}"] + [f"{x:.4f}" for x in np.degrees(Q[k])]
                               + [f"{x:.4f}" for x in tau[k]])
    # worst dynamic: straight horizontal, max accel lifting + J1 swinging, payload
    dy = ArmDynamics(arm, MassModel(**{**mm0.__dict__, "payload": ARM.payload}), I_ROT)
    q = np.zeros(6)
    qd = V_MAX * np.array([1, 0, 0, 0, 0, 0])
    qdd = A_MAX * np.array([1, 1, 1, 1, 1, 1])
    tw = np.abs(Tm @ dy.rnea(q, qd, qdd, gvec(TILT, np.pi / 2)))
    ts = np.abs(Tm @ dy.rnea(q, np.zeros(6), np.zeros(6), gvec(TILT, np.pi / 2)))
    peak_dyn = np.maximum(peak_dyn, tw - ts)
    print(f"full reach, all joints at a_max, J1 at v_max, tilt 30: |tau| "
          + " ".join(f"{x:6.1f}" for x in tw) + "  (static same pose "
          + " ".join(f"{x:5.1f}" for x in ts) + ")")
    print(f"  of which reflected rotor inertia N^2 Jm a: "
          + " ".join(f"{x:5.2f}" for x in I_ROT * A_MAX))
    M0 = dy.mass_matrix(q)
    print(f"  inertia about J1 at full reach (links only) {M0[0,0]-I_ROT[0]:.3f} kg m^2")
    # peak = worst static anywhere + largest inertial increment seen
    r["peak_tot"] = np.maximum(r["carry"], r["push"]) + peak_dyn
    r["I1"], r["vmax"] = M0[0, 0] - I_ROT[0], vmax
    print("requirement for step 4 (actuator coordinates):")
    print("  act  rated N m (1.5 x static)  peak N m (static + inertial)  "
          "max speed rpm (task moves)  power W")
    for j in range(6):
        print(f"  J{j+1}  {r['need'][j]:10.1f}  {r['peak_tot'][j]:24.1f}  "
              f"{vmax[j]*60/(2*np.pi):22.2f}  {r['peak_tot'][j]*vmax[j]:10.1f}")

# =========================================================== F. Scorpio
header("F. Plausibility: same model with Scorpio geometry and payload")
# Scorpio (Piechota 2025): l2 405, l3+l4 425, l5+l6 320 mm, 13 kg arm,
# 50 N at the end effector; CFRP tubes 40x36 (seg. 2) and 30x26 (seg. 4).
sc_arm = Arm(a2=0.405, d4=0.425, d6=0.32)
cf = dict(upper_tube=(0.040, 0.002), fore_tube=(0.030, 0.002), tube_rho=1550.0)
mm_s = MassModel(layout="A_at_joints", a2=0.405, d4=0.425, tcp=0.32, payload=50 / G,
                 T_drive=np.array([64.3, 106.9, 53.6, 20, 17.3, 10]), gripper=0.8,
                 **cf)
dy_s = ArmDynamics(sc_arm, mm_s, I_ROT)
mass_s = mm_s.arm_mass()
t_s = np.abs(dy_s.gravity(np.zeros(6)))
print(f"our model with Scorpio's published drive torques -> arm mass {mass_s:.1f} kg "
      f"(published < 13 kg)")
mm_s0 = MassModel(**{**mm_s.__dict__, "payload": 0.0})
t_self = np.abs(ArmDynamics(sc_arm, mm_s0, I_ROT).gravity(np.zeros(6)))
t_pay = t_s - t_self
k = 13.0 / mass_s
t_13 = t_pay + k * t_self
print(f"static straight-arm torques: our masses ({mass_s:.1f} kg) | self-weight scaled "
      f"x{k:.2f} to 13 kg | published")
for name, j, pub in (("J2 shoulder (B)", 1, 106.9), ("J3 elbow (C)", 2, 53.6),
                     ("J5 wrist (E)", 4, 17.3)):
    print(f"  {name:16s} {t_s[j]:6.1f} | {t_13[j]:6.1f} | {pub:6.1f}  "
          f"(scaled/published {t_13[j]/pub:.3f})")
print(f"  J1 base (A), 30 deg tilt: sin30 x J2 = {np.sin(TILT)*t_13[1]:.1f} vs published "
      f"64.3 -- theirs is for MOVING the arm under tilt (adds acceleration/friction)")

# =========================================================== figures
# Fig 1: drive law
fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
Tc = np.array([d[1] for d in CUBEMARS]); mc = np.array([d[2] for d in CUBEMARS])
Tl = np.logspace(0, 2.2, 100)
ax[0].loglog(Tc, mc, "ko", label="CubeMars AK/AKH actuators")
for d in CUBEMARS:
    ax[0].annotate(d[0], (d[1], d[2]), fontsize=6, xytext=(3, 3), textcoords="offset points")
ax[0].loglog(Tl, C_LAW * Tl**B_LAW, "b-", label=f"fit m = {C_LAW:.3f} T^{B_LAW:.2f}")
ax[0].fill_between(Tl, C_LAW * Tl**B_LAW / SCATTER, C_LAW * Tl**B_LAW * SCATTER,
                   color="b", alpha=0.15, label="+-1 sigma")
for (lay, r), mk in zip(results.items(), ("r*", "g^", "mD")):
    ax[0].loglog(r["need"], [drive_mass(x) for x in r["need"]], mk, ms=10,
                 label=f"required drives, layout {lay[0]}")
ax[0].set_xlabel("rated torque [N m]"), ax[0].set_ylabel("actuator mass [kg]")
ax[0].set_title("Drive-mass law (motor + gearbox + driver)"), ax[0].legend(fontsize=7)
ax[0].grid(alpha=0.3, which="both")
# mass breakdown
keys = sorted({k for r in results.values() for k in r["groups"]})
bottom = np.zeros(3)
for k in keys:
    v = np.array([r["groups"].get(k, 0) for r in results.values()])
    ax[1].bar(["A: drives\nat joints", "B: motors\nmoved back",
               "C: elbow drive\nat shoulder\n(parallelogram)"], v, bottom=bottom, label=k)
    bottom += v
ax[1].axhline(ARM.mass_target, color="g", ls="--", label="target 8 kg")
ax[1].axhline(ARM.mass_max, color="r", ls="--", label="max 9 kg")
ax[1].set_ylabel("arm mass [kg]"), ax[1].legend(fontsize=7, loc="upper left", bbox_to_anchor=(1.01, 1.0))
ax[1].set_title("Mass budget after the mass-torque fixed point")
ax[1].set_ylim(0, 11)
fig.tight_layout(), fig.savefig(FIG / "step3_mass_budget.png", dpi=130)

# Fig 2: torques per joint
fig, ax = plt.subplots(figsize=(11, 4.6))
x = np.arange(6)
for k, (lay, r) in enumerate(results.items()):
    ax.bar(x + (k - 1) * 0.27, r["need"], 0.25, alpha=0.85,
           label=f"{lay}: rated required (1.5 x static)")
    ax.plot(x + (k - 1) * 0.27, r["peak_tot"], "k_", ms=12, mew=2,
            label="peak (worst static + inertial)" if k == 0 else None)
ax.plot([1, 2, 0, 4], [106.9, 53.6, 64.3, 17.3], "rx", ms=10, mew=2,
        label="Scorpio published (5 kg payload, 1.15 m; a different arm)")
ax.set_xticks(x, [f"J{i}" for i in range(1, 7)]), ax.set_ylabel("torque [N m]")
ax.set_title("Joint torque requirements"), ax.legend(fontsize=8), ax.grid(alpha=0.3, axis="y")
fig.tight_layout(), fig.savefig(FIG / "step3_torques.png", dpi=130)

# Fig 3: pick -> stow time histories (layout A)
t, Q, Qd, Qdd, tau, tau_g = results["A_at_joints"]["traj"]
fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
for j in range(6):
    ax[0].plot(t, np.degrees(Q[:, j]), label=f"q{j+1}")
    ax[1].plot(t, tau[:, j], label=f"J{j+1}")
    ax[1].plot(t, tau_g[:, j], ":", color=ax[1].lines[-1].get_color())
ax[0].set_xlabel("t [s]"), ax[0].set_ylabel("joint angle [deg]"), ax[0].legend(ncol=3)
ax[0].set_title("Pick (ground, far) -> stow (container), 2 kg, quintic moves")
ax[1].set_xlabel("t [s]"), ax[1].set_ylabel("torque [N m]"), ax[1].legend(ncol=3)
ax[1].set_title("Joint torques (solid total, dotted gravity only), layout A")
for a_ in ax:
    a_.grid(alpha=0.3)
fig.tight_layout(), fig.savefig(FIG / "step3_pick_stow.png", dpi=130)
print(f"\nfigures in {FIG}, trajectories in {RES}")
