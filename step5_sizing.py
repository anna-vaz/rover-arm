"""Step 5a -- structural sizing before CAD (hand calculations).

The step-3/4 tubes (Al 6061, 40x2 and 35x2 mm) were sized for MASS only.
Before Anna draws them, check them against the structural requirements:

  A. Interface wrenches (force + moment) at the joints for the governing
     load cases, from the component masses. Check: the moment about each
     joint axis equals the step-3 RNEA torque (independent formulation).
  B. Tube strength: bending + torsion, von Mises, FS vs 6061-T6 yield (R-16).
  C. TCP sag budget (R-11 <= 3 mm): tube bending (numerical double
     integration of M/EI, checked against PL^3/3EI) + gear wind-up from the
     catalogue torsional-stiffness curves.
  D. Tube trade: diameter x wall -> sag, mass; choose the lightest pair that
     meets 3 mm, then re-run the step-3 worst-case torques with it and
     re-check the step-4 margins.
  E. First vertical-plane natural frequency: eigenvalues of K vs M(q)
     (joint springs + rigid links), checked by Rayleigh f ~ sqrt(g/delta)/2pi.
  F. Load table for the step-6 FEA (per link: fixture, interface loads,
     expected reaction) -> results/step5_fea_loads.json.

Run:  .venv/Scripts/python.exe step5_sizing.py > step5_output.txt   (~1 min)
"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from spec import ARM, G
from kinematics import Arm
from mass_model import MassModel, tube_mass_per_m
from dynamics import ArmDynamics
from loads import static_worst, gvec, TILT
from design import M_DRIVE, gear_twist, JOINT_GEAR, TUBES
from drivetrain import GEARS

FIG = Path(__file__).parent / "figures"
RES = Path(__file__).parent / "results"
RES.mkdir(exist_ok=True)
arm = Arm()
E_AL, FTY_AL = 68.9e9, 276e6          # 6061-T6 [30]
G_AL = 26e9
E_CF, RHO_CF = 110e9, 1550.0     # pultruded/roll-wrapped UD-dominated CFRP tube (ASSUMED)
SF = ARM.structural_sf


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


MAT = {"Al": (E_AL, 2700.0), "CFRP": (E_CF, RHO_CF)}


def model(tubes, payload=ARM.payload):
    return MassModel(layout="A_at_joints", payload=payload, m_drive=M_DRIVE,
                     m_motor=M_DRIVE * 0, upper_tube=tubes["upper"], fore_tube=tubes["fore"],
                     tube_rho=MAT[tubes.get("mat", "Al")][1])


def comp_world(mm, q):
    """World position of every component at q (mass model gives home x, z)."""
    F0, Fq = arm.frames(np.zeros(6)), arm.frames(q)
    out = []
    for c in mm.components():
        p = np.array([c.x, 0.0, arm.d1 if c.z is None else c.z, 1.0])
        k = int(c.link)
        out.append((c, (Fq[k] @ np.linalg.solve(F0[k], p))[:3]))
    return out


def wrench_at(mm, q, joint, g_vec, f_tip=np.zeros(3), n_tip=np.zeros(3)):
    """Force and moment that the distal side applies to the joint `joint`
    (1..6), about the joint origin, world frame (static)."""
    o = arm.frames(q)[joint - 1][:3, 3]
    F, M = np.zeros(3), np.zeros(3)
    for c, p in comp_world(mm, q):
        if c.link >= joint:
            f = c.m * np.asarray(g_vec)
            F += f
            M += np.cross(p - o, f)
    tcp = arm.fk(q)[:3, 3]
    F += f_tip
    M += np.cross(tcp - o, f_tip) + n_tip
    return F, M


def tube_props(D, t):
    d = D - 2 * t
    I = np.pi * (D**4 - d**4) / 64
    return I, I / (D / 2), 2 * I     # I, Z, J


# ============================================================ A. wrenches
mm0 = model(dict(upper=(0.040, 0.002), fore=(0.035, 0.002)))
dy0 = ArmDynamics(arm, mm0)
header("A. Interface wrenches; check vs RNEA (independent formulation)")
rng = np.random.default_rng(5)
err = 0.0
for _ in range(200):
    q = rng.uniform(arm.qmin, arm.qmax)
    gv = gvec(TILT, rng.uniform(0, 2 * np.pi))
    tau = dy0.rnea(q, np.zeros(6), np.zeros(6), gv)
    Fr = arm.frames(q)
    for j in range(1, 7):
        _, M = wrench_at(mm0, q, j, gv)
        err = max(err, abs(-M @ Fr[j - 1][:3, 2] - tau[j - 1]))
print(f"tau_j = -M_j . z_j vs RNEA over 200 random poses and tilts: max error {err:.1e} N m")

q_h = np.zeros(6)                          # straight horizontal arm: max bending
CASES = {
    "carry: horizontal arm, 2 kg, 1 g": (q_h, (0, 0, -G), np.zeros(3), np.zeros(3), ARM.payload),
    "push: horizontal arm, 50 N along tool + 3 N m, 1 g": (
        q_h, (0, 0, -G), np.array([ARM.tip_force, 0, 0]), np.array([ARM.tip_torque, 0, 0]), 0.0),
    "side load: horizontal arm, 50 N lateral at TCP": (
        q_h, (0, 0, -G), np.array([0, ARM.tip_force, 0]), np.zeros(3), 0.0),
}

# ============================================================ B. strength
header("B. Tube strength at the joint-side roots (von Mises, 6061-T6 yield 276 MPa)")


def strength(tubes, verbose=True):
    rows = []
    for name, (q, gv, ft, nt, pay) in CASES.items():
        mm = model(tubes, pay)
        for j, key, x_root in ((2, "upper", 0.0), (3, "fore", arm.a2)):
            F, M = wrench_at(mm, q, j, gv, ft, nt)
            D, t = tubes[key]
            I, Z, Jp = tube_props(D, t)
            A = np.pi * (D**2 - (D - 2 * t)**2) / 4
            # tube axis = world x at q = 0: bending = My, Mz; torsion = Mx; axial = Fx
            Mb = np.hypot(M[1], M[2])
            sig = Mb / Z + abs(F[0]) / A
            tau = abs(M[0]) * (D / 2) / Jp + 2 * np.hypot(F[1], F[2]) / A
            vm = np.sqrt(sig**2 + 3 * tau**2)
            rows.append((name, key, Mb, M[0], vm, FTY_AL / vm))
            if verbose:
                print(f"{name[:44]:44s} {key:5s} tube {D*1e3:.0f}x{t*1e3:.1f}: bend {Mb:5.1f} N m, "
                      f"torsion {M[0]:5.2f} N m -> vM {vm/1e6:5.1f} MPa, FS {FTY_AL/vm:5.1f}")
    return rows


strength(dict(upper=(0.040, 0.002), fore=(0.035, 0.002)))
print(f"=> strength is not the issue (FS >> {SF}); the tubes are stiffness-driven")


# ============================================================ C. sag budget
def sag(tubes, payload=ARM.payload, verbose=False, n=4001, rigid_joints=False):
    """Vertical TCP sag of the horizontal arm (q = 0), gravity -Z.
    Beam from the J2 axis (x = 0) to the TCP; tube EI between joint axes
    (modules counted as tube: conservative), wrist beyond J5 rigid.
    Joint wind-up at J2, J3, J5 from the catalogue curves."""
    mm = model(tubes, payload)
    L = arm.a2 + arm.d4 + arm.d6
    x = np.linspace(0, L, n)
    # bending moment M(x) = sum over components distal of x of m g (x_k - x)
    M = np.zeros_like(x)
    for c in mm.components():
        if c.link < 2:
            continue
        w = c.m * G
        if c.L > 0:                        # distributed tube weight: 200 slices
            xs = c.x - c.L / 2 + (np.arange(200) + 0.5) * c.L / 200
            for xk in xs:
                M += np.where(x < xk, w / 200 * (xk - x), 0.0)
        else:
            M += np.where(x < c.x, w * (c.x - x), 0.0)
    E = MAT[tubes.get("mat", "Al")][0]
    EI = np.where(x <= arm.a2, E * tube_props(*tubes["upper"])[0],
                  np.where(x <= arm.a2 + arm.d4, E * tube_props(*tubes["fore"])[0], 1e12))
    kappa = M / EI
    slope = np.concatenate([[0], np.cumsum(0.5 * (kappa[1:] + kappa[:-1]) * np.diff(x))])
    if not rigid_joints:
        for j, xj in (("J2", 0.0), ("J3", arm.a2), ("J5", arm.a2 + arm.d4)):
            Mj = np.interp(xj, x, M)
            slope += np.where(x >= xj, gear_twist(Mj, JOINT_GEAR[j]), 0.0)
    defl = np.concatenate([[0], np.cumsum(0.5 * (slope[1:] + slope[:-1]) * np.diff(x))])
    parts = {}
    if verbose or True:
        tip_b = 0.0
        sl = np.concatenate([[0], np.cumsum(0.5 * (kappa[1:] + kappa[:-1]) * np.diff(x))])
        tip_b = np.sum(0.5 * (sl[1:] + sl[:-1]) * np.diff(x))
        parts["tubes"] = tip_b
        for j, xj in (("J2", 0.0), ("J3", arm.a2), ("J5", arm.a2 + arm.d4)):
            parts[j] = gear_twist(np.interp(xj, x, M), JOINT_GEAR[j]) * (L - xj)
            parts[j + "_T"] = np.interp(xj, x, M)
    return defl[-1], parts, (x, M, defl)


header("C. TCP sag budget, horizontal arm, 2 kg (R-11: <= 3 mm)")
# check the integrator on a textbook case: uniform cantilever, tip load only
P_, L_, EI_ = 20.0, 0.97, E_AL * tube_props(0.04, 0.002)[0]
xx = np.linspace(0, L_, 4001)
kk = P_ * (L_ - xx) / EI_
ss = np.concatenate([[0], np.cumsum(0.5 * (kk[1:] + kk[:-1]) * np.diff(xx))])
dd = np.sum(0.5 * (ss[1:] + ss[:-1]) * np.diff(xx))
print(f"integrator check: 20 N tip load on a 0.97 m 40x2 tube: {dd*1e3:.4f} mm vs PL^3/3EI "
      f"{P_*L_**3/(3*EI_)*1e3:.4f} mm")
for nm, tb in (("step 3/4 tubes", dict(upper=(0.040, 0.002), fore=(0.035, 0.002))),):
    d, parts, _ = sag(tb)
    print(f"{nm}: total sag {d*1e3:.2f} mm = tubes {parts['tubes']*1e3:.2f} + J2 gear "
          f"{parts['J2']*1e3:.2f} (T {parts['J2_T']:.1f} N m) + J3 gear {parts['J3']*1e3:.2f} "
          f"(T {parts['J3_T']:.1f}) + J5 {parts['J5']*1e3:.2f} (T {parts['J5_T']:.1f})")
    print(f"  J2 moment check: beam M(0) = {parts['J2_T']:.2f} N m vs RNEA gravity torque "
          f"{abs(ArmDynamics(arm, model(tb)).gravity(np.zeros(6))[1]):.2f} N m")

# ============================================================ D. tube trade
header("D. Tube trade (both tubes same wall; forearm D = upper D - 10 mm)")
cands = []
for mat in ("Al", "CFRP"):
    for D in (0.040, 0.045, 0.050, 0.055, 0.060, 0.065, 0.070):
        for t in (0.0015, 0.002, 0.003):
            tb = dict(upper=(D, t), fore=(D - 0.010, t), mat=mat)
            d, parts, _ = sag(tb)
            rho = MAT[mat][1]
            m_t = tube_mass_per_m(D, t, rho) * arm.a2 + tube_mass_per_m(D - 0.01, t, rho) * arm.d4
            cands.append((D, t, d, parts["tubes"], m_t, mat))
LIM = 0.95 * ARM.deflection_max          # keep 5 % margin on R-11
print(f"{'mat':5s} {'upper':>8s} {'fore':>8s} {'sag mm':>7s} {'tubes mm':>8s} {'tube kg':>7s}")
for D, t, d, dt_, m_t, mat in cands:
    print(f"{mat:5s} {D*1e3:5.0f}x{t*1e3:.1f} {(D-0.01)*1e3:5.0f}x{t*1e3:.1f} {d*1e3:7.2f} "
          f"{dt_*1e3:8.2f} {m_t:7.3f}" + ("  <- meets 3 mm - 5 %" if d <= LIM else ""))
for mat in ("Al", "CFRP"):
    ok = [c for c in cands if c[2] <= LIM and c[5] == mat]
    b = min(ok, key=lambda c: c[4])
    print(f"lightest {mat} pair with sag <= {LIM*1e3:.2f} mm: {b[0]*1e3:.0f}x{b[1]*1e3:.1f} / "
          f"{(b[0]-0.01)*1e3:.0f}x{b[1]*1e3:.1f}, sag {b[2]*1e3:.2f} mm, {b[4]:.3f} kg")
    if mat == "Al":
        best = b
print("baseline = aluminium (clamped/pinned fittings, no bonding); CFRP = lighter option "
      "that needs bonded inserts")
print(f"design.TUBES = {TUBES}")
dT, partsT, (xT, MT, defT) = sag(TUBES)
assert abs(TUBES["upper"][0] - best[0]) < 1e-9 and abs(TUBES["upper"][1] - best[1]) < 1e-9, \
    "design.TUBES differs from the chosen tubes -- update design.py"
print(f"chosen: sag {dT*1e3:.2f} mm = tubes {partsT['tubes']*1e3:.2f} + J2 {partsT['J2']*1e3:.2f} "
      f"+ J3 {partsT['J3']*1e3:.2f} + J5 {partsT['J5']*1e3:.2f}; rigid joints would give "
      f"{sag(TUBES, rigid_joints=True)[0]*1e3:.2f} mm")
print(f"local buckling of thin walls: D/t upper {TUBES['upper'][0]/TUBES['upper'][1]:.0f}, "
      f"fore {TUBES['fore'][0]/TUBES['fore'][1]:.0f} (keep <~ 50 for clamped ends)")
strength(TUBES)

# closure on torques and margins with the new tubes
mmT = model(TUBES)
dyT = ArmDynamics(arm, mmT)
carry, push, _ = static_worst(dyT, np.eye(6), n=3000, rng=np.random.default_rng(6))
S = np.maximum(carry, push)
cont = [40, 67, 40, 10, 10, 8]
print(f"\narm mass with the new tubes: {mmT.arm_mass():.3f} kg (step 4: 7.974; max {ARM.mass_max})")
print("worst static [N m] " + " ".join(f"{x:5.1f}" for x in S))
print("continuous rating / static: " + " ".join(f"{c/s:4.2f}" for c, s in zip(cont, S)))

# ============================================================ E. frequency
header("E. First natural frequency (joint springs J2, J3, J5 + rigid links), horizontal arm")
q0 = np.zeros(6)
Mq = dyT.mass_matrix(q0)
idx = [1, 2, 4]
Ks = []
for j, i in zip(("J2", "J3", "J5"), idx):
    T = abs(dyT.gravity(q0)[i])
    Ks.append(1.0 / ((gear_twist(T + 0.5, JOINT_GEAR[j]) - gear_twist(T - 0.5, JOINT_GEAR[j]))))
K = np.diag(Ks)
Mr = Mq[np.ix_(idx, idx)]
w2, V = np.linalg.eig(np.linalg.solve(Mr, K))
f = np.sqrt(np.sort(w2.real)) / (2 * np.pi)
d_gear = sag(TUBES)[0] - sag(TUBES, rigid_joints=True)[0]
f_ray = np.sqrt(G / d_gear) / (2 * np.pi)
print(f"tangent stiffness [N m/rad] J2 {Ks[0]:.3g}, J3 {Ks[1]:.3g}, J5 {Ks[2]:.3g}")
print(f"eigen frequencies (joints only, rigid tubes): {np.round(f, 2)} Hz")
# Rayleigh with the SAME (tangent) springs: static sag under gravity of the linear model
Lr = np.array([arm.a2 + arm.d4 + arm.d6, arm.d4 + arm.d6, arm.d6])
Mg = np.abs(dyT.gravity(q0)[idx])
d_lin = np.sum(Mg / np.array(Ks) * Lr)
# Rayleigh quotient with the deflected shape: w^2 = g sum(m y) / sum(m y^2) ~ g / y_tip (tip-heavy)
th = Mg / np.array(Ks)
w2_r = (th @ K @ th) / (th @ Mr @ th)
print(f"Rayleigh quotient with the gravity-deflected shape (same tangent springs): "
      f"{np.sqrt(w2_r)/(2*np.pi):.2f} Hz vs eigen {f[0]:.2f} Hz (Rayleigh >= exact, close if shape is right)")
print(f"rough f = sqrt(g/sag)/2pi: linear-spring sag {d_lin*1e3:.2f} mm -> {np.sqrt(G/d_lin)/(2*np.pi):.1f} Hz; "
      f"catalogue (secant) gear sag {d_gear*1e3:.2f} mm -> {f_ray:.1f} Hz")
f_all = np.sqrt(G / dT) / (2 * np.pi)
print(f"with tube bending too (Rayleigh on total sag {dT*1e3:.2f} mm): ~{f_all:.1f} Hz "
      f"-> keep joint position-loop bandwidth below ~{f_all/3:.1f} Hz")

# ============================================================ F. FEA load table
header("F. Load table for the step-6 FEA (carry case, chosen tubes)")
mm = model(TUBES, ARM.payload)
fea = {}
for link, j_root, j_tip, parts in (("upper_arm", 2, 3, "upper tube + fittings"),
                                   ("forearm", 3, 5, "fore tube + fittings + J4 module")):
    F_tip, M_tip = wrench_at(mm, q_h, j_tip, (0, 0, -G))
    F_root, M_root = wrench_at(mm, q_h, j_root, (0, 0, -G))
    # the part between root and tip: its own weight = difference
    own = F_root - F_tip
    fea[link] = dict(fixture=f"J{j_root} flange face (fixed)",
                     tip_interface=f"J{j_tip} flange (remote load at the J{j_tip} axis)",
                     force_at_tip_N=np.round(F_tip, 2).tolist(),
                     moment_at_tip_Nm=np.round(M_tip, 3).tolist(),
                     gravity="-Z (1 g), self-weight on",
                     expected_reaction_force_N=np.round(F_root, 2).tolist(),
                     expected_reaction_moment_Nm=np.round(M_root, 2).tolist(),
                     own_weight_N=round(-own[2], 2))
    print(f"{link}: fixed at J{j_root}; at J{j_tip} axis apply F = {np.round(F_tip,1)} N, "
          f"M = {np.round(M_tip,2)} N m; expected reaction F = {np.round(F_root,1)} N, "
          f"M = {np.round(M_root,2)} N m (own weight {-own[2]:.1f} N)")
json.dump(dict(tubes=TUBES, cases=fea, sag_mm=round(dT * 1e3, 3),
               sag_tubes_only_mm=round(partsT["tubes"] * 1e3, 3)),
          open(RES / "step5_fea_loads.json", "w"), indent=2)

# ============================================================ figure
TLAB = " / ".join(f"{TUBES[k][0]*1e3:.0f}x{TUBES[k][1]*1e3:.1f}" for k in ("upper", "fore")) + " " + TUBES["mat"]
fig, ax = plt.subplots(1, 3, figsize=(16, 4.4))
for D, t, d, dt_, m_t, mat in cands:
    ax[0].scatter(m_t, d * 1e3, c="tab:green" if d <= LIM else "tab:red", s=28,
                  marker="o" if mat == "Al" else "^")
    if t == 0.002 or (D, t) == TUBES["upper"]:
        ax[0].annotate(f"{D*1e3:.0f}x{t*1e3:.1f}", (m_t, d * 1e3), fontsize=6.5,
                       xytext=(3, 2), textcoords="offset points")
ax[0].scatter([], [], marker="o", c="0.4", label="Al 6061 (o)")
ax[0].scatter([], [], marker="^", c="0.4", label="CFRP (^)")
ax[0].axhline(ARM.deflection_max * 1e3, color="k", ls="--", label="R-11: 3 mm")
ax[0].set_xlabel("tube mass, both tubes [kg]"), ax[0].set_ylabel("TCP sag [mm]")
ax[0].set_title("Tube trade: thin wall + large diameter wins"), ax[0].legend()
d0, p0, _ = sag(dict(upper=(0.040, 0.002), fore=(0.035, 0.002)))
lab = ["tubes", "J2 gear", "J3 gear", "J5 gear"]
for k, (nm, pp) in enumerate((("40x2 / 35x2 (step 3)", p0), ("chosen " + TLAB, partsT))):
    vals = [pp["tubes"], pp["J2"], pp["J3"], pp["J5"]]
    bottom = 0
    for v, l, c in zip(vals, lab, ["0.5", "tab:orange", "tab:green", "tab:red"]):
        ax[1].bar(k, v * 1e3, bottom=bottom, color=c, label=l if k == 0 else None)
        bottom += v * 1e3
    ax[1].text(k, bottom + 0.25, f"{bottom:.2f} mm", ha="center", backgroundcolor="w")
ax[1].axhline(3, color="k", ls="--"), ax[1].set_ylim(0, 7.8)
ax[1].set_xticks([0, 1], ["40x2 / 35x2\n(step 3)", "chosen\n" + TLAB])
ax[1].set_ylabel("TCP sag [mm]"), ax[1].set_title("Sag budget: where the 3 mm goes"), ax[1].legend()
ax[2].plot(xT * 1e3, MT, label="bending moment [N m]")
ax2 = ax[2].twinx()
ax2.plot(xT * 1e3, defT * 1e3, "r", label="sag [mm]")
for xj in (0, arm.a2, arm.a2 + arm.d4):
    ax[2].axvline(xj * 1e3, color="0.6", ls=":")
ax[2].set_xlabel("distance from J2 axis [mm]"), ax[2].set_ylabel("M [N m]")
ax2.set_ylabel("sag [mm]", color="r")
ax[2].set_title("Chosen tubes: moment and sag along the arm")
fig.tight_layout(), fig.savefig(FIG / "step5_sizing.png", dpi=130)
print(f"\nfigure {FIG / 'step5_sizing.png'}")
