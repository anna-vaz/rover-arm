"""Step 6 -- verification of the CAD model (prepared before the CAD exists).

  A. FEA inputs and hand predictions for the two arm links (L2 upper arm,
     L3 forearm), from the CAD link mass properties
     (results/cad_link_params.json; falls back to the concept layout):
     loads at the distal joint, remote masses for the non-structural parts,
     expected reactions (the FEA reaction sum must match), beam-theory tip
     deflection and stresses -> results/step6_fea_inputs.json.
  B. Motion Study comparison: joint torques exported from SOLIDWORKS Motion
     (results/motion/J1_torque.csv .. J6_torque.csv) vs the Python RNEA run
     with the SAME mass properties (CAD link params) and the same trajectory
     (motion_profiles.py). Static part (hold at home) and full time history.
  --selftest: B on a synthetic export (Python torques in N mm with one motor
     direction flipped) to prove the parser, unit handling and sign detection.

Run:  .venv/Scripts/python.exe step6_verify.py [--selftest]
"""
import csv
import json
import re
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from spec import G
from kinematics import Arm
from mass_model import MassModel
from dynamics import ArmDynamics
from motion_profiles import build_profile
from cad_layout import LINK_ASM, PARTS, part_mass_com, Z_UP
from design import TUBES

ROOT = Path(__file__).parent
RES, FIG = ROOT / "results", ROOT / "figures"
arm = Arm()
SW2M = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
E_AL = 68.9e9


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


def link_params():
    f = RES / "cad_link_params.json"
    if f.exists():
        return json.load(open(f)), "CAD (results/cad_link_params.json)"
    # concept layout as stand-in (inertia from the parts' primitive centroids only)
    out = {}
    for L, nm in enumerate(LINK_ASM):
        ms = [(part_mass_com(e)) for e in PARTS if e[1] == L]
        m = sum(x[0] for x in ms)
        c = sum(x[0] * x[1] for x in ms) / m / 1e3
        I = np.zeros((3, 3))
        for mi, ci in ms:
            r = ci / 1e3 - c
            I += mi * (r @ r * np.eye(3) - np.outer(r, r))
        out[nm] = dict(link=L, mass=m, com_model_m=(SW2M @ c).tolist(),
                       I_com_model=(SW2M @ I @ SW2M.T).tolist())
    return out, "concept layout (no CAD yet)"


def dynamics_from(params):
    """ArmDynamics with link mass properties replaced by the CAD ones
    (payload merged into link 6); same RNEA as steps 3/4."""
    dy = ArmDynamics(arm, MassModel(layout="A_at_joints"), np.zeros(6))
    T0 = arm.frames(np.zeros(6))
    dy.m[:] = 0
    dy.c[:] = 0
    dy.I[:] = 0
    acc = {i: [] for i in range(1, 7)}
    for nm, p in params.items():
        L = min(p["link"], 6)
        if L >= 1:
            acc[L].append(p)
    for i, ps in acc.items():
        if not ps:
            continue
        M = sum(p["mass"] for p in ps)
        cw = sum(p["mass"] * np.array(p["com_model_m"]) for p in ps) / M
        Iw = np.zeros((3, 3))
        for p in ps:
            r = np.array(p["com_model_m"]) - cw
            Iw += np.array(p["I_com_model"]) + p["mass"] * (r @ r * np.eye(3) - np.outer(r, r))
        R, o = T0[i][:3, :3], T0[i][:3, 3]
        dy.m[i], dy.c[i], dy.I[i] = M, R.T @ (cw - o), R.T @ Iw @ R
    return dy


# ============================================================ A. FEA inputs
def fea_inputs(params, verbose=True):
    """Static carry case at home, gravity -Y_sw: for L2 and L3, the wrench the
    distal links put on the distal joint axis, the remote masses replacing the
    override parts (Simulation ignores mass overrides), expected reactions and
    beam-theory predictions."""
    g_sw = np.array([0, -G, 0])
    distal = lambda L0: [p for p in params.values() if p["link"] > L0]
    ax_pt = {2: np.array([0, 120, 0]) / 1e3, 3: np.array([390, 120, 0]) / 1e3,
             5: np.array([790, 120, 0]) / 1e3}
    out = {}
    for L, j_root, j_tip in ((2, 2, 3), (3, 3, 5)):
        tip = ax_pt[j_tip if L == 2 else 5] if L == 3 else ax_pt[3]
        # wrench from all links beyond this one, about the distal joint axis point
        F = np.zeros(3); M = np.zeros(3)
        for p in distal(L):
            c = SW2M.T @ np.array(p["com_model_m"])
            f = p["mass"] * g_sw
            F += f
            M += np.cross(c - tip, f)
        # remote masses = override parts of this link
        remote = [dict(part=e[0], mass=e[2], com_mm=np.round(part_mass_com(e)[1], 1).tolist())
                  for e in PARTS if e[1] == L and e[2] != "Al"]
        own = [e for e in PARTS if e[1] == L]
        m_link = params[LINK_ASM[L]]["mass"]
        c_link = SW2M.T @ np.array(params[LINK_ASM[L]]["com_model_m"])
        root = ax_pt[j_root]
        Fr = F + m_link * g_sw
        Mr = np.cross(tip - root, F) + M + np.cross(c_link - root, m_link * g_sw)
        out[LINK_ASM[L]] = dict(
            fixture=f"faces bolted to the J{j_root} " + ("output (lug_J2 face at Z 35)" if L == 2
                                                         else "output (lug_J3 face at Z -35)"),
            remote_load_point_mm=np.round(tip * 1e3, 1).tolist(),
            remote_load_face="mount_J3 face at Z 35 (J3 stator seat)" if L == 2
            else "mount_J4 flange face at X 660 (J4 stator seat)",
            remote_force_N=np.round(F, 2).tolist(), remote_moment_Nm=np.round(M, 3).tolist(),
            remote_masses=remote, gravity="-Y 9.81 m/s^2",
            expected_reaction_force_N=np.round(-Fr, 2).tolist(),
            expected_reaction_moment_Nm=np.round(-Mr, 2).tolist(),
            link_mass_kg=round(m_link, 3))
        if verbose:
            print(f"{LINK_ASM[L]}: fixture {out[LINK_ASM[L]]['fixture']}")
            print(f"   remote load at {np.round(tip*1e3,0)} mm: F {np.round(F,1)} N, M {np.round(M,2)} N m")
            print("   remote masses: " + ", ".join(f"{r['part']} {r['mass']} kg at {r['com_mm']}" for r in remote))
            print(f"   expected reaction: F {np.round(-Fr,1)} N, M {np.round(-Mr,2)} N m "
                  f"(link {m_link:.3f} kg)")
    # beam predictions for the tubes (Euler-Bernoulli, root at the socket end)
    D, t = TUBES["upper"]
    I_up = np.pi * (D**4 - (D - 2 * t)**4) / 64
    Lb = (330 - 95) / 1e3                         # free tube length between sockets
    Fy = abs(out["L2_upper_arm"]["remote_force_N"][1])
    Mz = abs(out["L2_upper_arm"]["remote_moment_Nm"][2])
    # moment at the tube root (x = 95 mm) from everything beyond it (approx: remote + J3 module + tube)
    M_root = Mz + Fy * (0.390 - 0.095) + 1.15 * G * (0.390 - 0.095) + 0.45 * G * 0.12
    sig = M_root * (D / 2) / I_up
    d_tip = (Fy + 1.15 * G) * Lb**3 / (3 * E_AL * I_up) + Mz * Lb**2 / (2 * E_AL * I_up)
    tors = Fy * Z_UP / 1e3
    tau_t = tors * (D / 2) / (2 * I_up)
    hand = dict(upper_tube_root_moment_Nm=round(M_root, 2), upper_tube_root_sigma_MPa=round(sig / 1e6, 2),
                upper_tube_torsion_Nm=round(tors, 2), upper_tube_tau_MPa=round(tau_t / 1e6, 2),
                upper_tube_free_span_deflection_mm=round(d_tip * 1e3, 3))
    if verbose:
        print(f"hand: upper tube root moment {M_root:.1f} N m -> sigma {sig/1e6:.1f} MPa; torsion from "
              f"the {Z_UP:.0f} mm offset {tors:.1f} N m -> tau {tau_t/1e6:.2f} MPa; free-span "
              f"deflection {d_tip*1e3:.3f} mm (lugs/sockets add compliance -> FEA expected higher)")
    return out, hand


# ============================================================ B. Motion comparison
def read_sw_csv(path):
    """SOLIDWORKS Motion plot export: header row with units, then time, value.
    Returns t [s], y [N m]."""
    rows = list(csv.reader(open(path, encoding="utf-8-sig")))
    head = ",".join(rows[0]).lower()
    data = np.array([[float(x) for x in r[:2]] for r in rows[1:] if r and r[0].strip()])
    scale = 1e-3 if re.search(r"n[\s\-\*·]*mm|newton[\s\-]*mm", head) else 1.0
    return data[:, 0], data[:, 1] * scale, head


def compare_motion(params, export_dir, tag="", verbose=True):
    t, Q, Qd, Qdd, segs, _, _ = build_profile()
    dy = dynamics_from(params)
    tau = np.array([dy.rnea(q, qd, qdd) for q, qd, qdd in zip(Q, Qd, Qdd)])
    rows = []
    fig, ax = plt.subplots(2, 3, figsize=(15, 7), sharex=True)
    for j in range(6):
        f = Path(export_dir) / f"J{j+1}_torque.csv"
        if not f.exists():
            rows.append((j, None))
            continue
        ts, ys, head = read_sw_csv(f)
        y = np.interp(t, ts, ys)
        sgn = 1.0 if np.dot(y, tau[:, j]) >= 0 else -1.0
        e = sgn * y - tau[:, j]
        hold = t <= 0.5
        peak = max(np.abs(tau[:, j]).max(), 0.05)
        s_py, s_sw = tau[hold, j].mean(), sgn * y[hold].mean()
        rows.append((j, dict(sign=sgn, static_py=s_py, static_sw=s_sw,
                             max_err=np.abs(e).max(), rms_err=np.sqrt((e**2).mean()), peak=peak,
                             units="N mm" if "mm" in head else "N m")))
        a = ax.flat[j]
        a.plot(t, tau[:, j], "k", lw=1.5, label="Python RNEA (CAD mass props)")
        a.plot(t, sgn * y, "r--", lw=1.2, label="SOLIDWORKS Motion" + (" (sign flipped)" if sgn < 0 else ""))
        a.set_title(f"J{j+1}"), a.set_ylabel("torque [N m]"), a.grid(alpha=0.3)
    ax.flat[0].legend(fontsize=8)
    for a in ax[1]:
        a.set_xlabel("time [s]")
    fig.suptitle("Step 6: joint torques, Motion Study vs Python" + tag)
    fig.tight_layout()
    fig.savefig(FIG / f"step6_motion_compare{tag.replace(' ', '_')}.png", dpi=120)
    if verbose:
        print(f"{'joint':5s} {'sign':>4s} {'static py':>9s} {'static sw':>9s} {'max err':>8s} "
              f"{'rms err':>8s} {'peak':>7s}  verdict")
    ok_all = True
    for j, r in rows:
        if r is None:
            print(f"J{j+1}: no export found")
            ok_all = False
            continue
        ok = (abs(r["static_sw"] - r["static_py"]) <= 0.01 * abs(r["static_py"]) + 0.05
              and r["rms_err"] <= 0.03 * r["peak"] + 0.02)
        ok_all &= ok
        if verbose:
            print(f"J{j+1:<4d} {r['sign']:+4.0f} {r['static_py']:9.3f} {r['static_sw']:9.3f} "
                  f"{r['max_err']:8.3f} {r['rms_err']:8.3f} {r['peak']:7.2f}  "
                  f"{'PASS' if ok else 'FAIL'}" + ("  (motor direction opposite to the DH axis)"
                                                    if r["sign"] < 0 else ""))
    return ok_all, rows, (t, tau)


if __name__ == "__main__":
    params, src = link_params()
    header(f"A. FEA inputs and hand predictions (mass properties: {src})")
    fea, hand = fea_inputs(params)
    json.dump(dict(source=src, links=fea, hand=hand), open(RES / "step6_fea_inputs.json", "w"), indent=2)
    if "--selftest" in sys.argv:
        header("B. self-test of the Motion comparison (synthetic export)")
        tmp = RES / "motion_selftest"
        tmp.mkdir(exist_ok=True)
        t, Q, Qd, Qdd, *_ = build_profile()
        tau = np.array([dynamics_from(params).rnea(q, qd, qdd) for q, qd, qdd in zip(Q, Qd, Qdd)])
        ts = np.arange(0, t[-1], 0.004)                 # SW output grid differs from ours
        for j in range(6):
            y = np.interp(ts, t, tau[:, j]) * 1e3 * (-1 if j == 2 else 1)    # N mm, J3 flipped
            with open(tmp / f"J{j+1}_torque.csv", "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["Time (sec)", f"Torque{j+1} (newton-mm)"])
                for a, b in zip(ts, y):
                    w.writerow([f"{a:.4f}", f"{b:.4f}"])
        ok, rows, _ = compare_motion(params, tmp, tag=" selftest")
        assert ok and rows[2][1]["sign"] < 0 and all(r["sign"] > 0 for j, r in rows if j != 2)
        print("self-test OK: units (N mm) converted, J3 flip detected, all joints PASS")
    else:
        header("B. Motion Study comparison")
        d = RES / "motion"
        if not any(d.glob("J*_torque.csv")) if d.exists() else True:
            print("no SOLIDWORKS exports yet in results/motion/ (see docs/06_verification_guide.md)")
        else:
            ok, rows, _ = compare_motion(params, d)
            print("ALL PASS" if ok else "some joints FAIL -- see table")
