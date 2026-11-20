"""Step 6c -- link FEA post-processing and independent checks.

Reads results/fea/<link>_<fix>_h<h>_{reactions,vm,seat_disp}.csv written by cad/sw/FeaLink.cs and
results/step6c_fea_cases.json (step6c_fea_setup.py). For every run:

  1. Reaction-sum gate: the summed fixture reaction force and its moment about the joint axis point
     must equal minus the applied weights (step6c_fea_setup.py, from the CAD masses), to 0.5 %.
  2. Stress: peak von Mises per part and the hottest spots (clustered), each flagged when it sits on
     the edge of the fixture face (a boundary-condition singularity, not a real stress: a fully fixed
     face edge has infinite stiffness), FS = 276 / (2 sigma) >= 1 required (R-16: FS 2 on yield).
  3. Hand check of the stress field away from the joints: tube bending + torsion from beam theory
     at a mid-span section vs the FEA surface stress there.
  4. Stiffness: distal-seat translation and rotation -> contribution of this link to the TCP sag,
     compared with the step-5 allowance for the tubes (beam theory, 0.89 mm in total).
  5. Mesh (h 4 vs 2.5 mm) and fixture (whole face vs bore only) sensitivity.
Prints a report; writes results/step6c_fea_summary.json.
"""
import json
import re
from pathlib import Path
import numpy as np

from design import gear_twist, JOINT_GEAR
ROOT = Path(__file__).parent
FEA = ROOT / "results" / "fea"
YIELD = 276.0                 # MPa, 6061-T6 (MatWeb, ledger [30])
FS_REQ = 2.0
X_TCP = 970.0                 # payload centre at home, mm (SW X)
CASES = json.load(open(ROOT / "results" / "step6c_fea_cases.json"))
FIX_PLANE = {"L1": (1, 39.0), "L2": (2, 35.0), "L3": (2, -35.0), "L4": (0, 720.0)}
SEAT_X = {"L1": 0.0, "L2": 390.0, "L3": 660.0, "L4": 790.0}
TUBE = {"L2": dict(D=70, t=2, y=120, z=80, x=250), "L3": dict(D=60, t=2, y=120, z=0, x=550)}


def load(tag):
    rd = lambda s: np.genfromtxt(FEA / f"{tag}_{s}.csv", delimiter=",", names=True, dtype=None, encoding=None)
    return rd("reactions"), rd("vm"), rd("seat_disp")


def flange_mass(tag):
    f = FEA / f"{tag}_extra.txt"
    if not f.exists():
        return 0.0
    return float(f.read_text().split()[1])


def reaction_check(link, R, m_extra=0.0):
    c = CASES[link]
    P = np.array(c["fixture_ref_mm"])
    xyz = np.c_[R["x_mm"], R["y_mm"], R["z_mm"]]
    F = np.c_[R["Fx"], R["Fy"], R["Fz"]]
    Fs = F.sum(0)
    Ms = np.cross((xyz - P) / 1e3, F).sum(0)
    Fe, Me = np.array(c["expected_reaction_F_N"]), np.array(c["expected_reaction_M_Nm"])
    Fe = Fe + np.array([0, 9.81 * m_extra, 0])          # clamp flange: CoM on the joint axis
    eF = abs(Fs[1] - Fe[1]) / abs(Fe[1])
    eM = abs(Ms[2] - Me[2]) / abs(Me[2])
    return Fs, Ms, Fe, Me, eF, eM


def on_fix_edge(link, x, y, z, fix):
    """True when the node lies on the fixture face plane (fix=face) / bore (fix=bore): the singular zone."""
    if fix == "flange":
        return abs(y - 39.0) < 0.05 if link == "L1" else abs(abs(z) - 29.0) < 0.05
    if fix == "face":
        ax, v = FIX_PLANE[link]
        return abs((x, y, z)[ax] - v) < 0.05
    cx = {"L2": (0, 120), "L3": (390, 120)}.get(link)
    if cx:
        return abs(np.hypot(x - cx[0], y - cx[1]) - 25) < 0.5
    return abs(np.hypot(y - 120, z) - 10) < 0.5


def hotspots(V, link, fix, n=4, sep=12.0):
    order = np.argsort(-V["vm_MPa"])
    picked = []
    for i in order:
        p = np.array([V["x_mm"][i], V["y_mm"][i], V["z_mm"][i]])
        if all(np.linalg.norm(p - q[1]) > sep for q in picked):
            picked.append((i, p))
        if len(picked) >= n:
            break
    return [dict(part=str(V["part"][i]), vm=float(V["vm_MPa"][i]), at=p.round(1).tolist(),
                 bc_edge=bool(on_fix_edge(link, *p, fix))) for i, p in picked]


def peak_off_bc(V, link, fix, margin=3.0):
    """Max von Mises excluding nodes within `margin` mm of the fixture face/bore (singular zone)."""
    x, y, z = V["x_mm"], V["y_mm"], V["z_mm"]
    if fix == "flange":
        d = np.where(np.char.startswith(V["part"].astype(str), "flange"), 0.0, 99.0)      # arm parts only
    elif fix == "face":
        ax, v = FIX_PLANE[link]
        d = np.abs(np.c_[x, y, z][:, ax] - v)
    else:
        cx = {"L2": (0, 120), "L3": (390, 120)}.get(link)
        d = np.abs(np.hypot(x - cx[0], y - cx[1]) - 25) if cx else np.abs(np.hypot(y - 120, z) - 10)
    m = d > margin
    i = np.argmax(np.where(m, V["vm_MPa"], -1))
    return float(V["vm_MPa"][i]), str(V["part"][i]), [float(x[i]), float(y[i]), float(z[i])]


def tube_hand(link):
    """Beam theory at section x: bending about Z from everything beyond x, torsion about the tube axis."""
    T = TUBE[link]
    c = CASES[link]
    D, t = T["D"], T["t"]
    I = np.pi * (D**4 - (D - 2 * t)**4) / 64            # mm^4
    s = c["seat_load"]
    Pl = np.array(s["point_mm"]); F = np.array(s["F_N"]); M = np.array(s["M_Nm"])
    sec = np.array([T["x"], T["y"], T["z"]], float)
    Msec = M + np.cross((Pl - sec) / 1e3, F)
    # structure beyond the section (mount part + the tube beyond x), from the setup's part list
    parts = {"L2": [("mount_J3", 0.2973, (343.4, 120, 55.6))], "L3": [("mount_J4", 0.1339, (653.7, 120, 0))]}[link]
    tube_m = {"L2": (0.2999, 70, 330), "L3": (0.1968, 450, 650)}[link]
    frac = (tube_m[2] - T["x"]) / (tube_m[2] - tube_m[1])
    parts.append(("tube beyond x", tube_m[0] * frac, ((T["x"] + tube_m[2]) / 2, T["y"], T["z"])))
    for _, m, cc in parts:
        Msec = Msec + np.cross((np.array(cc) - sec) / 1e3, np.array([0, -9.81 * m, 0]))
    Mb = np.hypot(Msec[1], Msec[2]) * 1e3                 # N mm, bending (about Y and Z)
    Tq = abs(Msec[0]) * 1e3                               # N mm, torsion about the tube axis (X)
    sig = Mb * (D / 2) / I
    tau = Tq * (D / 2) / (2 * I)
    return dict(x=T["x"], M_bend_Nm=Mb / 1e3, T_Nm=Tq / 1e3, sigma=sig, tau=tau, vm=float(np.hypot(sig, np.sqrt(3) * tau)))


def tube_fea_at(V, link, half_width=6.0):
    T = TUBE[link]
    tube = {"L2": "upper_tube", "L3": "fore_tube"}[link]
    m = (V["part"] == tube) & (np.abs(V["x_mm"] - T["x"]) < half_width)
    r = np.hypot(V["y_mm"] - T["y"], V["z_mm"] - T["z"])
    m &= r > T["D"] / 2 - 0.3                             # outer surface
    return float(V["vm_MPa"][m].max()), int(m.sum())


def seat_motion(link, S):
    """Mean seat translation and rotation about Z (least squares on uy vs x and ux vs y)."""
    x, y = S["x_mm"], S["y_mm"]
    uy, ux = S["uy"], S["ux"]
    A = np.c_[np.ones_like(x), x - x.mean(), y - y.mean()]
    cy = np.linalg.lstsq(A, uy, rcond=None)[0]
    cxx = np.linalg.lstsq(A, ux, rcond=None)[0]
    theta = (cy[1] - cxx[2]) / 2                           # rad, small rotation about Z
    uy_axis = cy[0] + cy[1] * (SEAT_X[link] - x.mean())    # uy at the joint axis
    tcp = uy_axis + theta * (X_TCP - SEAT_X[link])
    return dict(uy_mm=float(uy_axis), theta_mrad=float(theta * 1e3), tcp_sag_mm=float(tcp))


def main():
    tags = sorted({re.sub(r"_(reactions|vm|seat_disp)\.csv$", "", p.name) for p in FEA.glob("*_reactions.csv")})
    summary = {}
    print("Step 6c -- link FEA (static carry at full reach, 1 g, 2 kg payload)\n")
    for tag in tags:
        link, fix, h = re.match(r"(L\d)_(\w+)_h([\d.]+)", tag).groups()
        try:
            R, V, S = load(tag)
        except Exception as ex:
            print(tag, "incomplete:", ex)
            continue
        Fs, Ms, Fe, Me, eF, eM = reaction_check(link, R, flange_mass(tag))
        hs = hotspots(V[~np.char.startswith(V["part"].astype(str), "flange")], link, fix)
        pk, pk_part, pk_at = peak_off_bc(V, link, fix)
        sm = seat_motion(link, S)
        row = dict(link=link, fix=fix, h=float(h), reaction_F=Fs.round(3).tolist(), reaction_M=Ms.round(3).tolist(),
                   err_F=eF, err_M=eM, vm_max=float(V["vm_MPa"].max()), hotspots=hs,
                   vm_off_bc=pk, vm_off_bc_part=pk_part, vm_off_bc_at=pk_at, FS=YIELD / pk, **sm)
        if link in TUBE:
            row["tube_hand"] = tube_hand(link)
            row["tube_fea"], row["tube_nodes"] = tube_fea_at(V, link)
        summary[tag] = row
        print(f"== {tag}")
        print(f"   reaction F ({Fs[0]:.3f}, {Fs[1]:.3f}, {Fs[2]:.3f}) N  expected Fy {Fe[1]:.3f}  err {eF:.2%}; "
              f"Mz about fixture ref {Ms[2]:.3f} N m expected {Me[2]:.3f}  err {eM:.2%}  "
              f"{'PASS' if max(eF, eM) <= 0.005 else 'FAIL'}")
        print(f"   max vM {row['vm_max']:.2f} MPa; hot spots:")
        for s in hs:
            print(f"      {s['vm']:7.2f} MPa  {s['part']:11s} at {s['at']}" + ("  (fixture-edge singularity)" if s["bc_edge"] else ""))
        print(f"   peak away from the fixture (>3 mm): {pk:.2f} MPa in {pk_part} at {np.round(pk_at,1).tolist()} "
              f"-> FS on yield {YIELD/pk:.1f} (need >= {FS_REQ})")
        if link in TUBE:
            th = row["tube_hand"]
            print(f"   tube at x = {th['x']} mm: hand sigma {th['sigma']:.2f} + tau {th['tau']:.2f} -> vM {th['vm']:.2f} MPa "
                  f"(M {th['M_bend_Nm']:.2f}, T {th['T_Nm']:.2f} N m); FEA max {row['tube_fea']:.2f} MPa "
                  f"({row['tube_nodes']} surface nodes)  ratio {row['tube_fea']/th['vm']:.3f}")
        print(f"   distal seat: uy {sm['uy_mm']*1e3:.1f} um, rotation {sm['theta_mrad']:.4f} mrad -> TCP sag from this link "
              f"{sm['tcp_sag_mm']*1e3:.1f} um")
    json.dump(summary, open(ROOT / "results" / "step6c_fea_summary.json", "w"), indent=2)

    print("\nSensitivity")
    for link in ("L1", "L2", "L3", "L4"):
        a, b, c = (summary.get(f"{link}_face_h4"), summary.get(f"{link}_face_h2.5"), summary.get(f"{link}_bore_h4"))
        if a and b:
            print(f"   {link} mesh 4 -> 2.5 mm: peak off-BC {a['vm_off_bc']:.2f} -> {b['vm_off_bc']:.2f} MPa "
                  f"({b['vm_off_bc']/a['vm_off_bc']-1:+.1%}), TCP sag {a['tcp_sag_mm']*1e3:.1f} -> {b['tcp_sag_mm']*1e3:.1f} um")
        if a and c:
            print(f"   {link} fixture face -> bore only: peak off-BC {a['vm_off_bc']:.2f} -> {c['vm_off_bc']:.2f} MPa, "
                  f"TCP sag {a['tcp_sag_mm']*1e3:.1f} -> {c['tcp_sag_mm']*1e3:.1f} um")
    for link in ("L2", "L3"):
        a, f = summary.get(f"{link}_face_h4"), summary.get(f"{link}_flange_h4")
        f2 = summary.get(f"{link}_flange_h2.5")
        if a and f:
            print(f"   {link} fixture whole face -> clamp flange: peak {a['vm_off_bc']:.2f} -> {f['vm_off_bc']:.2f} MPa, "
                  f"TCP sag {a['tcp_sag_mm']*1e3:.1f} -> {f['tcp_sag_mm']*1e3:.1f} um")
        if f and f2:
            print(f"   {link} clamp flange mesh 4 -> 2.5 mm: peak {f['vm_off_bc']:.2f} -> {f2['vm_off_bc']:.2f} MPa "
                  f"({f2['vm_off_bc']/f['vm_off_bc']-1:+.1%}), TCP sag {f['tcp_sag_mm']*1e3:.1f} -> {f2['tcp_sag_mm']*1e3:.1f} um")
    best = lambda L, fx: summary.get(f"{L}_{fx}_h2.5") or summary.get(f"{L}_{fx}_h4")
    real = [best("L2", "flange"), best("L3", "flange"), best("L4", "face")]
    if all(real):
        bt, Mj = beam_sag_cad()
        gear = {j: gear_twist(Mj[j], JOINT_GEAR[j]) * (X_TCP - xj) for j, xj in (("J2", 0.0), ("J3", 390.0), ("J5", 790.0))}
        s = sum(abs(r["tcp_sag_mm"]) for r in real)
        l1 = best("L1", "flange")
        if l1:
            print(f"\n(+ L1 turntable, J1 clamp -> J2 stator ring: {abs(l1['tcp_sag_mm'])*1e3:.0f} um at the TCP -> "
                  f"TOTAL incl. L1 {s + abs(l1['tcp_sag_mm']) + sum(gear.values()):.2f} mm)")
        print(f"\nREALISTIC JOINTS (clamp flanges on L2/L3, disc face on L4): structure sag {s*1e3:.0f} um "
              f"(beam model with CAD masses {bt:.0f} um); + gear wind-up "
              + ", ".join(f"{j} {v:.2f}" for j, v in gear.items()) + f" mm -> TOTAL {s + sum(gear.values()):.2f} mm "
              f"vs 3 mm ({'PASS' if s + sum(gear.values()) <= 3 else 'FAIL'})")
        summary["_realistic"] = dict(structure_um=s * 1e3, beam_um=bt, gear_mm=gear, total_mm=s + sum(gear.values()),
                                     tags=[k for k, v in summary.items() if any(v is r for r in real)])
        json.dump(summary, open(ROOT / "results" / "step6c_fea_summary.json", "w"), indent=2)
    links = [summary.get(f"{L}_face_h2.5") or summary.get(f"{L}_face_h4") for L in ("L2", "L3", "L4")]
    if all(links):
        tot = sum(r["tcp_sag_mm"] for r in links)
        totb = sum((summary.get(f"{L}_bore_h4") or r)["tcp_sag_mm"] for L, r in zip(("L2", "L3", "L4"), links))
        bt, Mj = beam_sag_cad()
        gear = {j: gear_twist(Mj[j], JOINT_GEAR[j]) * (X_TCP - xj)
                for j, xj in (("J2", 0.0), ("J3", 390.0), ("J5", 790.0))}
        print(f"\nTCP sag from the structure of L2 + L3 + L4 (FEA): {abs(tot)*1e3:.0f} um with the bolted face, "
              f"{abs(totb)*1e3:.0f} um fixed at the bore only")
        print(f"   independent: step-5 beam model (joint-to-joint tubes, modules counted as tube) with the CAD "
              f"masses: {bt:.0f} um  -> FEA / beam {abs(tot)*1e3/bt:.2f}")
        print(f"   gear wind-up at the CAD torques (J2 {Mj['J2']:.1f}, J3 {Mj['J3']:.1f}, J5 {Mj['J5']:.1f} N m): "
              + ", ".join(f"{j} {v:.2f} mm" for j, v in gear.items()))
        total = abs(totb) + sum(gear.values())
        print(f"   bracket: whole face fixed {abs(tot) + sum(gear.values()):.2f} mm; bore only (no clamping) {total:.2f} mm")
        print(f"   TOTAL TCP sag (bore-only bracket) {total:.2f} mm vs R-11 limit 3 mm "
              f"({'PASS' if total <= 3 else 'FAIL'}, margin {3 - total:.2f} mm); step 5 predicted 2.77 mm")
        summary["_total"] = dict(structure_um=abs(tot) * 1e3, structure_bore_um=abs(totb) * 1e3, beam_um=bt,
                                 gear_mm=gear, total_mm=total)
        json.dump(summary, open(ROOT / "results" / "step6c_fea_summary.json", "w"), indent=2)


def beam_sag_cad(n=4001):
    """Step-5 method (Euler-Bernoulli beam from the J2 axis to the TCP, upper tube EI on 0..390, fore
    tube EI on 390..790, rigid beyond), loads = every CAD part of L2.. + payload as point weights.
    Returns TCP sag [um] and the joint moments [N m]."""
    d = json.load(open(ROOT / "results" / "cad_inspect.json"))
    pts = []
    for top in d["components"]:
        if top["name"][:2] in ("L0", "L1"):
            continue
        for k in (top.get("children") or [top]):
            pts.append((k["mass"]["mass"], k["mass"]["com"][0] * 1e3))
    x = np.linspace(0, X_TCP, n)
    M = sum(np.where(x < xc, m * 9.81 * (xc - x) / 1e3, 0.0) for m, xc in pts)     # N m
    I = lambda D, t: np.pi * (D**4 - (D - 2 * t)**4) / 64 * 1e-12
    EI = np.where(x <= 390, 68.9e9 * I(70, 2), np.where(x <= 790, 68.9e9 * I(60, 2), 1e12))
    k = M / EI
    xm = x / 1e3
    slope = np.concatenate([[0], np.cumsum(0.5 * (k[1:] + k[:-1]) * np.diff(xm))])
    defl = np.concatenate([[0], np.cumsum(0.5 * (slope[1:] + slope[:-1]) * np.diff(xm))])
    Mj = {"J2": float(np.interp(0, x, M)), "J3": float(np.interp(390, x, M)), "J5": float(np.interp(790, x, M))}
    return float(defl[-1] * 1e6), Mj


if __name__ == "__main__":
    main()
