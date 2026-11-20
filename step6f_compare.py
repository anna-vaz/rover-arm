"""Step 6f -- Gazebo vs Python: the third independent check of the joint torques.

Gazebo (DART, ros2_control joint_trajectory_controller in effort mode) moves the URDF built from the
CAD mass properties along the pick -> stow trajectory. The controller's effort output is the torque
Gazebo applied. Python then computes, with the step-3/4 RNEA (dynamics_from: same CAD params), the
torque needed for the motion Gazebo ACTUALLY made (measured q, qd; qdd = d(qd)/dt). Agreement means
the URDF, Gazebo's multibody solver and the Python dynamics describe the same arm -- and it does not
depend on the controller gains or tracking error.

Checks
  1. URDF parsed back: total mass, and the gravity torque at home by hand statics (sum m g x) from the
     URDF's own numbers = Gazebo's hold torque.
  2. Controller reference = motion_profiles quintic (the trajectory really is the step-3/6b one).
  3. Applied torque vs RNEA(q, qd, qdd) over the whole run: max error, and as % of the dynamic part.
Writes figures/step6f_gazebo.png and results/step6f_summary.json.
"""
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motion_profiles import build_profile
from step6_verify import dynamics_from

ROOT = Path(__file__).parent
GZ = ROOT / "results" / "gazebo"
G = 9.81


def urdf_statics(path):
    r = ET.parse(path).getroot()
    org = {"world": np.zeros(3)}
    joints = {j.find("child").get("link"): j for j in r.findall("joint")}
    def origin(link):                       # link frames are world-aligned at home: just add offsets
        if link in org:
            return org[link]
        j = joints[link]
        xyz = np.array([float(v) for v in j.find("origin").get("xyz").split()])
        org[link] = origin(j.find("parent").get("link")) + xyz
        return org[link]
    pts = []
    for l in r.findall("link"):
        inn = l.find("inertial")
        if inn is None:
            continue
        c = origin(l.get("name")) + np.array([float(v) for v in inn.find("origin").get("xyz").split()])
        pts.append((l.get("name"), float(inn.find("mass").get("value")), c))
    m_tot = sum(p[1] for p in pts)
    order = ["L0_base", "L1_shoulder", "L2_upper_arm", "L3_forearm", "L4_wrist", "L5_tool_roll", "L6_gripper", "payload"]
    rank = {n: i for i, n in enumerate(order)}
    tq = {}
    for j, xj in ((2, 0.0), (3, 0.39), (5, 0.79)):         # gravity torque about the -Y axis joints at home
        tq[j] = G * sum(m * (c[0] - xj) for n, m, c in pts if rank[n] >= j)
    return m_tot, tq


def main():
    d = np.load(GZ / "gazebo_run.npz")
    t, i = np.unique(d["t"], return_index=True)
    q, qd, tau, qref = d["q"][i], d["qd"][i], d["tau"][i], d["q_ref"][i]
    dt = np.median(np.diff(t))
    print(f"Gazebo log: {len(t)} samples, t {t[0]:.3f}..{t[-1]:.3f} s, dt {dt*1e3:.3f} ms")

    m_urdf, tq_h = urdf_statics(GZ / "rover_arm.urdf")
    P = json.load(open(ROOT / "results" / "cad_link_params.json"))
    print(f"1. URDF mass {m_urdf:.4f} kg vs CAD {sum(v['mass'] for v in P.values()):.4f} kg")

    tp, Qp, *_ = build_profile()
    sel = (t >= 0) & (t <= tp[-1])
    e_ref = np.degrees(np.abs(qref[sel] - np.array([np.interp(t[sel], tp, Qp[:, j]) for j in range(6)]).T)).max()
    print(f"2. controller reference vs motion_profiles quintic: max {e_ref:.2e} deg")
    print(f"   tracking error |q - q_ref| max per joint [deg]: "
          + " ".join(f"{x:.3f}" for x in np.degrees(np.abs(q - qref)[sel]).max(0)))

    dy = dynamics_from(P)
    qdd = np.gradient(qd, t, axis=0)
    tau_py = np.array([dy.rnea(a, b, c) for a, b, c in zip(q, qd, qdd)])
    tau_g = np.array([dy.rnea(a, 0 * b, 0 * b) for a, b in zip(q, qd)])
    hold = t < 0.45
    print("3. hold at home (t < 0.45 s), N m:")
    for j in (2, 3, 5):
        print(f"   J{j}: Gazebo {tau[hold, j-1].mean():8.4f}   Python RNEA {tau_py[hold, j-1].mean():8.4f}   "
              f"hand statics from the URDF {tq_h[j]:8.4f}")
    # skip the first 50 ms after the controller starts (settling transient, qdd spike from the step in effort)
    # ... and +-2 ms around skipped controller cycles (log gap > dt): over a gap Gazebo holds the previous
    # effort, so the logged effort/qdd pair there is not the one that acted. Counted and reported.
    gaps = t[1:][np.diff(t) > 1.5 * dt]
    near = np.zeros(len(t), bool)
    for g in gaps:
        near |= np.abs(t - g) < 0.002 + 1e-9
    ok = (t > 0.05) & ~near
    print(f"   excluded around {len(gaps)} skipped controller cycles: {near.sum()} of {len(t)} samples ({near.mean():.2%})")
    rows = []
    print("4. whole run: applied torque (Gazebo) vs RNEA of the measured motion")
    print("joint   peak |tau|   dynamic part   max |err|   rms err   err / dynamic part")
    for j in range(6):
        err = tau[ok, j] - tau_py[ok, j]
        dyn = np.abs(tau_py[ok, j] - tau_g[ok, j]).max()
        rows.append(dict(joint=j + 1, peak=float(np.abs(tau[ok, j]).max()), dynamic=float(dyn),
                         max_err=float(np.abs(err).max()), rms=float(np.sqrt((err**2).mean()))))
        r = rows[-1]
        print(f"J{j+1}     {r['peak']:9.4f}   {r['dynamic']:12.4f}   {r['max_err']:9.5f}   {r['rms']:7.5f}   "
              f"{r['max_err']/max(r['dynamic'],1e-9):8.2%}")
    json.dump(dict(rows=rows, ref_err_deg=float(e_ref), urdf_mass=m_urdf, skipped_cycles=int(len(gaps)), excluded=int(near.sum())), open(ROOT / "results" / "step6f_summary.json", "w"), indent=2)

    fig, ax = plt.subplots(2, 3, figsize=(16, 7.5), sharex=True)
    for j in range(6):
        a = ax.flat[j]
        a.plot(t[ok], tau[ok, j], lw=2.2, color="0.6", label="Gazebo (applied)")
        a.plot(t[ok], tau_py[ok, j], "r--", lw=1.1, label="Python RNEA of the Gazebo motion")
        a2 = a.twinx()
        a2.plot(t[ok], (tau - tau_py)[ok, j], ".", color="tab:blue", ms=0.8)
        a2.set_ylabel("difference [N m]", color="tab:blue", fontsize=8)
        a2.tick_params(axis="y", labelsize=7, colors="tab:blue")
        a.set_title(f"J{j+1}", fontsize=10)
        a.set_ylabel("torque [N m]")
        if j >= 3:
            a.set_xlabel("time [s]")
    ax.flat[0].legend(fontsize=8, loc="lower left")
    fig.suptitle("Step 6f: Gazebo (URDF from the CAD) vs Python RNEA, pick -> stow with 2 kg", fontsize=12)
    fig.tight_layout()
    fig.savefig(ROOT / "figures" / "step6f_gazebo.png", dpi=110)
    print("wrote figures/step6f_gazebo.png")


if __name__ == "__main__":
    main()
