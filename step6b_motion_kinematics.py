"""Step 6b check 1 (kinematics): joint angles SOLIDWORKS actually simulated vs the profile.
Reads results/motion/link_pose.csv (MotionPose.cs: Component2.Transform2 of every link at
t = 0, 0.25, ... 16 s). Transform2.ArrayData[0:9] holds R row-major as R^T (verified: with this
reading every relative rotation is a pure rotation about the joint axis). Joint angle =
rotation of child relative to parent about the joint axis. Also reports the off-axis
rotation (must be ~0: the joint really is a hinge) and the sign of each motor vs DH.
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
AX = [np.array(a, float) for a in ([0, 1, 0], [0, 0, 1], [0, 0, 1], [1, 0, 0], [0, 0, 1], [1, 0, 0])]
NAMES = ["L0", "L1", "L2", "L3", "L4", "L5", "L6"]


def load(path=ROOT / "results" / "motion" / "link_pose.csv"):
    P = defaultdict(dict)
    for r in csv.DictReader(open(path)):
        v = np.array([float(r[k]) for k in
                      ["r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "tx", "ty", "tz"]])
        P[float(r["t_s"])][r["link"].split("-")[0][:2]] = v
    return P


def joint_angles(P):
    ts = sorted(P)
    ang = np.zeros((len(ts), 6)); off = np.zeros((len(ts), 6))
    for i, t in enumerate(ts):
        for j in range(6):
            Rp = P[t][NAMES[j]][:9].reshape(3, 3).T
            Rc = P[t][NAMES[j + 1]][:9].reshape(3, 3).T
            rv = Rotation.from_matrix(Rp.T @ Rc).as_rotvec()
            ang[i, j] = np.degrees(rv @ AX[j])
            off[i, j] = np.degrees(np.linalg.norm(rv - (rv @ AX[j]) * AX[j]))
    return np.array(ts), ang, off


def main():
    ts, ang, off = joint_angles(load())
    ref = [np.loadtxt(ROOT / "cad" / "motion" / f"J{j}.csv", delimiter=",") for j in range(1, 7)]
    print("Kinematics: SOLIDWORKS joint angle vs profile (deg), 65 instants 0..16 s")
    print("joint  sign   max |err|   max off-axis   range simulated")
    ok = True
    signs = []
    for j in range(6):
        q = np.interp(ts, ref[j][:, 0], ref[j][:, 1])
        wrap = lambda x: (x + 180) % 360 - 180
        e = {s: np.abs(wrap(s * ang[:, j] - q)).max() for s in (1, -1)}
        s = min(e, key=e.get)
        signs.append(s)
        good = e[s] < 0.05 and off[:, j].max() < 0.05
        ok &= good
        print(f"J{j+1}    {s:+d}   {e[s]:9.4f}   {off[:, j].max():12.4f}   "
              f"{ang[:, j].min():8.2f} .. {ang[:, j].max():8.2f}   {'OK' if good else 'FAIL'}")
    print("kinematics " + ("OK" if ok else "FAIL") + "; motor sign vs DH axis: " + str(signs))
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
