"""Where does the upper arm (L2) flex? Rigid-motion fit (u = t + theta x r) on groups of surface
nodes from results/fea/<tag>_disp_all.csv; prints theta_z (and theta_x, theta_y) per station from
the J2 clamp to the J3 seat, plus the step between stations.  Usage: py step6c_compliance.py TAG"""
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).parent
tag = sys.argv[1] if len(sys.argv) > 1 else "L2_flange_h4"
D = np.genfromtxt(ROOT / "results" / "fea" / f"{tag}_disp_all.csv", delimiter=",", names=True, dtype=None, encoding=None)
X, Y, Z = D["x_mm"], D["y_mm"], D["z_mm"]
U = np.c_[D["ux"], D["uy"], D["uz"]] * 1e-3            # mm -> m? (FEA exports mm); keep mm, rotation in rad
U = np.c_[D["ux"], D["uy"], D["uz"]]
part = D["part"]


def fit(mask):
    r = np.c_[X[mask], Y[mask], Z[mask]]
    r0 = r.mean(0)
    d = r - r0
    n = mask.sum()
    A = np.zeros((3 * n, 6)); b = U[mask].reshape(-1)
    A[0::3, 0] = A[1::3, 1] = A[2::3, 2] = 1
    # theta x d = (ty dz - tz dy, tz dx - tx dz, tx dy - ty dx)
    A[0::3, 4], A[0::3, 5] = d[:, 2], -d[:, 1]
    A[1::3, 3], A[1::3, 5] = -d[:, 2], d[:, 0]
    A[2::3, 3], A[2::3, 4] = d[:, 1], -d[:, 0]
    s = np.linalg.lstsq(A, b, rcond=None)[0]
    res = np.abs(A @ s - b).max()
    return s[3:] * 1e3, n, res                            # mrad (u in mm, r in mm)


if tag.startswith("L2"):
    rJ2 = np.hypot(X, Y - 120)
    st = [("flange (clamped)", part == "flange"),
          ("lug plate ring r<45", (part == "lug_J2") & (Z < 41.01) & (rJ2 < 45)),
          ("lug plate under neck X60..100", (part == "lug_J2") & (Z < 41.01) & (X > 60)),
          ("lug neck top Z 60..65", (part == "lug_J2") & (Z > 60) & (Z < 65) & (np.abs(Y - 120) > 30)),
          ("lug socket X65..70 (stop wall)", (part == "lug_J2") & (X < 70.01) & (Z > 41.5) & (np.hypot(Y - 120, Z - 80) > 30)),
          ("tube X 95..105", (part == "upper_tube") & (X > 95) & (X < 105)),
          ("tube X 195..205", (part == "upper_tube") & (X > 195) & (X < 205)),
          ("tube X 295..305", (part == "upper_tube") & (X > 295) & (X < 305)),
          ("mount socket X330..335", (part == "mount_J3") & (X > 329.99) & (Z > 41.5) & (np.hypot(Y - 120, Z - 80) > 30)),
          ("mount neck Z 60..65", (part == "mount_J3") & (Z > 60) & (Z < 65) & (np.abs(Y - 120) > 30)),
          ("mount plate under neck X300..340", (part == "mount_J3") & (Z < 41.01) & (X < 340) & (X > 300)),
          ("mount seat ring r<45 (J3)", (part == "mount_J3") & (Z < 35.01) & (np.hypot(X - 390, Y - 120) < 45))]
elif tag.startswith("L1"):
    T = part == "turntable"
    st = [("J1 clamp ring (fixed)", part == "flange"),
          ("disc inside clamp r<40", T & (Y < 55.01) & (np.hypot(X, Z) < 40)),
          ("disc rim -Z side (under cheek) r>42, Z<-25", T & (Y < 55.01) & (np.hypot(X, Z) > 42) & (Z < -25)),
          ("disc rim +Z side r>42, Z>25", T & (Y < 55.01) & (np.hypot(X, Z) > 42) & (Z > 25)),
          ("cheek root Y 55..60", T & (Y > 55) & (Y < 60) & (Z < -34.9)),
          ("gussets", T & (Z > -34.9) & (Y > 55.01)),
          ("cheek below window Y 60..63", T & (Y >= 60) & (Y < 63) & (Z < -34.9)),
          ("cheek beside window Y 63..85", T & (Y >= 63) & (Y < 85) & (Z < -34.9) & (np.abs(X) > 22)),
          ("cheek above window Y 85..95", T & (Y >= 85) & (Y < 95) & (Z < -34.9)),
          ("cheek top Y>140", T & (Y > 140) & (Z < -34.9)),
          ("J2 stator ring (load)", part == "flange2s")]
else:
    raise SystemExit("no stations for " + tag)

print(f"{tag}: rigid-fit rotations [mrad] per station (theta_z = the sag-relevant one)")
prev = None
for name, m in st:
    th, n, res = fit(m)
    step = "" if prev is None else f"  step {th[2]-prev:+.4f}"
    print(f"  {name:34s} n {n:5d}  theta ({th[0]:+.4f}, {th[1]:+.4f}, {th[2]:+.4f}){step}")
    prev = th[2]
