"""Step 2 -- kinematics: link lengths, FK/IK checks, workspace, singularities.

  A. Choose link lengths a2 (upper arm) and d4 (forearm): sweep a grid and
     keep designs where EVERY task target from step 1 has an IK solution that
     respects joint limits, stays >= 15 deg away from the straight-arm
     singularity and does not hit the rover body or the ground.
     Pick the shortest total a2 + d4 (shorter arm = less torque and mass).
  B. Independent checks of the kinematics code:
     FK vs hand-computed poses; Jacobian vs finite differences of FK;
     analytic IK round trip on random poses; closed-form det J vs numeric;
     analytic IK vs numerical damped-least-squares IK on every task target.
  C. Workspace and singularity margins at the task targets + figures.

Run:  .venv/Scripts/python.exe step2_kinematics.py   (~1-2 min, the sweep)
"""
from pathlib import Path
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

from spec import ROVER, ARM, PANEL
from kinematics import Arm, tool_frame, rot_error, D2R
from tasks import all_targets, panel, BUMPER_X

FIG = Path(__file__).parent / "figures"
rng = np.random.default_rng(2)
Q3_MARGIN = 15 * D2R          # stay this far from the straight-arm singularity
LINK_R = 0.04                 # link "radius" for the collision check [m]
DECK = ROVER.deck_height


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


# ----------------------------------------------------------- targets
# rover frame (origin on the ground) -> arm frame (origin at the base mount)
TARGETS = {}
for name, (P, Z) in all_targets().items():
    TARGETS[name] = [tool_frame(p - [0, 0, DECK], z, x_hint=(p[0], p[1], 0) if
                                np.hypot(p[0], p[1]) > 1e-6 else (1, 0, 0))
                     for p, z in zip(P, Z)]


def collides(arm, q):
    """Links (sampled) vs rover body box and the ground, in the arm frame."""
    pts = arm.points(q)
    seg = np.vstack([pts[i] + np.linspace(0, 1, 12)[:, None] * (pts[i + 1] - pts[i])
                     for i in range(1, 4)])          # shoulder->elbow->wrist->TCP
    x, y, z = seg.T
    body = ((x < BUMPER_X + LINK_R) & (x > BUMPER_X - ROVER.length) &
            (np.abs(y) < ROVER.width / 2) & (z < LINK_R))    # deck is z = 0
    ground = z < -DECK + 0.005
    return bool(np.any(body) or np.any(ground))


def feasible_solutions(arm, T):
    S = arm.ik(T)
    keep = [s for s in S if arm.within_limits(s) and abs(s[2]) >= Q3_MARGIN
            and not collides(arm, s)]
    return np.array(keep).reshape(-1, 6)


def dexterity(arm, q, L=None):
    """Inverse condition number of J with rotations scaled by a length L
    (1 = isotropic, 0 = singular)."""
    L = L or (arm.a2 + arm.d4)
    J = arm.jacobian(q)
    J[3:] *= L
    s = np.linalg.svd(J, compute_uv=False)
    return s[-1] / s[0]


def best_solution(arm, T):
    S = feasible_solutions(arm, T)
    if len(S) == 0:
        return None
    return S[np.argmax([dexterity(arm, s) for s in S])]


# ================================================= A. link-length sweep
header("A. Link-length sweep (d1 = 0.12, d6 = tool 0.18 m fixed)")
order = sorted(((np.linalg.norm(T[:3, 3] - ARM.tool_len * T[:3, 2] - [0, 0, 0.12]), n, i)
                for n, Ts in TARGETS.items() for i, T in enumerate(Ts)), reverse=True)
flat = [TARGETS[n][i] for _, n, i in order]          # hardest (farthest) first
grid = np.round(np.arange(0.25, 0.551, 0.01), 3)
ok = np.zeros((len(grid), len(grid)), bool)
t0 = time.time()
for i, a2 in enumerate(grid):
    for j, d4 in enumerate(grid):
        arm = Arm(a2=a2, d4=d4, d6=ARM.tool_len)
        if a2 + d4 + 0.0 < order[0][0] - 1e-9:       # cannot even reach the farthest
            continue
        ok[i, j] = all(len(feasible_solutions(arm, T)) for T in flat)
print(f"{ok.sum()} of {ok.size} designs feasible ({time.time()-t0:.0f} s)")
I, Jx = np.nonzero(ok)
tot = grid[I] + grid[Jx]
best = np.flatnonzero(tot == tot.min())
for k in best:
    print(f"  minimum total: a2 = {grid[I[k]]:.2f}, d4 = {grid[Jx[k]]:.2f}, "
          f"sum {tot[k]:.2f} m")
# choose: the min-sum design, rounded UP by 2 cm each as build margin
k = best[np.argmin(np.abs(grid[I[best]] - grid[Jx[best]]))]
A2, D4 = round(grid[I[k]] + 0.02, 3), round(grid[Jx[k]] + 0.02, 3)
arm = Arm(a2=A2, d4=D4, d6=ARM.tool_len)
assert (Arm().a2, Arm().d4, Arm().d6) == (A2, D4, ARM.tool_len), \
    "update the defaults in kinematics.Arm to the chosen lengths"
print(f"CHOSEN (min-sum + 2 cm margin per link): d1 = {arm.d1:.2f}, a2 = {A2:.2f}, "
      f"d4 = {D4:.2f}, d6 = {arm.d6:.2f} m")
print(f"reach mount->wrist centre (straight up/forward): {arm.d1:.2f} + {A2+D4:.2f}; "
      f"horizontal from shoulder {A2+D4:.2f} m vs step-1 R-02 >= 0.753 m from mount")

# ================================================= B. verification
header("B1. Forward kinematics vs hand-computed poses")
cases = [
    ("q = 0 (straight, forward)", np.zeros(6), [A2 + D4 + arm.d6, 0, arm.d1]),
    ("q2 = 90 (straight up)", np.r_[0, 90, 0, 0, 0, 0] * D2R,
     [0, 0, arm.d1 + A2 + D4 + arm.d6]),
    ("q3 = -90 (forearm down)", np.r_[0, 0, -90, 0, 0, 0] * D2R,
     [A2, 0, arm.d1 - D4 - arm.d6]),
    ("q1 = 90, q5 = 90 (left, tool up)", np.r_[90, 0, 0, 0, 90, 0] * D2R,
     [0, A2 + D4, arm.d1 + arm.d6]),
]
for name, q, hand in cases:
    p = arm.fk(q)[:3, 3]
    print(f"{name:34s} FK {np.round(p, 4)}  hand {np.round(hand, 4)}  "
          f"err {np.abs(p - hand).max():.1e}")

header("B2. Jacobian vs finite differences of FK (200 random q)")
err = 0.0
for _ in range(200):
    q = rng.uniform(-np.pi, np.pi, 6)
    J = arm.jacobian(q)
    T0 = arm.fk(q)
    Jfd = np.zeros((6, 6))
    h = 1e-6
    for i in range(6):
        dq = np.zeros(6); dq[i] = h
        Tp, Tm = arm.fk(q + dq), arm.fk(q - dq)
        Jfd[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
        Jfd[3:, i] = (rot_error(Tm[:3, :3], Tp[:3, :3])) / (2 * h)
    err = max(err, np.abs(J - Jfd).max())
print(f"max |J - J_fd| = {err:.1e}")

header("B3. Analytic IK round trip (10 000 random q)")
worst, hit = 0.0, 0
for _ in range(10_000):
    q = rng.uniform(-np.pi, np.pi, 6)
    T = arm.fk(q)
    S = arm.ik(T)
    worst = max(worst, max(np.abs(arm.fk(s) - T).max() for s in S))
    hit += np.abs((S - q + np.pi) % (2 * np.pi) - np.pi).max(1).min() < 1e-6
print(f"8 solutions per pose; max FK(IK(T)) - T = {worst:.1e}; "
      f"original q among them: {hit}/10000")

header("B4. Closed-form det J vs numerical det (1000 random q)")
rel = max(abs(np.linalg.det(arm.jacobian(q)) - arm.det_formula(q)) /
          (abs(arm.a2 * arm.d4 * (arm.a2 + arm.d4))) for q in
          rng.uniform(-np.pi, np.pi, (1000, 6)))
print(f"det J = a2 d4 sin(q3) (a2 cos q2 + d4 cos(q2+q3)) sin(q5): "
      f"max error / scale = {rel:.1e}")
print("  -> elbow singular: q3 = 0 (arm straight); shoulder singular: wrist centre on"
      " the J1 axis; wrist singular: q5 = 0 (J4 and J6 aligned)")

header("B5. Analytic IK vs numerical DLS IK on every task target")
n_t = n_num = n_agree = 0
dmax = 0.0
for name, Ts in TARGETS.items():
    for T in Ts:
        S = feasible_solutions(arm, T)
        n_t += 1
        for _ in range(3):                    # 3 random seeds inside the limits
            q0 = rng.uniform(arm.qmin, arm.qmax)
            q0[5] = rng.uniform(-np.pi, np.pi)
            qn, conv = arm.ik_numeric(T, q0)
            if conv:
                n_num += 1
                d = np.abs((arm.ik(T) - qn + np.pi) % (2 * np.pi) - np.pi).max(1).min()
                dmax = max(dmax, d)
                n_agree += d < 1e-6
print(f"{n_t} targets; numeric IK converged {n_num}/{3*n_t} runs; every converged "
      f"answer equals one analytic branch: {n_agree}/{n_num} (max diff {dmax:.1e} rad)")

# ================================================= C. margins at targets
header("C. Per-task: feasible branches, singularity margins, dexterity")
summary = {}
for name, Ts in TARGETS.items():
    nb, q3m, s5m, rhom, dex, qsel = [], [], [], [], [], []
    for T in Ts:
        S = feasible_solutions(arm, T)
        q = best_solution(arm, T)
        nb.append(len(S))
        rho = arm.a2 * np.cos(q[1]) + arm.d4 * np.cos(q[1] + q[2])
        q3m.append(abs(q[2])), s5m.append(abs(np.sin(q[4]))), rhom.append(abs(rho))
        dex.append(dexterity(arm, q)), qsel.append(q)
    summary[name] = dict(dex=np.array(dex), q=np.array(qsel))
    print(f"{name:18s} n={len(Ts):3d} branches {min(nb)}-{max(nb)} | min|q3| "
          f"{np.degrees(min(q3m)):5.1f} deg | min|sin q5| {min(s5m):.2f} | "
          f"min wrist radius {min(rhom):.3f} m | 1/cond {min(dex):.3f}-{max(dex):.3f}")
header("C2. Same, allowing an approach-angle tolerance (task redundancy)")
CONE = {"ground pick": 20, "container": 20, "panel (45-90 deg)": 10, "electromagnet": 10}


def best_in_cone(arm, T, max_tilt_deg, n_tilt=3, n_az=8):
    """Tilt the approach axis up to max_tilt about the TCP; keep the TCP point.
    Returns (q, dexterity, tilt_deg) of the most dexterous feasible pose."""
    best = (None, -1.0, 0.0)
    for tilt in np.linspace(0, max_tilt_deg, n_tilt):
        for az in (np.linspace(0, 2 * np.pi, n_az, endpoint=False) if tilt else [0.0]):
            x, y = T[:3, 0], T[:3, 1]
            k = np.cos(az) * x + np.sin(az) * y            # tilt axis, perp. to z
            t = np.radians(tilt)
            K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            Rk = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K   # Rodrigues
            Tt = T.copy(); Tt[:3, :3] = Rk @ T[:3, :3]
            q = best_solution(arm, Tt)
            if q is not None and (d := dexterity(arm, q)) > best[1]:
                best = (q, d, tilt)
    return best


for name, Ts in TARGETS.items():
    res = [best_in_cone(arm, T, CONE[name]) for T in Ts]
    q_ = np.array([r[0] for r in res])
    summary[name]["dex_cone"] = np.array([r[1] for r in res])
    print(f"{name:18s} tilt <= {CONE[name]:2d} deg | min|sin q5| "
          f"{np.abs(np.sin(q_[:, 4])).min():.2f} | 1/cond {min(r[1] for r in res):.3f}-"
          f"{max(r[1] for r in res):.3f} | tilt used up to {max(r[2] for r in res):.0f} deg")

allq = np.vstack([s["q"] for s in summary.values()])
print("joint ranges used [deg]:")
for i in range(6):
    print(f"  J{i+1}: {np.degrees(allq[:, i].min()):7.1f} .. "
          f"{np.degrees(allq[:, i].max()):7.1f}   (limit {np.degrees(arm.qmin[i]):.0f}"
          f" .. {np.degrees(arm.qmax[i]):.0f})")
np.savez("step2_results.npz", d1=arm.d1, a2=A2, d4=D4, d6=arm.d6, grid=grid, ok=ok)

# ================================================= figures
# Fig 1: arm drawn at representative targets, side + top view
picks = [("ground pick", int(np.argmax([T[0, 3] for T in TARGETS["ground pick"]]))),
         ("container", 1),
         ("panel (45-90 deg)", int(np.argmax([T[0, 3] for T in TARGETS["panel (45-90 deg)"]]))),
         ("electromagnet", 4)]
cols = {"ground pick": "tab:green", "container": "tab:purple",
        "panel (45-90 deg)": "tab:orange", "electromagnet": "tab:red"}
fig, ax = plt.subplots(1, 2, figsize=(13, 5.4))
for a_, (i, j) in zip(ax, ((0, 2), (0, 1))):
    if j == 2:
        a_.add_patch(Rectangle((BUMPER_X - ROVER.length, 0.15), ROVER.length,
                               DECK - 0.15, fc="0.88", ec="k"))
        for wx in (BUMPER_X - 0.15, BUMPER_X - ROVER.length + 0.15):
            a_.add_patch(Circle((wx, ROVER.wheel_radius), ROVER.wheel_radius, fc="0.6", ec="k"))
        a_.axhline(0, color="saddlebrown", lw=2)
        for th in PANEL.tilt_range_deg:
            p_, _ = panel(th, 2, 1)
            a_.plot(p_[:, 0], p_[:, 2], color="tab:orange", lw=1.5)
    else:
        a_.add_patch(Rectangle((BUMPER_X - ROVER.length, -ROVER.width / 2),
                               ROVER.length, ROVER.width, fc="0.88", ec="k"))
    for name, idx in picks:
        q = best_solution(arm, TARGETS[name][idx])
        P = arm.points(q) + [0, 0, DECK]
        a_.plot(P[:, i], P[:, j], "-o", color=cols[name], lw=3, ms=5, label=name)
    a_.set_aspect("equal"), a_.grid(alpha=0.3), a_.set_xlabel("x forward [m]")
    a_.set_ylabel("z up [m]" if j == 2 else "y left [m]")
ax[0].set_xlim(-1.2, 1.2), ax[0].set_ylim(-0.05, 1.3)
ax[1].set_xlim(-1.2, 1.2), ax[1].set_ylim(-0.8, 0.8)
ax[0].set_title(f"Arm at extreme targets (d1 {arm.d1:.2f}, a2 {A2:.2f}, d4 {D4:.2f}, "
                f"tool {arm.d6:.2f} m)")
ax[1].set_title("Top view")
ax[0].legend(fontsize=8, loc="upper left")
fig.tight_layout(), fig.savefig(FIG / "step2_arm_poses.png", dpi=130)

# Fig 2: (a) design map of the sweep, (b) wrist-centre workspace slice
fig, ax = plt.subplots(1, 2, figsize=(13, 5.2))
ax[0].imshow(ok.T, origin="lower", cmap="Greens", alpha=0.6,
             extent=[grid[0] - 0.005, grid[-1] + 0.005, grid[0] - 0.005, grid[-1] + 0.005])
for s in (0.7, 0.8, 0.9, 1.0):
    ax[0].plot(grid, s - grid, "k:", lw=0.8)
    xt = min(s - 0.30, 0.52)
    ax[0].text(xt, s - xt, f"a2+d4={s}", fontsize=7, rotation=-45,
               ha="center", va="center", backgroundcolor="w")
ax[0].plot(A2 - 0.02, D4 - 0.02, "ks", label="min-sum feasible")
ax[0].plot(A2, D4, "r*", ms=14, label="chosen (+2 cm each)")
ax[0].set_xlim(grid[0], grid[-1]), ax[0].set_ylim(grid[0], grid[-1])
ax[0].set_xlabel("a2 upper arm [m]"), ax[0].set_ylabel("d4 forearm [m]")
ax[0].set_title("Designs reaching ALL task targets (green)"), ax[0].legend()
# workspace slice: wrist centre over q2, q3 within limits and margin
q2s = np.linspace(arm.qmin[1], arm.qmax[1], 220)
q3s = np.linspace(arm.qmin[2], arm.qmax[2], 220)
Q2, Q3 = np.meshgrid(q2s, q3s)
mask = np.abs(Q3) >= Q3_MARGIN
R_ = A2 * np.cos(Q2) + D4 * np.cos(Q2 + Q3)
Z_ = arm.d1 + A2 * np.sin(Q2) + D4 * np.sin(Q2 + Q3) + DECK
ax[1].plot(np.r_[R_[mask], -R_[mask]], np.r_[Z_[mask], Z_[mask]], ".", ms=1,
           color="0.75", label="wrist-centre workspace (J1 = 0 / 180 deg)")
for name, Ts in TARGETS.items():
    W = np.array([T[:3, 3] - arm.d6 * T[:3, 2] for T in Ts])
    r = np.hypot(W[:, 0], W[:, 1]) * np.sign(W[:, 0] + 1e-12)
    ax[1].plot(r, W[:, 2] + DECK, "x", color=cols[name], label=name + " (wrist centre)")
ax[1].add_patch(Rectangle((BUMPER_X - ROVER.length, 0.15), ROVER.length, DECK - 0.15,
                          fc="none", ec="k", lw=1))
ax[1].axhline(0, color="saddlebrown", lw=2)
ax[1].set_aspect("equal"), ax[1].grid(alpha=0.3)
ax[1].set_xlabel("signed horizontal distance from J1 axis [m]"), ax[1].set_ylabel("z [m]")
ax[1].set_title("Workspace slice vs task wrist centres (|q3| >= 15 deg;\n"
                "collisions are checked in the IK, not shaded here)")
ax[1].legend(fontsize=7, loc="upper left", bbox_to_anchor=(1.01, 1.0), markerscale=1)
fig.tight_layout(), fig.savefig(FIG / "step2_workspace.png", dpi=130)

# Fig 3: dexterity on the panel face (60 deg) + per-task distribution
fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
P60, Z60 = panel(PANEL.tilt_deg, 19, 15)
D60 = []
for p, z in zip(P60, Z60):
    q = best_solution(arm, tool_frame(p - [0, 0, DECK], z, (p[0], p[1], 0)))
    D60.append(np.nan if q is None else dexterity(arm, q))
s_ = np.linspace(0, PANEL.height, 19)
y_ = np.linspace(-PANEL.width / 2, PANEL.width / 2, 15)
im = ax[0].pcolormesh(y_ * 1e3, s_ * 1e3, np.array(D60).reshape(19, 15), shading="auto",
                      cmap="viridis", vmin=0)
fig.colorbar(im, ax=ax[0], label="1 / cond(J)  (0 = singular)")
ax[0].set_aspect("equal"), ax[0].set_xlabel("across panel [mm]")
ax[0].set_ylabel("up the panel face [mm]")
ax[0].set_title(f"Dexterity over the panel face (tilt {PANEL.tilt_deg:.0f} deg)")
for k_, (name, s) in enumerate(summary.items()):
    jit = rng.uniform(-0.12, 0.12, len(s["dex"]))
    ax[1].plot(k_ - 0.18 + jit, s["dex"], "o", mfc="none", ms=4, color=cols[name],
               label="exact approach" if k_ == 0 else None)
    ax[1].plot(k_ + 0.18 + jit, s["dex_cone"], "o", ms=4, color=cols[name],
               label="with approach tolerance" if k_ == 0 else None)
ax[1].legend(fontsize=8)
ax[1].set_xticks(range(len(summary)), list(summary), fontsize=8)
ax[1].set_ylabel("1 / cond(J) at the chosen IK branch"), ax[1].set_ylim(0, None)
ax[1].set_title("Distance from singularity at every task target"), ax[1].grid(alpha=0.3)
fig.tight_layout(), fig.savefig(FIG / "step2_dexterity.png", dpi=130)
print(f"\nfigures written to {FIG}")
