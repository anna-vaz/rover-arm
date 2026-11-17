"""Step 1 -- requirements: derive the numbers in spec.py and check them.

What this script does
  1. Payload masses (probe, rock, liquid) -- each computed two ways.
  2. Task target points -> where the wrist centre must go (ground pick,
     onboard container, maintenance panel over a range of tilts,
     electromagnet on the side face). Reach requirement = farthest one.
  3. Mass budget from the ERC mass scoring (points vs rover mass).
  4. Joint speed from the Probing-task time bonus.
  5. Figures: figures/step1_task_geometry.png, figures/step1_mass_budget.png

Frame: rover frame, origin on the ground directly under the arm base axis,
x forward, y left, z up. The arm mounts at (0, 0, deck_height).

Run:  .venv/Scripts/python.exe step1_requirements.py
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

from spec import ROVER, OBJ, PANEL, ARM, G, mass_points, MASS_LIMIT

FIG = Path(__file__).parent / "figures"
FIG.mkdir(exist_ok=True)
rng = np.random.default_rng(1)


def header(t):
    print("\n" + t + "\n" + "-" * len(t))


# ---------------------------------------------------------------- 1. masses
header("1. Payload masses")
o = OBJ
# probe: analytic = cone + cylinder shaft + cylinder head
r_s, r_h = o.probe_shaft_d / 2, o.probe_head_d / 2
L_shaft = o.probe_len - o.probe_cone_len - o.probe_head_len
V_probe = (np.pi * r_s**2 * o.probe_cone_len / 3 + np.pi * r_s**2 * L_shaft
           + np.pi * r_h**2 * o.probe_head_len)


# independent: revolve the radius profile r(x) and integrate pi r^2 dx
def probe_radius(x):
    return np.where(x < o.probe_cone_len, r_s * x / o.probe_cone_len,
                    np.where(x < o.probe_len - o.probe_head_len, r_s, r_h))


x = np.linspace(0, o.probe_len, 400_001)
V_probe_num = np.trapezoid(np.pi * probe_radius(x) ** 2, x)
m_probe = o.rho_al * V_probe
print(f"probe volume analytic {V_probe*1e6:8.3f} cm^3 | revolved profile "
      f"{V_probe_num*1e6:8.3f} cm^3 | rel. diff {abs(V_probe-V_probe_num)/V_probe:.1e}")
print(f"probe mass (solid Al) = {m_probe:.3f} kg  (upper bound; may be hollow)")

# rock: ellipsoid with full axes a,b,c -> V = pi/6 abc ; check: Monte Carlo
a, b, c = o.rock_axes
V_rock = np.pi / 6 * a * b * c
P = rng.uniform(-0.5, 0.5, size=(2_000_000, 3))
inside = ((P / 0.5) ** 2).sum(1) <= 1.0          # unit-cube ellipsoid test
V_rock_mc = inside.mean() * a * b * c
m_rock = o.rho_rock * V_rock
print(f"rock {a*1e3:.0f}x{b*1e3:.0f}x{c*1e3:.0f} mm ellipsoid: V = {V_rock*1e6:.1f} cm^3 "
      f"(Monte Carlo {V_rock_mc*1e6:.1f}) -> {m_rock:.2f} kg at {o.rho_rock:.0f} kg/m^3")
m_liquid = o.liquid_ml * 1e-3
print(f"liquid sample {o.liquid_ml:.0f} ml -> {m_liquid:.2f} kg ; plate (assumed) "
      f"{o.plate_mass:.1f} kg")
heaviest = max(m_probe, m_rock, m_liquid, o.plate_mass)
print(f"heaviest object {heaviest:.2f} kg -> design payload {ARM.payload:.1f} kg "
      f"(margin x{ARM.payload/heaviest:.2f}); + gripper {ARM.gripper_mass:.1f} kg "
      f"= {ARM.payload+ARM.gripper_mass:.1f} kg hanging at the tool")

# --------------------------------------------------------------- 2. targets
header("2. Task targets -> wrist-centre positions")
base = np.array([0.0, 0.0, ROVER.deck_height])
bumper_x = ROVER.base_setback
tl = ARM.tool_len
targets = {}   # name -> (grasp points Nx3, wrist centres Nx3)

# (a) ground pick: probe / rock / Astro-Bio cup in front of the bumper,
#     vertical top-down approach, grasp 30 mm above ground
xs = np.linspace(bumper_x + 0.10, bumper_x + 0.40, 7)
ys = np.linspace(-0.30, 0.30, 7)
gp = np.array([[xx, yy, 0.03] for xx in xs for yy in ys])
targets["ground pick"] = (gp, gp + [0, 0, tl])

# (b) onboard container on the deck behind the base, vertical approach
cp = np.array([[-0.35, yy, ROVER.deck_height + 0.15] for yy in (-0.15, 0.0, 0.15)])
targets["container"] = (cp, cp + [0, 0, tl])


# (c) maintenance panel, face tilted th from horizontal, swept over the range
def panel_points(th_deg, n_s=10, n_y=7):
    th = np.radians(th_deg)
    x0 = bumper_x + PANEL.standoff
    s = np.linspace(0, PANEL.height, n_s)
    y = np.linspace(-PANEL.width / 2, PANEL.width / 2, n_y)
    pts = np.array([[x0 + si * np.cos(th), yi, PANEL.bottom_z + si * np.sin(th)]
                    for si in s for yi in y])
    n_out = np.array([-np.sin(th), 0.0, np.cos(th)])   # face normal, toward rover
    return pts, pts + tl * n_out


pan_p, pan_w = [], []
for th in np.linspace(*PANEL.tilt_range_deg, 7):
    p_, w_ = panel_points(th)
    pan_p.append(p_), pan_w.append(w_)
targets["panel (45-90 deg)"] = (np.vstack(pan_p), np.vstack(pan_w))

# (d) electromagnet on the left side face (normal +y), sideways approach
y_face = PANEL.width / 2 + 0.05
mz = np.linspace(*PANEL.magnet_z, 5)
mp = np.array([[bumper_x + PANEL.standoff + 0.10, y_face, zz] for zz in mz])
targets["electromagnet"] = (mp, mp + [0, tl, 0])

reach = {}
for k, (p_, w_) in targets.items():
    d = np.linalg.norm(w_ - base, axis=1)
    reach[k] = (d.min(), d.max())
    print(f"{k:20s}: |wrist centre - base mount| = {d.min():.3f} ... {d.max():.3f} m")
R_need = max(v[1] for v in reach.values())
R_req = 1.10 * R_need
print(f"farthest wrist centre {R_need:.3f} m -> reach requirement (+10%) "
      f"{R_req:.3f} m from the base mount to the wrist centre, "
      f"{R_req + tl:.3f} m to the fingertip")

# hand check of the farthest ground point (bumper + 0.40, y = 0.30)
hx, hy, hz = bumper_x + 0.40, 0.30, 0.03 + tl - ROVER.deck_height
print(f"hand check ground corner: sqrt({hx:.2f}^2 + {hy:.2f}^2 + {hz:.2f}^2) = "
      f"{np.sqrt(hx**2 + hy**2 + hz**2):.3f} m")
c45 = np.cos(np.radians(45))          # 45 deg panel, top far corner
hx = bumper_x + PANEL.standoff + PANEL.height * c45 - tl * c45
hz = PANEL.bottom_z + PANEL.height * c45 + tl * c45 - ROVER.deck_height
print(f"hand check 45-deg panel top corner: sqrt({hx:.3f}^2 + 0.165^2 + {hz:.3f}^2)"
      f" = {np.sqrt(hx**2 + 0.165**2 + hz**2):.3f} m")
# minimum reach: the arm must also fold close to its base (container)
print(f"closest wrist centre {min(v[0] for v in reach.values()):.3f} m "
      "-> arm must fold to < this (no reach hole near the base)")

# ----------------------------------------------------------- 3. mass budget
header("3. Mass budget from ERC scoring")
for m in (55, 60, 61, 70, 75, 80, 100):
    print(f"rover {m:5.1f} kg -> {float(mass_points(m)):6.1f} pts per ride")
print("check vs Appendix 2: max 6 x 30 = "
      f"{6*float(mass_points(40)):.0f} (sheet: 180); penalty floor 6 x "
      f"{float(mass_points(120)):.0f} = {6*float(mass_points(120)):.0f} (sheet: -300)")
m_free = 60.0 - (ROVER.mass_total - ROVER.old_arm_mass)
print(f"Talos 2 {ROVER.mass_total:.0f} kg incl. old arm (assumed {ROVER.old_arm_mass:.0f} kg)"
      f" -> new arm can weigh up to {m_free:.1f} kg before losing mass points")
print(f"every kg above that costs 1 pt on each of the 4 rides with the arm "
      f"(Sampling, Astro-Bio, Maintenance, Probing) = 4 pts/kg of 3000")
print(f"=> mass_max {ARM.mass_max:.1f} kg, target {ARM.mass_target:.1f} kg (1 kg margin)")

# ------------------------------------------------------------- 4. speeds
header("4. Joint speed from the Probing time bonus (< 7:30 for 100 %)")
v, acc = ARM.v_joint_big_dps, 2 * ARM.v_joint_big_dps    # deg/s, deg/s^2
t_swing = 180 / v + v / acc          # trapezoid 180 deg: cruise + one ramp time
t_cycle = 2 * t_swing + 15 + 3       # out + back + fine approach + grasp
print(f"J1 swing 180 deg at {v:.0f} deg/s, {acc:.0f} deg/s^2: {t_swing:.1f} s")
print(f"pick-and-stow cycle ~ {t_cycle:.0f} s -> 3 probes {3*t_cycle/60:.1f} min "
      f"of 7.5 min; leaves {7.5-3*t_cycle/60:.1f} min to drive/search")

# --------------------------------------------------------------- figures
# Fig 1: side view (x-z) and top view (x-y) of the task geometry
fig, ax = plt.subplots(1, 2, figsize=(13, 5.2))
cols = {"ground pick": "tab:green", "container": "tab:purple",
        "panel (45-90 deg)": "tab:orange", "electromagnet": "tab:red"}
for view, a_ in zip(((0, 2), (0, 1)), ax):
    i, j = view
    # rover body
    if j == 2:
        a_.add_patch(Rectangle((bumper_x - ROVER.length, 0.15), ROVER.length,
                               ROVER.deck_height - 0.15, fc="0.85", ec="k"))
        for wx in (bumper_x - 0.15, bumper_x - ROVER.length + 0.15):
            a_.add_patch(Circle((wx, ROVER.wheel_radius), ROVER.wheel_radius,
                                fc="0.6", ec="k"))
        a_.axhline(0, color="saddlebrown", lw=2)
        for th in PANEL.tilt_range_deg + (PANEL.tilt_deg,):
            p_, _ = panel_points(th, 2, 1)
            a_.plot(p_[:, 0], p_[:, 2], "-", color="tab:orange",
                    lw=3 if th == PANEL.tilt_deg else 1)
    else:
        a_.add_patch(Rectangle((bumper_x - ROVER.length, -ROVER.width / 2),
                               ROVER.length, ROVER.width, fc="0.85", ec="k"))
        x0 = bumper_x + PANEL.standoff
        a_.add_patch(Rectangle((x0, -PANEL.width / 2 - 0.05), 0.45,
                               PANEL.width + 0.10, fc="none", ec="tab:orange", lw=2))
    for k, (p_, w_) in targets.items():
        a_.plot(p_[:, i], p_[:, j], ".", ms=3, color=cols[k], alpha=0.5)
        a_.plot(w_[:, i], w_[:, j], "x", ms=4, color=cols[k], label=k)
    a_.add_patch(Circle((base[i], base[j]), R_req, fc="none", ec="b", ls="--"))
    a_.plot(base[i], base[j], "bs", ms=8, label="arm base mount")
    a_.set_aspect("equal"), a_.grid(alpha=0.3)
    a_.set_xlabel("x forward [m]")
    a_.set_ylabel("z up [m]" if j == 2 else "y left [m]")
ax[0].set_title(f"Side view: dots = grasp points, x = wrist centres\n"
                f"dashed = reach requirement {R_req:.2f} m (mount -> wrist centre)")
ax[1].set_title("Top view (panel box outline, orange)")
ax[0].set_xlim(-1.2, 1.3), ax[0].set_ylim(-0.1, 1.4)
ax[1].set_xlim(-1.2, 1.3), ax[1].set_ylim(-1.0, 1.0)
ax[0].legend(loc="upper left", fontsize=8)
fig.tight_layout()
fig.savefig(FIG / "step1_task_geometry.png", dpi=130)

# Fig 2: mass scoring + reference arms
fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
m = np.linspace(40, 110, 701)
ax[0].plot(m, mass_points(m), "k")
ax[0].axvline(60, ls=":", c="g"), ax[0].axvline(MASS_LIMIT, ls=":", c="r")
ax[0].plot(ROVER.mass_total, mass_points(ROVER.mass_total), "bo",
           label=f"Talos 2 ({ROVER.mass_total:.0f} kg)")
ax[0].axvspan(ROVER.mass_total - ROVER.old_arm_mass + ARM.mass_target,
              ROVER.mass_total - ROVER.old_arm_mass + ARM.mass_max, color="g",
              alpha=0.2, label="Talos + new arm (target..max)")
ax[0].set_xlabel("rover mass during the ride [kg]"), ax[0].set_ylabel("points per ride")
ax[0].set_title("ERC mass score per ride (App. 2 O/ADP-010/030)")
ax[0].legend(), ax[0].grid(alpha=0.3)
# reference arms: arm mass vs payload moment (payload x reach)
refs = [("FRoST ARES (10 kg tested, 0.73 m)", 16.0, 10.0 * 0.73),
        ("Scorpio (5 kg, 1.2 m)", 13.0, 5.0 * 1.2),
        ("ARES 7 URC (7 kg, 1.17 m)", 14.0, 7.0 * 1.17)]
for name, ma, mom in refs:
    ax[1].plot(mom, ma, "ko"), ax[1].annotate(name, (mom, ma), fontsize=8,
                                               xytext=(4, 4), textcoords="offset points")
mom_ours = (ARM.payload + ARM.gripper_mass) * (R_req + tl)
ax[1].plot(mom_ours, ARM.mass_target, "g*", ms=14, label="this arm: target")
ax[1].plot(mom_ours, ARM.mass_max, "r*", ms=10, label="this arm: max")
ax[1].set_xlabel("payload x reach [kg m]"), ax[1].set_ylabel("arm mass [kg]")
ax[1].set_xlim(0, 10), ax[1].set_ylim(0, 20)
ax[1].set_title("Reference rover arms vs this design")
ax[1].legend(loc="lower right"), ax[1].grid(alpha=0.3)
fig.tight_layout()
fig.savefig(FIG / "step1_mass_budget.png", dpi=130)
print(f"\nfigures written to {FIG}")
print(f"our payload moment {(ARM.payload+ARM.gripper_mass):.1f} kg x "
      f"{R_req+tl:.2f} m = {mom_ours:.2f} kg m")
