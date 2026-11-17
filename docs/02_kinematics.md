# Step 2 — Kinematics

## 2.1 Layout

The arm is six revolute joints: an anthropomorphic arm with a spherical wrist. This is the PUMA layout, and most of the rover arms in step 1 use it.

| Joint | Motion | Axis at q = 0 |
|---|---|---|
| J1 | base yaw | vertical |
| J2 | shoulder pitch | horizontal |
| J3 | elbow pitch | horizontal |
| J4 | forearm roll | along the forearm |
| J5 | wrist pitch | ⟂ forearm |
| J6 | tool roll | along the tool |

Axes 4, 5 and 6 cross in one point, the **wrist centre**. This choice matters for two reasons:

- **Decoupling.** The wrist centre position depends only on q1–q3. IK therefore splits into a 3-joint position problem and a 3-joint orientation problem, each solved in closed form (Pieper's condition). The solver is fast and exact and returns all 8 solutions. The autonomous panel approaches need exactly this, because 144 of the 300 Maintenance points are autonomy bonuses (8 elements x 18 pts).
- **Mechanical.** Putting the three wrist axes through one point makes the wrist compact. Step 4 has to fit three drives there, probably as a differential wrist or with motors moved back into the forearm.

## 2.2 DH parameters

Standard DH, Spong convention: `A_i = Rz(θ_i) Tz(d_i) Tx(a_i) Rx(α_i)`. Frame 0 is at the base mount on the deck, with x forward, y left and z up.

| i | a [m] | α | d [m] | θ |
|---|---|---|---|---|
| 1 | 0 | +90° | d1 = 0.12 | q1 |
| 2 | a2 = 0.39 | 0 | 0 | q2 |
| 3 | 0 | +90° | 0 | q3 + 90° |
| 4 | 0 | −90° | d4 = 0.40 | q4 |
| 5 | 0 | +90° | 0 | q5 |
| 6 | 0 | 0 | d6 = 0.18 | q6 |

The +90° offset on joint 3 makes q = 0 the straight arm pointing forward. With that offset, "elbow singular" simply means q3 = 0.

The joint limits are ASSUMED hardware stops: J1 ±180°, J2 −45…135°, J3 ±160°, J4 ±180°, J5 ±120°, J6 ±360°. d1 = 0.12 m is ASSUMED to leave room for the J1 and J2 drives.

## 2.3 Choosing a2 and d4

I swept a grid of a2 and d4 from 0.25 to 0.55 m in 1 cm steps, 961 designs. A design is feasible if **every** task target from step 1 (547 poses) has an IK branch that:
- stays within the joint limits,
- keeps |q3| ≥ 15° (away from the straight-arm singularity),
- has no link (shoulder → elbow → wrist → TCP, 4 cm radius) inside the rover body or below the ground.

- **Result:** 189 designs are feasible. The shortest is a2 = 0.37, d4 = 0.38 (sum 0.75 m). I added 2 cm per link for build tolerance, giving **a2 = 0.39 m, d4 = 0.40 m** (sum 0.79 m). This is consistent with step 1's R-02 (≥ 0.753 m mount → wrist centre).
- **The lower edge of the feasible region** is set by the far electromagnet target (reach).
- **The upper edge** is set by the *near* panel points. A long arm has to fold the tool back toward the rover there, which exceeds the J5 ±120° and J2 −45° limits or hits the deck. I checked this by listing the failing constraint for the designs (0.50, 0.50), (0.55, 0.35) and (0.30, 0.50). So an arm can be too long, not only too short.
- For comparison, Scorpio uses 405 + 425 mm and FRoST 430 + 435 mm (step 1, refs [6], [7]). The two-link sum here comes out shorter because the ERC targets are close to the rover.

## 2.4 Independent checks

| Check | Result |
|---|---|
| FK vs hand-computed poses (straight forward, straight up, forearm down, turned left with tool up) | error ≤ 1e-16 m |
| Geometric Jacobian vs central finite differences of FK (200 random q) | max error 2.2e-10 |
| Analytic IK round trip (10 000 random q) | 8 solutions per pose, FK(IK(T)) − T ≤ 3.9e-13, original q found 10000/10000 |
| Closed-form det J vs numerical det (1000 random q) | 9e-16 (relative) |
| Analytic IK vs numerical damped-least-squares IK, 3 random seeds per target | 1633/1641 converged (8 stalled at limits); every converged answer equals an analytic branch (max diff 8e-9 rad) |

## 2.5 Singularities

```math
\det J = a_2\, d_4\, \sin q_3\,\bigl(a_2\cos q_2 + d_4\cos(q_2+q_3)\bigr)\,\sin q_5
```

The determinant factors into three singularities, and check B4 confirms the formula numerically:

| Factor | Singularity | Physical meaning |
|---|---|---|
| sin q3 = 0 | **elbow** | Arm fully straight; no velocity along the arm. Kept ≥ 15° away by design (margin at targets ≥ 42°). |
| a2 cos q2 + d4 cos(q2+q3) = 0 | **shoulder** | Wrist centre on the J1 axis; J1 has no effect on it. Closest target is 0.22 m away. |
| sin q5 = 0 | **wrist** | J4 and J6 aligned; one tool rotation is lost and J4/J6 rates blow up near it. |

**Finding: the wrist singularity sits right on the task targets.** With a strictly vertical top-down grasp, or a push exactly normal to the panel, some ground and panel targets come out with |sin q5| = 0.01–0.03, i.e. 1/cond(J) = 0.002. These are the poses where the forearm happens to line up with the tool. Cartesian jogging, which teleoperation and visual servoing both use, would ask J4 and J6 for huge speeds there.

The fix is in the task, not the hardware. Allowing the approach to tilt up to 20° from vertical for ground picks, and 10° from the panel normal for switches (ASSUMED acceptable; confirm with gripper and panel tests), lets the planner choose a better pose:

| Task | worst 1/cond, exact approach | worst 1/cond, with tolerance | worst wrist angle |q5| |
|---|---|---|---|
| ground pick | 0.002 | 0.089 | 21° |
| panel (45–90° tilt) | 0.007 | 0.062 | 16° |
| container | 0.156 | 0.172 | 67° |
| electromagnet | 0.075 | 0.092 | 70° |

1/cond(J) is the inverse condition number with the rotation rows scaled by a2 + d4: 1 is isotropic, 0 is singular. **Rule for the arm software:** treat the approach direction as a cone, not a single vector, and pick the most dexterous pose inside it. MoveIt supports this with orientation-constraint tolerances.

## 2.6 Joint ranges used, which feed steps 4 and 5

J1 needs the full ±180° (the container is behind the base). J2 needs −15…135°, J3 ±148°, J5 ±118° against its ±120° limit, so **J5 range is a binding hardware requirement**. J4 and J6 need ±180°. J6 rolls continuously, so it should get a slip ring or cable loop, as Scorpio's wrist does.

## Figures

![arm poses](../figures/step2_arm_poses.png)
![workspace](../figures/step2_workspace.png)
![dexterity](../figures/step2_dexterity.png)

## Rerun

```bash
.venv/Scripts/python.exe step2_kinematics.py      # ~2.5 min (sweep), log in step2_output.txt
```
