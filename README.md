# Rover arm: design study of a 6-DOF arm for a Mars rover

Design study of a 6-DOF robotic arm for an ERC-class Mars rover. The host rover is Beyond Robotics' **Talos 2.x**, which stays as it is; only the arm is redesigned. The study covers requirements, kinematics, joint torques, a drivetrain trade study, SOLIDWORKS CAD and verification (FEA, Motion Study, optional ROS 2/Gazebo).

Every result is checked against something independent: a hand calculation, a second method, or published data.

## Steps

| # | Step | Main files | Status |
|---|---|---|---|
| 1 | Requirements: ERC tasks, reach, payload, mass budget (cited) | `spec.py`, `step1_requirements.py`, [docs/01_requirements.md](docs/01_requirements.md) | ✅ done |
| 2 | Kinematics: DH parameters, FK/IK, workspace vs targets, singularities | `kinematics.py`, `tasks.py`, `step2_kinematics.py`, [docs/02_kinematics.md](docs/02_kinematics.md) | ✅ done |
| 3 | Joint torques and mass budget: static + dynamic, motors at the base vs at the joints | `mass_model.py`, `dynamics.py`, `step3_torques.py`, [docs/03_torques_mass.md](docs/03_torques_mass.md) | ✅ done |
| 4 | Drivetrain trade study per joint; catalogue motors/gearboxes with margins | | ⏳ next |
| 5 | SOLIDWORKS CAD (built by Anna, guided step by step, model checked) | | |
| 6 | Verification: link FEA, Motion Study torques vs step 3, URDF → ROS 2/Gazebo (optional) | | |

## Step 1 results

Full details, sources and the assumptions still to confirm are in [docs/01_requirements.md](docs/01_requirements.md).

| Requirement | Value |
|---|---|
| Reach, base mount → wrist centre | ≥ 0.75 m (0.93 m to the fingertip) |
| Design payload | 2.0 kg + 0.8 kg gripper (the heaviest object is a ~1.7 kg rock) |
| Load case | Full reach, rover tilted 30°, 50 N / 3 N·m at the tool |
| Arm mass | 8 kg target, 9 kg max (rover stays ≤ 60 kg and keeps full ERC mass points) |
| Joint speed | J1–J3 ≥ 30 °/s, wrist ≥ 60 °/s (the Probing task needs < 7:30) |
| Holds pose without power | Required (self-locking or brake on shoulder and elbow) |
| Tip deflection / repeatability | ≤ 3 mm / ≤ 2 mm |

![task geometry](figures/step1_task_geometry.png)

## Step 2 results

6R arm with a spherical wrist and closed-form IK (8 branches). Links: **d1 0.12, a2 0.39, d4 0.40, tool 0.18 m**. These are the shortest lengths that reach all 547 task poses within the joint limits without hitting the rover, plus 2 cm per link. Checks: FK against hand-computed poses (1e-16), Jacobian against finite differences (2e-10), IK round trip on 10 000 poses (4e-13), det J closed form against numeric (9e-16), analytic IK against numeric DLS IK on every target (8e-9 rad).

The wrist singularity (q5 = 0) lands on some ground and panel targets when the approach is exact. A 20° / 10° approach-angle tolerance lifts the worst 1/cond(J) from 0.002 to 0.06–0.09. See [docs/02_kinematics.md](docs/02_kinematics.md).

![workspace](figures/step2_workspace.png)

## Step 3 results

Recursive Newton–Euler dynamics, checked against an independently built mass matrix (5e-16), the potential-energy gradient (1e-8 N·m), Jᵀ F (3e-14) and an energy balance (4e-11 J). The drive mass comes from a law fitted to 14 catalogue actuators (m = 0.194·T^0.45). Drive masses and torques are iterated until they agree.

| Layout | Shoulder rated torque | Arm mass |
|---|---|---|
| A: drives at the joints | 66 N·m | 7.06 kg |
| B: motors moved back (belts carry speed) | 62 N·m | 7.20 kg |
| C: elbow drive at the shoulder + parallelogram | **48 N·m** | 7.21 kg |

Gravity under a 30° rover tilt sets the drive sizes. The inertial part is at most about 4 N·m at the required speeds, so holding without power matters more than speed. Run on Scorpio's geometry with the self-weight scaled to their 13 kg, the same model reproduces their published shoulder and wrist torques within 0.2 % (elbow +7 %).

![torques](figures/step3_torques.png)

## Run

```bash
py -3.14 -m venv .venv
.venv/Scripts/python.exe -m pip install --no-cache-dir -r requirements.txt
.venv/Scripts/python.exe step1_requirements.py
.venv/Scripts/python.exe step2_kinematics.py     # ~2.5 min
.venv/Scripts/python.exe step3_torques.py        # ~7 min
```

ERC documents are not redistributed here. See [references/README.md](references/README.md) for where to download them.
