# Rover arm: design study of a 6-DOF arm for a Mars rover

Design study of a 6-DOF robotic arm for an ERC-class Mars rover. The host rover is Beyond Robotics' **Talos 2.x**, which stays as it is; only the arm is redesigned. The study covers requirements, kinematics, joint torques, a drivetrain trade study, SOLIDWORKS CAD and verification (FEA, Motion Study, optional ROS 2/Gazebo).

Every result is checked against something independent: a hand calculation, a second method, or published data.

## Steps

| # | Step | Main files | Status |
|---|---|---|---|
| 1 | Requirements: ERC tasks, reach, payload, mass budget (cited) | `spec.py`, `step1_requirements.py`, [docs/01_requirements.md](docs/01_requirements.md) | ✅ done |
| 2 | Kinematics: DH parameters, FK/IK, workspace vs targets, singularities | `kinematics.py`, `tasks.py`, `step2_kinematics.py`, [docs/02_kinematics.md](docs/02_kinematics.md) | ✅ done |
| 3 | Joint torques and mass budget: static + dynamic, motors at the base vs at the joints | `mass_model.py`, `dynamics.py`, `step3_torques.py`, [docs/03_torques_mass.md](docs/03_torques_mass.md) | ✅ done |
| 4 | Drivetrain trade study per joint; catalogue motors/gearboxes with margins | `drivetrain.py`, `loads.py`, `step4_drivetrain.py`, [docs/04_drivetrain.md](docs/04_drivetrain.md) | ✅ done |
| 5 | Pre-CAD sizing + concept layout; SOLIDWORKS CAD (built by Anna, guided step by step, model checked) | `step5_sizing.py`, `cad_layout.py`, `step5_layout_clash.py`, `check_cad.py`, `cad/sw/CadCheck.cs`, [docs/05_cad_guide.md](docs/05_cad_guide.md) | ✅ sizing + layout + checker · ✅ 19 parts, 7 link sub-assemblies, top assembly `cad/asm/rover_arm.SLDASM` (checker 42/42) |
| 6 | Verification: CAD torques/margins, Motion Study vs Python, link FEA, URDF → ROS 2/Gazebo | `step6a_cad_torques.py`, `cad/sw/MotionStudyRun.cs`, `step6_verify.py`, `step6b_motion_kinematics.py`, `step6c_fea*.py`, `cad/sw/FeaLink.cs`, `step6f_*.py`, `ros2/`, [docs/06_verification_guide.md](docs/06_verification_guide.md) | ✅ 6a torques with CAD masses (all parts pass, J2 1.17) · ✅ 6b Motion Study = Python to 0.5 % of the dynamic torque · ✅ 6c link FEA (strength FS ≥ 12.5; rev B sag 3.28 mm failed) · ✅ 6d rev C lugs + 6e rev C turntable: sag 3.00 mm incl. turntable (at the limit), arm 8.90 kg ≤ 9, J2 clear to −44° · ✅ 6f URDF + Gazebo: torques = Python RNEA within 2 % of the dynamic part · ⏳ URDF |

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

## Step 4 results

Every mechanism was checked against every joint for torque, peak, range, power-off holding, motor torque and speed. The checks include hand calculations: lead-screw self-locking, linear-actuator range and worm irreversibility.
- **Backlash decides the gear type.** RSS TCP error is 42 mm with planetary geared steppers, 13 mm with worms and **1.1 mm with strain-wave gears** on J1–J3. The requirement is 2 mm.
- **Linear actuators** only reach 70–92° across a joint; J2 needs 150°.
- **Selected:** Harmonic CSF-20/25-100 + NEMA17 closed-loop steppers with brakes on J1–J3, custom 25:1 cycloids on J4–J5, CubeMars AK45-36 on J6.
- **Closure:** with the real part masses fed back into the step-3 dynamics, the arm is **7.97 kg** and the smallest torque margin is 1.36 (J2).
- **Plan B without harmonics:** 10.66 kg and 2.6 mm, so order the harmonic drives early.

![precision](figures/step4_margins_precision.png)

## Step 5 results (before CAD)

- **Stiffness, not strength, sizes the tubes.** The step-3/4 tubes (40×2 / 35×2) are at FS 12 on yield, but the TCP sags 6.8 mm under 2 kg at full reach; the limit is 3 mm.
- **Gear wind-up takes 1.9 mm of the 3 mm**, from the catalogue torsional-stiffness curves.
- **New tubes: Al 70×2 / 60×2.** Sag 2.77 mm, at +0.37 kg. CFRP 65×1.5 would save 0.5 kg.
- **Upper arm offset 80 mm sideways**, so the elbow can fold to 148° for the near-panel tasks. With coplanar tubes, 207 of 548 task poses self-collide; with the offset, 0 of 548. The layout check is validated with poses that must clash.
- **Concept layout: 8.26 kg**, J2 gravity torque 52.1 N·m (CSF-25 rated 67).
- **First vertical frequency about 14.5 Hz** (joint springs), about 9.5 Hz including tube bending.
- **Model checker** (SOLIDWORKS API reader + comparison) is self-tested: it catches 4 of 4 seeded modelling errors.

![CAD guide](figures/step5_cad_guide.png)

## Run

```bash
py -3.14 -m venv .venv
.venv/Scripts/python.exe -m pip install --no-cache-dir -r requirements.txt
.venv/Scripts/python.exe step1_requirements.py
.venv/Scripts/python.exe step2_kinematics.py     # ~2.5 min
.venv/Scripts/python.exe step3_torques.py        # ~7 min
.venv/Scripts/python.exe step4_drivetrain.py     # ~2 min
.venv/Scripts/python.exe step5_sizing.py         # ~1 min
.venv/Scripts/python.exe step5_layout_clash.py   # ~1 min
.venv/Scripts/python.exe step6_verify.py --selftest
```

ERC documents are not redistributed here. See [references/README.md](references/README.md) for where to download them.
