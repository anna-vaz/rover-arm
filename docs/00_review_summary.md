# Rover arm design study — review summary (steps 1–6)

A walk-through of the whole process for review. Read it in order. Each section says **what was decided, why, how it was checked, and what is still assumed**. Details and sources are in `docs/01…06`, and the numbers are in the `stepN_output.txt` files.

**Ground rules used throughout**
- `spec.py` is the single source of every requirement number. Each number is tagged:
  - **RULE**: from the ERC documents;
  - **REF**: from published arms;
  - **DERIVED**: calculated;
  - **ASSUMED**: my estimate, to confirm with the team.
- Every result is checked by a second, independent method: a hand calculation, a different algorithm or published data.

---

## Step 1 — Requirements (`step1_requirements.py`, `docs/01_requirements.md`)

**Question:** what does the arm actually have to do on Talos 2.x at ERC?

**Sources.**
- The newest published rules: ERC 2026 Rules Rev.3, with the Requirements and Scoring appendices and the Briefing.
- Six reference arms:
  - Scorpio Infinity (Wrocław): 13 kg, 5 kg payload, harmonic drives plus cycloid wrist;
  - FRoST ARES: 16 kg, harmonic drives, motors moved back on belts;
  - ARES 7;
  - Sooner;
  - BRACU;
  - Perseverance.
- Talos 2 itself: about 55 kg, with a detachable drill.

**Tasks that load the arm**
- **Maintenance (300 pts).** A 330 × 450 mm panel with switches, an IEC C14 plug and a plate for the electromagnet. 144 of the 300 points are *autonomy* bonuses, so precision and a good IK matter more than payload.
- **Probing (200).** Three aluminium probes (200 mm long, about 0.2 kg each) to pick up and stow, in under 7:30 for full points.
- **Sampling (200).** A rock with its largest dimension over 150 mm, which sets the payload.
- **Deep sampling.** Talos already has a drill, so it is ASSUMED not to be carried by the arm.
- **Astro-Bio.** Small cups and a liquid sample.

**Derived numbers (each checked a second way)**
- **Payload.**
  - The worst rock is a 150 × 100 × 80 mm ellipsoid: 628 cm³ (Monte Carlo check 629). At 2700 kg/m³ (an ASSUMED rock density) that is **1.70 kg**.
  - Design payload is **2.0 kg**, plus an ASSUMED 0.8 kg gripper.
  - Probe volume was found analytically and again by integrating its revolved profile (difference 1e-6).
- **Reach.** The farthest target is the electromagnet face, 0.684 m from the mount to the wrist centre.
  - Requirement: **≥ 0.75 m** to the wrist centre (+10 %), about 0.93 m to the fingertip.
  - Two corners were checked by hand with Pythagoras and match the script.
- **Mass.** The score function was reproduced from the scoring sheet.
  - Talos (55 kg) + new arm ≤ 9 kg = 60 kg, which still scores full mass points.
  - Every kg above that costs about 4 of 3000 points.
  - So: **target 8 kg, max 9 kg**. The arm can be removed for the drive-only tasks.
- **Speed.** J1–J3 at 30 °/s and the wrist at 60 °/s give about 31 s per pick-and-stow, so 3 probes take about 1.6 of the 7.5 minutes.

**Requirements list (R-01…R-16).** Key items:
- 6 DOF;
- reach ≥ 0.75 m;
- J1 range 360°;
- 2 kg payload;
- **static case: full horizontal reach with the rover tilted 30°** (from Scorpio);
- tool push 50 N and 3 N·m (ASSUMED);
- **J2 and J3 hold with the power off** (brake or self-locking);
- mass 8 kg target, 9 kg max;
- **tip sag ≤ 3 mm** (Scorpio's figure);
- repeatability ≤ 2 mm (plug insertion, ASSUMED);
- torque margin ≥ 1.5;
- structural safety factor ≥ 2.

**To confirm with the team**
- deck height and base position;
- mass of the current arm (4 kg assumed);
- panel tilt and electromagnet height;
- plate mass;
- real switch and plug forces;
- the drill;
- gripper size.

---

## Step 2 — Kinematics (`step2_kinematics.py`, `docs/02_kinematics.md`)

**Choice:** 6 revolute joints with a **spherical wrist** (PUMA type), as most rover arms use.
- J1 base yaw, J2 shoulder pitch, J3 elbow pitch, J4 forearm roll, J5 wrist pitch, J6 tool roll.
- Axes 4–6 cross in one point, the wrist centre.
- *Why:* the inverse kinematics then splits into position (q1–q3) and orientation (q4–q6). Both have closed-form solutions: exact, fast, all 8 solutions. That is what autonomous panel approaches need.

**DH parameters** (standard, Spong convention):

| i | a [m] | α | d [m] | θ |
|---|---|---|---|---|
| 1 | 0 | +90° | **d1 0.12** | q1 |
| 2 | **a2 0.39** | 0 | 0 | q2 |
| 3 | 0 | +90° | 0 | q3 + 90° |
| 4 | 0 | −90° | **d4 0.40** | q4 |
| 5 | 0 | +90° | 0 | q5 |
| 6 | 0 | 0 | **d6 0.18** | q6 |

The +90° offset on J3 makes q = 0 the straight arm pointing forward. Joint limits are ASSUMED hardware stops: J1 ±180°, **J2 −45…135°**, J3 ±160°, J4 ±180°, **J5 ±120°**, J6 ±360°.

**How the link lengths were chosen.** A sweep of a2 and d4 from 0.25 to 0.55 m in 1 cm steps (961 designs). A design passes only if **every one of the 547 task poses** has an IK solution that:
- is within the joint limits;
- keeps the elbow ≥ 15° from straight (away from the singularity);
- has no link inside the rover body or below the ground.

Results:
- 189 designs pass. The shortest is 0.37 + 0.38; I added 2 cm each for tolerance, giving **0.39 + 0.40**.
- Finding: the arm can also be **too long**. Near-panel targets force a long arm to fold back past the J5/J2 limits.
- For comparison, Scorpio is 405 + 425 mm and FRoST 430 + 435 mm. The ERC targets are close to the rover, so this arm is shorter.

**Checks**

| Check | Result |
|---|---|
| FK vs poses worked out by hand | ≤ 1e-16 m |
| Jacobian vs finite differences | 2e-10 |
| Analytic IK on 10 000 random poses | all 8 solutions, FK(IK) error 4e-13, original pose recovered 10000/10000 |
| Analytic IK vs a numerical solver (damped least squares) | every converged answer matches an analytic branch |

**Singularities.** det J = a2·d4·sin q3·(a2 cos q2 + d4 cos(q2+q3))·sin q5, also checked numerically. The three singularities are:
- **elbow** (arm straight);
- **shoulder** (wrist centre on the J1 axis);
- **wrist** (q5 = 0: J4 and J6 aligned).

**Finding:** with an exactly vertical grasp or an exactly normal panel push, several task poses sit right on the wrist singularity (1/cond(J) = 0.002). Cartesian jogging would then demand huge J4/J6 speeds.
- **Fix in the task, not the hardware:** allow the approach to tilt up to 20° for ground picks and 10° for the panel (ASSUMED acceptable).
- Worst 1/cond rises to 0.06–0.09.
- Rule for the software: treat the approach as a cone and pick the most dexterous pose inside it. MoveIt supports this with orientation tolerances.

**Ranges actually used:** J1 ±180°, J2 −15…135°, J3 ±148°, **J5 ±118° (binding against its ±120° limit)**. J6 rolls continuously, so it needs a slip ring or cable loop.

---

## Step 3 — Joint torques and mass budget (`step3_torques.py`, `docs/03_torques_mass.md`)

**Models**
- **Mass model** (`mass_model.py`): a list of components, each with its mass, position and the link that carries it. It covers drives, Al tubes (40×2 / 35×2 at this stage), fittings, harness, gripper and payload.
- **Dynamics** (`dynamics.py`): recursive Newton–Euler (RNEA).
  - Gravity is a vector in the base frame, so rover tilt simply rotates it.
  - The tool wrench is applied at the TCP.
  - Reflected rotor inertia N²·J_m is included.
- **Drive-mass law:** fitted to 14 CubeMars integrated actuators: **m = 0.194·T^0.45 kg**. Doubling a joint's torque costs only about 37 % more mass.

**Checks of the dynamics code (all independent formulations)**

| Check | Result |
|---|---|
| Mass matrix from RNEA vs the Jacobian form Σ(mJvᵀJv + JωᵀIJω) | 5e-16 |
| Gravity torque vs the derivative of potential energy | 1e-8 N·m |
| Tool wrench vs Jᵀ·F | 3e-14 |
| Energy along a move: ∫τ·q̇ dt vs ΔKE + ΔPE | 29.5591 J = 29.5591 J |
| Worst-case search vs the straight-arm hand formula (J2 = g·Σm·x, …) | ratio 1.0000 |

**Load cases**
1. **Carry:** 2 kg in any pose, rover tilted 30° in any direction. Searched over 5000 random poses plus a grid, then refined.
2. **Push:** every panel pose, ±50 N and ±3 N·m at the tool, 30° tilt.
3. **Moves:** smooth (quintic) moves at the speed and acceleration limits: pick → container, container → pick and panel corner to corner, plus an artificial worst case with everything at maximum.

**Sizing rule:** rated torque ≥ 1.5 × worst static torque (holding is continuous duty). Drive mass depends on torque and torque depends on mass, so the model iterates to a fixed point (3–4 iterations).

**Where to put the drives: three layouts compared**

| | A: drives at the joints | B: motors moved back on belts (FRoST) | C: elbow drive at the shoulder plus a parallelogram rod |
|---|---|---|---|
| Worst static J2 | 44.1 N·m | 41.1 | **20.4** |
| Rated J2 required | 66 | 62 | **48** |
| Arm mass | **7.06 kg** | 7.20 | 7.21 |

**What it showed**
1. **Gravity dominates.** Inertial torques are below 1 N·m on the task moves (about 4 N·m in the artificial worst case). So the drives are sized by **holding under tilt**, which makes power-off holding and backlash the real drivetrain questions, not speed.
2. **B is not worth it.** It cuts J2 by 7 %, but the belts and shafts add mass and backlash. The wrist drives are light anyway.
3. **C halves the shoulder torque**, but doesn't reduce total mass, because of the T^0.45 law and the rod. It also adds a linkage and couples the joint control.

**Independent check vs Scorpio's published torques.** I ran the model with Scorpio's geometry and scaled the self-weight to their 13 kg:

| Joint | My model | Published |
|---|---|---|
| Shoulder | 106.7 | 106.9 |
| Elbow | 57.2 | 53.6 |
| Wrist | 17.3 | 17.3 |

That is 0.2–7 % agreement with another team's numbers.

**Passed to step 4 (layout A, rated / peak N·m):** J1 33/26, **J2 66/51**, J3 40/31, J4 6.5/4.4, J5 6.5/5.2, J6 4.5/3.0. J2 and J3 must hold without power.

---

## Step 4 — Drivetrain trade study (`step4_drivetrain.py`, `docs/04_drivetrain.md`)

**Each mechanism, from hand calculations and catalogues**

- **Lead screw.** Self-locking (lead angle 5.2° < friction angle 5.9°), but its range is only 70–92° across a joint. J2 needs 150° and J3 294°. → **Out (range).**
- **Worm (NMRV030).** Self-locking only statically; the catalogue warns that vibration can break it. Also 22 N·m maximum, 1.2 kg and 56 % efficient. → **Too weak and heavy for J2.**
- **Planetary geared stepper.** Cheap and has a brake, but **up to 1.6° backlash** and a 20 N·m rating. → **Fails torque and precision.**
- **Strain wave (Harmonic Drive CSF).** About zero backlash (1.5 arcmin accuracy) and light (CSF-20 0.28 kg, CSF-25 0.42 kg). It is not self-locking, so it needs a motor brake, and lead time can be over 12 weeks.
- **Cycloid (custom 7075).** Low backlash if well made, under 200 g as on Scorpio's wrist. Ratings are ASSUMED until the team builds and tests one.
- **Integrated BLDC (CubeMars AK).** Plug and play, but it **back-drives with the power off**.
- **Belts.** Only as a 2:1 *speed* pre-stage. FRoST's torque-carrying belts slipped.
- **Differential wrist.** Adds bevel backlash and doesn't remove a motor. → Not used.
- **Parallelogram (layout C).** Possible only on the elbow-up branch: with the other branch, **400 of 547 targets become unreachable**.

**Per-joint feasibility.** For each joint, every option is checked against:
- static torque ≤ continuous rating;
- 1.5 × peak ≤ peak rating;
- range;
- brake × ratio ≥ 1.2 × static;
- motor torque and speed limits.

The lightest passing combination wins.

**Weighted trade matrix.** Weights: precision 0.25, hold 0.15, mass 0.15, range 0.15, buildability 0.15, cost 0.10, efficiency 0.05.

**What decides it is backlash × lever arm** (about 1 m at J1/J2). Total TCP error (root-sum-square):
- all planetary: **41.8 mm**;
- worms: 13.0 mm;
- **harmonics on J1–J3: 1.1 mm**. Only this passes the 2 mm requirement, and it matches what Scorpio and FRoST chose.

**Selection**

| Joint | Drive | Mass |
|---|---|---|
| J1 | CSF-20-100 + NEMA17 closed-loop with brake + output bearing | 1.03 kg |
| J2 | **CSF-25-100** + NEMA17 with brake, 2:1 belt | 1.34 kg |
| J3 | CSF-20-100 + NEMA17 with brake, 2:1 belt | 1.15 kg |
| J4, J5 | custom cycloid 25:1 + NEMA17 with brake | 0.75 kg each |
| J6 | CubeMars AK45-36 (no gravity load, so no hold needed) | 0.40 kg |

- **Lost motion at the TCP:** 0.79 mm RSS (1.73 mm worst-case sum), against 2 mm.
- **Closure:** the real part masses were fed back into the step-3 dynamics: **arm 7.97 kg**, smallest margin J2 continuous 1.36, brakes 2.0–3.5× the static load.
- **Plan B without harmonics** (cycloids 40:1): 10.66 kg and 2.64 mm. It fails both requirements, so order strain-wave gears early.

**Open items**
- quotes and lead times for the CSF gears;
- the NEMA17 torque–speed curve at 650–1000 rpm (J2 sits near the limit at spec speed);
- building and testing one wrist cycloid;
- sizing the J1 output bearing for the tilt moment.

---

## Step 5 — Structure sizing, layout, CAD (`step5_*.py`, `cad/sw/*.cs`, `docs/05_cad_guide.md`)

**Sizing before CAD**
- **Strength is not the problem; stiffness is.**
  - The step-3 tubes (40×2 / 35×2) carry only 23 MPa: a safety factor of 12 against 6061-T6 yield (276 MPa).
  - But the tip sags **6.8 mm** (limit 3).
- **Gear wind-up** from the Harmonic Drive stiffness curves is **1.9 mm** by itself: J2 1.12, J3 0.63, J5 0.10 mm. This is a floor that no tube can remove.
- **Tubes changed to Al 70×2 / 60×2.** Sag is now 2.77 mm (0.89 tubes + 1.88 gears) and the arm is +0.37 kg. Thin wall and large diameter win, because stiffness grows with D³t while mass grows only with Dt. CFRP would save 0.5 kg.
- **Checks:**
  - joint wrenches vs RNEA: 1e-14;
  - beam integrator vs PL³/3EI: exact;
  - first natural frequency, eigenvalue vs Rayleigh: 14.49 vs 14.53 Hz. So keep the position-loop bandwidth below about 3 Hz.

**Concept layout** (`cad_layout.py`). Coordinates are the SOLIDWORKS frame: X forward, Y up, Z sideways. Drive modules are envelopes with the catalogue mass; the structure is real 6061-T6 geometry.
- **Self-collision check:** every part is filled with points and moved through all 548 task poses.
  - Positive controls (deliberately folded poses) do clash, so the test can see a clash.
  - With both tubes in one plane: **207 of 548 poses clash**.
  - With the upper arm **offset 80 mm sideways**: **0 of 548**. The offset doesn't change the kinematics.
- Layout mass: 8.26 kg.

**CAD.** 19 parts are built by C# script "in place": the part origin is the assembly origin.
- **Envelopes:** J1–J6 modules, harness, gripper and payload carry a mass override.
- **Real 6061-T6 structure:**
  - turntable;
  - lug_J2, upper tube and mount_J3;
  - lug_J3, fore tube and mount_J4;
  - wrist_yoke and J6_bracket.
- Volumes were checked by hand along the way.
- **7 link sub-assemblies** (L0–L6), each rigid. The interference check was proven with a deliberately duplicated body.
- **Top assembly.** Each joint uses **Concentric + Coincident**; the Hinge API returned null, and this pair is kinematically identical. There is also a payload Lock and a **HOME** folder (one plane mate per joint) that snaps the arm to q = 0.
  - With HOME on, every link is fully constrained; with HOME off, every link is free to rotate. 0 interferences.
- **`check_cad.py`** (validated by catching 4 seeded errors): **42/42 PASS**.
  - Joint axes within 0.00 mm / 0.000°.
  - Arm 8.688 kg.
  - CAD gravity torque J2 53.37 N·m = RNEA with the CAD masses.

---

## Step 6 — Verification of the CAD (`docs/06_verification_guide.md`)

**6a — Torques with the CAD masses.** Same load cases as step 3.
- **J2 worst static 44.1 → 53.4 N·m.** The CAD is 21 % heavier at the shoulder: stiffer tubes and real lugs.
- All parts still pass. J2 margins: 1.26 continuous / 1.17 peak.
- About 9.5 N·m of J2 torque per kg added beyond the wrist.
- **Checks:** RNEA = hand statics (7e-15), and search = hand formula.

**6b — SOLIDWORKS Motion Study vs Python.** The pick → stow move driven by STEP5 expression motors, which are exactly the Python quintic.
- Joint angles recovered from the CAD link poses: within 0.027°.
- Torques: max difference **≤ 0.5 %** of the motion-driven part on every joint (J2 hold 53.37 N·m).
- Found and fixed a bug: SOLIDWORKS part inertia ignores the mass override. The payload's inertia went from 0.00013 to 0.0012 kg·m², matching the hand formula.

**6c — Link FEA** (SOLIDWORKS Simulation, 13 solves, L2/L3/L4). Envelopes become remote loads; steel clamp flanges act as realistic fixtures.
- **Checks:** reaction = applied load within 0.01 %; tube stress vs beam theory 4.96 vs 5.37 MPa; mesh sensitivity < 1 %.
- **Strength is fine:** peak 22 MPa, FS 12.5.
- **Stiffness fails:** tip sag **3.28 mm > 3**. Torsion and bending in the lug necks, caused by the 80 mm offset.

**6d — Rev C lugs.** A compliance map showed where the rotation happens. lug_J2 and mount_J3 were changed:
- full-width neck;
- 55 mm gussets;
- 15 mm longer socket;
- window filled.

Results:
- sag **2.82 mm**, peak stress 14 MPa;
- arm 8.923 kg (+0.235);
- clash 0/548, check 42/42, J2 margin 1.16.

A joint-range sweep found an old J2 × turntable clash at −32°.

**6e — Turntable.** Its FEA showed it had been **missing from the sag budget** (+0.26 mm → 3.09 mm). Rev C turntable:
- dead +Z half trimmed and a centre hole cut;
- base tab under the whole cheek;
- 2×2 gussets.

Results:
- 0.316 kg (−26 g), turntable contribution 0.177 mm;
- **J2 clash fixed: clear to −44°**;
- **total sag 3.00 mm, exactly at the limit**;
- arm **8.90 kg**.

**6f — URDF + ROS 2/Gazebo.** A URDF generated from the CAD mass properties (10.8966 kg = CAD), run in Gazebo with a ros2_control trajectory controller.
- Gazebo's applied torque vs the Python RNEA of the motion Gazebo actually made:
  - hold: agreement to **0.0001 N·m**;
  - whole move: ≤ 2 % of the motion-driven part.
- **Three engines now agree on the torques:** Python, SOLIDWORKS Motion and Gazebo.

---

## Current state of the design

| | Value | Limit | Status |
|---|---|---|---|
| Arm mass | 8.90 kg | target 8, max 9 | ✅, but 0.1 kg headroom |
| Tip sag, 2 kg at full reach | 3.00 mm | 3 mm | ⚠ zero margin |
| Repeatability (lost motion) | 0.79 mm RSS | 2 mm | ✅ |
| Weakest torque margin | J2 1.16 (peak) | ≥ 1 | ✅ |
| Structural FS | ≥ 6 (turntable), ≥ 12 (links) | ≥ 2 | ✅ |
| Self-collision on task poses | 0 / 548 | 0 | ✅ |
| J2 range | clear to −44° | spec −45° | ⚠ 1° short at the stop |

## The biggest assumptions (decide or confirm these first)

1. **Is the 3 mm sag limit before or after software gravity compensation?** If after, the margin becomes large. This is the single most important question.
2. Real switch and plug forces (50 N and 3 N·m assumed) and the 10–20° approach tolerance.
3. Deck height, base position and the current arm's mass, which sets the 9 kg ceiling.
4. Strain-wave gear quotes and lead time, and the CSF-25-LW variant (−0.19 kg).
5. Drive flange sizes and module envelopes. These are my estimates; replace them with the vendors' STEP files.
6. In-house CNC vs bolted plates for the turntable and lugs. Al vs CFRP tubes.
7. Gripper design and mass (0.8 kg envelope).

## Suggested review order

1. `docs/01_requirements.md`: check every **ASSUMED** row.
2. `figures/step2_workspace.png` and `step2_dexterity.png`, then §2.5 (the approach cone).
3. `figures/step3_torques.png` and the layout A/B/C table.
4. `figures/step4_trade_matrix.png` and the selection table.
5. `figures/step5_cad_guide.png` and `cad/reference/rover_arm_tri.png`, then open `cad/asm/rover_arm.SLDASM`.
6. Step 6 results tables, and the figures `step6_motion_compare.png`, `step6c_fea.png` and `step6f_gazebo.png`.
