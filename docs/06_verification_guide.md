# Step 6 — Verification guide: Motion Study, FEA, (optional) URDF

Prepared before the CAD exists. Every number below comes from `step6_verify.py`, using the concept-layout mass properties. Once `check_cad.py` has read your model, the script reruns with the **CAD** mass properties (`results/cad_link_params.json`) and these numbers update.

## 6.1 Motion Study: joint torques vs the Python dynamics

**What it checks.** SOLIDWORKS Motion integrates the multibody equations from your CAD (masses, inertias, joint axes). The Python RNEA from step 3 computes the same torques with the same mass properties and the same trajectory. They are two independent implementations of rigid-body dynamics. Agreement shows that both the CAD and the step-3/4 torque numbers are right.

**Inputs.** I generated these (`motion_profiles.py`):
- `cad/motion/J1.csv … J6.csv`: time [s] and angle [deg] for each joint.
- The trajectory: hold at home 0.5 s → far ground pick (5.6 s) → container stow (9.5 s) → hold 0.5 s. **Total 16.09 s**, 2 kg payload throughout.
- The pick → stow segment equals the step-3 trajectory to 1.2e-4°.

**Set-up.**
1. Open `rover_arm.SLDASM` and **suppress the HOME mate folder**. Keep payload_2kg unsuppressed.
2. Turn on the Motion add-in: Tools > Add-Ins > SOLIDWORKS Motion. Open the Motion Study tab and set the type to **Motion Analysis**.
3. Gravity: Y, −9.81 m/s². This is the default direction, −Y.
4. Add one **Rotary Motor** per joint:
   - Component/direction: the child link's hinge face (e.g. lug_J2's R50 arc for J2).
   - Relative to: the parent link.
   - Motion: **Data Points** → Displacement → **Import** `cad/motion/Jk.csv` (time s, angle deg) → interpolation **Akima**.
5. Study properties: 200 frames/s, accuracy 1e-4. Set the study end time to 16.09 s.
6. Calculate. **Look first:** at t ≈ 6.1 s the gripper should be low in front of the rover pointing down (the pick), and at 16 s over the container behind it. If a joint moves the wrong way, flip that motor's direction and recalculate.
7. Results > New Plot: Forces > **Motor Torque** for each motor. In each plot, right-click > **Export CSV** to `results/motion/Jk_torque.csv` (k = 1…6). Units can be N·mm or N·m; the script reads the header.

**What I then run:**

```bash
.venv/Scripts/python.exe step6_verify.py
```

It compares each joint's static torque (the hold at home) and its full time history, prints a PASS/FAIL table and draws `figures/step6_motion_compare.png`.
- **Pass:** static within 1 % (+0.05 N·m), RMS error ≤ 3 % of the joint's peak.
- **Motor sign:** if a motor's direction is opposite to the DH axis, the script detects it and flips it.

**Predicted values (layout masses):** hold at home J2 **52.13 N·m**, J3 24.59, J5 4.86 N·m. They update once your masses are read.

How the comparison script was tested (`--selftest`): it was fed a synthetic export in N·mm on a different time grid, with J3's sign flipped. It converted the units, detected the J3 flip, and passed all 6 joints.

## 6.2 FEA of the arm links (SOLIDWORKS Simulation)

**Why links, not the whole arm.** Each link is a structure between two bearings. FEA of one link with the real loads at its joints is how arm links are verified in practice, and it gives clean, hand-checkable reactions.

**Mass overrides are ignored by Simulation.** Simulation uses material density only. So the module envelopes and harness rods are **excluded from the analysis** (right-click > Exclude from analysis) and replaced by **Remote Mass** features with the same mass at the same CoM.

Study on `L2_upper_arm.SLDASM` (repeat the same way for `L3_forearm.SLDASM`):

| Item | L2 upper arm | L3 forearm |
|---|---|---|
| Fixture (Fixed Geometry) | lug_J2 face at Z 35 (bolted to the J2 output) | lug_J3 face at Z −35 (bolted to the J3 output) |
| Exclude + Remote Mass | J3_module 1.15 kg at (390, 120, 5) on mount_J3's Z 35 face; harness_upper 0.15 kg at (200, 120, 80) on the tube bore | J4_module 0.75 kg at (690, 120, 0) on mount_J4's X 660 face; harness_fore 0.15 kg at (550, 120, 0) on the tube bore |
| Remote Load (rigid) | on mount_J3's Z 35 face, location **(390, 120, 0)**: F = (0, −55.1, 0) N, M = (0, 0, −24.6) N·m | on mount_J4's X 660 face, location **(790, 120, 0)**: F = (0, −41.8, 0) N, M = (0, 0, −4.78) N·m |
| Gravity | −Y 9.81 m/s² | same |
| Contacts | Global Bonded (the tube is glued or pinned into its sockets) | same |
| Mesh | Standard, 4 mm global, 1.5 mm control on the lug plates | same |
| **Expected reaction** (List Result Force) | **F_y = +74.8 N, M_z = +52.1 N·m** | **F_y = +55.1 N, M_z = +24.6 N·m** |

The remote loads are the weight of every link beyond this one, including the 2 kg payload, moved to the joint axis. This is the static carry case at full horizontal reach (`results/step6_fea_inputs.json`).

Acceptance and independent checks:
1. **Reaction sum = applied loads**, to 0.5 %. If it is short, a part failed to mesh or an override part is still included.
2. **Stress:** max von Mises with FS ≥ 2 on 276 MPa (R-16) means ≤ 138 MPa.
   - Hand predictions: tube root bending σ ≈ 6.3 MPa; torsion from the 80 mm offset 4.4 N·m → τ ≈ 0.3 MPa.
   - So any high stress will be at the **lug plates and pocket corners**, not in the tubes. That is where the design effort should go.
3. **Deflection:** the free tube span adds only ≈ 0.06 mm (beam theory). The FEA displacement at the distal mount, divided into the step-5 sag budget (tubes 0.89 mm in total), shows how much the lugs and sockets add. If the FEA total exceeds about 2× the beam value, stiffen the lugs (thicker plate, fewer pockets) and recheck R-11.
4. **Mesh check:** rerun at 3 mm and 2 mm. The peak lug stress should change by < 10 %.

## 6.3 Optional: URDF → ROS 2 / Gazebo

After the CAD check, I can write a URDF from `results/cad_link_params.json` and the DH joint axes, so the inertias are the CAD's own. Then I run it in Gazebo (as in space-robotics project 5): hold the home pose and replay the Motion Study trajectory. Gazebo's joint efforts become a third, independent check of the same torques.

## Rerun

```bash
.venv/Scripts/python.exe motion_profiles.py           # Motion Study inputs
.venv/Scripts/python.exe step6_verify.py --selftest   # FEA inputs + comparison self-test
.venv/Scripts/python.exe step6_verify.py              # after the CAD and the Motion exports exist
```

## Results

### 6a: worst-case joint torques with the CAD mass properties (`step6a_cad_torques.py`)

Same load cases and search as steps 3/4. The only change is that each link's mass, centre of mass and inertia now come from the SOLIDWORKS model (`results/cad_link_params.json`). The arm is 8.688 kg, plus the 2 kg payload.

| Check | Value |
|---|---|
| RNEA gravity at home vs hand statics Σ m·g·x (J2 / J3 / J5) | 53.369 / 24.849 / 4.857 N·m, difference ≤ 7e-15 |
| Search vs straight-arm hand formula (J1 = sin30·g·Σ m·x, J2, J3, J5) | ratio 1.0001 / 1.0000 / 1.0000 / 1.0000 |

| Joint | Part | Worst static S (step 3 → CAD) | Peak P | Cont / S | Peak / 1.5P | Hold / S |
|---|---|---|---|---|---|---|
| J1 | CSF-20-100 | 22.1 → **26.7** | 31.6 | 1.50 | 1.73 | 1.87 |
| J2 | CSF-25-100 | 44.1 → **53.4** | 61.6 | **1.26** | **1.17** | 1.87 |
| J3 | CSF-20-100 | 26.6 → **29.0** (push governs) | 33.5 | 1.38 | 1.63 | 3.45 |
| J4 | cycloid 25:1 | 4.3 → 4.9 | 4.9 | 2.06 | 2.73 | 2.57 |
| J5 | cycloid 25:1 | 4.3 → 4.9 | 5.8 | 2.06 | 2.28 | 2.57 |
| J6 | AK45-36 | 3.0 → 3.0 | 3.0 | 2.67 | 5.28 | 0.27 (no hold required) |

**Every part passes.** The criteria are the same as in step 4: continuous rating ≥ S, peak rating ≥ 1.5 P, and brake hold ≥ 1.2 S on J1–J3.

The CAD is 21 % heavier at the shoulder than the step-3 sizing assumed. Two things cause this:
- the stiffer 70 × 2 / 60 × 2 tubes from step 5;
- the real lugs, which add necks, gussets and cable holes (+0.3 kg).

**J2 is the joint to watch.** Its margins are 1.26 on the continuous rating and 1.17 on the peak. Any further mass added beyond the wrist costs about 9.5 N·m of shoulder torque per kg.

**J6 (AK45-36) back-drives at 0.8 N·m.** With the power off, a 3 N·m panel torque would turn it. That is acceptable, because J6 holds nothing against gravity.

### 6b: Motion Study, joint torques vs the Python dynamics (`cad/sw/MotionStudyRun.cs`, `step6_verify.py`, `step6b_motion_kinematics.py`)

**Set-up.** This was built by script; the GUI equivalent is in 6.1, with two changes found while doing it.
- Study "PickStow": Motion Analysis, 16.09 s, 100 frames/s, accuracy 1e-5, gravity −Y. The HOME mates stay suppressed.
- Six rotary motors. Each sits on the child link's hinge face, relative to the parent link, driving Displacement.
- **Motion = Expression, not Data Points.** For each joint I used `STEP5(TIME, 0.5, 0, 6.125, q_pick) + STEP5(TIME, 6.125, 0, 15.587, q_stow − q_pick)`; the values are in `cad/motion/expr_deg.txt`.
  - STEP5 is exactly the quintic used in `motion_profiles.py`. Evaluated in Python, the expression matches the trajectory to 4e-10°.
  - It is also exact in velocity and acceleration, unlike a spline through samples.
- **Motor directions:** J1, J2, J4, J5 and J6 are reversed, because their hinge-face normals point against the DH axes. J3 is not reversed. The direction of each motor was found from the link poses in a first run.

**Check 1, kinematics.** At 65 instants, each link's orientation is read from SOLIDWORKS and the joint angles are extracted from it.

| Joint | Max angle error vs profile | Max rotation off the joint axis |
|---|---|---|
| J1 / J2 / J3 | 0.009 / 0.006 / 0.008° | 0.0000° |
| J4 / J5 / J6 | 0.027 / 0.003 / 0.027° | 0.0000° |

So every joint turns about its own axis only, by the planned angle. The largest error, 0.027°, is on the fastest joints (60°/s). It equals a timing offset of 0.5 ms, below one solver frame (10 ms).

**Check 2, torques.** The SOLIDWORKS motor torques are compared with the Python RNEA (same code as steps 3–4) fed the CAD mass properties.

| Joint | Static at home, Python / SW (N·m) | Peak torque | Dynamic part of the torque | Max \|SW − Python\| | as % of the dynamic part |
|---|---|---|---|---|---|
| J1 | 0.000 / 0.000 | 0.408 | 0.408 | 0.0003 | 0.07 % |
| J2 | 53.369 / 53.369 | 53.37 | 0.441 | 0.0022 | 0.50 % |
| J3 | 24.849 / 24.849 | 24.85 | 0.392 | 0.0014 | 0.35 % |
| J4 | 0.004 / 0.004 | 0.820 | 0.054 | 0.0001 | 0.13 % |
| J5 | 4.857 / 4.857 | 4.86 | 0.098 | 0.0003 | 0.29 % |
| J6 | 0.000 / 0.000 | 0.0023 | 0.0023 | 0.00001 | 0.46 % |

**All six joints pass.** The "dynamic part" is the torque minus its gravity-only value. The errors are reported against it because on J2, J3 and J5 gravity is 99 % of the torque and would hide an inertia error. Two independent multibody implementations agree on the CAD's masses, centres of mass, inertias and joint axes. That is the check on the step-3/4 torque model.

![Motion Study vs Python](../figures/step6_motion_compare.png)

**What the check found**
1. **A mass-property bug in my CAD reader.** On the first pass the J6 torque from SOLIDWORKS was twice the Python value.
   - Cause: for a *part* with a mass override, `GetMomentOfInertia` returns the inertia of volume × 1000 kg/m³, not of the overridden mass. The 2 kg payload cube was read as 0.00013 kg·m² instead of 0.0012 (hand: m·(a² + b²)/12 = 2 × 0.0072 / 12).
   - The link sub-assemblies were not affected: their mass properties are scaled correctly. Rebuilding every link from its scaled parts reproduces the sub-assembly values exactly.
   - Fix: `check_cad.py` now scales each part's inertia by m / (V·ρ).
   - Effect on step 6a: at most 0.01 N·m (J5 peak 5.84 → 5.85). All margins are unchanged.
2. **SOLIDWORKS API traps.** These are documented in the script so the study can be rebuilt.
   - Data-point motors take radians through the API.
   - Several times a spline motor played a *neighbouring* joint's data, even though each motor read back correctly.
   - A saved study re-binds some motors to the wrong joints when it is reopened.

   So the results are taken in the session that builds the study, and the study copy is closed without saving. If you rebuild it in the GUI, check the motion of each joint before reading any torque.

### 6c: link FEA (`step6c_fea_setup.py`, `cad/sw/FeaLink.cs`, `cad/sw/FeaFlange.cs`, `step6c_fea.py`)

**Load case.** Static carry with the arm stretched out horizontally (the CAD home pose), 1 g, 2 kg payload. This is the case that gives the largest gravity moment at J2 and J3.

**Model, for each of L2 (upper arm), L3 (forearm) and L4 (wrist yoke)**
- **Structure:** the link's own 6061-T6 parts, using their real geometry.
- **Drive modules and harness rods suppressed.** Simulation ignores mass overrides, so these parts are taken out and their weight is applied as loads:
  - the module on the far seat, plus everything beyond the link, becomes one rigid remote load on the seat face (force and moment about the joint axis);
  - the harness becomes a distributed remote load on the tube bore.
- **Contacts:** global bonded (tubes glued or pinned into their sockets).
- **Mesh:** standard mesher, quadratic elements, 4 mm and 2.5 mm, with 2 mm elements on the tubes.
- **Joint fixture, three variants:**
  1. *clamp flange* (the realistic case): a steel annulus that stands in for the harmonic drive's output flange. It is bonded to the lug plate over Ø90/Ø50 (J2) or Ø80/Ø50 (J3), and the fixture is on its far face. These flange sizes are **ASSUMED**; they sit inside the drive envelopes. On L4 the yoke disc is the flange, so the whole disc face is fixed.
  2. *whole face fixed*: too stiff, because it also clamps plate area outside the drive.
  3. *bore only*: too soft, as if the plate were not clamped at all.

**Check 1, reaction sum = applied loads.** Every run, all 13 of them, meets the gate (0.5 %) with a difference below 0.01 %. Examples: L2 F_y 78.245 N and M_z 53.369 N·m about the J2 axis, which equals the J2 gravity torque from 6a and 6b. With the clamp flange, the flange's 2.0 N weight is added to the expected value.

**Check 2, stress (FS 2 on 276 MPa means ≤ 138 MPa).**

| Link | Realistic fixture, h 2.5 mm | Where | FS on yield | Worst bracket |
|---|---|---|---|---|
| L2 | 22.0 MPa | lug_J2 neck, where it meets the socket (sharp CAD corner) | **12.5** | 21.2 MPa (bore only) |
| L3 | 11.0 MPa | lug_J3 neck corner at the plate | 25 | 11.9 MPa |
| L4 | 11.1 MPa | wrist-yoke web-to-plate corner (the web flagged in step 5) | 25 | 11.1 MPa |

- The peaks sit on sharp re-entrant edges. Refining the mesh raises them by 2–44 %, which is the signature of a zero-radius corner. The R3 milling fillets needed for manufacture will cap them.
- Even taking these peaks at face value, every link is at least 6× stronger than needed. The tubes see 5 MPa.
- **Strength is not a concern anywhere.** Mass can come out of the necks and plates, as long as stiffness is kept (see check 4).

**Check 3, hand calculation of the tube stress.** At mid-span, beam theory (bending plus torsion from the 80 mm offset) is compared with the FEA's maximum surface stress at the same section.

| | Hand | FEA |
|---|---|---|
| Upper tube, x = 250 | 4.96 MPa | 5.35–5.38 MPa (ratio 1.08) |
| Forearm tube, x = 550 | 3.15 MPa | 3.27–3.35 MPa (ratio 1.04–1.06) |

The 4–8 % gap is the tube's own weight and the shear stress, which the hand formula leaves out.

**Check 4, stiffness: TCP sag (requirement R-11 ≤ 3 mm).** The FEA gives the translation and rotation of each link's distal seat. From those, the sag each link causes at the TCP is computed (x = 970 mm).

| Contribution | Clamp flange (realistic) | Whole face | Bore only |
|---|---|---|---|
| L2 upper arm | 1.12 mm | 0.78 | 1.16 |
| L3 forearm | 0.18 | 0.12 | 0.20 |
| L4 wrist yoke | 0.01 | 0.01 | 0.06 |
| **Structure total** | **1.31 mm** | 0.91 | 1.42 |
| Gear wind-up at the CAD torques (J2 1.19, J3 0.67, J5 0.11) | 1.97 | 1.97 | 1.97 |
| **Total TCP sag** | **3.28 mm (FAIL by 0.28)** | 2.87 | 3.38 |

- **Independent check:** step 5's beam model (tubes spanning joint to joint) with the CAD masses gives 0.94 mm for the structure. That matches the whole-face FEA (0.91 mm, ratio 0.96). Step 5 predicted 2.77 mm in total, using the lighter pre-CAD masses.
- **Why the real joint is softer:** in L2 the seat rotates 1.35 mrad, against 0.59 mrad for the bare tube.
  - The extra 0.77 mrad is in the lugs. Because the tube is offset 80 mm in Z (for clearance), the 53 N·m joint moment passes through each neck as **torsion**.
  - Hand estimate for the lug_J2 neck (30 × 50 mm section, 39 mm long, G = 26 GPa): θ = T·L/(G·J) ≈ 53 N·m × 39 mm / (26 GPa × 2.8e5 mm⁴) ≈ **0.28 mrad**. The mount_J3 neck at the other end adds about 0.13 mrad. The rest comes from plate bending around the window between the clamp and the neck.
- **Verdict.** Strength passes with a big margin, but stiffness misses R-11 by 0.28 mm (9 %) once the drive flange is modelled realistically.
- **Where to gain it:** the L2 lugs. Options:
  - a longer or boxed neck (torsion stiffness grows with the cube of the section's smaller side);
  - closing the lug_J2 window;
  - a thicker lug_J2 plate.

  The cost is a few tens of grams, which the strength margin pays for elsewhere. This goes into the design iteration.
- **Question for the team:** does R-11 apply before or after software gravity compensation? This was already on the list. The sag is static and repeatable, so the controller can model and remove it.

**Sensitivity**

| Variation | Peak stress | TCP sag |
|---|---|---|
| Mesh 4 → 2.5 mm | +2 to +5 % with the clamp flanges (+15 to +44 % on corners touching a fixed face) | changes by < 1 % |

![Link FEA](../figures/step6c_fea.png)

### 6d: design iteration, rev C of lug_J2 and mount_J3 (stiffness fix)

**Where the upper arm flexed.** `step6c_compliance.py` fits a rigid rotation to groups of FEA surface nodes along L2 and reports the rotation about Z (the one that causes sag) station by station. Rev B, realistic clamp:

| Segment | Rotation added (mrad) | Lever to the TCP |
|---|---|---|
| lug_J2 plate (clamp → under the neck) | 0.14 | ~890 mm |
| lug_J2 neck | 0.36 | ~890 mm |
| lug_J2 socket | 0.14 | ~890 mm |
| upper tube | 0.51 | ~770 mm |
| mount_J3 (socket, neck, plate) | 0.20 | ~640 mm |
| **Total at the J3 seat** | **1.35** | |

So lug_J2 alone caused about 0.57 mm of the 1.11 mm L2 sag.

The neck was 50 mm wide in Y, but the socket is 78 mm wide. The tube's outer fibres (the ones carrying the bending) therefore had to pass their load around the 4 mm socket wall before reaching the neck.

**Changes (rev C, both parts; the scripts are parametric, `RC_*` env vars):**
1. **Neck** widened to the socket's full width, Y 84..156 (was 95..145).
2. **Two 6 mm gussets** on the neck sides, 55 mm long onto the plate, sloping from 66 mm high at the socket down to the plate. They take the outer fibres' load straight down into the clamped zone.
3. **Socket and neck** 15 mm longer along the tube: 40 mm of tube engagement instead of 25.
4. **Plate window filled.**
5. **Ø20 cable hole** built into the part script (it was a retrofit before).

**Trials (L2 FEA with the realistic clamp, h 4 mm, total TCP sag):**

| Variant | Total TCP sag | Arm mass |
|---|---|---|
| rev B | 3.28 mm | 8.688 kg |
| + wide neck, 30 mm gussets, window filled | 3.08 mm | 8.788 kg |
| gussets 55 mm | 3.01 mm | 8.808 kg |
| **+ socket 15 mm longer (chosen)** | **2.82 mm** | **8.923 kg** |

**Checks on rev C**
- **Part volumes** match the hand sums. For example, lug_J2 +19,100 mm³ = window 4,671 + gussets 2 × 2,177 + neck widening 10,075, for the first trial.
- Both parts are single bodies. No interference in the assembly.
- **Model checker:** 42/42 after the layout update. L2 is 2.441 kg against the layout's 2.361 (+3.4 %).
- **Layout clash check:** 0 of 548 task poses, 0 same-link overlaps.
- **Joint range:** unchanged from rev B. J3 folds to +168 / −156°.
  - **Pre-existing finding, present in rev B too:** lug_J2 hits the turntable at **J2 = −32°**, while the spec allows −45°. The task poses never go below that, but the limit in `spec.py` or the turntable disc needs changing (question for the team / next iteration).
- **FEA, all runs:** reaction gate exact. Tube stress = beam theory (ratio 1.00).

| Fixture | Peak stress | FS on yield |
|---|---|---|
| Clamp flange, h 2.5 mm (realistic) | 14.2 MPa | 19 |
| Whole face fixed | 27.4 MPa | 10 |

  The peak sits at the gusset-to-socket corner, where an R3 fillet is needed.
- **Mesh 4 → 2.5 mm:** TCP sag changes by 0.4 %.
- **TCP sag:**
  - realistic clamp: **2.82 mm, PASS** (margin 0.18 mm);
  - whole face fixed: 2.56 mm;
  - bore only, the softest case: 2.95 mm, which also passes now.
- **Where L2 rotates now (rev C, h 2.5):**
  - lug_J2 plate + neck + socket: 0.15 mrad (was 0.64);
  - socket-to-tube transition: 0.16;
  - tube: 0.43;
  - mount_J3: 0.07 (was 0.20).
  - Seat total **0.80 mrad (was 1.35)**.
- **Torques with the rev C masses (6a rerun):**
  - J2 static 53.83 N·m (+0.46);
  - J2 margins 1.24 continuous / **1.16 peak**;
  - every part still passes.

**Cost:** +0.235 kg. The arm is now **8.92 kg**: inside the 9.0 kg maximum (R-10), but 0.92 kg over the 8 kg target, with only 77 g of headroom left. The next mass work should come from parts off the sag path, for example the turntable (L1), which carries neither sag nor J2 torque. Check its stiffness at the same time: the J2 stator side, which sits in L1, is not yet in the sag budget.

### 6e: turntable (L1), lighten or stiffen? (`PartTurntable.cs` rev C, env `TT_*`; L1 case in `FeaLink.cs` / `step6c_fea.py`)

**Model**
- **Fixture:** a steel J1-output clamp ring under the disc, Ø80/Ø40, Y 39..45.
- **Load:** a J2 stator ring on the cheek, Ø90/Ø50, Z −35..−29. It carries a rigid remote load: the J2 drive plus everything beyond it, F_y −93.7 N and M_z −53.8 N·m.
- Both ring sizes are **ASSUMED**: they are guesses inside the drive envelopes, not catalogue dimensions.
- **Reaction gate:** passes on every run (0.00 %).

**Rev B result.** The turntable rotates the J2 axis by 0.26 mrad, which adds **0.26 mm at the TCP**. This term was missing from the 6c/6d sag budget. With it included, rev C of the arm reached **3.09 mm (FAIL)**.

**Where it flexed (rev B, rotation about Z, mrad)**

| Segment | Rotation |
|---|---|
| Clamp → disc rim under the cheek | 0.13 |
| Disc → cheek root | 0.08 |
| Window and upper cheek | 0.05 |
| **Disc rim on the +Z side** | **0.000** (dead weight) |

Also, the round disc supports only about |X| < 30 of the 100 mm wide cheek root.

**Trials (L1 contribution at the TCP / turntable mass)**

| Variant | TCP contribution | Turntable mass |
|---|---|---|
| rev B | 0.264 mm | 0.342 kg |
| c1: disc trimmed at Z +25, centre hole Ø36, base tab under the full cheek root, gussets moved to X ±42 | 0.213 | 0.291 |
| c2: gussets reaching Z +20, across the clamp | 0.194 | 0.301 |
| **c3: + second gusset pair at X ±28 (chosen)** | **0.173 (0.177 at h 2.5)** | **0.316** |

**Rev C result**
- **Mass:** −26 g. Arm 8.897 kg.
- **Stiffness:** turntable flex down 33 %.
- **Strength:** peak 43.9 MPa at the cheek-window corner (sharp corner), FS 6.3.
- **J2 range:** the turntable trim clears the J2 −32° clash. J2 is now clash-free down to −44°; at −45° lug_J2 touches the J1 drive envelope.
- **Layout and checker:** clash check 0/548, checker 42/42.

**Total TCP sag, including the turntable:** 0.847 (L2–L4) + 0.177 (L1) + 1.98 (gears) = **3.00 mm**. That is exactly at the R-11 limit, with no margin.

**Verdict, "is lightening worth it?"**
- Removing the dead +Z segment and the centre: yes, it's free.
- Removing anything else: no. The turntable is now on the stiffness-critical path.
- The design meets 3 mm only with zero margin, and that margin depends on two unverified items:
  - the assumed drive flange sizes;
  - the CSF stiffness curves. Gear wind-up is 1.98 mm, the largest term.

**Ways to get real margin**
1. **Agree with the team that R-11 applies after software gravity compensation.** The sag is static and repeatable, so a controller can remove most of it.
2. **Use a thicker base** (+6 mm in the −Z half, about +80 g). The disc bending (0.10 mrad) is now the largest turntable term.
3. **Use a stiffer J2 drive** (for example CSF-32): heavier, and it costs J2 margin elsewhere.

### 6f: URDF + ROS 2 / Gazebo dynamics check (`step6f_urdf.py`, `ros2/rover_arm_gz`, `ros2/run_gazebo.sh`, `step6f_compare.py`)

**What it checks.** This is a third, independent dynamics engine (Gazebo Harmonic / DART) running the arm built from the CAD mass properties.
- The URDF is generated from `results/cad_link_params.json`. Each link frame sits on its joint axis and is world-aligned at home, so the URDF joint angle equals the DH angle and the CAD inertia tensors are used unchanged.
- The arm (plus 2 kg payload) follows the pick → stow move under the standard ros2_control `joint_trajectory_controller` in effort mode, at 2 kHz.
- The torque Gazebo applied is then compared with the Python RNEA evaluated on **the motion Gazebo actually made** (measured q, q̇, and q̈ = dq̇/dt). This makes the check independent of the controller gains and of tracking error.

**Results** (`step6f_output.txt`, `figures/step6f_gazebo.png`)

| Check | Result |
|---|---|
| URDF mass vs CAD | 10.8966 = 10.8966 kg |
| Controller reference vs `motion_profiles` quintic | ≤ 0.03° |
| Hand statics from the URDF (Σ m g x) vs RNEA at exact home | 53.8259 / 24.8490 / 4.8572 N·m, identical |
| Gazebo hold vs RNEA at the held pose (J2/J3/J5) | 53.7526 / 24.7971 / 4.8319 vs 53.7525 / 24.7970 / 4.8319 N·m |

The held pose sits 0.77° / 1.19° / 3.46° below home: a PD controller has no integral term, so it droops under gravity.

**Whole move, Gazebo vs RNEA (N·m)**

| Joint | Peak | Dynamic part | Max error | Max error / dynamic part |
|---|---|---|---|---|
| J1 | 0.45 | 0.46 | 0.005 | 1.1 % |
| J2 | 53.87 | 0.43 | 0.009 | 2.0 % |
| J3 | 24.86 | 0.39 | 0.005 | 1.4 % |
| J4 | 0.82 | 0.05 | 0.0001 | 0.2 % |
| J5 | 4.85 | 0.10 | 0.0008 | 0.9 % |
| J6 | 0.002 | 0.002 | 0.0001 | 3.8 % |

RMS errors are ≤ 0.0002 N·m. Compared with the total torque, the errors are below 0.02 %.

**Points to know**
- **Run 1 chattered** (±1600 N·m at 1 kHz). The PD gains were guesses that were too stiff for the light wrist (M₄₄ goes down to 0.003 kg·m²). The gains are now sized from M_jj(q) along the move, with k_d·dt/M_jj,min ≤ 0.1 at a 0.5 ms step.
- **Skipped controller cycles.** 72 cycles were skipped (log gaps of 1 ms). Around each one, the logged effort is not the one Gazebo held, so ±2 ms around each gap (1.7 % of samples) is excluded. These points are counted in the output, not hidden.
- **Agreement across three methods.** Python RNEA, SOLIDWORKS Motion (6b, ≤ 0.5 %) and Gazebo all give the same joint torques for the CAD arm.
- **What is not modelled.** The URDF has no collision geometry and no gear or rotor dynamics. Visuals are the `cad_layout` primitives.

To watch it: `wsl -d Ubuntu-24.04`, then `source ~/ros2_ws/install/setup.bash && ros2 launch rover_arm_gz sim.launch.py`, and in a second terminal run `ros2 run rover_arm_gz run_trajectory --ros-args -p use_sim_time:=true -p waypoints:=$(ros2 pkg prefix --share rover_arm_gz)/waypoints.json`.
