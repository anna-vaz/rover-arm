# Step 5 — Structural sizing before CAD, concept layout, and the SOLIDWORKS build guide

Step 5 has two parts.

**Before CAD.** I checked the step-3/4 arm against the structural requirements and fixed what failed (§5.1). I also turned it into a concept layout that is checked against every task pose (§5.2).

**Your build.** You then build the arm in SOLIDWORKS from that layout (§5.3–5.8). I check the model with a script (§5.9).

## Summary

- **Strength is not the problem; stiffness is.**
  - The step-3/4 tubes (Al 40×2 and 35×2) are only at 23 MPa: a factor of safety of 12 against the 276 MPa yield of 6061-T6.[30]
  - But the TCP sags **6.8 mm** under 2 kg at full horizontal reach. R-11 allows 3 mm.
- **Gear wind-up uses 60 % of the deflection budget.** From the catalogue stiffness curves, the strain-wave gears alone give 1.9 mm of the 3 mm: J2 1.12, J3 0.63, J5 0.10 mm.[28][29] The tubes only get what is left.
- **Tubes changed to Al 6061-T6 70×2 (upper) and 60×2 (forearm).**
  - TCP sag becomes **2.77 mm** (tubes 0.89 + gears 1.88).
  - The arm gains +0.37 kg (8.34 kg with the mass model).
  - Carbon tubes (65×1.5 / 55×1.5) would meet it at 0.51 kg less, but they need bonded inserts. I kept that as an option.
- **The upper arm sits 80 mm to the side of the forearm plane.**
  - The near-panel tasks need the elbow folded up to 148°.
  - With both tubes in one plane, they collide in **207 of 548** task poses.
  - With the offset, all 548 task poses are clash-free.
  - A sideways tube offset does not change the kinematics: only the joint axes and the wrist centre matter.
- **Concept layout: 8.26 kg** (target 8, max 9). The 8 mm solid lugs I drew first came to 9.14 kg. Lightened 6 mm lugs (40 % pocketed) bring it to 8.26.
- **First natural frequency in the vertical plane is about 14.5 Hz** (joint springs alone), or about 9.5 Hz including tube bending. So keep the joint position-loop bandwidth below about 3 Hz.

## 5.1 Structural sizing (`step5_sizing.py`, log `step5_output.txt`)

| Check | Method | Independent check | Result |
|---|---|---|---|
| Joint interface wrenches | Sum of component weights and moments about each joint | RNEA torque = −M·z over 200 random poses and tilts | **1.4e-14 N·m** |
| Beam integrator | Numerical double integration of M/EI | PL³/3EI, 20 N on a 0.97 m 40×2 tube | 2.0434 = **2.0434 mm** |
| Beam moment at J2 | Beam model, M(0) | Step-3 RNEA gravity torque | 49.18 = **49.18 N·m** |
| First frequency | Eigenvalues of K vs M(q) (J2, J3, J5 tangent stiffness) | Rayleigh quotient with the gravity-deflected shape | 14.49 vs **14.53 Hz** (Rayleigh ≥ exact, as expected) |

**Strength** (straight horizontal arm, 1 g; von Mises at the tube roots):

| Case | 40×2 / 35×2 (step 3) | 70×2 / 60×2 (chosen) |
|---|---|---|
| Carry 2 kg | 22.8 MPa, FS 12 | 7.2 MPa, FS 38 |
| Push 50 N + 3 N·m | 14.3 MPa | 4.6 MPa |
| 50 N side load at TCP | 26.4 MPa, FS 10 | 8.2 MPa, FS 34 |

R-16 asks for FS ≥ 2, so the tubes pass easily. The lugs and bolted joints are the real strength question, and the step-6 FEA covers them.

**Sag budget** (R-11 ≤ 3 mm; selection rule ≤ 2.85 mm to keep 5 % margin):

| Tubes | Total sag | Tubes | J2 gear | J3 gear | J5 gear | Tube mass |
|---|---|---|---|---|---|---|
| 40×2 / 35×2 (step 3) | **6.77 mm** | 4.92 | 1.12 | 0.63 | 0.10 | 0.47 kg |
| **70×2 / 60×2 Al (chosen)** | **2.77 mm** | 0.89 | 1.14 | 0.64 | 0.10 | 0.84 kg |
| 65×1.5 / 55×1.5 CFRP (E 110 GPa, ASSUMED) | 2.73 mm | 0.90 | | | | 0.34 kg |

- **Thin wall and large diameter wins.** Bending stiffness grows with D³t but mass only with Dt. The full 42-option trade is in the log and the figure.
- **The gear wind-up (1.9 mm) is a floor.** No tube can remove it; only stiffer gears can. A CSF-25 on J3 instead of a CSF-20 would save about 0.3 mm.
- **The sag is repeatable.** Most of it can be removed in software by gravity-compensated kinematics, which makes it a smaller problem than the lost motion from step 4.
- **Margins with the new tubes:** worst static torque J2 50.5 N·m. Continuous rating / static = 1.58 / 1.33 / 1.40 / 2.32 / 2.32 / 2.67, all ≥ 1.

![sizing](../figures/step5_sizing.png)

## 5.2 Concept layout (`cad_layout.py`, `step5_layout_clash.py`)

`cad_layout.py` is the single source for this guide's part table, the figure and the checker's expected values.
- **Coordinates:** SOLIDWORKS assembly frame, home pose (q = 0, arm straight forward). X forward, **Y up**, Z sideways; this frame is X, z, −y of the DH model.
- **Drive modules:** simple envelopes with the catalogue/budget mass.
- **Structure:** real 6061-T6 geometry.

| Link sub-assembly | Mass (layout) | CoM (X, Y, Z) mm |
|---|---|---|
| L0_base | 1.030 | (0, 18.6, 0) |
| L1_shoulder | 1.606 | (0, 112.1, −2.4) |
| L2_upper_arm | 2.003 | (308.0, 120, 31.6) |
| L3_forearm | 1.361 | (622.3, 120, −1.8) |
| L4_wrist | 0.919 | (781.8, 120, −2.3) |
| L5_tool_roll | 0.538 | (849.9, 120, 4.3) |
| L6_gripper | 0.800 | (918.6, 120, 0) |
| **Arm** | **8.256 kg** | |
| payload_2kg (Motion Study only) | 2.000 | (970, 120, 0) |

Where the layout differs from the step-3/4 mass model, and what it costs:
- The J6 module and gripper sit 28 / 49 mm further out. The J5 module (R 35) occupies the wrist centre, so the AK45 has to start beyond it.
- The upper arm is offset sideways.

With these masses, the gravity torque at home is J2 **52.1 N·m**, against 50.5 in the design model. That is +3 % and still within the CSF-25 rating of 67 N·m. Both `check_cad.py` and a hand sum Σ m·g·x give this value.

**Self-collision check** (`step5_layout_clash.py`, about 1 min). Method:
- Every part is filled with sample points on a 4 mm grid, shrunk 0.6 mm so that touching faces don't count.
- The points are moved with the forward kinematics and tested against every part of the other links.

Results:
- **Positive controls:** elbow folded 175°, wrist folded 170° and shoulder at −100° all clash (6, 21 and 6 part pairs), so the test can see a clash.
- **Layout:** 0 of 548 poses clash (home plus every task pose the planner uses).
- **Same layout with coplanar tubes** (`RA_Z_UP=0`): 207 of 548 clash, all of them panel poses (`step5_clash_coplanar_output.txt`). This is why the upper arm is offset.

![layout](../figures/step5_cad_guide.png)

## 5.3 How you'll model it (and why)

- **Build every part "in place".** The part origin is the assembly origin, and the part sits at its home coordinates. Inserting it origin-to-origin then puts it exactly where it belongs, with no positioning mates. This is the master-coordinate (skeleton) method used for large assemblies.
- **One sub-assembly per link** (L0…L6), solved as rigid. Each sub-assembly is one rigid body in the Motion Study, so the top assembly needs exactly **6 Hinge mates**.
- **Drive modules are envelopes** (cylinders) with a mass override set to the catalogue/budget mass. The real CSF/AK CAD can replace them later; Harmonic Drive and CubeMars both publish STEP files.
- **Structure is real geometry** in 6061-T6, so its mass is computed and the FEA has real shapes to work on.

## 5.4 Phase A — setup (10 min)

1. Create the folders `D:\Projects\rover-arm\cad\parts\` and `D:\Projects\rover-arm\cad\asm\`. Save every part into `parts`, every assembly into `asm`.
2. Units: Tools > Options > Document Properties > Units > **MMGS**, decimals 0.1 mm.
3. Know the planes:
   - **Front plane** = XY plane; its normal is +Z, pointing at you in the Front view.
   - **Top plane** = XZ plane; its normal is +Y.
   - **Right plane** = YZ plane; its normal is +X.
   - In the Right view (Ctrl+4), +Z points to the **left**. In the Top view, +Z points **down** the screen. The figure above draws the Top view the same way.

## 5.5 Phase B — parts (19 files)

### Four recipes cover every part

**R1, cylinder along an axis** (modules, tubes, discs). Sketch on the plane normal to that axis:

| Axis | Sketch plane | Circle centre at |
|---|---|---|
| X | Right plane | (Y, Z) |
| Y | Top plane | (X, Z) |
| Z | Front plane | (X, Y) |

Then Extruded Boss with **From: Offset** = start coordinate and Depth = length. For a tube, draw two concentric circles (OD and bore) in the same sketch. For a cylinder centred on its sketch plane (the J2 and J3 modules, Z −35..35), use End Condition **Mid Plane**.

**R2, teardrop lug plate.** Sketch on the Front plane:
1. Draw circle R about the joint axis and circle Rb about the socket centre.
2. Add two lines tangent to both circles and trim the inner arcs.
3. Extrude with From: Offset = z0, Depth = z1 − z0 (6 mm).
4. Add **lightening pockets**: 2–3 cut-outs removing about 40 % of the plate area. Keep ≥ 8 mm webs around the edges and leave a 10 mm ring for a bolt circle around the joint.
5. Add the socket boss with recipe R1 in the same part. Do the bore cut **last**, so it also clears any plate material inside the bore.

**R3, block.** Rectangle on the Front plane at (X, Y), extruded From: Offset z0 to z1.

**R4, cheek** (turntable only):
1. Draw a 100-wide rectangle from Y 55 to Y 120 and a semicircle R50 on top, about (0, 120).
2. Extrude on the Front plane, Z −41..−35.
3. Add pockets as in R2.

**Material or override:**
- **6061-T6 rows:** right-click Material > Edit Material > SOLIDWORKS Materials > Aluminium Alloys > **6061-T6 (SS)**.
- **"override" rows:** Evaluate > Mass Properties > **Override Mass Properties** > tick *Override mass* and type the value. Leave the centre of mass as computed, which is the envelope centroid.

### Part table (all coordinates in mm, home pose)

| # | Part (file name) | Link | Material / mass | Geometry (assembly frame, mm) |
|---|---|---|---|---|
| 1 | `J1_module` | L0_base | override **1.030 kg** | cyl along Y: Y 0..45, centre X 0 Z 0, Ø88; cyl along Y: Y 0..6, centre X 0 Z 0, Ø120 (base flange) — CSF-20 + crossed-roller bearing; NEMA17 + brake beside it on a 1:1 belt (envelope only) |
| 2 | `turntable` | L1_shoulder | 6061-T6 (≈0.266 kg) | cyl along Y: Y 45..55, centre X 0 Z 0, Ø88; cheek plate Z −41..−35: X −50..50 from Y 55 up to an R50 arc about (X 0, Y 120) — disc on the J1 output + one cheek carrying the J2 stator |
| 3 | `J2_module` | L1_shoulder | override **1.340 kg** | cyl along Z: Z −35..35, centre X 0 Y 120, Ø100 — CSF-25 + NEMA17 brake + 2:1 belt; stator on the cheek (−Z face), output on the +Z face |
| 4 | `lug_J2` | L2_upper_arm | 6061-T6 (≈0.206 kg) | teardrop plate Z 35..41: R50 about (X 0, Y 120) tangent to R39 about (X 80, Y 120), pockets −40 %; cyl along X: X 65..95, centre Y 120 Z 80, Ø78 / bore Ø70 — bolted to the J2 output face; socket for the upper tube |
| 5 | `upper_tube` | L2_upper_arm | 6061-T6 (≈0.300 kg) | cyl along X: X 70..330, centre Y 120 Z 80, Ø70 / bore Ø66 — tube 70 × 2 |
| 6 | `harness_upper` | L2_upper_arm | override **0.150 kg** | cyl along X: X 70..330, centre Y 120 Z 80, Ø15 — cable bundle inside the tube |
| 7 | `mount_J3` | L2_upper_arm | 6061-T6 (≈0.197 kg) | teardrop plate Z 35..41: R50 about (X 390, Y 120) tangent to R39 about (X 320, Y 120), pockets −40 %; cyl along X: X 305..335, centre Y 120 Z 80, Ø78 / bore Ø70 — upper-tube socket; carries the J3 stator on its −Z face |
| 8 | `J3_module` | L2_upper_arm | override **1.150 kg** | cyl along Z: Z −35..35 (Mid Plane 70), centre X 390 Y 120, Ø90 — CSF-20 + NEMA17 brake + 2:1 belt; stator on the +Z face, output on the −Z face (Z −35, so the forearm tube clears lug_J3) |
| 9 | `lug_J3` | L3_forearm | 6061-T6 (0.247 kg as built) | teardrop plate Z −41..−35: R45 about (X 390, Y 120) tangent to R34 about (X 460, Y 120), Ø50 cable hole + window X 420..440, Y 106..134, R5; neck Y 98..142, Z −35..0, X 445..475; socket Ø68 X 445..475 on (Y 120, Z 0); bore Ø60 cut X 450..475 (end wall = tube stop) — bolted to the J3 output face |
| 10 | `fore_tube` | L3_forearm | 6061-T6 (≈0.197 kg) | cyl along X: X 450..650, centre Y 120 Z 0, Ø60 / bore Ø56 — tube 60 × 2 |
| 11 | `harness_fore` | L3_forearm | override **0.150 kg** | cyl along X: X 450..650, centre Y 120 Z 0, Ø15 — cable bundle inside the tube |
| 12 | `mount_J4` | L3_forearm | 6061-T6 (≈0.112 kg) | cyl along X: X 640..654, centre Y 120 Z 0, Ø68 / bore Ø60; cyl along X: X 654..660, Ø80 (flange) — forearm socket + flange for the J4 stator |
| 13 | `J4_module` | L3_forearm | override **0.750 kg** | cyl along X: X 660..720, centre Y 120 Z 0, Ø70 — cycloid 25:1 + NEMA17 brake (roll) |
| 14 | `wrist_yoke` | L4_wrist | 6061-T6 (0.200 kg as built) | disc Ø70 X 720..730 on the J4 axis with Ø20 cable hole; side plate Z −36..−30: R40 about (X 790, Y 120) tangent to R35 about (X 755, Y 120), Ø30 cable hole + window X 756..770, Y 108..132, R5; web Y 95..145, Z −30..−15, X 720..734 (ties plate to disc) — on the J4 output; the side plate carries the J5 stator |
| 15 | `J5_module` | L4_wrist | override **0.750 kg** | cyl along Z: Z −30..30, centre X 790 Y 120, Ø70 — cycloid 25:1 + NEMA17 brake (wrist pitch); stator on the −Z face, output on the +Z face |
| 16 | `J6_bracket` | L5_tool_roll | 6061-T6 (0.148 kg as built) | slot plate Z 30..36: R35 about (X 790, Y 120) and (X 829, Y 120) joined by straight tangents (Y 85 / 155), Ø30 cable hole on the J5 axis + window X 809..822, Y 108..132, R5; flange X 826..832, Y 88..152, Z −30..36 with Ø20 cable hole on the J6 axis — on the J5 output; the flange carries the AK45-36 |
| 17 | `J6_module` | L5_tool_roll | override **0.399 kg** | cyl along X: X 832..888.5, centre Y 120 Z 0, Ø55 — CubeMars AK45-36 |
| 18 | `gripper` | L6_gripper | override **0.800 kg** | cyl along X: X 888.5..892.5, Ø55 (adapter); block X 892.5..940, Y 80..160, Z −40..40 (palm); two fingers: blocks X 940..980, Y 150..165 and Y 75..90, Z −10..10 — envelope of a 2-finger gripper (own motor inside); fingers open along Y |
| 19 | `payload_2kg` | (top level) | override **2.000 kg** | block X 940..1000, Y 90..150, Z −30..30 — Motion Study payload at the TCP (970, 120, 0); suppress it for FEA |

Tip: after each part, check its mass with Evaluate > Mass Properties against the table. Pocketed lugs will differ a little, which is fine. The checker compares link totals within ±10 %.

## 5.6 Phase C — link sub-assemblies (7 files)

For each link, do the following:
1. New Assembly. Insert the link's parts. In the Insert Component panel, **click the green tick straight away**: the part lands origin-to-origin and is fixed, which is what in-place modelling wants.
2. Save it as `L0_base`, `L1_shoulder`, `L2_upper_arm`, `L3_forearm`, `L4_wrist`, `L5_tool_roll` or `L6_gripper` in `cad\asm\`.
3. Check: Mass Properties of the sub-assembly ≈ the layout table above.

## 5.7 Phase D — the arm assembly and the 6 joints

1. New Assembly `cad\asm\rover_arm.SLDASM`. Insert L0…L6 and `payload_2kg`, each with the immediate green tick. **L0 stays fixed.** Right-click each of L1…L6 and payload_2kg and choose **Float**.
2. Add one **Hinge** mate per joint (Mate > Mechanical Mates > Hinge). In each pair below, the first face is on the parent link and the second on the child link.

| Joint | Concentric: cylindrical faces | Coincident: flat faces |
|---|---|---|
| J1 | J1_module Ø88 OD ↔ turntable disc Ø88 OD | J1_module top (Y 45) ↔ turntable bottom (Y 45) |
| J2 | J2_module Ø100 OD ↔ lug_J2 R50 arc | J2_module +Z face (Z 35) ↔ lug_J2 face at Z 35 |
| J3 | J3_module Ø90 OD ↔ lug_J3 R45 arc | J3_module −Z face (Z −35) ↔ lug_J3 face at Z −35 |
| J4 | J4_module Ø70 OD ↔ wrist_yoke disc Ø70 | J4_module end (X 720) ↔ wrist_yoke face at X 720 |
| J5 | J5_module Ø70 OD ↔ J6_bracket R35 arc | J5_module +Z face (Z 30) ↔ J6_bracket face at Z 30 |
| J6 | J6_module Ø55 OD ↔ gripper adapter Ø55 | J6_module end (X 888.5) ↔ gripper face at X 888.5 |

3. payload_2kg: one **Lock** mate to L6_gripper.
4. **HOME mates.** Create a mate folder `HOME`. In it, add one Coincident mate per joint between the planes of consecutive links:
   - J1: Front ↔ Front
   - J2, J3, J5: Top ↔ Top
   - J4, J6: Top ↔ Top

   Suppress the folder to move the arm; unsuppress it to snap the arm back to q = 0.
5. **Drag test** with HOME suppressed: each link should turn about its own axis only. Then unsuppress HOME and save.

## 5.8 Phase E — your own checks in SOLIDWORKS

| Check | How | Expect |
|---|---|---|
| Arm mass | Evaluate > Mass Properties, with payload_2kg suppressed | ≈ 8.26 kg (must be ≤ 9.0) |
| Interference at home | Evaluate > Interference Detection | None. Contact between the bolted faces is fine: untick *Treat coincidence as interference*. |
| Elbow fold | Drag J3 to about ±150° | Forearm passes beside the upper arm: 11 mm between the tubes. The tightest gap is about 1 mm, where the lug_J3 socket passes under the mount_J3 plate; chamfer the socket edge. |
| Joint signs | Drag each joint a little positive | J2/J3/J5 positive lifts the TCP at home. J1 positive turns the arm towards −Z. Right-hand rule about +Y (J1), +Z (J2, J3, J5), +X (J4, J6). |

## 5.9 Phase F — my check of your model

Save everything with HOME **unsuppressed** (arm at home) and tell me. I then run:

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File cad/sw/run.ps1 CadCheck   # reads the model, read-only
.venv/Scripts/python.exe check_cad.py                                             # report
```

The checker reports PASS/WARN/FAIL for:
- structure: 7 rigid links, L0 fixed, the rest floating
- home pose
- link masses and centres of mass against the layout
- arm total ≤ 9 kg and the J2/J3/J5 gravity torques
- each joint's mate types, and its axis within 0.5 mm / 0.1° of the intended line
- materials and mass overrides
- interferences

It also writes `results/cad_link_params.json`: the CAD mass, CoM and inertia per link, which step 6 uses.

How the checker was validated:
- **Reader** (`cad/sw/CadCheck.cs`): tested read-only on two existing assemblies. On the CubeSat v5 it gave 4.000 kg, the known value; on the rocker-bogie assembly it read the Concentric/Coincident mates and their axis data. The files' timestamps were unchanged afterwards. Hinge mates haven't been read yet, because no existing model has one; your model will be the first test.
- **Comparison** (`check_cad.py --selftest`): a synthetic model built from the layout passes 42/42. A copy with 4 seeded errors (J3 axis 2 mm off, an extra mate locking J5, a steel lug, L2 left fixed) gives exactly those 4 FAILs.

## Points to confirm / questions

1. Tubes: Al 70×2 / 60×2 (simple, clamp/pin fittings) or CFRP 65×1.5 / 55×1.5 (−0.5 kg, bonded aluminium inserts as on Scorpio[6]). The team's manufacturing capability decides.
2. Is ≤ 3 mm raw sag at full reach with 2 kg the right requirement, or will the team use gravity compensation in software? If compensation is accepted, a lighter pair such as 55×2 / 45×2 (3.8 mm raw, −0.2 kg) may be enough. The old 40×2 / 35×2 (6.8 mm raw) would still leave a lot to compensate.
3. The CSF-25-100-**LW** lightweight variant is 0.23 kg instead of 0.42 kg[31]. Worth asking for in the quote.
4. Module envelopes (diameters and widths) are my estimates around the catalogue gears. Replace them with the vendors' STEP files when the parts are chosen.

## Rerun

```bash
.venv/Scripts/python.exe step5_sizing.py > step5_output.txt          # ~1 min
.venv/Scripts/python.exe cad_layout.py                              # part table + link predictions
.venv/Scripts/python.exe step5_layout_clash.py > step5_clash_output.txt          # ~1 min
RA_Z_UP=0 .venv/Scripts/python.exe step5_layout_clash.py > step5_clash_coplanar_output.txt
.venv/Scripts/python.exe cad_guide_fig.py && .venv/Scripts/python.exe cad_targets.py
.venv/Scripts/python.exe check_cad.py --selftest
.venv/Scripts/python.exe motion_profiles.py                         # Motion Study inputs (step 6)
```

## Sources

[6] https://doi.org/10.12913/22998624/207983 — Piechota et al. 2025, Precision in DIY lightweight manipulator (Scorpio Infinity), Adv. Sci. Technol. Res. J. 19(9)
[28] https://harmonicdrive.net/products/miniature-products/miniature-gearheads/csf-2uh-ulw/csf-20-100-2uh-ulw — Harmonic Drive CSF-20-100 torsional stiffness (T1 7, K1 1.6e4, T2 25, K2 2.5e4, K3 2.9e4)
[29] https://www.harmonicdrive.net/products/gear-units/gear-units/csf-2uh-lw/csf-25-100-2uh-lw — Harmonic Drive CSF-25-100 torsional stiffness (T1 14, K1 3.1e4, T2 48, K2 5.0e4, K3 5.7e4), repeated peak 157 N m
[30] https://asm.matweb.com/search/specificmaterial.asp?bassnum=ma6061t6 — ASM MatWeb: Aluminum 6061-T6 (yield 276 MPa, E 68.9 GPa, 2.70 g/cc)
[31] https://www.harmonicdrive.net/products/component-sets/cup-type/csf-2a-lw/csf-25-100-2a-gr-lw — Harmonic Drive CSF-25-100-2A-GR-LW (lightweight, 0.23 kg)
