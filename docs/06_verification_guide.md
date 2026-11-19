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
