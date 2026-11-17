# Step 3 — Joint torques and mass budget

## 3.1 Model

- **Kinematics:** from step 2 (d1 0.12, a2 0.39, d4 0.40, tool 0.18 m).
- **Mass model (`mass_model.py`):** a list of components, each placed at its position when the arm is straight and carried by a specific link.
  - Drives (sized by a mass law, below).
  - Al 6061 tubes: 40 x 2 mm upper arm, 35 x 2 mm forearm (ASSUMED, checked by FEA in step 6).
  - 0.12 kg per tube-end fitting, 0.3 kg harness, 0.5 kg base bracket.
  - Gripper 0.8 kg, its centre of mass 0.08 m beyond the wrist centre.
  - Payload at the TCP.
- **Dynamics (`dynamics.py`):** recursive Newton–Euler (RNEA). Gravity is a vector in the arm base frame, so tilting the rover only rotates it. The tool wrench is applied at the TCP. Reflected rotor inertia N²·J_m is added on each joint axis, ASSUMED N = 100 / 50 and J_m = 3e-5 / 5e-6 kg m² until step 4 picks the real parts.
- **Drive-mass law:** integrated actuators (motor + planetary gearbox + driver + encoder) from the CubeMars AK/AKH catalogue: 14 units, 1.3–74 N·m rated, 0.19–1.40 kg.[15] A log-log fit gives **m = 0.194 · T_rated^0.45 kg**, with a 1σ scatter of x/1.19. The exponent is below 1, so doubling a joint's torque costs only about 37 % more drive mass.

## 3.2 Independent checks of the dynamics code

| Check | Result |
|---|---|
| Mass matrix built column by column from RNEA vs M = Σ m Jvᵀ Jv + Jωᵀ I Jω from the centre-of-mass Jacobians (200 random q) | 4.8e-16 (relative) |
| Gravity torque from RNEA vs numerical gradient of the potential energy | 1.1e-8 N·m |
| Tool wrench through RNEA vs Jᵀ [F; M] | 2.8e-14 N·m |
| Power balance along the pick→stow move: ∫ τ·q̇ dt vs ΔT + ΔV | 29.5591 J vs 29.5591 J (3.8e-11 J) |
| Worst-case static search vs hand calculation (straight horizontal arm: J2 = g Σ m x, J1 = g sin30° Σ m x, J3, J5) | ratio 1.0000 for all, all layouts |

## 3.3 Load cases

- **Carry:** 2 kg payload, any pose in the joint limits. The rover is tilted up to 30° in any direction (R-06). The search covers 5000 random poses plus a grid of straight-arm poses, then refines each joint with Nelder–Mead.
- **Push:** every panel pose, no payload. ±50 N along the tool and ±3 N·m about it (R-07). Tilt up to 30°.
- **Moves:** quintic joint moves at the step-1 limits (30 °/s and 60 °/s² for J1–J3, 60 °/s and 120 °/s² for the wrist):
  - pick (far ground point) → container with 2 kg,
  - container → pick, empty,
  - panel corner → corner.

  Plus a worst case: full reach, all joints at maximum acceleration, J1 at maximum speed, 30° tilt.
- **Sizing rule:** rated torque ≥ 1.5 x worst static torque (R-15), because static holding is continuous duty. Peak torque ≥ worst static + largest inertial increment.
- **Fixed point:** drive masses depend on the torques and the torques depend on the masses, so the loop iterates. It converges in 3–4 iterations.

## 3.4 Where the drives sit: three layouts

| Layout | Description |
|---|---|
| **A: drives at the joints** | Every motor and gearbox at its own joint. J4 roll sits just before the wrist. |
| **B: motors moved back** | Gearboxes stay at the joints; motors move toward the base and a belt or shaft carries *speed*, not torque. This is FRoST's ARES approach, with the motor in the previous link and an AT5 belt to a harmonic drive at the joint.[7] The J3 motor sits next to the shoulder; J5 and J6 motors sit at the elbow end of the forearm. |
| **C: elbow drive at the shoulder** | The complete J3 drive is coaxial with J2 on the turntable and moves the forearm through a parallelogram rod, so it sets the forearm's *absolute* angle p3 = q2 + q3. Wrist motors as in B. |

For layout C, the actuator torques follow from virtual work: τ_p2 = τ_q2 − τ_q3 and τ_p3 = τ_q3. The shoulder no longer carries the forearm's moment. The forearm's weight reaches it only as a force at the elbow: hand check J2 = g(Σ_upper-arm m·x + a2·Σ_forearm m) = 20.4 N·m, which the search matches exactly.

## 3.5 Results

| | A at joints | B motors back | C parallelogram |
|---|---|---|---|
| Worst static J1 / J2 / J3 [N·m] (carry, 30° tilt) | 22.1 / 44.1 / 21.1 | 20.6 / 41.1 / 19.0 | 19.7 / **20.4** / 19.0 |
| Push case J2 / J3 [N·m] | 41.0 / 26.6 | 38.9 / 25.1 | 32.0 / 25.1 |
| **Rated torque required** J1…J6 [N·m] | 33 / 66 / 40 / 6.5 / 6.5 / 4.5 | 31 / 62 / 38 / 6.4 / 6.4 / 4.5 | 30 / **48** / 38 / 6.4 / 6.4 / 4.5 |
| Peak (static + inertial) J1 / J2 / J3 | 26 / 51 / 31 | 24 / 48 / 29 | 23 / 35 / 29 |
| Inertia about J1 at full reach | 3.64 kg m² | 3.33 kg m² | 3.27 kg m² |
| **Arm mass** (± drive-law scatter) | **7.06 kg** (6.35–7.90) | 7.20 kg (6.51–8.02) | 7.21 kg (6.54–8.00) |

All three layouts fit the 8 kg target. Drives are 59–64 % of the arm mass.

What this shows:

1. **Gravity dominates; dynamics barely matter at these speeds.** The inertial part of the torque is at most about 4 N·m (J1: 3.6 kg m² x 1.05 rad/s²). On the task moves it stays below 1 N·m. The reflected rotor inertia is about 0.3 N·m. The drives are therefore sized by **holding** torque under tilt. That makes holding efficiency and power-off holding (R-09: self-locking or brake) the real drivetrain questions for step 4, more than speed or acceleration.
2. **Moving only the motors back (B) is not worth it here.** Shoulder torque drops 7 % (44.1 → 41.1 N·m), but belts and shafts add 0.24 kg, so the arm ends up 0.14 kg *heavier*. It also adds backlash and compliance. The wrist drives weigh only about 0.4 kg each, so there is little to move.
3. **Putting the elbow drive at the base (C) halves the shoulder carry torque** (44.1 → 20.4 N·m). The 50 N panel push then becomes the governing case, so the rated requirement drops 28 % (66 → 48 N·m). Total arm mass does not drop, for two reasons: drive mass grows only as T^0.45, and the rod and crank add mass. The gain is a smaller shoulder gearbox, a lower holding load and less heat at the most loaded joint. The costs are a 4-bar linkage (fewer elbow angles before the rod hits the upper arm, more bearings) and coupled joint control. A lead-screw actuator mounted low on the upper arm is a cheaper relative of C. BRACU's arm uses three linear actuators (see the step-1 reference table).
4. **Speed requirement:** the task moves need up to 5 rpm on J1, 3.3 rpm on J2 and 4.4 rpm on J3 (7.7 rpm for the absolute elbow angle in C), and up to 8.9 rpm on the wrist. Mechanical power is at most 24 W per joint, so this is a torque-limited design, not a power-limited one.
5. **Pick-and-stow time:** a smooth quintic move takes 9.5 s each way (step 1 assumed a trapezoid at 6.5 s). Three probes then need about 2 min of the 7.5 min Probing budget, which is still comfortable.

## 3.6 Comparison with Scorpio's published torques

Scorpio's paper gives its sizing torques for a 13 kg arm with 50 N at 1.15 m.[6] I ran the same model with Scorpio's geometry (405 / 425 / 320 mm), CFRP tubes and drives sized to their published torques. It predicts an 8.3 kg arm. Their mass distribution isn't published, so for a like-for-like comparison I scaled our self-weight uniformly to their 13 kg:

| Joint | Our model, 8.3 kg | Self-weight scaled to 13 kg | Published |
|---|---|---|---|
| Shoulder (B) | 89.1 | **106.7** | 106.9 |
| Elbow (C) | 50.0 | **57.2** | 53.6 |
| Wrist pitch (E) | 16.8 | **17.3** | 17.3 |
| Base (A), 30° tilt | — | 53.4 (static) | 64.3 (for *moving* the arm under tilt, so it includes acceleration and friction) |

The torque model and the load case reproduce an independent team's numbers within 0.2–7 %. The mass model is lighter than their real arm. That is consistent with their harmonic drives with polymer pre-stages, slip rings and composite joints being heavier than integrated planetary actuators, and it is why step 4 must re-check the budget with real catalogue parts.

## 3.7 Requirements passed to step 4 (per actuator)

| Actuator | Rated N·m (A / C) | Peak N·m (A / C) | Max speed rpm | Notes |
|---|---|---|---|---|
| J1 base yaw | 33 / 30 | 26 / 23 | 5.0 | Also carries the tilt moment on its bearing |
| J2 shoulder | 66 / 48 | 51 / 35 | 3.3 | Must hold without power |
| J3 elbow | 40 / 38 | 31 / 29 | 4.4 (7.7 abs.) | Must hold without power |
| J4 forearm roll | 6.5 | 4.4 | 2.6 (≥ 10 spec) | |
| J5 wrist pitch | 6.5 | 5.2 | 8.9 (≥ 10 spec) | ±120° range (step 2) |
| J6 tool roll | 4.5 | 3.0 | 0.9 (≥ 10 spec) | Continuous rotation |

`results/step3_pick_stow_A.csv` (and `_B`, `_C`) hold the pick→stow joint angles and torques every 10 ms. These are the reference curves for the SOLIDWORKS Motion Study in step 6.

## Figures

![torques](../figures/step3_torques.png)
![mass budget](../figures/step3_mass_budget.png)
![pick and stow](../figures/step3_pick_stow.png)

## Rerun

```bash
.venv/Scripts/python.exe step3_torques.py > step3_output.txt    # ~7 min
```

## Sources

[6] https://doi.org/10.12913/22998624/207983 — Piechota et al. 2025, Precision in DIY lightweight manipulator (Scorpio Infinity), Adv. Sci. Technol. Res. J. 19(9)
[7] https://ieeexplore.ieee.org/document/9661538 — FRoST, Development of a 6 DOF manipulator for a mobile robot (ARES), ICAMechS 2021
[15] https://www.cubemars.com/product/ak80-64-kv80-robotic-actuator.html — CubeMars AK/AKH robotic actuator specification table (cubemars.com, accessed Nov 2026)
