# Step 4 — Drivetrain trade study and part selection

## 4.1 What decides the drivetrain

Step 3 showed that **holding** under gravity and a 30° tilt sets the joint torques, not acceleration. Step 1 requires J2 and J3 to hold without power (R-09) and the TCP to repeat within 2 mm (R-12). Those two requirements, plus the joint ranges from step 2, rule out most options before mass is even considered.

## 4.2 Physics of each mechanism (hand calculations in `step4_drivetrain.py` A1–A4)

| Mechanism | Holds without power? | Lost motion | Range | Notes |
|---|---|---|---|---|
| **Lead screw** (Tr12x3) | Yes: lead angle 5.20° < friction angle 5.91° (μ = 0.10), so it self-locks | ≈ 0 when preloaded | **70–92°** across a joint for extended/retracted length ratios of 1.5–2.0 | Forward efficiency 0.46 by the power-screw formula. igus quotes 20–48 % for single-start trapezoidal screws running dry, and says they are self-locking.[25][26] **The range kills it:** J2 needs 150° and J3 294° (step 2). The lever arm also falls to 0.26 x pin distance at the end of travel. |
| **Worm** (NMRV030 i = 50) | Yes, statically: catalogue static efficiency 0.31 < 0.5[24] | Large | Unlimited | Rated 22 N·m at 500 rpm input; 1.2 kg without motor.[23] The catalogue warns that vibration and shock can break irreversibility, and a rover sees both.[24] Only 56 % efficient when driving.[24] |
| **Planetary** (NEMA23 + 50:1 HG gearbox + brake, as one unit) | With the built-in 2.0 N·m brake | **≤ 1.6°**[20] | Unlimited | 20 N·m continuous, 40 N·m peak, 2.08 kg, 75 % efficient.[20] Cheap and off the shelf. |
| **Strain wave** (Harmonic Drive CSF-20/25-100) | No (back-drives at about 2.8 N·m for size 17), so it needs a motor brake[16] | **~0**, accuracy 1.5 arcmin[16] | Unlimited | CSF-20-100: 40 N·m rated, 82 N·m repeated peak, 147 N·m momentary, 0.28 kg.[17][18] CSF-25-100: 67 N·m rated, 108 N·m average limit, 0.42 kg.[19] **Lead time can exceed 12 weeks.**[17] |
| **Cycloidal** (custom, machined 7075) | No, needs a brake | Low if well made (6 arcmin ASSUMED) | Unlimited | Scorpio built wrist cycloids under 200 g.[6] Ratings and masses here are ASSUMED design targets that the team would have to make and test. |
| **Integrated BLDC + planetary** (CubeMars AK45-36 / AK80-64) | **No:** AK45-36 back-drives at 0.8 N·m[27] | 12 arcmin (AK45-36)[27] | Unlimited | AK45-36: 8 N·m rated, 24 peak, 0.349 kg, plug-and-play CAN.[27][15] |
| **Belts** | Only as a *speed* pre-stage: a 2:1 belt ahead of the gearbox, as FRoST did after their torque-carrying belts slipped[7] | Adds compliance | — | Used here as an optional 2:1 pre-stage (+0.12 kg, ASSUMED). |
| **Differential (bevel) wrist** | Depends on the motors | Adds bevel backlash | — | Two motors share the wrist-pitch load: each needs about (τ5 + τ6)/2 = 5.5 N·m instead of 6.5. It doesn't remove a motor and adds a gear pair, so I left it out of the baseline. |

**Parallelogram elbow (layout C from step 3).** A parallelogram goes singular when its cranks line up with the upper arm, which happens every 180° of elbow angle. Step 2 used both elbow branches (q3 from −148° to +146°). Re-running every task with q3 limited to one branch:
- q3 ∈ [15°, 160°]: **400 targets unreachable**.
- q3 ∈ [−160°, −15°]: **all 547 reachable**.

So layout C is kinematically possible, but only "elbow-up", and only if the panel stays within the tested 45–90° range.

## 4.3 Every option checked against every joint (section B)

For each joint the script checks, with the step-3 loads:
- worst static torque S ≤ continuous rating,
- 1.5 x peak load ≤ peak rating,
- required range,
- power-off holding (J1–J3: brake torque x ratio ≥ 1.2 S, or self-locking),
- motor torque ≤ 0.6 x holding torque at the operating speed, and motor speed ≤ 1000 rpm (both ASSUMED stepper limits).

It then picks the lightest motor and pre-stage combination. Motors considered: StepperOnline closed-loop NEMA17 with a 0.5 N·m brake (0.72 N·m, 0.50 kg), and NEMA23 with a 2.8 N·m brake (2.0 N·m, 1.61 kg).[22][21]

What fails, and why (full list in `step4_output.txt`):
- **Planetary geared steppers:** J2 and J3 exceed their 20/40 N·m ratings, and the 1.6° backlash is far too much.
- **Worm NMRV030:** too weak above 22 N·m. A 040 frame (2.3 kg) would be needed for J2.[23]
- **Lead screw:** range.
- **CubeMars AK80-64:** no power-off hold.
- **CSF-20 on J2 in layout A:** static 44.1 > 40 N·m, so it needs a CSF-25.

## 4.4 Trade matrix (section C)

Weights: precision 0.25 (the autonomy points depend on it), power-off hold 0.15, mass 0.15, range 0.15, buildability and lead time 0.15, cost 0.10, efficiency 0.05.
- **Computed scores:** precision is TCP error = lost motion x lever arm (0.97 m for J1/J2, 0.58 for J3, 0.18 for the wrist), mapped ≤ 0.5 mm → 5 … > 5 mm → 1. Mass comes from section B.
- **Judgement scores:** cost and buildability are ASSUMED. Get quotes before relying on them.

| Big joints (J2) | Score | Wrist (J5) | Score |
|---|---|---|---|
| Harmonic CSF-25 + NEMA17 2:1 | **3.97** | Custom cycloid 25:1 + NEMA17 brake | **4.23** |
| CubeMars AK80-64 | 3.53 (no hold) | CubeMars AK45-36 | 4.03 (no hold, lightest) |
| Planetary geared stepper | 3.50 (fails torque) | Worm NMRV030 + NEMA17 | 3.75 |
| Custom cycloid 40:1 | 3.41 | Planetary geared stepper | 3.26 |
| Worm NMRV030 | 3.12 (fails torque) | | |

**Backlash is what decides the gear type.** Lost motion at J1–J3 multiplies by about 1 m of lever arm. RSS TCP error by drivetrain:

| Drivetrain | RSS TCP error |
|---|---|
| All planetary geared steppers | **41.8 mm** |
| Worms on J1–J3 | 13.0 mm |
| Harmonics on J1–J3 + AK wrist | **1.1 mm** |

Against the 2 mm requirement, only strain-wave gearing on the big joints passes. That is also what Scorpio (harmonics on J1–J4) and FRoST (harmonic units on J2–J5) chose.[6][7] Encoders matter too: a 14-bit output encoder resolves 0.37 mm at 0.97 m; Scorpio's 18-bit encoders resolve 0.023 mm.[6]

## 4.5 Selection (layout A, all drives at the joints)

| Joint | Part | Mass | Motor duty |
|---|---|---|---|
| J1 base yaw | Harmonic CSF-20-100 + NEMA17 closed-loop with brake (direct) + output bearing | 1.03 kg | 0.37 N·m at 500 rpm |
| J2 shoulder | Harmonic **CSF-25-100** + NEMA17 with brake + 2:1 belt pre-stage | 1.34 kg | 0.38 N·m at 1000 rpm ⚠ |
| J3 elbow | Harmonic CSF-20-100 + NEMA17 with brake + 2:1 belt | 1.15 kg | 0.23 N·m at 1000 rpm |
| J4 forearm roll | Custom cycloid 25:1 + NEMA17 with brake | 0.75 kg | 0.21 N·m at 250 rpm |
| J5 wrist pitch | Custom cycloid 25:1 + NEMA17 with brake | 0.75 kg | 0.24 N·m at 250 rpm |
| J6 tool roll | CubeMars AK45-36 (no gravity load on this axis, so no hold needed) | 0.40 kg | — |

⚠ J2 reaches the 1000 rpm stepper limit (ASSUMED) only at the 5 rpm *spec* speed. The task moves need 3.3 rpm, i.e. 650 rpm at the motor. Before buying, check the 17E1KBK05-07 torque–speed curve at 650–1000 rpm. The fallback is a NEMA23 with brake directly on the CSF-25 (+1.1 kg, still under 9 kg).

**Lost-motion budget:** J1 0.42, J2 0.42, J3 0.25, J4 0.31, J5 0.31 mm. Linear sum 1.73 mm, **RSS 0.79 mm**, both within the 2 mm requirement.

## 4.6 Closure with real masses (section E)

The selected parts are heavier than the step-3 mass law predicted, mainly because of brakes, output bearings and belt pre-stages. So I fed their actual masses back into the step-3 dynamics and re-ran the worst-case static search and the peak case:

| | Layout A (selected) | Layout C (parallelogram, CSF-20 on J2) |
|---|---|---|
| Arm mass | **7.97 kg** (law estimate 7.06) | 8.06 kg |
| J2 static / peak with the real masses | 49.2 / 56.7 N·m (CSF-25: 67 / 108) | 34.3 / 37.3 N·m (CSF-20: 40 / 82) |
| Smallest margin | J2 continuous **1.36** | J2 continuous **1.17** |
| Brake hold / static, J1–J3 | 2.03 / 2.03 / 3.53 | 2.32 / 2.91 / 1.92 |

Every margin is ≥ 1. **Layout A is selected:** C saves a gear size at the shoulder, but the rod and crank cost back more mass than that saves. C also adds a linkage and restricts the arm to one elbow branch.

**Plan B (no harmonic drives).** With custom 40:1 cycloids on J1–J3, the arm is **10.66 kg** (> 9 kg) and the TCP RSS is **2.64 mm** (> 2 mm). The lower ratio forces NEMA23 motors. Plan B is therefore not "the same arm, cheaper": it costs mass points and precision. Order the harmonic drives (or equivalent strain-wave units) early.

## 4.7 Open items for the team

1. Real quotes and lead times: Harmonic Drive CSF-20/25, or cheaper strain-wave equivalents (check their lost-motion spec against the 1.5 arcmin used here).
2. NEMA17 torque–speed curve at 650–1000 rpm (J2/J3 with the 2:1 pre-stage).
3. Wrist cycloid: design and bench-test one unit (ratio 25:1, ≥ 10 N·m, ≤ 0.2 kg target), or fall back to AK45-36 on J4/J5 (saves 0.7 kg but the wrist drops at e-stop).
4. J1 output bearing must carry the tilt moment (crossed-roller or four-point contact). Size it in step 5 from the J1 reaction loads.

## Figures

![trade matrix](../figures/step4_trade_matrix.png)
![margins and precision](../figures/step4_margins_precision.png)

## Rerun

```bash
.venv/Scripts/python.exe step4_drivetrain.py > step4_output.txt    # ~2 min
```

## Sources

[6] https://doi.org/10.12913/22998624/207983 — Piechota et al. 2025, Precision in DIY lightweight manipulator (Scorpio Infinity), Adv. Sci. Technol. Res. J. 19(9)
[7] https://ieeexplore.ieee.org/document/9661538 — FRoST, Development of a 6 DOF manipulator for a mobile robot (ARES), ICAMechS 2021
[15] https://www.cubemars.com/product/ak80-64-kv80-robotic-actuator.html — CubeMars AK/AKH robotic actuator specification table (cubemars.com, accessed Nov 2026)
[16] https://harmonicdrive.net/products/component-sets/cup-type/csf-2a-lw/csf-17-100-2a-gr-lw — Harmonic Drive CSF-17-100-2A-GR-LW product data
[17] https://electromate.com/csf-20-100-2a-gr — Electromate: Harmonic Drive CSF-20-100-2A-GR (40 N m, 0.28 kg, lead time)
[18] https://harmonicdrive.net/products/component-sets/cup-type/csf-2a-lw — Harmonic Drive CSF-2A-LW ratings table (CSF-20-100 peaks)
[19] https://www.harmonicdrive.net/products/component-sets/cup-type/csf-2a/csf-25-100-2a-gr — Harmonic Drive CSF-25-100-2A-GR product data
[20] https://www.stepperonline.co.uk/nema-23-closed-loop-stepper-motor-1-2nm-169-97oz-in-with-electromagnetic-brake-50-1-high-precision-gearbox-23e1kbk20-12-hg50.html — StepperOnline 23E1KBK20-12-HG50 closed-loop stepper + brake + 50:1 planetary
[21] https://www.stepperonline.co.uk/s-series-nema-23-closed-loop-stepper-motor-2-0nm-283-28oz-in-with-2-8nm-396-51oz-in-electromagnetic-brake-23hs30-5004d-e1000-b280.html — StepperOnline 23HS30-5004D-E1000-B280 NEMA23 closed-loop + 2.8 N m brake
[22] https://omc-stepperonline.com/en-gb/p-series-nema-17-closed-loop-stepper-motor-72ncm-101-98oz-in-with-electromagnetic-brake-17e1kbk05-07 — StepperOnline 17E1KBK05-07 NEMA17 closed-loop + 0.5 N m brake
[23] https://wormgearmotorsonline.com/wp-content/uploads/2023/08/NMRV030-50-63B5-14-U-MV.pdf — NMRV030 i=50 worm reducer datasheet (torque, mass table)
[24] https://my.motovario.com/uploads/pdf_static/TECHNICAL%20CATALOGUE_VSF_IEC_ATEX_EN_rev1_2017.pdf — Motovario VSF worm catalogue: mesh data, static/dynamic efficiency, irreversibility
[25] https://blog.igus.eu/self-locking-what-is-it — igus blog: single-start trapezoidal lead screws are self-locking
[26] https://www.igus.com/linear-bearings/lead-screw-units-trapezoid-spindle-technical-data — igus DryLin trapezoidal lead screw technical data (efficiency 20-48 %)
[27] https://www.cubemars.com/product/ak45-36-v3-0-kv80-robotic-actuator.html — CubeMars AK45-36 V3.0 actuator specification (backlash, back-drive torque)
