# Step 1 — Requirements

The arm has to do the ERC tasks on the rover Beyond Robotics already has (Talos 2.x). This step fixes the numbers that every later step is checked against. Each number is tagged as **RULE** (ERC documents), **REF** (published rover arms), **DERIVED** (calculated in `step1_requirements.py`) or **ASSUMED** (my estimate, to confirm with the team). All numbers live in `spec.py`, so each one is defined in a single place.

## 1.1 Which rules

The newest published rulebook is ERC 2026 Rules Rev.3, with its appendices (Requirements Rev.2, Scoring Rev.1) and the Briefing for Teams.[1][2][3] The 2026 file repository is linked from the ERC Competitor Zone. Registration for the 2026 edition ran from 20 February to 15 March 2026.[5] The ERC 2027 rules are not out yet. When they are published, re-run this step: only `spec.py` and this page should need changes.

## 1.2 Host rover

Talos 2 has four wheels, a composite bogie suspension and an aluminium-frame chassis. It carries a 6-axis 3D-printed robotic arm and a detachable drill. It weighs about 55 kg and measures about 1.2 x 1 x 0.8 m.[12] Beyond Robotics finished 13th at ERC 2025 with 1399.5 points.[13] The 2026 entry was Talos 2.2.[14]

## 1.3 What the arm has to do

| Task (max points) | Arm operations | Rule details that drive the design |
|---|---|---|
| Maintenance (300) | Set the main switch first, then 4 lever switches, 3 of 5 rotary switches, insert a plug into one of two IEC320 C14 sockets, turn 2 rotary power switches, place the plate on the electromagnet.[1] | Flat panel 330 mm wide x 450 mm tall on an angled side of a lander module. Industrial-grade lever and rotary switches, actuated one at a time. Some elements can be damaged by excess force or torque. 30 min limit.[1] ArUco markers are 50 x 50 mm.[4] |
| Probing (200) | Find 3 probes, pick each one up and put it in an onboard container.[1] | Probes are aluminium, 200 mm long, Ø20 shaft and Ø30 x 50 head (Fig. 16).[1] Full points only if the task is finished in under 7:30 min.[1] |
| Surface sampling (200) | Pick up a regolith sample and a rock sample and put them in onboard containers.[1] | Rock goal: largest dimension >150 mm, mass >100 g. Special tools, e.g. a gripper on the robotic arm, must be used.[1] |
| Deep sampling (200) | Core from at least 30 cm depth.[1] | The rules give "a drilling mechanism assembled on the robotic arm" as an example.[1] Talos already has a detachable drill, so the drill stays out of the arm's load cases (ASSUMED, confirm). |
| Astro-Bio (300) | pH measurement in Ø60 x 75 mm cups that are half-buried, plus a liquid sample of no more than 100 ml.[1] | The rover needs a manipulator or other tools for this task.[2] |

The Maintenance scoring rewards autonomy for every element: 4 points for detection, 6 for automatic approach and 8 for automatic grasping or operating.[3] In practice this means the arm needs repeatable positioning and an IK solver good enough for autonomous approaches. Payload is not what the scoring rewards here.

Rover mass is scored on every ride. The rule reads "15pts + 1pt/kg" up to 75 kg, capped at 30 points per ride, and −2 points per kg above 75 kg.[3] The 75 kg limit applies to each task separately. Elements that are not mounted during a task do not count.[2] Configuration changes between tasks are allowed.[1] So the arm can stay off the rover for the Traverse and Exploration rides.

## 1.4 Reference arms

| Arm | DOF | Reach | Mass | Payload | Drivetrain |
|---|---|---|---|---|---|
| Scorpio Infinity (Wrocław)[6] | 6 | 1200 mm working range | < 13 kg | 5 kg; holds arm plus payload with power off | Harmonic drives J1–J4 with a 3D-printed planetary pre-stage, custom 7075 cycloidal drives on the wrist (< 200 g each), frameless BLDC motors, carbon tubes |
| FRoST ARES (Frankfurt, ERC)[7] | 6 | 73 cm | 16 kg | 10 kg tested (43.78 kg calculated) | Stepper motors; planetary gearbox J1, harmonic units J2–J5; motors placed in the previous link with AT5 belts carrying speed, not torque |
| ARES 7 (URC)[8] | 5 | 1170 mm | 14 kg | 5 kg mission objects | Custom 1:38 cycloid reducer on J1; ball-screw lateral axis |
| Sooner Rover Team (URC)[9] | — | — | 13.97 kg | > 5 kg lifted | Chain-driven wrist, slip ring, Acme-screw claw |
| BRACU Mongol Tori (URC)[10] | 6 | — | — | 5 kg | 3 linear actuators + 3 DC motors |
| Perseverance (flight)[11] | 5 | 2.1 m | — | Instrument turret | Rotary actuators: shoulder azimuth, shoulder elevation, elbow, wrist, turret |

Scorpio's published joint torques are a ready-made independent check for step 3: J1 64.3 N·m (30° tilt, 5 kg at full extension), shoulder 106.9 N·m, elbow 53.6 N·m, wrist pitch 17.3 N·m, wrist 20 N·m and 10 N·m.[6] Both Scorpio and FRoST used harmonic drives in the main joints and pushed motor mass toward the base, Scorpio with lighter cycloidal wrist drives and FRoST by belts from motors in the previous link.[6][7] Step 4 tests that pattern rather than assuming it.

## 1.5 Requirements

| ID | Requirement | Value | Type | Verified in |
|---|---|---|---|---|
| R-01 | Degrees of freedom | 6 (position + full tool orientation for the panel) | RULE-driven | 2 |
| R-02 | Reach, base mount → wrist centre | ≥ 0.75 m (farthest target 0.684 m + 10 %) | DERIVED | 2 |
| R-03 | Fold close to the base (no hole in the reach) | wrist centre ≤ 0.22 m from mount | DERIVED | 2 |
| R-04 | J1 range | 360° (container behind, panel ahead) | DERIVED | 2 |
| R-05 | Design payload at the tool | 2.0 kg (rock 1.70 kg) + 0.8 kg gripper | DERIVED / ASSUMED | 3 |
| R-06 | Static load case | Full horizontal reach + rover tilted 30° | REF (Scorpio) | 3 |
| R-07 | Tool force / torque | 50 N push along the tool, 3 N·m about the tool axis | ASSUMED (measure on the team's panel) | 3, 4 |
| R-08 | Joint speed | J1–J3 ≥ 30 °/s (5 rpm), J4–J6 ≥ 60 °/s | DERIVED (Probing < 7:30) | 3, 4 |
| R-09 | Holds pose with power off (e-stop) | Self-locking or brake on J2, J3 | REF (Scorpio) | 4 |
| R-10 | Arm mass incl. gripper | target 8.0 kg, max 9.0 kg | DERIVED (mass score) | 3, 5 |
| R-11 | Tip deflection at full load | ≤ 3 mm | REF (Scorpio < 3 mm) | 6 (FEA) |
| R-12 | Repeatability | ≤ 2 mm (plug insertion) | ASSUMED | 4 (backlash budget) |
| R-13 | Gripper stroke | ≥ 120 mm (rock minor axes) | ASSUMED | 5 |
| R-14 | Environment | 0–30 °C, moderate rain, dust and mud | RULE | 4, 5 |
| R-15 | Torque margin on motors/gearboxes | ≥ 1.5 on worst-case static + dynamic | ASSUMED | 4 |
| R-16 | Structural factor of safety (yield) | ≥ 2 | ASSUMED (Scorpio used 3) | 6 |

The operating temperature requirement is 0 °C to +30 °C, and the rover must cope with moderate rain, dust and mud.[2]

## 1.6 Derived numbers (output of `step1_requirements.py`)

- **Probe:** 74.09 cm³ analytically, 74.09 cm³ by integrating the revolved profile (relative difference 1e-6). Solid aluminium gives 0.200 kg, an upper bound.
- **Rock:** a 150 x 100 x 80 mm ellipsoid has a volume of 628.3 cm³ (Monte Carlo 628.9). At 2700 kg/m³ that is **1.70 kg**, the heaviest object. Design payload is 2.0 kg (x1.18). With the 0.8 kg gripper, 2.8 kg hangs at the tool.
- **Reach:**

  | Target | Wrist centre distance from mount |
  |---|---|
  | Ground pick | 0.347–0.671 m |
  | Container | 0.481–0.504 m |
  | Panel, 45–90° | 0.220–0.621 m |
  | Electromagnet side face | 0.638–0.684 m |

  Requirement: 0.753 m to the wrist centre, 0.933 m to the fingertip. Hand checks: ground corner √(0.55² + 0.30² + 0.24²) = 0.671 m, and 45° panel top corner √(0.591² + 0.165² + 0.095²) = 0.621 m. Both match the script.
- **Mass:** the score function reproduces the sheet totals (6 x 30 = 180, 6 x −50 = −300). Talos is 55 kg with an old arm assumed at 4 kg. A new arm of up to 9.0 kg keeps the rover at 60 kg, which still gets full mass points. Each kg above that costs 4 points out of 3000. Mass matters, but much less than Maintenance and Probing performance.
- **Speed:** a 180° J1 swing at 30 °/s and 60 °/s² takes 6.5 s, so a pick-and-stow cycle takes about 31 s. Three probes take 1.6 min of the 7.5 min budget.
- **Context:** this arm's payload moment is 2.8 kg x 0.93 m = 2.6 kg·m, against 6–8 kg·m for the reference arms. A 13–16 kg reference mass would be oversized here, so 8 kg is a reasonable target.

![task geometry](../figures/step1_task_geometry.png)
![mass budget](../figures/step1_mass_budget.png)

## 1.7 Assumptions to confirm with Beyond Robotics

1. Deck height (0.45 m) and arm base position (0.15 m behind the bumper) on Talos 2.2.
2. Mass of the current arm (4 kg assumed). This sets the 9 kg ceiling.
3. Panel tilt, panel bottom height and electromagnet height. The rules give only the 330 x 450 mm face; the reach covers tilts from 45° to 90°.
4. Plate ("heavy metal bar") mass, assumed ≤ 1.5 kg.
5. Switch, rotary isolator and C14 plug forces and torques (assumed 50 N, 3 N·m). Measure them on the team's replica panel with a luggage scale and a torque screwdriver.
6. Whether the drill stays a separate module (assumed: not carried by the arm).
7. Gripper size and mass (0.18 m, 0.8 kg). These will be refined in step 5.

## Sources

[1] https://drive.google.com/file/d/1eMiUwws_7kugarypcZ06cwV4LhNhMauv/view — ERC 2026 Rules Rev.3 (European Space Foundation)
[2] https://drive.google.com/file/d/1PC2andjDXJsgY63Lg097vQm0EtrKtiP1/view — ERC 2026 Appendix 3 - Requirements Rev.2 (xlsx)
[3] https://drive.google.com/file/d/1ZR_4PvOT1TA42_sSeRCbLKv4RN_JHHl2/view — ERC 2026 Appendix 2 - Scoring Rev.1 (xlsx)
[4] https://drive.google.com/file/d/1dKAIf6chHKnzPJQPEsq9HdwYAo9vYzp1/view — ERC 2026 Briefing for Teams
[5] https://roverchallenge.eu/competitor-zone — ERC Competitor Zone (registration dates, 2026 file repository)
[6] https://doi.org/10.12913/22998624/207983 — Piechota et al. 2025, Precision in DIY lightweight manipulator (Scorpio Infinity), Adv. Sci. Technol. Res. J. 19(9)
[7] https://ieeexplore.ieee.org/document/9661538 — FRoST, Development of a 6 DOF manipulator for a mobile robot (ARES), ICAMechS 2021
[8] https://robogaku.jp/content/files/award/2025/2K2-07.pdf — Development of a Multifunctional Rover System ... (ARES 7, URC), RSJ 2024
[9] https://www.ou.edu/content/dam/coe/ame/ame/capstone-posters/posters/2023/P6.pdf — Sooner Rover Team Robotic Arm capstone poster 2023
[10] https://arxiv.org/pdf/2111.02004 — BRACU Mongol Tori: Next Generation Mars Exploration Rover (arXiv 2111.02004)
[11] https://science.nasa.gov/mission/mars-2020-perseverance/rover-components — NASA, Perseverance Rover Components
[12] https://doi.org/10.52202/078379-0038 — Talos: Developing the First Greek Rover for the ERC (IAC 2024)
[13] https://roverchallenge.eu/erc2025-on-site-scoreboard-results — ERC2025 on-site scoreboard results
[14] https://roverchallenge.eu/team/beyond-robotics-gr-2026 — ERC team page: Beyond Robotics (GR) (2026), rover Talos 2.2
