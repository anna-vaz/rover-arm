"""Design requirements for the rover arm -- the single source of truth.

Every later step (kinematics, torques, drivetrain, CAD, FEA) imports its
numbers from here, so a requirement changes in exactly one place.

Each value is tagged with where it comes from:
  RULE    -- ERC 2026 rulebook / appendices (see docs/01_requirements.md)
  REF     -- reference student/flight arms (cited in the doc)
  DERIVED -- computed in step1_requirements.py from RULE/REF values
  ASSUMED -- engineering assumption; to be confirmed with Beyond Robotics
Units: SI (m, kg, s, N, N m, rad) unless the name says otherwise.
"""
from dataclasses import dataclass, field
import numpy as np

G = 9.81  # m/s^2 (the Mars Yard is on Earth)


# --------------------------------------------------------------------------
# Host rover: Talos 2.x (Beyond Robotics)
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Rover:
    length: float = 1.2           # REF  Talos 2 envelope 1.2 x 1.0 x 0.8 m
    width: float = 1.0            # REF
    height: float = 0.8           # REF
    mass_total: float = 55.0      # REF  "about 55 kg" incl. old arm
    deck_height: float = 0.45     # ASSUMED top of chassis above ground
    base_setback: float = 0.15    # ASSUMED arm base axis behind front bumper
    wheel_radius: float = 0.15    # ASSUMED (front wheel sets the stand-off)
    max_tilt_deg: float = 30.0    # REF  Scorpio sizes J1 for 30 deg rover tilt
    old_arm_mass: float = 4.0     # ASSUMED mass of the Talos 2.x 3D-printed arm


# --------------------------------------------------------------------------
# Task objects (what the gripper must hold or touch)
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Objects:
    # Probing task probe, aluminium (RULE Fig. 16): cone 40 + shaft dia 20
    # + head dia 30 x 50, overall 200 mm
    probe_len: float = 0.200
    probe_cone_len: float = 0.040
    probe_shaft_d: float = 0.020
    probe_head_d: float = 0.030
    probe_head_len: float = 0.050
    rho_al: float = 2700.0
    # Surface sampling rock: largest dimension > 150 mm, mass > 100 g (RULE)
    rock_axes: tuple = (0.150, 0.100, 0.080)   # ASSUMED ellipsoid axes
    rho_rock: float = 2700.0                   # ASSUMED basalt/granite-like
    # Astro-Bio liquid sample <= 100 ml (RULE); cup dia 60 x 75 half-buried
    liquid_ml: float = 100.0
    cup_d: float = 0.060
    cup_h: float = 0.075
    # Maintenance "heavy metal bar" / plate for the electromagnet: mass not
    # published -> ASSUMED upper bound
    plate_mass: float = 1.5


# --------------------------------------------------------------------------
# Maintenance panel (RULE: 330 x 450 mm flat panel on an angled lander side)
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Panel:
    width: float = 0.330
    height: float = 0.450
    bottom_z: float = 0.10       # ASSUMED panel lower edge above ground
    tilt_deg: float = 60.0       # ASSUMED face angle from horizontal (render)
    tilt_range_deg: tuple = (45.0, 90.0)   # design must cover this range
    standoff: float = 0.25       # ASSUMED bumper-to-panel-bottom gap
    # the electromagnet sits on the vertical side face (briefing renders)
    magnet_z: tuple = (0.20, 0.50)         # ASSUMED height band


# --------------------------------------------------------------------------
# Arm-level requirements (the numbers later steps verify against)
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class ArmReq:
    dof: int = 6
    payload: float = 2.0             # DERIVED: rock ~1.7 kg -> 2.0 kg design
    tool_len: float = 0.18           # ASSUMED wrist centre -> fingertip
    gripper_mass: float = 0.8        # ASSUMED end effector incl. motor
    gripper_stroke: float = 0.12     # ASSUMED opening (rock minor axes)
    mass_target: float = 8.0         # DERIVED arm incl. gripper, goal
    mass_max: float = 9.0            # DERIVED rover stays at 60 kg (full pts)
    tip_force: float = 50.0          # ASSUMED push along tool axis (switch/plug)
    tip_torque: float = 3.0          # ASSUMED about tool axis (rotary isolators)
    deflection_max: float = 0.003    # REF-like (Scorpio < 3 mm full load)
    repeatability: float = 0.002     # ASSUMED (plug insertion)
    v_joint_big_dps: float = 30.0    # DERIVED J1-J3 min speed, deg/s (5 rpm)
    v_joint_wrist_dps: float = 60.0  # DERIVED J4-J6
    hold_without_power: bool = True  # REF Scorpio; safety on e-stop
    j1_range_deg: float = 360.0      # DERIVED: container behind, panel ahead
    temp_range_c: tuple = (0.0, 30.0)  # RULE REQ-ENV-010
    torque_safety_factor: float = 1.5  # ASSUMED on worst-case static+dynamic
    structural_sf: float = 2.0         # ASSUMED on yield (Scorpio used 3)


ROVER = Rover()
OBJ = Objects()
PANEL = Panel()
ARM = ArmReq()


# --------------------------------------------------------------------------
# ERC mass scoring (RULE, Appendix 2 O/ADP-010 and O/ADP-030), per ride
# --------------------------------------------------------------------------
MASS_LIMIT = 75.0       # kg, REQ-GEN-040
MASS_PTS_MAX = 30.0     # per ride, 6 rover rides -> 180
MASS_PEN_MAX = -50.0    # per ride, 6 rides -> -300


def mass_points(m):
    """Points per rover ride vs mass, Appendix 2 O/ADP-010/030.

    '15 pts + 1 pt/kg' below 75 kg, capped at 30 per ride (our reading:
    1 pt for every kg under the limit, so the cap is reached at 60 kg);
    above 75 kg: -2 pts/kg, floored at -50 per ride.
    """
    m = np.asarray(m, dtype=float)
    below = np.minimum(15.0 + (MASS_LIMIT - m), MASS_PTS_MAX)
    above = np.maximum(-2.0 * (m - MASS_LIMIT), MASS_PEN_MAX)
    return np.where(m <= MASS_LIMIT, below, above)
