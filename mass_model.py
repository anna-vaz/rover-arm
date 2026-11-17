"""Mass model of the arm: drive-mass law, link components, two motor layouts.

Drive mass law
  Fitted to the CubeMars AK/AKH integrated actuators (motor + planetary
  gearbox + driver + encoder; catalogue table, cubemars.com, Nov 2026):
  m = c * T_rated^b. These are planetary, backdrivable units -- a first
  estimate. Step 4 replaces the law with the actual selected parts.

Layouts (where the drive masses sit)
  "A_at_joints": every drive (motor + gearbox) at its own joint.
      J3 at the elbow, J4 (forearm roll) just before the wrist, J5/J6 at the
      wrist -- the simplest build.
  "B_motors_back": motors moved toward the base, gearboxes stay at the joint
      and the transmission carries SPEED, not torque (FRoST ARES style):
      J3 motor on the upper arm next to the shoulder, belt to the elbow
      gearbox; J4 actuator at the elbow (PUMA-style forearm roll); J5/J6
      motors at the elbow end of the forearm, shafts/belts to the wrist.
      Costs: transmission parts (belts, pulleys, shafts) and compliance.

Components are given as WORLD positions at q = 0 (arm straight along +x,
shoulder at x = 0, height d1) and the link that carries them. dynamics.py
converts them to each link's DH frame.
"""
from dataclasses import dataclass, field
import numpy as np

# ---------------------------------------------------------------- catalogue
# (model, rated torque N m, mass kg) -- CubeMars spec table
CUBEMARS = [
    ("AK40-10", 1.3, 0.190), ("AK45-10", 2.5, 0.262), ("AK60-6", 3.0, 0.380),
    ("AK80-6", 6.0, 0.485), ("AK45-36", 8.0, 0.349), ("AK70-10", 8.3, 0.621),
    ("AK70-9", 8.5, 0.540), ("AK80-9", 9.0, 0.490), ("AK80-8", 10.0, 0.575),
    ("AK10-9", 18.0, 0.940), ("AK60-39", 24.0, 0.750), ("AKH70-16", 26.0, 0.879),
    ("AK80-64", 48.0, 0.850), ("AKH70-48", 74.0, 1.396),
]


def fit_drive_law(data=CUBEMARS):
    T = np.array([d[1] for d in data]); m = np.array([d[2] for d in data])
    b, logc = np.polyfit(np.log(T), np.log(m), 1)
    resid = np.log(m) - (logc + b * np.log(T))
    return np.exp(logc), b, np.exp(resid.std())     # c, b, scatter factor


C_LAW, B_LAW, SCATTER = fit_drive_law()
MOTOR_FRACTION = 0.5          # ASSUMED share of drive mass that is the motor


def drive_mass(T_rated):
    return C_LAW * max(T_rated, 0.5) ** B_LAW


# ---------------------------------------------------------------- structure
RHO_AL = 2700.0


def tube_mass_per_m(D, t, rho=RHO_AL):
    return rho * np.pi / 4 * (D**2 - (D - 2 * t) ** 2)


@dataclass
class Component:
    name: str
    link: int                 # carried by link 0..6 (0 = rover/base, fixed)
    m: float
    x: float                  # world x at q = 0 [m] (z = d1 unless given)
    z: float | None = None
    L: float = 0.0            # >0: slender tube along x of this length, centred at x
    D: float = 0.0


@dataclass
class MassModel:
    layout: str = "A_at_joints"
    a2: float = 0.39
    d4: float = 0.40
    d1: float = 0.12
    upper_tube: tuple = (0.040, 0.002)     # Al 6061 round tube D, t [m] (ASSUMED)
    fore_tube: tuple = (0.035, 0.002)
    tube_rho: float = RHO_AL               # Al 6061; 1550 for CFRP
    fitting: float = 0.12                  # each tube-end bracket [kg] (ASSUMED)
    cables: float = 0.30                   # harness + connectors [kg] (ASSUMED)
    base_bracket: float = 0.50             # turntable/bracket on link 1 (ASSUMED)
    transmission: float = 0.08             # per belt/shaft drive in layout B (ASSUMED)
    gripper: float = 0.8
    gripper_x: float = 0.08                # gripper CoM beyond the wrist centre
    payload: float = 0.0
    tcp: float = 0.18
    T_drive: np.ndarray = field(default_factory=lambda: np.array(
        [30, 60, 30, 5, 5, 3.0]))          # rated torque of each drive (iterated)
    # step 4: real parts. If given, these override the mass law.
    m_drive: np.ndarray | None = None      # total mass per joint drive [kg]
    m_motor: np.ndarray | None = None      # of which motor (+brake, pre-stage) [kg]

    def components(self):
        a2, d4, d1 = self.a2, self.d4, self.d1
        if self.m_drive is not None:
            md = list(self.m_drive)
            mm = list(self.m_motor)
            mg = [a - b for a, b in zip(md, mm)]
        else:
            md = [drive_mass(T) for T in self.T_drive]
            mm = [MOTOR_FRACTION * m for m in md]
            mg = [(1 - MOTOR_FRACTION) * m for m in md]
        mu = tube_mass_per_m(*self.upper_tube, rho=self.tube_rho) * a2
        mf = tube_mass_per_m(*self.fore_tube, rho=self.tube_rho) * d4
        C = [
            Component("J1 drive", 0, md[0], 0.0, z=d1 / 3),
            Component("base bracket", 1, self.base_bracket, 0.0, z=d1 / 2),
            Component("J2 drive", 1, md[1], 0.0),
            Component("upper tube", 2, mu, a2 / 2, L=a2, D=self.upper_tube[0]),
            Component("upper fittings", 2, 2 * self.fitting, a2 / 2),
            Component("cables upper", 2, self.cables / 2, a2 / 2),
            Component("cables fore", 3, self.cables / 2, a2 + d4 / 2),
            Component("gripper", 6, self.gripper, a2 + d4 + self.gripper_x),
            Component("payload", 6, self.payload, a2 + d4 + self.tcp),
        ]
        if self.layout == "A_at_joints":
            C += [
                Component("J3 drive", 2, md[2], a2),
                Component("fore tube", 3, mf, a2 + d4 / 2, L=d4, D=self.fore_tube[0]),
                Component("fore fittings", 3, 2 * self.fitting, a2 + d4 / 2),
                Component("J4 drive", 3, md[3], a2 + d4 - 0.10),
                Component("J5 drive", 4, md[4], a2 + d4),
                Component("J6 drive", 5, md[5], a2 + d4 + 0.04),
            ]
        elif self.layout == "B_motors_back":
            C += [
                Component("J3 motor", 2, mm[2], 0.06),
                Component("J3 gearbox", 2, mg[2], a2),
                Component("J3 belt", 2, self.transmission, a2 / 2),
                Component("J4 drive", 3, md[3], a2 + 0.06),
                Component("fore tube", 4, mf, a2 + d4 / 2, L=d4, D=self.fore_tube[0]),
                Component("fore fittings", 4, 2 * self.fitting, a2 + d4 / 2),
                Component("J5 motor", 4, mm[4], a2 + 0.10),
                Component("J6 motor", 4, mm[5], a2 + 0.10),
                Component("J5/J6 shafts", 4, 2 * self.transmission, a2 + d4 / 2),
                Component("J5 gearbox", 4, mg[4], a2 + d4),
                Component("J6 gearbox", 5, mg[5], a2 + d4 + 0.04),
            ]
        elif self.layout == "C_parallelogram":
            # complete J3 drive coaxial with J2 on link 1; a rod (4-bar
            # parallelogram) drives the forearm's ABSOLUTE angle q2 + q3.
            # Wrist motors moved back as in B.
            C += [
                Component("J3 drive (at shoulder)", 1, md[2], 0.0),
                Component("J3 parallelogram rod", 2, 2 * self.transmission, a2 / 2),
                Component("J3 crank", 3, self.transmission, a2 + 0.03),
                Component("J4 drive", 3, md[3], a2 + 0.06),
                Component("fore tube", 4, mf, a2 + d4 / 2, L=d4, D=self.fore_tube[0]),
                Component("fore fittings", 4, 2 * self.fitting, a2 + d4 / 2),
                Component("J5 motor", 4, mm[4], a2 + 0.10),
                Component("J6 motor", 4, mm[5], a2 + 0.10),
                Component("J5/J6 shafts", 4, 2 * self.transmission, a2 + d4 / 2),
                Component("J5 gearbox", 4, mg[4], a2 + d4),
                Component("J6 gearbox", 5, mg[5], a2 + d4 + 0.04),
            ]
        else:
            raise ValueError(self.layout)
        for c in C:
            if c.z is None:
                c.z = d1
        return C

    def arm_mass(self):
        """Arm hardware mass (everything except the payload)."""
        return sum(c.m for c in self.components() if c.name != "payload")
