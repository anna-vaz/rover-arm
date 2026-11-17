"""Drivetrain catalogue (real parts, cited in docs/04) and per-joint evaluation.

Every number tagged [n] comes from the source list in docs/04_drivetrain.md;
ASSUMED values are engineering estimates to replace with quotes/tests.
"""
from dataclasses import dataclass
import numpy as np

ARCMIN = np.pi / (180 * 60)


@dataclass(frozen=True)
class Motor:
    name: str
    T_hold: float        # holding torque [N m]
    brake: float         # power-off brake torque [N m] (0 = none)
    mass: float          # [kg]
    src: str


# closed-loop steppers with power-off brakes (StepperOnline)
NEMA17_BRK = Motor("NEMA17 CL + brake 17E1KBK05-07", 0.72, 0.50, 0.50, "[22]")
NEMA23_BRK = Motor("NEMA23 CL + brake 23HS30-5004D-E1000-B280", 2.00, 2.80, 1.61, "[21]")
MOTORS = [NEMA17_BRK, NEMA23_BRK]
STEPPER_DERATE = 0.6       # ASSUMED usable torque at <= 1000 rpm / holding torque
STEPPER_MAX_RPM = 1000.0   # ASSUMED usable speed of a closed-loop stepper
PRESTAGE = {1: (0.0, 1.0), 2: (0.12, 0.95)}   # belt pre-stage: mass kg, efficiency (ASSUMED)


@dataclass(frozen=True)
class Gear:
    family: str          # HD, PL, WG, CY, AK, LS
    name: str
    N: float             # reduction ratio
    T_cont: float        # continuous/rated output torque [N m]
    T_peak: float        # repeated-peak output torque [N m]
    mass: float          # gear (or integrated unit) mass [kg]
    lost_motion: float   # backlash / lost motion [rad]
    eta: float           # forward efficiency
    self_locking: bool
    housing: float       # extra housing + output bearing allowance [kg] (ASSUMED)
    integrated_motor: bool = False
    backdrive_T: float = 0.0     # output torque that back-drives an unpowered unit
    range_deg: float = 360.0     # achievable joint range
    src: str = ""


GEARS = [
    # Harmonic Drive cup-type component sets (zero backlash; accuracy 1.5 arcmin)
    Gear("HD", "Harmonic CSF-20-100-2A-GR", 100, 40, 82, 0.28, 1.5 * ARCMIN, 0.70,
         False, 0.25, src="[17][18][16]"),
    Gear("HD", "Harmonic CSF-25-100-2A-GR", 100, 67, 108, 0.42, 1.5 * ARCMIN, 0.70,
         False, 0.30, src="[19][16]"),   # peak: limit for AVERAGE torque used (conservative)
    # integrated NEMA23 closed-loop + brake + 50:1 planetary (whole unit)
    Gear("PL", "StepperOnline 23E1KBK20-12-HG50 (motor+brake+planetary)", 50, 20, 40, 2.08,
         1.6 * np.pi / 180, 0.75, False, 0.10, integrated_motor=True, src="[20]"),
    # worm reducer, aluminium NMRV030 i = 50 (+ NEMA17); statically irreversible
    Gear("WG", "NMRV030 i=50 worm + NEMA17", 50, 22, 22, 1.2, 30 * ARCMIN, 0.56,
         True, 0.10, src="[23][24]"),
    # custom cycloidal (machined 7075, Scorpio-style). Mass, rating and lost
    # motion are ASSUMED design targets, not catalogue data.
    Gear("CY", "custom cycloidal 40:1 (7075) - big joints", 40, 60, 90, 0.55, 6 * ARCMIN,
         0.85, False, 0.20, src="[6] + ASSUMED"),
    Gear("CY", "custom cycloidal 25:1 (7075) - wrist", 25, 10, 20, 0.20, 6 * ARCMIN,
         0.85, False, 0.05, src="[6] (<200 g) + ASSUMED"),
    # integrated BLDC + planetary actuators (back-drivable, no brake)
    Gear("AK", "CubeMars AK45-36 (integrated)", 36, 8, 24, 0.349, 12 * ARCMIN, 0.80,
         False, 0.05, integrated_motor=True, backdrive_T=0.8, src="[27][15]"),
    Gear("AK", "CubeMars AK80-64 (integrated)", 64, 48, 120, 0.85, 12 * ARCMIN, 0.80,
         False, 0.08, integrated_motor=True, backdrive_T=None, src="[15]"),
    # trapezoidal lead-screw actuator across the joint (Tr12x3 + NEMA17)
    Gear("LS", "Tr12x3 lead-screw actuator + NEMA17", 1, 60, 90, 0.80, 0.0, 0.40,
         True, 0.10, range_deg=85.0, src="[25][26]"),
]


def lead_screw_self_locking(d2=0.0105, lead=0.003, mu=0.10, flank_deg=15.0):
    """Power-screw self-locking: lead angle < effective friction angle."""
    lam = np.arctan(lead / (np.pi * d2))
    phi = np.arctan(mu / np.cos(np.radians(flank_deg)))
    eta = np.tan(lam) / np.tan(lam + phi)
    return np.degrees(lam), np.degrees(phi), eta


def linear_actuator_range(stroke_ratio=1.8, theta_max_deg=150.0):
    """Joint range of a linear actuator pinned at equal distances a = b from
    the joint: L = 2 a sin(theta/2). For a given extended/retracted length
    ratio the range is theta_max - theta_min."""
    s_max = np.sin(np.radians(theta_max_deg) / 2)
    th_min = 2 * np.degrees(np.arcsin(s_max / stroke_ratio))
    return theta_max_deg - th_min, th_min


def evaluate(gear, S, P, rpm_out, range_deg=360.0, sf=1.5, hold_sf=1.2):
    """Check one gear family for a joint with worst static S, peak P [N m],
    max output speed rpm_out and required joint range. Returns the lightest
    feasible motor / pre-stage combination as a dict ('fails' lists every
    violated check; empty = feasible)."""
    fails = []
    if range_deg > gear.range_deg:
        fails.append(f"range {range_deg:.0f} > {gear.range_deg:.0f} deg")
    if S > gear.T_cont:
        fails.append(f"static {S:.1f} > cont {gear.T_cont}")
    if sf * P > gear.T_peak:
        fails.append(f"1.5 x peak {sf*P:.1f} > peak {gear.T_peak}")
    if gear.integrated_motor:
        if gear.family == "PL":     # NEMA23 1.2 N m motor + 2.0 N m brake inside [20]
            hold = 2.0 * gear.N >= hold_sf * S
            if P > STEPPER_DERATE * 1.2 * gear.N * gear.eta:
                fails.append("motor torque")
            if rpm_out * gear.N > STEPPER_MAX_RPM:
                fails.append("motor speed")
        else:
            hold = gear.backdrive_T is not None and gear.backdrive_T >= S
        return dict(gear=gear, motor=None, k=1, mass=gear.mass + gear.housing,
                    m_motor=0.0, hold=hold, fails=fails, T_motor_need=None)  # unit sits at the joint
    best = None
    for motor in MOTORS:
        for k, (m_pre, eta_pre) in PRESTAGE.items():
            n_in = rpm_out * gear.N * k
            T_need = P / (gear.N * k * gear.eta * eta_pre)
            ok_T = T_need <= STEPPER_DERATE * motor.T_hold
            ok_n = n_in <= STEPPER_MAX_RPM
            hold = gear.self_locking or motor.brake * gear.N * k >= hold_sf * S
            if ok_T and ok_n and hold:
                m = gear.mass + gear.housing + motor.mass + m_pre
                if best is None or m < best["mass"]:
                    best = dict(gear=gear, motor=motor, k=k, mass=m,
                                m_motor=motor.mass + m_pre, hold=True,
                                fails=list(fails), T_motor_need=T_need, n_in=n_in)
    if best is None:
        return dict(gear=gear, motor=None, k=None, mass=np.nan, m_motor=np.nan,
                    hold=gear.self_locking, fails=fails + ["no motor/pre-stage fits"])
    return best
