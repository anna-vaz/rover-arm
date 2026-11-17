"""Final design choices (single place) used by the CAD targets, the step-5
sizing and the step-6 verification. Earlier steps keep their own defaults so
their logged outputs stay reproducible.

- DRIVES: step-4 selection, layout A (masses = gear + housing/bearing
  allowance + motor with brake + belt pre-stage), see docs/04_drivetrain.md.
- TUBES: chosen in step5_sizing.py (TCP sag budget, R-11).
"""
import numpy as np
from drivetrain import NEMA17_BRK

DRIVES = {
    "J1": dict(gear="Harmonic CSF-20-100-2A-GR", motor=NEMA17_BRK.name, prestage=1, m=1.03),
    "J2": dict(gear="Harmonic CSF-25-100-2A-GR", motor=NEMA17_BRK.name, prestage=2, m=1.34),
    "J3": dict(gear="Harmonic CSF-20-100-2A-GR", motor=NEMA17_BRK.name, prestage=2, m=1.15),
    "J4": dict(gear="custom cycloidal 25:1 (7075) - wrist", motor=NEMA17_BRK.name, prestage=1, m=0.75),
    "J5": dict(gear="custom cycloidal 25:1 (7075) - wrist", motor=NEMA17_BRK.name, prestage=1, m=0.75),
    "J6": dict(gear="CubeMars AK45-36 (integrated)", motor="", prestage=1, m=0.399),
}
M_DRIVE = np.array([v["m"] for v in DRIVES.values()])

# Torsional stiffness of the joint gears, piecewise-linear catalogue curve:
# (T1 [N m], K1, T2, K2, K3 [N m/rad]).  Harmonic Drive catalogue [28][29];
# cycloid: ASSUMED (no catalogue part) -- to be measured on the prototype.
GEAR_STIFFNESS = {
    "CSF-20-100": (7.0, 1.6e4, 25.0, 2.5e4, 2.9e4),
    "CSF-25-100": (14.0, 3.1e4, 48.0, 5.0e4, 5.7e4),
    "cycloid-25": (2.0, 0.6e4, 6.0, 1.0e4, 1.2e4),
}
JOINT_GEAR = {"J2": "CSF-25-100", "J3": "CSF-20-100", "J5": "cycloid-25"}

# Tubes (D, t) [m] -- set by step5_sizing.py; the step-3/4 value was 40x2 / 35x2.
TUBES = dict(upper=(0.070, 0.002), fore=(0.060, 0.002), mat="Al")


def gear_twist(T, key):
    """Wind-up angle [rad] of a strain-wave/cycloid gear at output torque T."""
    T1, K1, T2, K2, K3 = GEAR_STIFFNESS[key]
    T = abs(T)
    if T <= T1:
        return T / K1
    if T <= T2:
        return T1 / K1 + (T - T1) / K2
    return T1 / K1 + (T2 - T1) / K2 + (T - T2) / K3
