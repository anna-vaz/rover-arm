"""Task target poses (rover frame: origin on the ground under the arm base,
x forward, y left, z up). Shared by step 1 (reach) and step 2 (IK checks).

Each target = TCP position p and tool approach axis z_tool (direction the
fingers point). Roll about z_tool is free (J6 is continuous), so it is not
part of the requirement.
"""
import numpy as np
from spec import ROVER, PANEL

BUMPER_X = ROVER.base_setback


def ground_pick():
    """Probe / rock / Astro-Bio cup in front of the bumper, top-down grasp."""
    xs = np.linspace(BUMPER_X + 0.10, BUMPER_X + 0.40, 7)
    ys = np.linspace(-0.30, 0.30, 7)
    p = np.array([[x, y, 0.03] for x in xs for y in ys])
    return p, np.tile([0.0, 0.0, -1.0], (len(p), 1))


def container():
    """Onboard probe/sample container on the deck behind the base."""
    p = np.array([[-0.35, y, ROVER.deck_height + 0.15] for y in (-0.15, 0.0, 0.15)])
    return p, np.tile([0.0, 0.0, -1.0], (len(p), 1))


def panel(tilt_deg, n_s=10, n_y=7):
    """Points on the maintenance panel face; tool pushes into the face."""
    th = np.radians(tilt_deg)
    x0 = BUMPER_X + PANEL.standoff
    s = np.linspace(0, PANEL.height, n_s)
    y = np.linspace(-PANEL.width / 2, PANEL.width / 2, n_y)
    p = np.array([[x0 + si * np.cos(th), yi, PANEL.bottom_z + si * np.sin(th)]
                  for si in s for yi in y])
    n_out = np.array([-np.sin(th), 0.0, np.cos(th)])     # face normal, to rover
    return p, np.tile(-n_out, (len(p), 1))


def panel_all(n_tilt=7):
    P, Z = zip(*(panel(t) for t in np.linspace(*PANEL.tilt_range_deg, n_tilt)))
    return np.vstack(P), np.vstack(Z)


def electromagnet():
    """Plate placed on the magnet on the left side face (normal +y)."""
    y_face = PANEL.width / 2 + 0.05
    p = np.array([[BUMPER_X + PANEL.standoff + 0.10, y_face, z]
                  for z in np.linspace(*PANEL.magnet_z, 5)])
    return p, np.tile([0.0, -1.0, 0.0], (len(p), 1))


def all_targets():
    return {"ground pick": ground_pick(), "container": container(),
            "panel (45-90 deg)": panel_all(), "electromagnet": electromagnet()}
