"""Clash-free range of the joints that the rev C lug changes touch (J2 down, J3 fold), for the current
cad_layout.py. Usage: RA_LAYOUT_TAG=name py step6d_joint_range.py"""
import numpy as np
import step5_layout_clash as C

def first_clash(j, angles, base=(0, 0, 0, 0, 0, 0)):
    for a in angles:
        q = np.radians(np.array(base, float)); q[j] = np.radians(a)
        h = C.clashes(q)
        if h:
            return a, h[:3]
    return None, []

for nm, j, rng in (("J2 down", 1, np.arange(0, -61, -1)), ("J3 fold +", 2, np.arange(0, 181, 1)),
                   ("J3 fold -", 2, np.arange(0, -181, -1))):
    a, h = first_clash(j, rng)
    print(f"{nm:10s}: first clash at {a} deg " + ", ".join(f"{p} x {q}" for p, q, _ in h) if a is not None
          else f"{nm:10s}: no clash over {rng[0]}..{rng[-1]} deg")
