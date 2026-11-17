"""Task-level IK helpers shared by steps 2 and 3: target poses in the arm
frame, collision check vs the rover body / ground, feasible IK branches,
dexterity, and the approach-cone search."""
import numpy as np
from spec import ROVER, ARM
from kinematics import Arm, tool_frame, D2R
from tasks import all_targets, BUMPER_X

Q3_MARGIN = 15 * D2R          # stay this far from the straight-arm singularity
LINK_R = 0.04                 # link "radius" for the collision check [m]
DECK = ROVER.deck_height
CONE = {"ground pick": 20, "container": 20, "panel (45-90 deg)": 10, "electromagnet": 10}

# ----------------------------------------------------------- targets
# rover frame (origin on the ground) -> arm frame (origin at the base mount)
TARGETS = {}
for name, (P, Z) in all_targets().items():
    TARGETS[name] = [tool_frame(p - [0, 0, DECK], z, x_hint=(p[0], p[1], 0) if
                                np.hypot(p[0], p[1]) > 1e-6 else (1, 0, 0))
                     for p, z in zip(P, Z)]


def collides(arm, q):
    """Links (sampled) vs rover body box and the ground, in the arm frame."""
    pts = arm.points(q)
    seg = np.vstack([pts[i] + np.linspace(0, 1, 12)[:, None] * (pts[i + 1] - pts[i])
                     for i in range(1, 4)])          # shoulder->elbow->wrist->TCP
    x, y, z = seg.T
    body = ((x < BUMPER_X + LINK_R) & (x > BUMPER_X - ROVER.length) &
            (np.abs(y) < ROVER.width / 2) & (z < LINK_R))    # deck is z = 0
    ground = z < -DECK + 0.005
    return bool(np.any(body) or np.any(ground))


def feasible_solutions(arm, T):
    S = arm.ik(T)
    keep = [s for s in S if arm.within_limits(s) and abs(s[2]) >= Q3_MARGIN
            and not collides(arm, s)]
    return np.array(keep).reshape(-1, 6)


def dexterity(arm, q, L=None):
    """Inverse condition number of J with rotations scaled by a length L
    (1 = isotropic, 0 = singular)."""
    L = L or (arm.a2 + arm.d4)
    J = arm.jacobian(q)
    J[3:] *= L
    s = np.linalg.svd(J, compute_uv=False)
    return s[-1] / s[0]


def best_solution(arm, T):
    S = feasible_solutions(arm, T)
    if len(S) == 0:
        return None
    return S[np.argmax([dexterity(arm, s) for s in S])]


def best_in_cone(arm, T, max_tilt_deg, n_tilt=3, n_az=8):
    """Tilt the approach axis up to max_tilt about the TCP; keep the TCP point.
    Returns (q, dexterity, tilt_deg) of the most dexterous feasible pose."""
    best = (None, -1.0, 0.0)
    for tilt in np.linspace(0, max_tilt_deg, n_tilt):
        for az in (np.linspace(0, 2 * np.pi, n_az, endpoint=False) if tilt else [0.0]):
            x, y = T[:3, 0], T[:3, 1]
            k = np.cos(az) * x + np.sin(az) * y            # tilt axis, perp. to z
            t = np.radians(tilt)
            K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            Rk = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K   # Rodrigues
            Tt = T.copy(); Tt[:3, :3] = Rk @ T[:3, :3]
            q = best_solution(arm, Tt)
            if q is not None and (d := dexterity(arm, q)) > best[1]:
                best = (q, d, tilt)
    return best


