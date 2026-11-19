"""Load cases shared by steps 3 and 4: rover-tilt gravity directions,
actuator-coordinate maps (incl. the parallelogram layout), worst-case static
search and the straight-arm hand calculation."""
import numpy as np
from scipy.optimize import minimize
from spec import ARM, ROVER, G
from kinematics import Arm
from mass_model import MassModel
from dynamics import ArmDynamics
from planning import TARGETS, best_in_cone

arm = Arm()
TILT = np.radians(ROVER.max_tilt_deg)
panel_T = TARGETS["panel (45-90 deg)"]


# actuator torques tau_act = TMAP @ tau_joint. Parallelogram (layout C): the
# elbow actuator drives the absolute forearm angle p3 = q2 + q3, so
# tau_p2 = tau_q2 - tau_q3 and tau_p3 = tau_q3; actuator speed p3' = q2' + q3'.
TMAP = {"A_at_joints": np.eye(6), "B_motors_back": np.eye(6),
        "C_parallelogram": np.eye(6) + np.diag([0, -1, 0, 0, 0], 1)}
PMAP = {k: np.linalg.inv(v).T for k, v in TMAP.items()}   # p' = PMAP q'



def gvec(alpha, phi):
    return -G * np.array([np.sin(alpha) * np.cos(phi), np.sin(alpha) * np.sin(phi),
                          np.cos(alpha)])


# =========================================================== C. static worst case
def static_worst(dyn, Tm=np.eye(6), n=5000, rng=None, dyn_push=None):
    """Max |tau_i| over: (carry) any q within limits, rover tilt <= 30 deg any
    direction, payload as set in dyn; (push) every panel pose, no payload,
    +-50 N along the tool, +-3 N m about it, tilt <= 30 deg.
    dyn_push: dynamics without payload for the push case (default: rebuilt
    from dyn.mm with payload 0 -- only possible for MassModel-based dyn)."""
    rng = rng or np.random.default_rng(3)
    lo, hi = arm.qmin.copy(), arm.qmax.copy()
    phis = np.linspace(0, 2 * np.pi, 36, endpoint=False)
    gdirs = np.array([gvec(TILT, p) for p in phis] + [gvec(0, 0)])

    def tau_all(q):                       # (n_dirs, 6) torques for all tilts
        B = np.array([dyn.rnea(q, np.zeros(6), np.zeros(6), e) for e in np.eye(3)])
        return gdirs @ B @ Tm.T

    worst = np.zeros(6); arg = [None] * 6
    samples = rng.uniform(lo, hi, (n, 6)); samples[:, 0] = 0.0
    straight = np.array([[0, q2, 0, 0, q5, 0] for q2 in np.radians(np.arange(-45, 136, 15))
                         for q5 in np.radians([-90, 0, 90])])
    for q in np.vstack([samples, straight]):
        Tq = np.abs(tau_all(q)).max(0)
        for j in range(6):
            if Tq[j] > worst[j]:
                worst[j], arg[j] = Tq[j], q.copy()
    # local refinement (Nelder-Mead over q2..q6 and the tilt azimuth)
    for j in range(6):
        def f(x):
            q = np.clip(np.r_[0, x[:5]], lo, hi)
            Bq = np.array([dyn.rnea(q, np.zeros(6), np.zeros(6), e) for e in np.eye(3)])
            return -abs((gvec(TILT, x[5]) @ Bq @ Tm.T)[j])
        x0 = np.r_[arg[j][1:], 0.0]
        best = min((minimize(f, np.r_[arg[j][1:], p], method="Nelder-Mead",
                             options=dict(xatol=1e-4, fatol=1e-6, maxiter=800))
                    for p in (0, np.pi / 2, np.pi, 3 * np.pi / 2)), key=lambda r: r.fun)
        if -best.fun > worst[j]:
            worst[j], arg[j] = -best.fun, np.clip(np.r_[0, best.x[:5]], lo, hi)
    carry = worst.copy()
    # push case: panel poses, no payload
    pay = dyn.mm.payload
    dyn_np = dyn_push if dyn_push is not None else ArmDynamics(
        arm, MassModel(**{**dyn.mm.__dict__, "payload": 0.0}), dyn.I_rotor)
    push = np.zeros(6)
    for T in panel_T[::3]:
        q = best_in_cone(arm, T, 0)[0]
        z = T[:3, 2]
        B = np.array([dyn_np.rnea(q, np.zeros(6), np.zeros(6), e) for e in np.eye(3)])
        g_part = np.abs(gdirs @ B @ Tm.T).max(0)
        J = arm.jacobian(q)
        w_part = np.abs(Tm @ J.T @ np.r_[ARM.tip_force * z, 0, 0, 0]) + \
            np.abs(Tm @ J.T @ np.r_[0, 0, 0, ARM.tip_torque * z])
        push = np.maximum(push, g_part + w_part)
    return carry, push, arg


def hand_static(mm):
    """Straight horizontal arm from the component list (independent of RNEA)."""
    C = [c for c in mm.components() if c.link >= 2]
    t2 = G * sum(c.m * c.x for c in C)
    t3 = G * sum(c.m * (c.x - mm.a2) for c in C if c.link >= 3)
    t5 = G * sum(c.m * (c.x - mm.a2 - mm.d4) for c in C if c.link >= 5)
    t1 = np.sin(TILT) * G * sum(c.m * c.x for c in mm.components() if c.link >= 1)
    if mm.layout == "C_parallelogram":      # forearm weight acts at the elbow
        t2 = G * (sum(c.m * c.x for c in C if c.link == 2)
                  + mm.a2 * sum(c.m for c in C if c.link >= 3))
    return t1, t2, t3, t5


