"""Rigid-body dynamics of the arm.

  rnea(q, qd, qdd, g_vec, f_tip)  recursive Newton-Euler -> joint torques
  mass_matrix(q)                  M(q) built independently from CoM Jacobians
  potential(q, g_vec), kinetic(q, qd)  energies (for the power-balance check)

Link inertial parameters come from mass_model.MassModel: every component is
placed at its q = 0 world position and carried into its link's DH frame
(p_local = T_i(0)^-1 p_world). Point masses get no own inertia, tubes get
the slender-rod inertia m L^2 / 12 about their transverse axes.
Rotor inertia reflected through the gearbox (N^2 J_m) is added on the joint
axis as I_rotor (diagonal of M) -- a first estimate until step 4.
"""
import numpy as np
from kinematics import Arm
from spec import G


class ArmDynamics:
    def __init__(self, arm: Arm, mm, I_rotor=None):
        self.arm = arm
        self.mm = mm
        self.I_rotor = np.zeros(6) if I_rotor is None else np.asarray(I_rotor, float)
        T0 = arm.frames(np.zeros(6))
        self.m = np.zeros(7)
        self.c = np.zeros((7, 3))           # CoM in link frame
        self.I = np.zeros((7, 3, 3))        # inertia about CoM, link frame
        comps = mm.components()
        for i in range(1, 7):
            cs = [c for c in comps if c.link == i and c.m > 0]
            if not cs:
                continue
            M = sum(c.m for c in cs)
            pw = np.array([[c.x, 0.0, c.z] for c in cs])           # world, q = 0
            cw = (np.array([c.m for c in cs]) @ pw) / M
            Iw = np.zeros((3, 3))
            for c, p in zip(cs, pw):
                r = p - cw
                Iw += c.m * (r @ r * np.eye(3) - np.outer(r, r))   # parallel axis
                if c.L > 0:                                        # rod along x
                    Iw += c.m * np.diag([c.D**2 / 4, c.L**2 / 12, c.L**2 / 12])  # thin wall
            R, o = T0[i][:3, :3], T0[i][:3, 3]
            self.m[i], self.c[i] = M, R.T @ (cw - o)
            self.I[i] = R.T @ Iw @ R

    # ------------------------------------------------------------------ RNEA
    def rnea(self, q, qd, qdd, g_vec=(0, 0, -G), f_tip=None, n_tip=None):
        """Joint torques. g_vec: gravity in the arm base frame.
        f_tip, n_tip: force / moment the TOOL exerts on the environment
        (applied at the TCP), base frame."""
        T = self.arm.frames(q)
        z = [Ti[:3, 2] for Ti in T]
        o = [Ti[:3, 3] for Ti in T]
        w = np.zeros(3); al = np.zeros(3); a = -np.asarray(g_vec, float)
        W, AL, AC = [None] * 7, [None] * 7, [None] * 7
        for i in range(1, 7):
            zi = z[i - 1]
            w_new = w + qd[i - 1] * zi
            al = al + qdd[i - 1] * zi + np.cross(w, qd[i - 1] * zi)
            w = w_new
            r = o[i] - o[i - 1]
            a = a + np.cross(al, r) + np.cross(w, np.cross(w, r))
            rc = T[i][:3, :3] @ self.c[i]                    # o_i -> CoM
            AC[i] = a + np.cross(al, rc) + np.cross(w, np.cross(w, rc))
            W[i], AL[i] = w, al
        f = np.zeros(3) if f_tip is None else np.asarray(f_tip, float)
        n = np.zeros(3) if n_tip is None else np.asarray(n_tip, float)
        tau = np.zeros(6)
        for i in range(6, 0, -1):
            R = T[i][:3, :3]
            Ii = R @ self.I[i] @ R.T
            c_w = o[i] + R @ self.c[i]
            F = self.m[i] * AC[i]
            n = (n + np.cross(o[i] - o[i - 1], f) + np.cross(c_w - o[i - 1], F)
                 + Ii @ AL[i] + np.cross(W[i], Ii @ W[i]))
            f = f + F
            tau[i - 1] = n @ z[i - 1]
        return tau + self.I_rotor * qdd

    # ------------------------------------------- independent constructions
    def com_world(self, q):
        T = self.arm.frames(q)
        return [None] + [T[i][:3, 3] + T[i][:3, :3] @ self.c[i] for i in range(1, 7)]

    def mass_matrix(self, q):
        """M = sum m Jv^T Jv + Jw^T I Jw (+ rotor), from CoM Jacobians."""
        T = self.arm.frames(q)
        z = [Ti[:3, 2] for Ti in T]
        o = [Ti[:3, 3] for Ti in T]
        cw = self.com_world(q)
        M = np.diag(self.I_rotor).astype(float)
        for i in range(1, 7):
            Jv = np.zeros((3, 6)); Jw = np.zeros((3, 6))
            for j in range(i):
                Jv[:, j] = np.cross(z[j], cw[i] - o[j])
                Jw[:, j] = z[j]
            R = T[i][:3, :3]
            M += self.m[i] * Jv.T @ Jv + Jw.T @ (R @ self.I[i] @ R.T) @ Jw
        return M

    def potential(self, q, g_vec=(0, 0, -G)):
        return -sum(self.m[i] * np.dot(g_vec, p) for i, p in
                    enumerate(self.com_world(q)) if p is not None)

    def kinetic(self, q, qd):
        return 0.5 * qd @ self.mass_matrix(q) @ qd

    def gravity(self, q, g_vec=(0, 0, -G)):
        return self.rnea(q, np.zeros(6), np.zeros(6), g_vec)
