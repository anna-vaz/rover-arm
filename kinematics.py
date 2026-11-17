"""6-DOF arm kinematics: DH model, forward kinematics, Jacobian, inverse kinematics.

Layout ("anthropomorphic arm + spherical wrist", like PUMA / most rover arms)
  J1 base yaw      (vertical axis)
  J2 shoulder pitch
  J3 elbow pitch
  J4 forearm roll   \
  J5 wrist pitch     > axes 4, 5, 6 cross in ONE point = wrist centre
  J6 tool roll      /
Because the wrist axes cross, the position of the wrist centre depends only on
q1..q3 and the tool orientation only adds q4..q6 (Pieper). That gives a
closed-form IK -- important for autonomous approaches on the panel.

Standard DH (Spong convention):  A_i = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i)
   i   a     alpha    d     theta
   1   0     +90      d1    q1
   2   a2     0       0     q2
   3   0     +90      0     q3 + 90 deg   (offset: q = 0 is the straight arm)
   4   0     -90      d4    q4
   5   0     +90      0     q5
   6   0      0       d6    q6
Joint zero: arm straight and horizontal, pointing forward (+x).
q2 > 0 lifts the upper arm, q3 > 0 bends the forearm further up.
Frame 0 sits at the arm's base mount; x forward, y left, z up (rover frame
shifted up by the deck height).
"""
from dataclasses import dataclass, field
import numpy as np

D2R = np.pi / 180


@dataclass
class Arm:
    d1: float = 0.12      # base mount -> shoulder axis (ASSUMED: room for J1/J2 drives)
    a2: float = 0.39      # shoulder -> elbow      (DERIVED in step 2 sweep)
    d4: float = 0.40      # elbow -> wrist centre  (DERIVED in step 2 sweep)
    d6: float = 0.18      # wrist centre -> TCP    (= spec ARM.tool_len)
    # joint limits [deg] (ASSUMED hardware: cable routing, hard stops)
    qmin: np.ndarray = field(default_factory=lambda: np.array(
        [-180, -45, -160, -180, -120, -360.0]) * D2R)
    qmax: np.ndarray = field(default_factory=lambda: np.array(
        [180, 135, 160, 180, 120, 360.0]) * D2R)

    # ------------------------------------------------------------ DH table
    def dh(self, q):
        """Rows (a, alpha, d, theta) for joint vector q."""
        q = np.asarray(q, float)
        return np.array([
            [0.0,     np.pi / 2, self.d1, q[0]],
            [self.a2, 0.0,       0.0,     q[1]],
            [0.0,     np.pi / 2, 0.0,     q[2] + np.pi / 2],
            [0.0,    -np.pi / 2, self.d4, q[3]],
            [0.0,     np.pi / 2, 0.0,     q[4]],
            [0.0,     0.0,       self.d6, q[5]],
        ])

    # ----------------------------------------------------------- forward
    def frames(self, q):
        """List of 7 homogeneous transforms T_0^i, i = 0..6."""
        T = [np.eye(4)]
        for a, al, d, th in self.dh(q):
            ct, st, ca, sa = np.cos(th), np.sin(th), np.cos(al), np.sin(al)
            A = np.array([[ct, -st * ca, st * sa, a * ct],
                          [st, ct * ca, -ct * sa, a * st],
                          [0, sa, ca, d],
                          [0, 0, 0, 1]])
            T.append(T[-1] @ A)
        return T

    def fk(self, q):
        return self.frames(q)[-1]

    def jacobian(self, q):
        """Geometric Jacobian at the TCP, rows [v; w] in frame 0."""
        T = self.frames(q)
        p = T[-1][:3, 3]
        J = np.zeros((6, 6))
        for i in range(6):
            z, o = T[i][:3, 2], T[i][:3, 3]
            J[:3, i] = np.cross(z, p - o)
            J[3:, i] = z
        return J

    # ----------------------------------------------------------- inverse
    def ik(self, T_goal):
        """All closed-form solutions (up to 8), wrapped to [-pi, pi].

        Returns an (n, 6) array; limits are NOT applied here (see
        within_limits) so the caller can see why a pose is unreachable.
        """
        R, p = T_goal[:3, :3], T_goal[:3, 3]
        pc = p - self.d6 * R[:, 2]                      # wrist centre
        xc, yc, h = pc[0], pc[1], pc[2] - self.d1
        sols = []
        r_xy = np.hypot(xc, yc)
        for q1, rho in ((np.arctan2(yc, xc), r_xy),             # facing it
                        (np.arctan2(yc, xc) + np.pi, -r_xy)):   # reaching back
            c3 = (rho**2 + h**2 - self.a2**2 - self.d4**2) / (2 * self.a2 * self.d4)
            if abs(c3) > 1 + 1e-12:
                continue
            c3 = np.clip(c3, -1, 1)
            for s3 in (np.sqrt(1 - c3**2), -np.sqrt(1 - c3**2)):  # elbow up/down
                q3 = np.arctan2(s3, c3)
                q2 = np.arctan2(h, rho) - np.arctan2(self.d4 * s3, self.a2 + self.d4 * c3)
                q123 = np.array([q1, q2, q3, 0, 0, 0])
                R03 = self.frames(q123)[3][:3, :3]
                W = R03.T @ R                                  # = R_3^6
                for sgn in (1, -1):                             # wrist flip
                    s5 = sgn * np.hypot(W[0, 2], W[1, 2])
                    q5 = np.arctan2(s5, W[2, 2])
                    if abs(s5) < 1e-9:      # wrist singular: q4 + q6 only
                        q4 = 0.0
                        q6 = np.arctan2(W[1, 0], W[0, 0])
                    else:
                        q4 = np.arctan2(sgn * W[1, 2], sgn * W[0, 2])
                        q6 = np.arctan2(sgn * W[2, 1], -sgn * W[2, 0])
                    sols.append([q1, q2, q3, q4, q5, q6])
        sols = np.array(sols).reshape(-1, 6)
        return (sols + np.pi) % (2 * np.pi) - np.pi

    def within_limits(self, q):
        return np.all((q >= self.qmin - 1e-9) & (q <= self.qmax + 1e-9), axis=-1)

    def ik_numeric(self, T_goal, q0, iters=300, lam=0.02, tol=1e-10):
        """Damped least-squares IK -- an independent second method."""
        q = np.array(q0, float)
        for _ in range(iters):
            T = self.fk(q)
            e = np.r_[T_goal[:3, 3] - T[:3, 3], rot_error(T[:3, :3], T_goal[:3, :3])]
            if e @ e < tol**2:
                return q, True
            J = self.jacobian(q)
            q = q + J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(6), e)
        return q, False

    # --------------------------------------------------------- utilities
    def det_formula(self, q):
        """Closed-form det J (derived in docs/02): elbow x shoulder x wrist."""
        q2, q3, q5 = q[1], q[2], q[4]
        rho = self.a2 * np.cos(q2) + self.d4 * np.cos(q2 + q3)   # wrist-centre radius
        return self.a2 * self.d4 * np.sin(q3) * rho * np.sin(q5)

    def points(self, q):
        """Joint origins for drawing: mount, shoulder, elbow, wrist, TCP."""
        T = self.frames(q)
        return np.array([T[0][:3, 3], T[1][:3, 3], T[2][:3, 3],
                         T[4][:3, 3], T[6][:3, 3]])


def rot_error(R, Rg):
    """Rotation vector (axis * angle) taking R to Rg, in the base frame."""
    E = Rg @ R.T
    ang = np.arccos(np.clip((np.trace(E) - 1) / 2, -1, 1))
    v = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
    if ang < 1e-12:
        return 0.5 * v
    if np.pi - ang < 1e-6:          # 180 deg: axis from the symmetric part
        w, V = np.linalg.eigh((E + E.T) / 2)
        return ang * V[:, -1]
    return ang / (2 * np.sin(ang)) * v


def tool_frame(p, z_tool, x_hint=(1.0, 0.0, 0.0)):
    """Homogeneous pose with TCP at p and tool z-axis (approach) along z_tool."""
    z = np.asarray(z_tool, float) / np.linalg.norm(z_tool)
    x = np.asarray(x_hint, float) - np.dot(x_hint, z) * z
    if np.linalg.norm(x) < 1e-6:
        x = np.array([0.0, 1.0, 0.0]) - z[1] * z
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.c_[x, np.cross(z, x), z]
    T[:3, 3] = p
    return T
