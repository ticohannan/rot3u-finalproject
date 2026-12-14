"""Gravity torque of a 5-joint ROT3U arm from a per-link mass file (DD-GRAV GB-1 to GB-4).

Conventions (docs/robots/rot3u.md, Spong):
  A_i = Rot(z, theta_i) Trans(z, d_i) Trans(x, r_i) Rot(x, alpha_i), z_(i-1) is the axis of joint i.
  Angles passed in are the joint variables theta1*..theta5* in degrees, the numbers ik_demo's J command
  takes. theta_4 = theta4* + 90 deg; the offset comes from the arm file and is added here.

tau = g(q) = dP/dq, P = sum m_i * |g| * z_ci. In D(q) q'' + C q' + g(q) = tau, g(q) is the torque the
servo must SUPPLY to hold the pose. tau_i > 0: the servo pushes toward +theta_i and gravity pulls the
link toward -theta_i.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import json
from pathlib import Path

import numpy as np

FORMAT = "gravbacklash-arm 1"
N_JOINTS = 5


def dh_matrix(theta, d, r, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca,  st * sa, r * ct],
                     [st,  ct * ca, -ct * sa, r * st],
                     [0.0,      sa,       ca,      d],
                     [0.0,     0.0,      0.0,    1.0]])


class ArmModel:
    """One arm: DH table, link masses and centers of mass, pulse calibration, backlash parameters."""

    def __init__(self, arm_file):
        self.path = Path(arm_file)
        data = json.loads(self.path.read_text())
        if data.get("format") != FORMAT:
            raise ValueError(f"{self.path}: format is {data.get('format')!r}, expected {FORMAT!r}")
        self.data = data
        self.name = data["arm"]
        dh = data["dh"]
        self.alpha = np.radians(dh["alpha_deg"])
        self.r = np.array(dh["r"], float)
        self.d = np.array(dh["d"], float)
        self.offset = np.radians(dh["theta_offset_deg"])
        self.gvec = np.array(data["gravity_frame0"], float)
        links = sorted(data["links"], key=lambda L: L["link"])
        if [L["link"] for L in links] != list(range(1, N_JOINTS + 1)):
            raise ValueError(f"{self.path}: links must be 1..{N_JOINTS}")
        self.link_mass = np.array([L["mass"] for L in links], float)
        self.link_com = np.array([L["com_in_frame"] for L in links], float)
        self.link_names = [L["name"] for L in links]
        cal = data["calibration"]
        self.US0 = np.array(cal["US0"], float)
        self.USPD = np.array(cal["USPD"], float)
        self.MIN_US = np.array(cal["MIN_US"], float)
        self.MAX_US = np.array(cal["MAX_US"], float)
        bl = data["backlash"]
        self.b_deg = np.array(bl["b_deg"], float)
        self.k_nm_per_deg = np.array(bl["k_nm_per_deg"], float)
        self.band_nm = np.array(bl["band_nm"], float)
        self.backlash_status = bl.get("status", "")
        self.set_payload(0.0)

    # ---------------------------------------------------------------- payload
    def set_payload(self, kg, com5=(0.0, 0.0, 0.0)):
        """Merge a payload of `kg` at `com5` (m, DH frame 5; default the grasp point o5) into link 5."""
        self.m = self.link_mass.copy()
        self.c = self.link_com.copy()
        if kg > 0:
            m5 = self.m[4]
            self.c[4] = (m5 * self.link_com[4] + kg * np.asarray(com5, float)) / (m5 + kg)
            self.m[4] = m5 + kg
        self.payload_kg = kg

    # ---------------------------------------------------------------- calibration
    def joint_limits_deg(self):
        """Soft limits of theta1*..theta5* (deg) from the pulse limits: (low, high)."""
        a = (self.MIN_US - self.US0) / self.USPD
        b = (self.MAX_US - self.US0) / self.USPD
        return np.minimum(a, b), np.maximum(a, b)

    def deg_to_us(self, theta_deg):
        return self.US0 + self.USPD * np.asarray(theta_deg, float)

    def us_to_deg(self, us):
        return (np.asarray(us, float) - self.US0) / self.USPD

    # ---------------------------------------------------------------- kinematics
    def frames(self, q_deg):
        """[T0_0, T0_1, ..., T0_5] (4x4, m) for joint variables theta1*..theta5* in degrees."""
        th = np.radians(np.asarray(q_deg, float)) + self.offset
        T = [np.eye(4)]
        for i in range(N_JOINTS):
            T.append(T[-1] @ dh_matrix(th[i], self.d[i], self.r[i], self.alpha[i]))
        return T

    def com_world(self, q_deg):
        """Center of mass of links 1..5 in frame 0 (m), 5 x 3."""
        T = self.frames(q_deg)
        return np.array([(T[i + 1] @ np.r_[self.c[i], 1.0])[:3] for i in range(N_JOINTS)])

    # ---------------------------------------------------------------- gravity
    def gravity_torque(self, q_deg):
        """Spong g(q), N*m: g(q) = -sum_i J_v,ci(q)^T m_i gvec,
        J_v,ci column j = z_(j-1) x (o_ci - o_(j-1)) for j <= i (all joints revolute)."""
        T = self.frames(q_deg)
        pc = self.com_world(q_deg)
        tau = np.zeros(N_JOINTS)
        for i in range(N_JOINTS):
            F = -self.m[i] * self.gvec
            for j in range(i + 1):
                tau[j] += np.cross(T[j][:3, 2], pc[i] - T[j][:3, 3]) @ F
        return tau

    def potential(self, q_deg):
        """P = sum m_i * |g| * z_ci (J)."""
        return float(np.sum(self.m * np.linalg.norm(self.gvec) * self.com_world(q_deg)[:, 2]))

    def gravity_torque_numeric(self, q_deg, h_deg=1e-4):
        """dP/dq by central differences: an independent check of gravity_torque."""
        q = np.asarray(q_deg, float)
        out = np.zeros(N_JOINTS)
        for j in range(N_JOINTS):
            e = np.zeros(N_JOINTS)
            e[j] = h_deg
            out[j] = (self.potential(q + e) - self.potential(q - e)) / (2 * np.radians(h_deg))
        return out
