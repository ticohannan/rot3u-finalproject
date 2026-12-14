"""Planned paths and test sweeps for the flip analysis (DD-GRAV GB-7, GB-8).

Atan2 note: Python atan2(y, x) is the class Atan2(x, y). Every call is commented.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import numpy as np

APPROACH_LIST = (-90, -85, -80, -75, -70, -65, -60, -55)   # ik_demo order, closest to straight down first
MIN_BEND_DEG = 10.0


def geometry_mm(arm):
    """d1, r2, r3, d5 in mm from the arm file."""
    return arm.d[0] * 1000, arm.r[1] * 1000, arm.r[2] * 1000, arm.d[4] * 1000


def ik_front_up(arm, x, y, z, psi_deg, roll_deg=0.0, check_limits=True):
    """Front / elbow-up branch (ik_demo branch 0). Grasp point (mm, frame 0), approach angle psi in the
    arm plane (-90 = straight down). Returns theta1*..theta5* (deg) or None."""
    d1, r2, r3, d5 = geometry_mm(arm)
    ps = np.radians(psi_deg)
    rxy = np.hypot(x, y)
    u = rxy - d5 * np.cos(ps)                     # wrist center along x1
    v = z - d5 * np.sin(ps) - d1                  # wrist center above the shoulder axis
    D = (u * u + v * v - r2 * r2 - r3 * r3) / (2 * r2 * r3)
    if D > np.cos(np.radians(MIN_BEND_DEG)) or D < -1:
        return None
    t1 = np.arctan2(y, x)                                   # class Atan2(x, y)
    t3 = np.arctan2(-np.sqrt(1 - D * D), D)                 # class Atan2(D, -sqrt(1 - D^2)): elbow up
    t2 = (np.arctan2(v, u)                                  # class Atan2(u, v)
          - np.arctan2(r3 * np.sin(t3), r2 + r3 * np.cos(t3)))  # minus Atan2(r2 + r3 c3, r3 s3)
    t4 = ps - t2 - t3                                       # theta2 + theta3 + theta4* = approach
    q = np.degrees([t1, t2, t3, t4, 0.0])
    q[:4] = (q[:4] + 180) % 360 - 180
    q[4] = roll_deg
    if check_limits:
        lo, hi = arm.joint_limits_deg()
        if np.any(q < lo - 0.01) or np.any(q > hi + 0.01):
            return None
    return q


def zero_crossings(x, y):
    """x positions where y changes sign (linear interpolation)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    idx = np.where(np.sign(y[:-1]) * np.sign(y[1:]) < 0)[0]
    return [float(x[i] - y[i] * (x[i + 1] - x[i]) / (y[i + 1] - y[i])) for i in idx]


def go_sequence(arm, pick=(15.0, 0.0), tower=(5.0, 5.0), base_xy_cm=(-5.2, -1.1), block_mm=25.0,
                block_kg=0.015, clear_mm=15.0, tip_beyond_mm=4.0, ready_r_mm=120.0, ready_z_mm=95.0, n=40):
    """An ik_demo pick-and-place (front/elbow-up, roll A) on the Robot Demo 3 paper layout.
    Paper coordinates in cm; heights in mm above frame 0. The block's mass is added while it is carried.
    Returns dict(psi, q (N x 5), tau (N x 5), edges, labels)."""
    def paper(X, Y, z):
        return (X - base_xy_cm[0]) * 10, (Y - base_xy_cm[1]) * 10, z

    zG = block_mm / 2
    zH = block_mm + clear_mm + tip_beyond_mm
    pG, pH, pUp = zG, zG + block_mm, block_mm + clear_mm + tip_beyond_mm
    for psi in APPROACH_LIST:
        pts = [paper(*pick, z) for z in (zG, zH)] + [paper(*tower, z) for z in (pG, pH, pUp)]
        if all(ik_front_up(arm, *p, psi) is not None for p in pts):
            break
    else:
        raise ValueError("no approach angle reaches both the pick and the tower")
    a = np.arctan2(tower[1] - base_xy_cm[1], tower[0] - base_xy_cm[0])   # class Atan2(dx, dy)
    ready = None
    for p2 in (psi,) + APPROACH_LIST:
        ready = ik_front_up(arm, ready_r_mm * np.cos(a), ready_r_mm * np.sin(a), ready_z_mm, p2)
        if ready is not None:
            break

    def joint_move(q0, q1):
        return [q0 + (q1 - q0) * f for f in np.linspace(0, 1, n)]

    def line(XY, z0, z1):
        return [ik_front_up(arm, *paper(*XY, z), psi) for z in np.linspace(z0, z1, n)]

    hover = ik_front_up(arm, *paper(*pick, zH), psi)
    plan = [("ready -> hover", joint_move(ready, hover), False),
            ("descend", line(pick, zH, zG), False),
            ("grip, lift", line(pick, zG, zH), True),
            ("carry", joint_move(hover, ik_front_up(arm, *paper(*tower, pH), psi)), True),
            ("lower", line(tower, pH, pG), True),
            ("release, raise", line(tower, pG, pUp), False),
            ("-> ready", joint_move(ik_front_up(arm, *paper(*tower, pUp), psi), ready), False)]
    Q, TAU, edges, labels = [], [], [0], []
    for name, qs, carrying in plan:
        arm.set_payload(block_kg if carrying else 0.0)
        for q in qs:
            Q.append(q)
            TAU.append(arm.gravity_torque(q))
        edges.append(len(Q))
        labels.append(name)
    arm.set_payload(0.0)
    return {"psi": psi, "q": np.array(Q), "tau": np.array(TAU), "edges": edges, "labels": labels}


def tau4_vs_approach(arm, phi_deg, roll_deg):
    """tau4 depends only on phi = theta2* + theta3* + theta4* and the roll; evaluated at a fixed arm."""
    return np.array([arm.gravity_torque([0, 90, -90, p, roll_deg])[3] for p in phi_deg])


# Flip-test sweeps used by the measurement plan (docs/method.md section 5)
C1 = {"name": "C1 shoulder sweep", "joint": 1, "range": (40.0, 180.0), "fixed": {2: -30.0, 3: -45.0, 4: 0.0}}
C2 = {"name": "C2 wrist sweep", "joint": 3, "range": None, "fixed": {1: 70.0, 2: -80.0}}


def sweep(arm, spec, roll_deg=0.0, n=281):
    """Single-joint sweep: returns (angles, q (N x 5), tau (N x 5))."""
    lo, hi = arm.joint_limits_deg()
    j = spec["joint"]
    a0, a1 = spec["range"] if spec["range"] else (hi[j], lo[j])
    ang = np.linspace(a0, a1, n)
    Q = []
    for a in ang:
        q = np.zeros(5)
        for k, v in spec["fixed"].items():
            q[k] = v
        q[4] = spec["fixed"].get(4, roll_deg)
        q[j] = a
        Q.append(q)
    Q = np.array(Q)
    return ang, Q, np.array([arm.gravity_torque(q) for q in Q])


def lowest_point_mm(arm, q):
    """Lowest of the elbow axis, wrist center and grasp point above frame 0 (mm)."""
    T = arm.frames(q)
    return min(T[k][2, 3] for k in (2, 3, 5)) * 1000
