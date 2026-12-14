"""Inverse kinematics for picking measurement poses (DD-PREC PR-6). ROT3U DH model and the loaded
robot_config.h (rot3u_demo4.robot): grasp point (x, y, z) in the base frame, mm, and the gripper's pitch
phi (deg, absolute: 0 level outward, -90 straight down), roll theta5. Elbow-up solution only.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import math
import numpy as np
from rot3u_demo4 import robot


def joint_range_deg(j):
    a, b = robot.us_to_deg(j, robot.MIN_US[j]), robot.us_to_deg(j, robot.MAX_US[j])
    return min(a, b), max(a, b)


def solve(x, y, z, phi_deg, roll_deg=0.0, margin_deg=2.0):
    """Joint angles (deg, theta1..theta5) or None if out of reach or outside a joint's range (less margin)."""
    t1 = math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    f = math.radians(phi_deg)
    wr, wz = r - robot.D5 * math.cos(f), z - robot.D5 * math.sin(f)
    dx, dz = wr, wz - robot.D1
    L = math.hypot(dx, dz)
    R2, R3 = robot.R2, robot.R3
    if L > R2 + R3 or L < abs(R2 - R3):
        return None
    c3 = (L * L - R2 * R2 - R3 * R3) / (2 * R2 * R3)
    t3 = -math.acos(max(-1.0, min(1.0, c3)))
    t2 = math.atan2(dz, dx) - math.atan2(R3 * math.sin(t3), R2 + R3 * math.cos(t3))
    q = [t1, math.degrees(t2), math.degrees(t3), 0.0, roll_deg]
    q[3] = phi_deg - q[1] - q[2]
    for j in range(5):
        lo, hi = joint_range_deg(j)
        m = margin_deg if j < 4 else 0.0          # roll: 0 sits at its limit by design (camera on top)
        if not (lo + m - 1e-9 <= q[j] <= hi - m + 1e-9):
            return None
    return q


def view_poses(center_xy, height_mm=140.0, spread_mm=40.0, phis=(-90, -80, -70), n_side=3, roll_deg=0.0):
    """Measurement poses over a board centered at center_xy (base frame, mm): grasp points on an
    n_side x n_side grid spread_mm apart, height_mm above the table, at each pitch in phis.
    Returns [(name, q_deg)] for the reachable ones."""
    out = []
    cx, cy = center_xy
    k = (np.arange(n_side) - (n_side - 1) / 2) * spread_mm
    for phi in phis:
        for dx in k:
            for dy in k:
                q = solve(cx + dx, cy + dy, height_mm, phi, roll_deg)
                if q is not None:
                    out.append((f"x{cx + dx:.0f}_y{cy + dy:.0f}_z{height_mm:.0f}_p{phi:.0f}", q))
    return out


def sees(q_deg, point_0, mount=None, size=(640, 480), f_px=None, frac=0.6, z_range=(140.0, 450.0)):
    """True if the point (base frame, mm) is in front of the camera, in the middle `frac` of the picture,
    between z_range mm away. f_px None: the mount's focal length at this picture width (the notebook sets it
    from the lens calibration; a wide lens such as the ELP's, f about 466 px, sees much more than the default
    720 px). Closer than about 140 mm the picture holds fewer than 3 x 3 tags of the default board (30 mm tags,
    38 mm pitch)."""
    from rot3u_demo4 import geometry
    mount = mount or geometry.CameraMount()
    if f_px is None:
        f_px = mount.f_at(size[0])
    T0c = geometry.frames(q_deg)[5] @ mount.T_5c()
    p = np.linalg.inv(T0c) @ np.r_[np.asarray(point_0, float), 1.0]
    if not (z_range[0] <= p[2] <= z_range[1]):
        return False
    W, H = size
    u, v = f_px * p[0] / p[2], f_px * p[1] / p[2]
    return abs(u) <= frac * W / 2 and abs(v) <= frac * H / 2


def board_view_poses(board_center_xy, n=40, heights=(30, 50, 70, 90, 110, 130), pitches=range(-80, -29, 10), mount=None,
                     size=(640, 480), f_px=None, roll_deg=0.0, seed=0, frac=0.6):
    """Up to n reachable poses whose camera sees the board's center near the middle of the picture, spread
    out in joint space (farthest-point selection), so a kinematic calibration sees varied poses.
    Grasp points are tried on a grid from 160 mm behind to 40 mm beyond the board center, +-90 mm sideways;
    poses that come near the base, the shoulder or the table (armprec.safety) are left out."""
    from . import safety
    env = safety.Envelope()
    cx, cy = board_center_xy
    target = (cx, cy, 0.0)
    cands = []
    for h in heights:
        for phi in pitches:
            for dx in np.arange(-160, 41, 20):
                for dy in np.arange(-90, 91, 30):
                    q = solve(cx + dx, cy + dy, float(h), float(phi), roll_deg)
                    if q is not None and sees(q, target, mount, size, f_px, frac) and env.ok(q):
                        cands.append((f"x{cx + dx:.0f}_y{cy + dy:.0f}_z{h:.0f}_p{phi:.0f}", q))
    if len(cands) <= n:
        return cands
    Q = np.array([c[1][:4] for c in cands])
    rng = np.random.default_rng(seed)
    pick = [int(rng.integers(len(cands)))]
    d = np.linalg.norm(Q - Q[pick[0]], axis=1)
    while len(pick) < n:
        k = int(np.argmax(d)); pick.append(k)
        d = np.minimum(d, np.linalg.norm(Q - Q[k], axis=1))
    return [cands[k] for k in sorted(pick)]


def center_view_pose(board_center_xy, mount=None, size=(640, 480), f_px=720.0, best_dist_mm=280.0):
    """The clear pose whose camera looks most squarely at the board's center: the center nearest the middle of
    the picture, the camera about best_dist_mm away (the whole board in view). Used for the first look in
    find_board. Returns (name, q) or None."""
    from rot3u_demo4 import geometry
    from . import safety
    env = safety.Envelope()
    mount = mount or geometry.CameraMount()
    cx, cy = board_center_xy
    T5c = mount.T_5c()
    best = None
    t1 = math.atan2(cy, cx)
    for h in range(60, 221, 20):
        for phi in range(-90, -19, 5):
            for back in range(0, 201, 20):
                x, y = cx - back * math.cos(t1), cy - back * math.sin(t1)
                q = solve(x, y, float(h), float(phi))
                if q is None:
                    continue
                p = np.linalg.inv(geometry.frames(q)[5] @ T5c) @ np.array([cx, cy, 0.0, 1.0])
                if p[2] <= 50:
                    continue
                off = math.hypot(f_px * p[0] / p[2], f_px * p[1] / p[2]) / (size[0] / 2)
                score = off + abs(p[2] - best_dist_mm) / best_dist_mm
                if (best is None or score < best[0]) and env.ok(q):
                    best = (score, f"center_x{x:.0f}_y{y:.0f}_z{h}_p{phi}", q)
    return None if best is None else (best[1], best[2])


def level_view_pose(roll_deg=0.0, heights=range(200, 341, 10), reaches=range(120, 341, 10)):
    """A pose with the gripper level and pointing along theta1 = 0, so the camera looks straight ahead
    (for holding a chessboard in front of it, or parking): among grasp points 200-340 mm high, the one whose
    shoulder, elbow and wrist sit farthest from their limits. Returns q_deg, or None if the arm has none.
    On Sir Pinch-a-lot this is close to Demo 4's WALL pose."""
    best, score = None, -1.0
    for z in heights:
        for r in reaches:
            q = solve(float(r), 0.0, float(z), 0.0, roll_deg, 0.0)
            if q is None:
                continue
            m = min(min(q[j] - joint_range_deg(j)[0], joint_range_deg(j)[1] - q[j]) for j in (1, 2, 3))
            if m > score:
                best, score = q, m
    return best
