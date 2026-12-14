"""Block following with one to four joints, and a set distance from the block (DD-PREC, FOL-1 to FOL-8).

Robot Demo 4 centered a colored block in the picture with two joints (base and wrist pitch) and an image
Jacobian measured by wiggling them. This module does the same job with any of the base, shoulder, elbow and
wrist-pitch joints, and with three or more of them it also holds the jaw tips a set distance from the block.

How one cycle works (Follower.step):

  1. Detect the block (rot3u_demo4.vision): centroid (u, v) and area A in pixels.
  2. Where it is, in the camera's frame (x right, y down, z forward, mm):
         Z = f * block_mm / sqrt(A)          depth from the apparent size (a square face seen straight on)
         X = (u - cx) Z / f,   Y = (v - cy) Z / f
     Z is low-pass filtered. A blob cut off at the top or bottom edge is sized by its width, one cut off at
     the left or right by its height; cut off both ways its size is not used (the distance is held, or the
     arm backs away if the blob fills much of the picture). The arm closes in at no more than approach_mm_s,
     and only once the block is near its place in the picture and fully in view.
  3. Where it should be: stand-off + tip length in front of the grasp point (frame 5), measured along the
     gripper, and sideways and up-down on the camera's axis (aim "camera", the default: the block stays in the
     middle of the picture, 34 mm above the line of the jaws) or on the gripper's axis (aim "gripper": the
     block sits near the picture's bottom edge when close, and is easily lost). Without depth control: the
     same line of sight at the block's present depth.
  4. Error e = p - p_wanted (mm). Which parts are used depends on the joints: 1 joint: the direction that
     joint moves the block most; 2 joints: x and y; 3 or more with depth control: x, y and z.
  5. Jacobian J = d p / d q for a block that stays where it is while the joints move, from the DH model
     (geometry.frames) and the mount, by small differences. Rows as in 4, columns the joints in use.
  6. Joint rates  dq = J^T (J J^T + lambda^2 I)^-1 (-K e)  (damped least squares: stays calm near a
     stretched-out or folded pose). With more joints than error rows, the spare freedom pulls the arm back
     toward a posture (the start pose):  dq += (I - pinv(J) J) k_posture (q_posture - q). A joint at its
     limit and asked to go further is left out for that cycle, so the others take over.
  7. Each joint's rate is capped, the command is integrated (so a still block ends with no error), kept
     within max_lead_us of where the sketch has got to, inside the pulse limits, and clear of the arm's own
     parts and the table (safety.Envelope). The sketch adds its speed and acceleration limits and, if
     switched on, input shaping.

The arm model only has to be roughly right: the camera closes the loop, so a few percent of slope error or
a few degrees of zero error change how fast the error shrinks, not where it ends.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import csv
import math
import os
from dataclasses import dataclass

import cv2
import numpy as np

from rot3u_demo4 import control, geometry, robot, vision

STAGES = {                       # name: joints (PCA9685 channels), what the stage adds
    "1 joint": (0,),             # base: left-right only (Demo 4, 1AXIS)
    "2 joints": (0, 3),          # base + wrist pitch: left-right and up-down (Demo 4, 2AXIS)
    "3 joints": (0, 1, 3),       # + shoulder: also the distance to the block (reaches more places than base + elbow + wrist)
    "4 joints": (0, 1, 2, 3),    # + elbow: one joint to spare, used to keep the start posture
}


@dataclass
class FollowConfig:
    joints: tuple = (0, 3)
    control_depth: object = None       # None: yes with 3 or more joints (and a known block size)
    aim: object = "auto"               # where the object is held in the picture: "camera" (on the lens's axis, the
                                       # picture's center), "gripper" (on the gripper's axis), a number between 0
                                       # (camera) and 1 (gripper), or "auto": the gripper's axis when that is within
                                       # the middle half of the picture (a camera tilted toward the jaws), else the camera's
    standoff_mm: float = 40.0          # jaw tips to the object's near surface, along the gripper
    tip_ahead_mm: float = 15.0         # jaw tips beyond the grasp point (frame 5 origin), along the gripper
    shape: str = "block"               # "block": a flat face toward the camera, size from sqrt(area);
                                       # "ball": size from the blob's box (the same from every side), goal at its center
    block_mm: float = 25.0             # side of the block's face, or the ball's diameter (0: unknown, no depth)
    z_nominal_mm: float = 250.0        # depth assumed when the object's size is unknown
    # The gains. e is the error at the object in mm (sideways and up-down: "aim"; along the view: "dist").
    #   joint command = integral part + J^+ (kp e + kd de/dt),   integral part grows by  J^+ (ki e) dt
    # ki (1/s) is the workhorse: the share of the error removed per second; it alone ends with no error on a still
    # object. kp (no unit) jumps by that share of the error at once: quicker, and overshoots when large. kd (s)
    # resists fast changes of the error: damps overshoot, amplifies noise. Robot Demo 4 ran kp 0.35, ki 3, kd 0.
    ki_aim: float = 3.0
    kp_aim: float = 0.0
    kd_aim: float = 0.0
    ki_dist: float = 1.0               # distance is noisier, so slower
    kp_dist: float = 0.0
    kd_dist: float = 0.0
    tau_d_s: float = 0.10              # low-pass on the error before its rate is taken
    pd_dist_mm: float = 10.0           # the kp and kd parts may ask for at most this much distance change at once
    pd_max_deg: float = 6.0            # and for at most this much of any joint
    kp_xy: object = None               # old names of ki_aim and ki_dist (armprec 0.6): used if given
    kp_z: object = None
    k_posture: float = 0.4             # 1/s: pull toward the starting posture (spare joints only)
    damping: float = 0.5               # lambda, mm per deg
    max_deg_s: tuple = (40.0, 20.0, 30.0, 40.0)   # rate cap for base, shoulder, elbow, wrist
    tau_xy_s: float = 0.06             # low-pass on the block's position in the picture
    tau_z_s: float = 0.25              # low-pass on the depth (a closer raw reading is believed at once)
    approach_mm_s: float = 40.0        # fastest closing on the block
    retreat_mm_s: float = 80.0         # fastest backing away
    approach_px: float = 60.0          # closes in only when the block is this near its place in the picture and fully in view
    px_in: float = 6.0                 # inside this (and z_in) for center_frames frames: HOLD, targets frozen
    px_out: float = 11.0               # outside this (or z_out): following again
    band_in: float = 0.06              # the two bands are at least this fraction of the block's size in the picture
    band_out: float = 0.12             # (a near block is large: a hand-held one never sits still to 6 px)
    z_in_mm: float = 5.0
    z_out_mm: float = 10.0
    center_frames: int = 4
    lost_frames: int = 6
    max_lead_us: float = 120.0
    min_step_us: float = 2.5
    margin_us: float = 10.0
    track_v: float = 500.0             # sketch speed limit while following, us/s
    track_a: float = 2500.0            # sketch acceleration limit, us/s^2
    edge_px: int = 3                   # a blob this close to the picture's edge is cut off there
    too_close_frac: float = 0.30       # cut off on both pairs of edges AND covering this much of the picture: back away

    def __post_init__(self):
        if self.kp_xy is not None:
            self.ki_aim = float(self.kp_xy)
        if self.kp_z is not None:
            self.ki_dist = float(self.kp_z)
        if self.shape not in ("block", "ball"):
            raise ValueError('shape is "block" or "ball"')

    def radius(self):
        """Center to near surface along the view: the ball's radius; 0 for a block (its face is what is seen)."""
        return self.block_mm / 2.0 if self.shape == "ball" else 0.0

    def depth_on(self):
        want = self.control_depth if self.control_depth is not None else len(self.joints) >= 3
        return bool(want and len(self.joints) >= 3 and self.block_mm > 0)

    def aim_frac(self):
        """0: on the camera's axis; 1: on the gripper's axis; None: "auto" (the Follower decides from the mount)."""
        if self.aim == "auto":
            return None
        if isinstance(self.aim, str) or self.aim is None:
            return 1.0 if self.aim == "gripper" else 0.0
        return min(1.0, max(0.0, float(self.aim)))


GAINS = ("ki_aim", "kp_aim", "kd_aim", "ki_dist", "kp_dist", "kd_dist")
_RUNNING = []                     # things following in the background (followpanel): stop_all() ends them


def stop_all():
    """Stop every follower running in the background (a FollowPanel). The arm holds."""
    for p in list(_RUNNING):
        try:
            p.stop()
        except Exception:                          # noqa: BLE001
            pass


def elp_bracket_mount(tilt_deg=0.0, f_px=466.0, ref_width=640, y5=-0.8):
    """The ELP-USBFHD01M's optical center and axes in frame 5 on Tico's printed brackets, from their drawings:
    tilt 0: sw-parts elp_camera_bracket rev 1.4 (plate square to the gripper axis, hole pattern 21 up the plate);
    tilt 15, 20, 25: elp_camera_bracket_20 (plate leaning forward by TILT, lens axis TILT below the gripper axis
    toward the jaw tips, hole pattern 23 up the plate).
    Bracket frame (SW): origin on the servo ear top between the ear screws, X toward the jaw tips, Y up. The plate's
    front face meets the ear plane at X0 = 12.15 + 2.4 / cos T. The optical center is u = LZ - 0.6 up the plate
    (0.6: the lens sits that far below the hole pattern's center, measured 2026-11-28) and n = 3.6 (boss) + 1.58
    (board) + 16.16 - 5.2 (lens front, less an estimated 5.2 back to the optical center) out of its front face.
    Into frame 5: x5 = Y + 13.7 (palm top 1.5 + 12.2 measured to the ear top), z5 = X - 82.69. At tilt 0 this
    gives (34.1, -0.8, -52.0), the mount measured on Sir Pinch-a-lot; at 20: (29.2, -0.8, -45.2), which matches
    the part report's lens front center (42.62, 14.31) and has NOT been measured on the arm."""
    T = math.radians(tilt_deg)
    u = (21.0 if abs(tilt_deg) < 1e-9 else 23.0) - 0.6
    n = 3.6 + 1.58 + 16.16 - 5.2
    X = 12.15 + 2.4 / math.cos(T) + u * math.sin(T) + n * math.cos(T)
    Y = u * math.cos(T) - n * math.sin(T)
    return geometry.CameraMount(pos_5=(round(Y + 13.7, 2), float(y5), round(X - 82.69, 2)),
                                up_5=(math.cos(T), 0.0, math.sin(T)), right_5=(0.0, 1.0, 0.0), f_px=f_px, ref_width=ref_width)


class Follower:
    """follower.step(frame, t) does one cycle; follower.run(...) loops with a live view until stopped."""

    def __init__(self, rig, mount: geometry.CameraMount, config: FollowConfig = None, envelope=None,
                 center=None, offsets_deg=None, posture_deg=None):
        self.rig, self.mount, self.cfg = rig, mount, config or FollowConfig()
        self.env = envelope
        self.center = center                       # (cx, cy) of the lens in pixels; None: the picture's middle
        self.off = np.zeros(5) if offsets_deg is None else np.asarray(offsets_deg, float)[:5]
        for j in self.cfg.joints:
            if j not in (0, 1, 2, 3):
                raise ValueError("joints are chosen from 0 base, 1 shoulder, 2 elbow, 3 wrist pitch")
        self.T5c = mount.T_5c()
        self.Tc5 = np.linalg.inv(self.T5c)
        self.u = None
        self.sent = None
        self.posture = None if posture_deg is None else np.asarray(posture_deg, float)[:5]   # None: the pose at start()
        self.q_start = None
        self.state = "IDLE"
        self.centered = False
        self.paused = False
        self._count = self._lost = 0
        self._t_prev = None
        self._pf = None                            # filtered (u, v)
        self._zf = None                            # filtered depth
        self._rw = self._rh = 1.0                  # the blob's box width and height over sqrt(area), while fully in view
        self._ef = None                            # low-passed error and its rate (mm, mm/s)
        self._de = np.zeros(3)
        self.log = []

    # ---------------------------------------------------------------- setup
    def start(self):
        link, c = self.rig.link, self.cfg
        st = link.get_state()
        for j in range(4):
            if not st.is_on(j):
                raise RuntimeError(f"channel {j} ({robot.JOINT_NAMES[j]}) is not started: power up the arm first")
        for j in c.joints:
            link.cmd(f"VA {c.track_v:.0f} {c.track_a:.0f} {j}")
        link.cmd("STREAM 50")
        self.u = [float(st.tgt[j]) for j in c.joints]
        self.sent = list(self.u)
        self.q_start = self._q([float(v) for v in st.tgt[:5]]) if self.posture is None else self.posture + self.off
        self.centered, self._count, self._lost, self._t_prev = False, 0, 0, None
        self._pf = self._zf = self._ef = None
        self._de = np.zeros(3)
        self.state = "SEARCH"

    def _q(self, us5):
        return np.array([robot.us_to_deg(j, us5[j]) for j in range(5)]) + self.off

    def _T0c(self, q):
        return geometry.frames(list(q))[5] @ self.T5c

    def jacobian(self, q, p_c):
        """d p_c / d q (mm per deg), 3 x len(joints), for a block that stays put while the joints move."""
        p0 = self._T0c(q) @ np.r_[p_c, 1.0]
        J = np.zeros((3, len(self.cfg.joints)))
        h = 0.5
        for k, j in enumerate(self.cfg.joints):
            qa, qb = np.array(q, float), np.array(q, float)
            qa[j] += h; qb[j] -= h
            J[:, k] = ((np.linalg.inv(self._T0c(qa)) @ p0)[:3] - (np.linalg.inv(self._T0c(qb)) @ p0)[:3]) / (2 * h)
        return J

    def goal5(self):
        """The object's wanted center in frame 5: on the gripper axis, tip + stand-off (+ a ball's radius) ahead."""
        c = self.cfg
        return np.array([0.0, 0.0, c.tip_ahead_mm + c.standoff_mm + c.radius(), 1.0])

    def aim_frac(self):
        """0: the object is held on the camera's axis; 1: on the gripper's axis ("auto" decided here)."""
        a = self.cfg.aim_frac()
        if a is not None:
            return a
        g = (self.Tc5 @ self.goal5())[:3]
        off_px = self.mount.f_px * math.hypot(g[0], g[1]) / max(g[2], 1.0)
        return 1.0 if off_px < 0.25 * 0.75 * self.mount.ref_width else 0.0

    def wanted(self, Z):
        """Where the object should be, camera frame (mm). With depth control: at the depth of the goal on the
        gripper axis, and sideways and up-down between the camera's axis (aim 0) and that goal (aim 1). Without:
        the same line of sight at the object's present depth Z."""
        c = self.cfg
        a = self.aim_frac()
        if c.depth_on():
            g = (self.Tc5 @ self.goal5())[:3]
            return np.array([a * g[0], a * g[1], g[2]])
        o = self.Tc5[:3, 3]; ax = self.Tc5[:3, 2]          # the gripper axis in the camera frame
        if a > 0 and abs(ax[2]) > 1e-6:
            p = o + (Z - o[2]) / ax[2] * ax
            return np.array([a * p[0], a * p[1], Z])
        return np.array([0.0, 0.0, Z])

    # ------------------------------------------------------------ one cycle
    def step(self, frame, t, want_view=True):
        c, rig = self.cfg, self.rig
        if self.u is None:
            self.start()
        rig.poll()
        dt = 0.033 if self._t_prev is None else min(0.25, max(0.005, t - self._t_prev))
        self._t_prev = t
        H, W = frame.shape[:2]
        f = self.mount.f_at(W)
        cx, cy = self.center if self.center is not None else (W / 2.0, H / 2.0)
        mask, det = rig.detect(frame)
        st = rig.link.state
        pos5 = [float(v) for v in st.pos[:5]] if st is not None else None
        n = len(c.joints)
        depth = c.depth_on()
        e = np.full(3, np.nan); e_px = float("nan"); gap = float("nan"); Z = float("nan")
        dq = np.zeros(n)
        want_px = (cx, cy)
        note = ""
        if self.paused:
            self.state = "PAUSED"
        elif not det.found or pos5 is None:
            self._lost += 1; self._count = 0
            self._ef = None; self._de = np.zeros(3)
            if self._lost >= c.lost_frames:
                self.state = "LOST"; self._pf = None
        else:
            self._lost = 0
            x0, y0, bw, bh = det.bbox
            cut_x = x0 <= c.edge_px or x0 + bw >= W - c.edge_px          # cut off at the left or right edge
            cut_y = y0 <= c.edge_px or y0 + bh >= H - c.edge_px          # cut off at the top or bottom edge
            cut = cut_x and cut_y
            # the block's apparent side (sqrt of its area) and center. Fully in view: from the blob. Cut off at one
            # pair of edges: the side from the box's extent along the other direction, and the center put back where
            # the whole block's would be (the visible part's centroid sits too far inside the picture)
            ball = c.shape == "ball"
            if ball:                               # a ball: its box is its diameter from any side, whatever shading
                ucx, ucy = x0 + bw / 2.0, y0 + bh / 2.0            # or a highlight does to the blob's area and centroid
                side = float(max(bw, bh, 1))
                self._rw = self._rh = 1.0
            else:
                ucx, ucy = float(det.cx), float(det.cy)
                side = math.sqrt(max(det.area, 1.0))
            if not (cut_x or cut_y):
                if not ball:
                    self._rw += 0.2 * (bw / side - self._rw); self._rh += 0.2 * (bh / side - self._rh)
            elif cut_y and not cut_x:
                side = bw / self._rw
                full = side * self._rh
                if full > bh:
                    ucy = (y0 + full / 2.0) if y0 + bh >= H - c.edge_px else (y0 + bh - full / 2.0)
            elif cut_x and not cut_y:
                side = bh / self._rh
                full = side * self._rw
                if full > bw:
                    ucx = (x0 + full / 2.0) if x0 + bw >= W - c.edge_px else (x0 + bw - full / 2.0)
            a = dt / (c.tau_xy_s + dt)
            p = np.array([ucx, ucy])
            self._pf = p if self._pf is None else self._pf + a * (p - self._pf)
            if c.block_mm > 0:
                z_raw = f * c.block_mm / max(side, 1.0)
                if not cut:
                    self._zf = z_raw if self._zf is None else self._zf + dt / (c.tau_z_s + dt) * (z_raw - self._zf)
                    self._zf = min(self._zf, z_raw)            # nearer than the average says: believe it now
                Z = self._zf if self._zf is not None else c.z_nominal_mm
            else:
                Z = c.z_nominal_mm
            pc = np.array([(self._pf[0] - cx) * Z / f, (self._pf[1] - cy) * Z / f, Z])
            pw = self.wanted(Z)
            want_px = (cx + f * pw[0] / Z, cy + f * pw[1] / Z)   # the wanted line of sight at the block's depth
            e = pc - pw
            if depth and self._zf is None:
                e[2] = 0.0; note = "block cut off by the picture's edges: no distance yet"
            elif depth and cut:                    # size not to be trusted: hold the distance, or back away
                e[2] = -20.0 if det.area > c.too_close_frac * W * H else 0.0
                note = "block cut off by the picture's edges: " + ("backing away" if e[2] else "distance held")
            gap = (float((self.T5c @ np.r_[pc, 1.0])[2] - c.tip_ahead_mm - c.radius())
                   if (c.block_mm > 0 and self._zf is not None) else float("nan"))
            if self._ef is None:
                self._ef = e.copy(); self._de = np.zeros(3)
            else:
                ef = self._ef + dt / (c.tau_d_s + dt) * (e - self._ef)
                self._de = (ef - self._ef) / dt
                self._ef = ef
            e_px = float(np.hypot(self._pf[0] - want_px[0], self._pf[1] - want_px[1]))
            q = self._q(pos5)
            J = self.jacobian(q, pc)
            if n == 1:
                rows = [int(np.argmax(np.abs(J[:2, 0])))]
                e_px = abs(float(self._pf[rows[0]] - want_px[rows[0]]))
            else:
                rows = [0, 1] + ([2] if depth else [])
            ez_ok = (not depth) or abs(e[2]) < (c.z_out_mm if self.centered else c.z_in_mm)
            b_in, b_out = max(c.px_in, c.band_in * side), max(c.px_out, c.band_out * side)
            if self.centered:
                if e_px > b_out or not ez_ok:
                    self.centered, self._count = False, 0
            else:
                self._count = self._count + 1 if (e_px < b_in and ez_ok) else 0
                if self._count >= c.center_frames:
                    self.centered = True
                    self.u = list(self.sent)
            if self.centered:
                self.state = "HOLD"
            else:
                self.state = "FOLLOW"
                K = np.array([c.ki_aim, c.ki_aim, c.ki_dist])[rows]
                v = -K * e[rows]
                may_close = e_px < c.approach_px and not (cut_x or cut_y)
                if depth:                          # v[2] < 0 closes in: slowly, and only once lined up and fully in view
                    v[2] = min(c.retreat_mm_s, max(-c.approach_mm_s if may_close else 0.0, v[2]))
                Jp = None
                cap = np.array([c.max_deg_s[j] for j in c.joints])
                lim = [(robot.MIN_US[j] + c.margin_us, robot.MAX_US[j] - c.margin_us) for j in c.joints]
                act = list(range(n))               # joints free to move this cycle
                for _ in range(n):
                    dq = np.zeros(n)
                    if not act:
                        break
                    Jr = J[rows][:, act]
                    A = Jr @ Jr.T + (c.damping ** 2) * np.eye(len(rows))
                    Jp = Jr.T @ np.linalg.inv(A)
                    d = Jp @ v
                    if len(act) > len(rows):       # spare joints: back toward the posture, in the directions
                        qs = np.array([self.q_start[c.joints[k]] - q[c.joints[k]] for k in act])   # that leave the block where it is
                        d = d + (np.eye(len(act)) - np.linalg.pinv(Jr, rcond=1e-3) @ Jr) @ (c.k_posture * qs)
                    dq[act] = d
                    s = float(np.max(np.abs(dq) / cap))
                    if s > 1.0:
                        dq = dq / s
                    stuck = []                     # a joint at its limit and asked to go further: the others take over
                    for k in act:
                        du = dq[k] * robot.USPD[c.joints[k]]
                        if (self.u[k] <= lim[k][0] + 0.5 and du < 0) or (self.u[k] >= lim[k][1] - 0.5 and du > 0):
                            stuck.append(k)
                    if not stuck:
                        break
                    act = [k for k in act if k not in stuck]
                    note = " and ".join(robot.JOINT_NAMES[c.joints[k]] for k in range(n) if k not in act) + " at the limit"
                if len(act) < len(rows):
                    self.state = "AT_LIMIT"
                pd = np.zeros(n)                   # the kp and kd parts, deg, on top of the integral part
                if act and Jp is not None and (c.kp_aim or c.kd_aim or (depth and (c.kp_dist or c.kd_dist))):
                    kp = np.array([c.kp_aim, c.kp_aim, c.kp_dist])[rows]
                    kd = np.array([c.kd_aim, c.kd_aim, c.kd_dist])[rows]
                    w = -(kp * e[rows] + kd * self._de[rows])
                    if depth:
                        w[2] = min(c.pd_dist_mm, max(-c.pd_dist_mm if may_close else 0.0, w[2]))
                    pd[act] = np.clip(Jp @ w, -c.pd_max_deg, c.pd_max_deg)
                out = [None] * robot.NUM_CH
                integ = list(self.u)
                new = list(self.u)
                for k, j in enumerate(c.joints):
                    u = self.u[k] + dq[k] * dt * robot.USPD[j]
                    u = min(pos5[j] + c.max_lead_us, max(pos5[j] - c.max_lead_us, u))
                    integ[k] = min(lim[k][1], max(lim[k][0], u))
                    u = integ[k] + pd[k] * robot.USPD[j]
                    u = min(pos5[j] + c.max_lead_us, max(pos5[j] - c.max_lead_us, u))
                    new[k] = min(lim[k][1], max(lim[k][0], u))
                if self.env is not None:           # the pose being asked for must be clear of the arm and the table
                    us5 = list(pos5)
                    for k, j in enumerate(c.joints):
                        us5[j] = new[k]
                    prob = self.env.problems(list(self._q(us5) - self.off))
                    if prob:
                        self.state = "BLOCKED"; note = prob[0]
                        new = list(self.sent); integ = list(self.sent)
                self.u = integ
                change = False
                for k, j in enumerate(c.joints):
                    if abs(new[k] - self.sent[k]) >= c.min_step_us:
                        out[j] = new[k]; self.sent[k] = new[k]; change = True
                if change:
                    rig.link.targets(out)
        rec = {"t": t, "state": self.state, "joints": "".join(map(str, c.joints)), "found": int(det.found),
               "cx": det.cx, "cy": det.cy, "area": det.area, "Z": Z, "gap_mm": gap,
               "ex": float(e[0]), "ey": float(e[1]), "ez": float(e[2]), "e_px": e_px}
        for j in range(4):
            k = c.joints.index(j) if j in c.joints else None
            rec[f"u{j}"] = self.sent[k] if k is not None else float("nan")
            rec[f"pos{j}"] = pos5[j] if pos5 is not None else float("nan")
        self.log.append(rec)
        view = None
        if want_view:
            names = "+".join(robot.JOINT_NAMES[j] for j in c.joints)
            l2 = "no block in the color range" if not det.found else (
                f"off by {e_px:.0f} px" + (f"   tips to block {gap:.0f} mm (want {c.standoff_mm:.0f})" if depth else
                                           (f"   block about {Z:.0f} mm from the lens" if c.block_mm > 0 else "")))
            lines = [f"{names}: {self.state}", l2] + ([note] if note else [])
            view = vision.annotate(frame, mask, det, None, want_px, lines, centered=self.centered)
        return rec, view

    # ------------------------------------------------------------------ loop
    def run(self, seconds=None, show="inline", record=None, width=960):
        """Follow until `seconds` of camera time have passed or the cell is interrupted (the notebook's stop
        button). The arm always ends holding where it is. Returns the log (one dict per frame)."""
        rig = self.rig
        self.start()
        rec = vision.Recorder(record, fps=20.0) if record else None
        widget = None
        if show == "inline":
            try:
                import ipywidgets
                from IPython.display import display
                widget = ipywidgets.Image(format="jpeg", width=width)
                display(widget)
            except Exception:                      # noqa: BLE001  (no notebook: run without a view)
                widget = None
        t0, k = None, 0
        try:
            while True:
                frame, t, _ = rig.camera.read()
                t0 = t if t0 is None else t0
                _, view = self.step(frame, t, want_view=bool(widget is not None or rec))
                k += 1
                if rec:
                    rec.write(view)
                if widget is not None and k % 2 == 0:
                    widget.value = vision.to_jpeg(view, 70)
                if seconds is not None and t - t0 >= seconds:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            try:
                rig.link.stop()
            finally:
                self.state = "IDLE"
                if rec:
                    rec.close()
        return self.log

    def save_log(self, path):
        if not self.log:
            return None
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(self.log[0].keys()))
            w.writeheader(); w.writerows(self.log)
        return path


def summary(log, cfg: FollowConfig = None):
    """One paragraph on a run: how much of the time the block was seen and held, the error while seen, and the
    tip-to-block distance."""
    if not log:
        return "no frames"
    t = np.array([r["t"] for r in log]); dur = float(t[-1] - t[0])
    found = np.array([r["found"] for r in log], bool)
    hold = np.array([r["state"] == "HOLD" for r in log])
    e = np.array([r["e_px"] for r in log])
    out = [f"{len(log)} frames in {dur:.1f} s ({len(log) / max(dur, 1e-6):.0f} frames/s); block seen {100 * found.mean():.0f} % "
           f"of the time, held on target {100 * hold.mean():.0f} %"]
    if found.any():
        out.append(f"error while seen: median {np.nanmedian(e[found]):.1f} px, 90 % under {np.nanpercentile(e[found], 90):.1f} px")
    gap = np.array([r["gap_mm"] for r in log])
    if cfg is not None and cfg.depth_on() and np.isfinite(gap[hold]).any():
        g = gap[hold & np.isfinite(gap)]
        out.append(f"tips to block while held: {g.mean():.0f} mm, spread {g.std():.1f} mm (wanted {cfg.standoff_mm:.0f})")
    other = sorted({r["state"] for r in log} - {"HOLD", "FOLLOW", "SEARCH"})
    if other:
        out.append("also: " + ", ".join(f"{s} {100 * np.mean([r['state'] == s for r in log]):.0f} %" for s in other))
    return "\n".join(out)


def plot(log, cfg: FollowConfig = None, title=""):
    """Error (px), tip-to-block distance (mm) and joint pulses over time."""
    import matplotlib.pyplot as plt
    t = np.array([r["t"] for r in log]); t = t - t[0]
    fig, ax = plt.subplots(3, 1, figsize=(8, 6), sharex=True)
    ax[0].plot(t, [r["e_px"] for r in log]); ax[0].set_ylabel("off target, px")
    if cfg is not None:
        ax[0].axhline(cfg.px_in, color="g", lw=0.6); ax[0].axhline(cfg.px_out, color="r", lw=0.6)
    ax[1].plot(t, [r["gap_mm"] for r in log]); ax[1].set_ylabel("tips to block, mm")
    if cfg is not None and cfg.depth_on():
        ax[1].axhline(cfg.standoff_mm, color="g", lw=0.6)
    for j in range(4):
        u = np.array([r[f"u{j}"] for r in log])
        if np.isfinite(u).any():
            ax[2].plot(t, u - u[np.isfinite(u)][0], label=robot.JOINT_NAMES[j])
    ax[2].set_ylabel("command change, us"); ax[2].set_xlabel("s"); ax[2].legend(ncol=4, fontsize=8)
    ax[0].set_title(title); fig.tight_layout()
    return fig


# ============================================================================ sway and smoothing
def measure_sway(rig, joint, step_us=25.0, seconds=3.0, v=3000.0, a=30000.0, skip_s=0.10, say=print):
    """Step one joint quickly and watch the block swing in the picture afterwards (the block must be in view
    and still). Fits a damped sine to the swing along the direction the block moved: f_hz and zeta are what
    the sketch's SHAPE needs. The joint returns to where it was. Swing faster than half the camera's frame
    rate cannot be measured."""
    link = rig.link
    st = link.get_state()
    u0 = float(st.tgt[joint])
    if not (robot.MIN_US[joint] + 10 < u0 + step_us < robot.MAX_US[joint] - 10):
        step_us = -step_us
    link.cmd("STREAM 20")
    if control.wait_still(rig) is None:
        link.cmd("STREAM 50")
        raise RuntimeError("the block is not in view")
    link.cmd(f"VA {v:.0f} {a:.0f} {joint}")
    ts, ps, t_done = [], [], None
    _, t0, _ = rig.camera.read()
    link.send(f"TC {joint} {u0 + step_us:.1f}")
    t = t0
    try:
        while t - t0 < seconds:
            frame, t, _ = rig.camera.read()
            rig.poll()
            _, det = rig.detect(frame)
            ts.append(t - t0); ps.append((det.cx, det.cy) if det.found else (np.nan, np.nan))
            s = link.state
            if t_done is None and s is not None and abs(float(s.pos[joint]) - (u0 + step_us)) <= 0.5:
                t_done = t - t0
    finally:
        link.cmd("STREAM 50")
        link.cmd(f"VA 400 2000 {joint}")
        link.cmd(f"TC {joint} {u0:.1f}")
        robot.wait_done(link, rig.sleep)
    ts, ps = np.array(ts), np.array(ps)
    out = {"joint": joint, "t": ts, "p": ps, "step_us": step_us, "t_done": t_done}
    if t_done is None:
        say(f"{robot.JOINT_NAMES[joint]}: the step did not finish in {seconds:g} s"); return out
    ok = np.isfinite(ps[:, 0]) & (ts >= t_done + skip_s)
    if ok.sum() < 12:
        say(f"{robot.JOINT_NAMES[joint]}: the block left the picture during the step (try a smaller step_us)"); return out
    tail = ps[ok] - ps[ok][-max(3, ok.sum() // 4):].mean(axis=0)
    _, _, vt = np.linalg.svd(tail - tail.mean(axis=0), full_matrices=False)
    y = tail @ vt[0]
    out["pp_px"] = float(np.ptp(y))
    try:
        fit = control.fit_damped_sine(ts[ok], y)
    except ValueError as ex:
        say(f"{robot.JOINT_NAMES[joint]}: {ex}"); return out
    out["fit"] = fit; out["y"] = y; out["t_fit"] = ts[ok]
    say(f"{robot.JOINT_NAMES[joint]}: after the servo stopped the block swung {out['pp_px']:.1f} px peak to peak; "
        f"{fit['f_hz']:.2f} Hz, damping ratio {fit['zeta']:.2f} (fit error {fit['rms_resid']:.2f} px rms)")
    return out


def worth_shaping(sway, min_pp_px=3.0, max_resid_frac=0.25, f_range=(1.2, 12.0), min_cycles=2.0):
    """True when a sway measurement shows a clear, well-fitted swing of the frame: at least min_pp_px, the fit
    within max_resid_frac of it, a frequency a frame can have (a slower "swing" is the block or the hand moving),
    lightly damped, and at least min_cycles of it in the record."""
    f = sway.get("fit")
    if not f or "t_fit" not in sway:
        return False
    span = float(sway["t_fit"][-1] - sway["t_fit"][0])
    return bool(sway["pp_px"] >= min_pp_px and f["rms_resid"] <= max_resid_frac * sway["pp_px"] and f["zeta"] < 0.4
                and f_range[0] <= f["f_hz"] <= f_range[1] and f["f_hz"] * span >= min_cycles)


def set_shaping(link, shaping, say=print):
    """shaping: {joint: (f_hz, zeta)} switches the sketch's input shaping on for those joints; every other
    joint is switched off. {} or None: all off."""
    link.cmd("SHAPE * 0")
    for j, (f, z) in sorted((shaping or {}).items()):
        control.apply_shaping(link, [int(j)], float(f), float(z), say=lambda s: None)
    say("input shaping: " + (", ".join(f"{robot.JOINT_NAMES[int(j)]} {f:.2f} Hz / {z:.2f}" for j, (f, z) in
                                       sorted(shaping.items())) if shaping else "off"))


def check_firmware(hello, need="0.3"):
    """hello: the sketch's HELLO fields (['HELLO', name, version, protocol]). Raises with what to upload when it
    is not servo_bridge at `need` or later."""
    name, ver = (hello[1], hello[2]) if hello and len(hello) >= 3 else ("?", "0")
    num = lambda s: tuple(int(x) for x in str(s).split(".") if x.isdigit())
    if name != "servo_bridge" or num(ver) < num(need):
        raise RuntimeError(f"the board runs {name} {ver}; this notebook needs servo_bridge {need} or later "
                           "(limits sent by the notebook, input shaping). Upload studies/arm-precision/firmware/"
                           "servo_bridge/servo_bridge.ino with the Arduino IDE, close its Serial Monitor, run this cell again")
    return f"{name} {ver}"


# ============================================================================ notebook helpers
def describe_aim(F):
    a = F.aim_frac()
    return {0.0: "in the middle of the picture (the camera's axis)", 1.0: "on the gripper's axis"}.get(
        a, f"{a:.2f} of the way from the camera's axis to the gripper's")


def make_rig(session, color, method="blob", min_area=150):
    """A fresh rig from what the session has open now (camera and arm are opened if they are not)."""
    session.camera_on() if session.cam is None or not getattr(session.cam, "is_open", lambda: True)() else None
    lk = session.arm_on()
    if color is None:
        raise RuntimeError("no block color yet: run the color section first")
    rng = color.range() if hasattr(color, "range") else color
    return control.Rig(lk, session.cam, rng, method=method, min_area=min_area, sleep=session.sleep)


def watch(rig, mount, block_mm=0.0, seconds=8.0, center=None, width=960, show=True):
    """Live picture and thresholded picture side by side with the centroid marked, for `seconds` of camera time
    or until interrupted. Nothing moves. Returns (fraction of frames with the block, median distance from the
    lens in mm or None)."""
    widget = None
    if show:
        try:
            import ipywidgets
            from IPython.display import display
            widget = ipywidgets.Image(format="jpeg", width=width); display(widget)
        except Exception:                          # noqa: BLE001
            widget = None
    found, zs, t0, k = [], [], None, 0
    try:
        while True:
            frame, t, _ = rig.camera.read()
            rig.poll()
            t0 = t if t0 is None else t0
            mask, det = rig.detect(frame)
            found.append(det.found)
            H, W = frame.shape[:2]
            line = "no block in the color range"
            if det.found:
                line = f"block at {det.cx:.0f}, {det.cy:.0f} px, {det.area:.0f} px in the blob"
                if block_mm > 0:
                    zs.append(mount.f_at(W) * block_mm / max(math.sqrt(det.area), 1.0))
                    line += f", about {zs[-1]:.0f} mm from the lens"
            k += 1
            if widget is not None and k % 2 == 0:
                widget.value = vision.to_jpeg(vision.annotate(frame, mask, det, None, center, [line]), 70)
            if seconds is not None and t - t0 >= seconds:
                break
    except KeyboardInterrupt:
        pass
    return (float(np.mean(found)) if found else 0.0), (float(np.median(zs)) if zs else None)


def run_stage(session, color, mount, joints, name=None, seconds=60.0, block_mm=25.0, standoff_mm=40.0, tip_ahead_mm=15.0,
              shaping=None, center=None, offsets_deg=None, posture_deg=None, method="blob", min_area=150, record=None, save_dir="results",
              stamp="", say=print, show="inline", plot_it=True, **tune):
    """One following run with these joints: opens what is needed, sets the smoothing, follows until `seconds` or
    the stop button, leaves the arm holding, prints the summary, saves the log. Returns (log, config)."""
    stop_all()
    rig = make_rig(session, color, method, min_area)
    say("firmware: " + check_firmware(getattr(rig.link, "hello", None)))
    set_shaping(rig.link, shaping or {}, say=say)
    cfg = FollowConfig(joints=tuple(joints), block_mm=float(block_mm), standoff_mm=float(standoff_mm),
                       tip_ahead_mm=float(tip_ahead_mm), **tune)
    F = Follower(rig, mount, cfg, envelope=session.envelope, center=center, offsets_deg=offsets_deg, posture_deg=posture_deg)
    names = " + ".join(robot.JOINT_NAMES[j] for j in cfg.joints)
    where = describe_aim(F)
    say(f"following with {names}: {cfg.shape} held {where}" + (f", jaw tips {cfg.standoff_mm:.0f} mm short of it" if cfg.depth_on() else "")
        + (f"; stops after {seconds:g} s" if seconds else "") + "; the stop button (square) ends it, the arm holds")
    log = F.run(seconds=seconds, show=show, record=record)
    say(summary(log, cfg))
    tag = name or "".join(map(str, cfg.joints))
    path = F.save_log(os.path.join(save_dir, f"{stamp}_follow_{tag}.csv"))
    if path:
        say(f"log: {path}")
    if plot_it and log:
        try:
            import matplotlib.pyplot as plt
            plot(log, cfg, f"{names}"); plt.show()
        except Exception as ex:                    # noqa: BLE001
            say(f"(no plot: {ex})")
    return log, cfg
