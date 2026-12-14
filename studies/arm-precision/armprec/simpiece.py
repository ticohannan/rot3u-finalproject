"""Checkers pieces for the simulated arm (DD-PREC, PP-9): where they stand, what the jaws do to them, and how
they look to the simulated gripper camera (simcam.SimBoardCamera(pieces=...)).

Rules, deliberately simple:

  gripped    the jaws close to the piece's width with its axis between the pads (along the gripper) and at least
             `min_contact_mm` of the pads' height on its band (the pads are tilted with the gripper, so the strip
             they touch is taller at steep pitches): the piece is centered across the jaws and from then on moves
             with them.
             Its place along the gripper stays where it was when the jaws closed.
  knocked    the jaws come down or close with a pad on top of the piece or outside it: the piece is pushed aside.
  released   the jaws open: the piece comes down where it is. Tilted (the gripper's pitch differs from the pitch it
             was picked at), its lower edge lands first and it rocks upright about that point, so it ends up
             shifted; tilted more than `topple_deg`, it falls over.
  stacked    released over a standing piece, it seats (a king) when its axis is within `seat_mm` of the other's
             and it is tilted less than `seat_tilt_deg`; otherwise it slides off and lies beside it.
  riding     the top piece of a king is not attached: it stays on while the stack is tilted less than
             `ride_tilt_deg`, and falls off beyond that.

The numbers are assumptions for exercising the code, not measurements of real pieces.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from . import piecevision
from .gripper import JawModel

R = piecevision.S40["d"] / 2.0
PITCH = piecevision.S40["pitch"]


def _upright(x, y, z):
    T = np.eye(4); T[:3, 3] = (x, y, z)
    return T


class Piece:
    def __init__(self, name, T):
        self.name, self.T = name, np.asarray(T, float)
        self.state = "standing"            # standing, held, toppled
        self.on = None                     # the piece this one is seated on
        self.T5 = None                     # pose in frame 5 while held
        self.events = []

    @property
    def xy(self):
        return self.T[:2, 3].copy()

    def tilt_deg(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, float(self.T[2, 2])))))


class PieceSim:
    def __init__(self, face_z_mm, jaw: JawModel = None, topple_deg=35.0, seat_mm=2.5, seat_tilt_deg=12.0,
                 ride_tilt_deg=30.0, noise_mm=0.2, color_hsv=(4, 210, 200), seed=5, min_contact_mm=3.0):
        self.face = float(face_z_mm)
        self.jaw = jaw or JawModel()
        self.topple, self.seat_mm, self.seat_tilt, self.ride_tilt = topple_deg, seat_mm, seat_tilt_deg, ride_tilt_deg
        self.noise = noise_mm
        self.min_contact_mm = min_contact_mm
        self.color_hsv = color_hsv
        self.rng = np.random.default_rng(seed)
        self.pieces = []
        self._gap = None
        self.log = []

    # ------------------------------------------------------------------ set-up
    def add(self, x, y, on=None, name=None):
        """A piece standing at base (x, y) on the mat, or seated on the piece `on`."""
        p = Piece(name or f"p{len(self.pieces) + 1}", _upright(x, y, self.face))
        if on is not None:
            p.T = on.T.copy(); p.T[:3, 3] += PITCH * on.T[:3, 2]; p.on = on
        self.pieces.append(p)
        return p

    def top_of(self, p):
        return next((q for q in self.pieces if q.on is p), None)

    def _say(self, p, what):
        p.events.append(what); self.log.append((p.name, what))

    # ------------------------------------------------------------------ one step
    def step(self, T05, grip_us):
        """Bring the pieces up to date with the gripper at T05 (true pose of frame 5) and the gripper pulse."""
        T05 = np.asarray(T05, float)
        gap = self.jaw.gap(grip_us)
        was = gap if self._gap is None else self._gap
        tip = self.jaw.tip_z5(grip_us)
        g5 = self.jaw.grasp_5()
        T50 = np.linalg.inv(T05)
        for p in self.pieces:
            if p.state == "held":
                if gap > 2 * R + 0.6:
                    self._release(p)
                else:
                    p.T = T05 @ p.T5
                    top = self.top_of(p)
                    if top is not None:
                        top.T = p.T.copy(); top.T[:3, 3] += PITCH * p.T[:3, 2]
                        if p.tilt_deg() > self.ride_tilt:
                            top.on = None; self._fall(top, "fell off the piece under it")
                continue
            if p.state != "standing" or p.on is not None and p.on.state == "held":
                continue
            o5, a5 = (T50 @ p.T)[:3, 3], (T50 @ p.T)[:3, 2]            # the piece's bottom center and axis in frame 5
            if abs(a5[0]) < 0.2:
                continue
            s = (g5[0] - o5[0]) / a5[0]                               # height on the piece where the pads' mid plane cuts its axis
            c = o5 + s * a5
            lo, hi = -self.jaw.stack_mm, piecevision.S40["band"] + self.jaw.stack_mm
            in_reach = lo < s < hi and tip - self.jaw.pad_len_mm - R < c[2] < tip + R
            if not in_reach:
                continue
            half = gap / 2.0
            closing = was > gap + 1e-6
            over = abs(c[1]) - (half - R)                              # how far a pad's face is inside the piece
            if gap > 2 * R + 0.3:
                if over > (0.0 if closing else 1.0) and abs(c[1]) < half + self.jaw.tip_width_mm + R and gap <= was + 1e-6:
                    self._push(p, T05, np.sign(c[1]) * over, None if closing else "a jaw came down on it")
                continue
            if was > 2 * R + 0.3:                                      # the jaws have just closed to the piece's width
                t = self.jaw.contact_height_mm(math.degrees(math.asin(max(-1.0, min(1.0, float(T05[2, 2]))))))
                on_band = min(s + t / 2, piecevision.S40["band"] - 0.5) - max(s - t / 2, 0.4) >= self.min_contact_mm
                on_pad = tip - self.jaw.pad_len_mm <= c[2] <= tip
                if on_band and on_pad and abs(c[1]) <= 1.5:
                    T5 = T50 @ p.T
                    T5[:3, 3] -= np.array([0.0, c[1], 0.0])            # the jaws center it
                    p.T5, p.state = T5, "held"
                    p.on = None
                    self._say(p, f"gripped {s:.1f} mm up, {tip - c[2]:.1f} mm behind the tips")
                else:
                    self._push(p, T05, 0.0, (f"the jaws closed on it off the pads (its axis {tip - c[2]:.1f} mm behind the tips, {c[1]:+.1f} mm across)"
                                             if on_band else f"the jaws closed off its band ({s:.1f} mm up)"))
        self._gap = gap

    # ------------------------------------------------------------------ what happens to a piece
    def _push(self, p, T05, across_mm, why):
        side = T05[:3, 1] * np.array([1, 1, 0]); side /= np.linalg.norm(side) + 1e-9
        fwd = T05[:3, 2] * np.array([1, 1, 0]); fwd /= np.linalg.norm(fwd) + 1e-9
        shift = side * (-across_mm if across_mm else 0.0) + fwd * (0.0 if across_mm else 6.0)
        p.T[:3, 3] += shift
        top = self.top_of(p)
        if top is not None:
            top.T[:3, 3] += shift
        if why:                                                        # (closing jaws centering a piece is not a knock)
            self._say(p, f"knocked: {why}")

    def _fall(self, p, why):
        p.state = "toppled"
        p.T[2, 3] = self.face
        self._say(p, f"toppled: {why}")

    def _release(self, p):
        p.state, p.T5 = "standing", None
        tilt = p.tilt_deg()
        c, ax = p.T[:3, 3].copy(), p.T[:3, 2].copy()
        e = np.array([0.0, 0.0, -1.0]) - (-ax[2]) * ax                 # down, within the piece's bottom plane
        if np.linalg.norm(e) > 1e-6:
            e /= np.linalg.norm(e)
            pivot = c + R * e                                          # the lowest point of its bottom edge
            eh = e[:2] / (np.linalg.norm(e[:2]) + 1e-9)
            xy = pivot[:2] - R * eh                                    # upright again about that point
        else:
            xy = c[:2]
        xy = xy + self.rng.normal(0, self.noise, 2)
        top = self.top_of(p)
        under = None
        for q in self.pieces:
            if q is not p and q is not top and q.state == "standing" and self.top_of(q) is None \
                    and np.hypot(*(q.xy - xy)) < 2 * R - 3 and c[2] > q.T[2, 3] + PITCH - 4:
                under = q
        if tilt > self.topple:
            p.T = _upright(xy[0], xy[1], self.face); self._fall(p, f"released tilted {tilt:.0f} deg")
        elif under is not None:
            off = float(np.hypot(*(under.xy - xy)))
            if off <= self.seat_mm and tilt <= self.seat_tilt:
                p.T = _upright(under.T[0, 3], under.T[1, 3], under.T[2, 3] + PITCH); p.on = under
                self._say(p, f"seated on {under.name} ({off:.1f} mm off center)")
            else:
                d = (xy - under.xy) / (off + 1e-9)
                p.T = _upright(*(under.xy + d * (2 * R + 2)), self.face)
                self._fall(p, f"slid off {under.name} ({off:.1f} mm off center, tilted {tilt:.0f} deg)")
        else:
            p.T = _upright(xy[0], xy[1], self.face)
            self._say(p, f"released tilted {tilt:.1f} deg, landed {np.hypot(*(xy - c[:2])):.1f} mm from where it was held")
        if top is not None:
            if p.state == "standing":
                top.T = p.T.copy(); top.T[2, 3] += PITCH
            else:
                top.on = None; self._fall(top, "the piece under it fell")

    # ------------------------------------------------------------------ the picture
    def draw(self, img, T_cam_0, K, T05, grip_us):
        """Paint the pieces and the jaw tips into the camera's picture (BGR), farthest first."""
        def bgr(v_scale):
            h, s, v = self.color_hsv
            return tuple(int(x) for x in cv2.cvtColor(np.uint8([[[h, s, int(v * v_scale)]]]), cv2.COLOR_HSV2BGR)[0, 0])
        dist = np.zeros(5)

        def paint(p):
            Tcp = T_cam_0 @ p.T
            if p.state == "toppled":                                   # lying on its side
                lay = np.eye(4); lay[:3, :3] = cv2.Rodrigues(np.array([math.pi / 2, 0, 0]))[0]; lay[2, 3] = R
                Tcp = T_cam_0 @ _upright(p.T[0, 3], p.T[1, 3], self.face) @ lay
            polys = piecevision.outline(Tcp, K, dist)
            for poly, shade in zip(polys, (0.8, 1.0)):
                cv2.fillConvexPoly(img, np.round(poly * 16).astype(np.int32), bgr(shade), lineType=cv2.LINE_AA, shift=4)
        depth = lambda p: float((T_cam_0 @ p.T)[2, 3])
        free = sorted([p for p in self.pieces if p.state != "held" and not (p.on is not None and p.on.state == "held")],
                      key=depth, reverse=True)
        for p in free:
            paint(p)
        Tc5 = T_cam_0 @ np.asarray(T05, float)
        for lo, hi in self.jaw.finger_boxes_5(grip_us):
            C = np.array([[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
            pc = (Tc5 @ C.T)[:3].T
            if (pc[:, 2] > 5).all():
                uv = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
                cv2.fillConvexPoly(img, np.round(cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2) * 16).astype(np.int32),
                                   (190, 190, 190), lineType=cv2.LINE_AA, shift=4)
        for p in [q for q in self.pieces if q.state == "held"]:
            paint(p)
            top = self.top_of(p)
            if top is not None:
                paint(top)
        return img
