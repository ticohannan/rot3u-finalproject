"""What the gripper camera sees of a piece held by the hung magnet, by hanger design and gripper pitch.

The magnet hangs by gravity, so in the gripper's own frame (frame 5) the held stack's place depends only on the
gripper's pitch, not on where the arm is: one table per design covers the whole board.

    python visibility.py            table for the hanger as built (0.3.0) and the boom candidates, and a search

For each design and pitch: the share of the held stack's outline (single T40, king) the camera sees past the magnet
and cup, the hanger strip, the boom and the jaws; its size in the picture; how far the stack's bottom moves in the
picture per degree of lean (the leads push the stack off plumb, away from the base); and the same for a piece standing
on the mat 30 mm under the magnet's face (the target at the hover pose).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

import hanger as h
from armprec.pickplace import R05

PIECE_R = 12.5
SINGLE_H, KING_H = 22.9, 36.8          # T40 rev B: head top above the mat, single and king
CUP_R, CUP_BELOW = 12.0, 8.4           # cone cup 0.4.0: outer radius, rim below the magnet's face
PAD = 400                              # canvas margin round the picture, px
W, H = h.CAM_SIZE
PITCHES = tuple(range(-90, -19, 10))


def _ring(c, axis, r, n=20):
    """n points of a circle of radius r about c, in the plane square to axis."""
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    u = np.cross(a, [0.0, 1.0, 0.0])
    if np.linalg.norm(u) < 1e-6:
        u = np.cross(a, [1.0, 0.0, 0.0])
    u /= np.linalg.norm(u); v = np.cross(a, u)
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return c + r * (np.outer(np.cos(t), u) + np.outer(np.sin(t), v))


def _cyl(c0, c1, r):
    return np.vstack([_ring(c0, c1 - c0, r), _ring(c1, c1 - c0, r)])


class View:
    """The camera's picture of points given in frame 5."""

    def __init__(self, rig=None):
        self.rig = rig or h.Rig()
        self.Tc5 = np.linalg.inv(self.rig.T5c)

    def uv(self, P5):
        Pc = (self.Tc5 @ np.c_[P5, np.ones(len(P5))].T)[:3].T
        if (Pc[:, 2] <= 8).any():
            return None
        n = Pc[:, :2] / Pc[:, 2:3]
        if (np.hypot(n[:, 0], n[:, 1]) > 1.3).any():           # outside what the lens model holds for
            return None
        uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), h.CAM_K, h.CAM_DIST)
        return uv.reshape(-1, 2)

    def mask(self, P5):
        m = np.zeros((H + 2 * PAD, W + 2 * PAD), np.uint8)
        uv = self.uv(P5)
        if uv is not None:
            hull = cv2.convexHull((uv + PAD).astype(np.float32))
            cv2.fillConvexPoly(m, np.round(hull).astype(np.int32), 255)
        return m, uv


def boom_points(ds):
    """The tip bracket: the tab on the jaw's outer face and the arm to the axle boss, frame 5."""
    c, a = ds.tip_center(), ds.axle()
    j = ds.jaw
    ys = sorted([ds.outer_y(), ds.outer_y() + ds.side * ds.plate_t])
    top_x = j.stack_mid_x5 + j.stack_mm / 2.0
    pts = [[x, y, z] for x in (c[0] - ds.plate_t, top_x) for y in ys for z in (c[2] - 7.0, ds.tip_front())]
    for y in ys:
        pts += _ring(np.array([a[0], y, a[2]]), [0, 1, 0], 5.5, 12).tolist()
    return np.array(pts)


def look(view: View, ds, phi, checkers=1, lean_deg=0.0, target_gap=None):
    """One picture: the held stack (or, with target_gap, a single piece standing that far under the magnet's face)
    against everything of the gripper in front of it. Returns a dict."""
    R = R05(0.0, float(phi), h.ROLL_DEG)
    g = R.T @ np.array([0.0, 0.0, -1.0])                 # down, in frame 5
    out = R.T @ np.array([1.0, 0.0, 0.0])                # away from the base, level
    a = math.radians(lean_deg)
    d = g * math.cos(a) + out * math.sin(a)              # the hang line
    A = ds.magnet_5()                                    # on the magnet's axis at the axle's height
    face = A + ds.hang * d
    occ = np.zeros((H + 2 * PAD, W + 2 * PAD), np.uint8)
    parts = [_cyl(face, face + CUP_BELOW * d, CUP_R), _cyl(face, face - h.MAGNET_H * d, h.MAGNET_D / 2 + 0.5)]
    sy = ds.strip_y()
    As = np.array([A[0], sy, A[2]])
    parts.append(np.vstack([_ring(As, [0, 1, 0], 5.0, 10), _ring(As + (ds.hang - h.MAGNET_H) * d, [0, 1, 0], 5.0, 10),
                            [face - h.MAGNET_H * d]]))
    parts.append(boom_points(ds))
    for lo, hi in ds.jaw.finger_boxes_5(ds.jaw_us):
        parts.append(np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]))
    for P in parts:
        m, _ = view.mask(P)
        occ |= m
    if target_gap is None:
        Hs = SINGLE_H if checkers == 1 else KING_H
        top, bot = face + 2.6 * d, face + Hs * d
    else:                                                # a piece standing on the mat under the magnet (plumb)
        top, bot = face + target_gap * g, face + (target_gap + SINGLE_H) * g
    stack, uv = view.mask(_cyl(top, bot, PIECE_R))
    total = int(np.count_nonzero(stack))
    if total == 0:
        return dict(frac=0.0, px=0, total=0, bottom=None)
    inpic = np.zeros_like(stack); inpic[PAD:PAD + H, PAD:PAD + W] = 255
    seen = stack & ~occ & inpic
    b = view.uv(np.array([bot]))
    return dict(frac=float(np.count_nonzero(seen)) / total, px=int(np.count_nonzero(seen)), total=total,
                bottom=None if b is None else b[0])


def row(view, ds, phi):
    s, k = look(view, ds, phi, 1), look(view, ds, phi, 2)
    t = look(view, ds, phi, target_gap=30.0)
    sens = None
    k3 = look(view, ds, phi, 2, lean_deg=3.0)
    if k["bottom"] is not None and k3["bottom"] is not None:
        sens = float(np.linalg.norm(k3["bottom"] - k["bottom"])) / 3.0
    return dict(phi=phi, single=s["frac"], single_px=s["px"], king=k["frac"], king_px=k["px"], target=t["frac"],
                target_px=t["px"], px_per_deg=sens)


def table(view, ds, pitches=PITCHES):
    return [row(view, ds, p) for p in pitches]


def score(rows, need_px=1500, need_frac=0.30):
    """How many pitches show enough of a held single piece and of a held king."""
    ok = lambda f, px: f >= need_frac and px >= need_px
    return (sum(ok(r["single"], r["single_px"]) and ok(r["king"], r["king_px"]) for r in rows),
            sum(r["target"] >= 0.5 for r in rows))


def show(name, rows):
    print(f"{name}\n  pitch  single  (px)   king  (px)   target-on-mat  px/deg of lean")
    for r in rows:
        s = "  -  " if r["px_per_deg"] is None else f"{r['px_per_deg']:4.1f}"
        print(f"  {r['phi']:4d}   {100 * r['single']:4.0f}% {r['single_px']:6d}  {100 * r['king']:4.0f}% {r['king_px']:6d}"
              f"      {100 * r['target']:4.0f}%          {s}")


def search(view, say=print):
    out = []
    for ahead in (30.0, 45.0, 60.0, 75.0, 90.0):
        for up in (0.0, 10.0, 20.0, 30.0, 40.0):           # axle above the bottom of the finger plates (+x5)
            for hang in (38.0, 50.0, 62.0):
                ds = h.Design(ahead=ahead, below=-up, hang=hang)
                rows = table(view, ds)
                sc = score(rows)
                out.append((sc, ahead, up, hang, rows))
    out.sort(key=lambda t: (-t[0][0], -t[0][1], t[1] + t[2]))
    for sc, ahead, up, hang, _ in out[:12]:
        say(f"ahead {ahead:.0f} up {up:.0f} hang {hang:.0f}: held piece seen at {sc[0]} of {len(PITCHES)} pitches, "
            f"target under the magnet at {sc[1]}")
    return out


if __name__ == "__main__":
    v = View()
    show("hanger 0.3.0 (ahead 30, up 0, hang 38)", table(v, h.Design()))
    search(v)
