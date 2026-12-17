"""Which squares and storage slots hold a piece, from the gripper camera at a few board-view poses: the check after a
magnet pick and place (armprec.magnet). The pieces held by the hung magnet hang below the gripper camera's picture,
so a dropped or missed piece is found on the mat instead (Tico, 2026-12-12).

    read(frame, res, spec, K, dist, ...)   {place: (state, fraction)}: "occupied", "empty", "hidden", "unclear", "out"
    plan_views(pp, ...)                    board-view poses (joint angles) that see every square and usable slot, with
                                           the hanging magnet clear of a king everywhere
    places(spec)                           the names and mat (X, Y) of the 32 squares and the usable slots

How a place is read: the outline of the lowest 8 mm of a standing piece there is laid into the picture by the tags'
pose, and the share of it that is not the bare mat (piecevision.mat_mask: brighter, darker or more colored than the printed
mat) is measured. Places are taken nearest the camera first; a place whose outline is mostly behind a nearer piece
that was found is "hidden" in this view. The lower part of the picture, where the jaws and the magnet are, is not
used.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import cv2
import numpy as np

from . import piecevision

OCCUPIED, EMPTY = 0.60, 0.35       # share of the read region that is not bare mat (a piece: about 1.0)
JAW_FRAC = 0.30                    # the lowest 30 % of the picture shows the jaws and the magnet
KING_UP, SINGLE_UP = 0.55, 0.25    # share of the king-only crescent that is not bare mat: a king, a single piece
LOW_MM = 8.0                       # a place is read on the lowest part of a piece there: a piece farther away
                                   # never overlaps it in the picture, a nearer one does (and is drawn whole)


def places(spec, slots=True):
    out = [(n, np.asarray(spec.square_center(n), float)) for n in range(1, 33)]
    if slots:
        out += [(s["name"], np.asarray(s["center"], float)) for s in spec.layout["slots"] if s.get("usable", True)]
    return out


def _poly_mask(polys, shape):
    m = np.zeros(shape[:2], np.uint8)
    for p in polys:
        p = np.asarray(p, float)
        if not np.isfinite(p).all() or np.abs(p).max() > 1e5:      # behind or beside the camera: not in the picture
            continue
        cv2.fillConvexPoly(m, np.round(np.asarray(p) * 16).astype(np.int32), 255, lineType=cv2.LINE_8, shift=4)
    return m


def _outline(T_cam_board, spec, K, dist, XY, piece, kind="single", level=0):
    T = np.asarray(T_cam_board, float) @ piecevision._T_board_piece(spec, XY, level * piece["pitch"])
    return T, piecevision.outline(T, K, dist, kind, piece)


def read(frame, res, spec, K, dist, piece, expected=None, names=None, jaw_frac=JAW_FRAC, min_px=150):
    """{place: (state, share)} for every place in view. expected: {place: checkers} (2 = a king), only to draw a
    king's outline where one is expected. names: the places to read (default: all)."""
    h, w = frame.shape[:2]
    mask = piecevision.mat_mask(frame, res, spec, K, dist)
    usable = np.zeros((h, w), np.uint8); usable[: int(h * (1 - jaw_frac))] = 255
    todo = []
    low = dict(piece, band=LOW_MM, height=LOW_MM + 0.01, shoulder_d=piece["d"] - 1.0, tip_d=piece["d"] - 1.0)
    for name, XY in places(spec):                                  # every place is read (a piece in front hides
        kind = "king" if (expected or {}).get(name, 1) >= 2 else "single"
        T, polys = _outline(res.T_cam_board, spec, K, dist, XY, low)          # read: the piece's lowest 8 mm
        _, whole = _outline(res.T_cam_board, spec, K, dist, XY, piece, kind)  # hides what is behind it
        todo.append((float(T[2, 3]), name, polys, whole))
    todo.sort(key=lambda t: t[0])                                   # nearest the camera first
    front = np.zeros((h, w), np.uint8)
    out = {}
    for _, name, polys, whole in todo:
        if not polys:
            out[name] = ("out", 0.0); continue
        m = _poly_mask(polys, (h, w))
        full = int(np.count_nonzero(m))
        inside = cv2.bitwise_and(m, usable)
        if full < min_px or np.count_nonzero(inside) < 0.6 * full:
            out[name] = ("out", 0.0); continue
        seen = cv2.bitwise_and(inside, cv2.bitwise_not(front))
        n = int(np.count_nonzero(seen))
        if n < 0.4 * full:
            out[name] = ("hidden", 0.0); continue
        share = float(np.count_nonzero(cv2.bitwise_and(seen, mask))) / n
        state = "occupied" if share >= OCCUPIED else "empty" if share <= EMPTY else "unclear"
        out[name] = (state, round(share, 2))
        if state != "empty":                                        # (grown a little: the tag pose is not exact)
            front = cv2.bitwise_or(front, cv2.dilate(_poly_mask(whole, (h, w)), np.ones((9, 9), np.uint8)))
    return out if names is None else {n: v for n, v in out.items() if n in names}


def kinds(frame, res, spec, K, dist, piece, names=None, jaw_frac=JAW_FRAC, readings=None, min_px=60):
    """Single or king at every occupied place in view, by height: the second piece of a king (its lowest 8 mm, the
    full diameter) is drawn where it would stand, the single piece's whole outline is taken out of it, and what is
    left (a crescent above and beside the single) is read like the board check reads a place: a king fills it, a single
    leaves it bare. Parts of it that a farther occupied place could fill are left out (the top of a king stands in
    front of what is behind it in the picture). Returns {place: (kind, share)}: kind "king", "single", "unclear" or
    "hidden"; places read empty or out are left out. readings: read()'s result for this frame (else it is read)."""
    h, w = frame.shape[:2]
    r = readings if readings is not None else read(frame, res, spec, K, dist, piece, jaw_frac=jaw_frac)
    mask = piecevision.mat_mask(frame, res, spec, K, dist)
    usable = np.zeros((h, w), np.uint8); usable[: int(h * (1 - jaw_frac))] = 255
    low = dict(piece, band=LOW_MM, height=LOW_MM + 0.01, shoulder_d=piece["d"] - 1.0, tip_d=piece["d"] - 1.0)
    P = dict(places(spec))
    depth = {}
    for name, XY in P.items():
        T, _ = _outline(res.T_cam_board, spec, K, dist, XY, low)
        depth[name] = float(T[2, 3])
    out = {}
    for name, (state, _) in r.items():
        if state not in ("occupied", "unclear") or (names is not None and name not in names):
            continue
        XY = P[name]
        _, up = _outline(res.T_cam_board, spec, K, dist, XY, low, level=1)     # the king's second piece
        _, one = _outline(res.T_cam_board, spec, K, dist, XY, piece)            # the single piece, whole
        if not up or not one:
            out[name] = ("hidden", 0.0); continue
        cres = cv2.bitwise_and(_poly_mask(up, (h, w)), cv2.bitwise_not(cv2.dilate(_poly_mask(one, (h, w)), np.ones((7, 7), np.uint8))))
        full = int(np.count_nonzero(cres))
        cres = cv2.bitwise_and(cres, usable)
        for other, (st, _) in r.items():                                      # farther pieces behind the crescent
            if other == name or st == "empty" or depth.get(other, 0) <= depth[name]:
                continue
            _, wo = _outline(res.T_cam_board, spec, K, dist, P[other], piece, "king")
            if wo:
                cres = cv2.bitwise_and(cres, cv2.bitwise_not(cv2.dilate(_poly_mask(wo, (h, w)), np.ones((7, 7), np.uint8))))
        n = int(np.count_nonzero(cres))
        if full < min_px or n < 0.35 * full:
            out[name] = ("hidden", 0.0); continue
        share = float(np.count_nonzero(cv2.bitwise_and(cres, mask))) / n
        out[name] = ("king" if share >= KING_UP else "single" if share <= SINGLE_UP else "unclear", round(share, 2))
    return out


def combine(readings):
    """One state per place from several views: a clear reading wins over hidden/out; two clear readings that
    disagree give "unclear"."""
    out = {}
    for r in readings:
        for name, (state, share) in r.items():
            if state in ("hidden", "out"):
                out.setdefault(name, (state, share)); continue
            old = out.get(name)
            if old is None or old[0] in ("hidden", "out"):
                out[name] = (state, share)
            elif old[0] != state:
                out[name] = ("unclear", share)
    return out


def _model_view(pp, q):
    """T_cam_board by the arm model at joint angles q."""
    T0c = pp.model_T05(q) @ pp.T5c
    return np.linalg.inv(T0c) @ pp.T0b


def _place_points(pp):
    """Every place's single-piece outline points in the mat's target frame, stacked (cached: the planner projects them
    for thousands of poses)."""
    key = (id(pp.spec), id(pp.piece))
    c = getattr(pp, "_place_pts", None)
    if c is None or c[0] != key:
        P = np.vstack(piecevision.parts("single", pp.piece))
        P = np.c_[P, np.ones(len(P))]
        names, pts = [], []
        for name, XY in places(pp.spec):
            names.append(name)
            pts.append((piecevision._T_board_piece(pp.spec, XY, 0.0) @ P.T)[:3].T)
        c = (key, names, np.stack(pts))                      # (places, points, 3)
        pp._place_pts = c
    return c[1], c[2]


def visible(pp, q, names=None, jaw_frac=JAW_FRAC, margin_px=8):
    """The places whose whole single-piece outline is in the usable picture at q, by the arm model (all places
    projected in one call: 2026-12-17, the planning took 20-35 s with one projection per place and part)."""
    w, h = pp.intr.size
    Tcb = _model_view(pp, q)
    allnames, pts = _place_points(pp)
    n, m, _ = pts.shape
    pc = pts.reshape(-1, 3) @ Tcb[:3, :3].T + Tcb[:3, 3]
    front = (pc[:, 2] >= 12.0).reshape(n, m).all(axis=1)
    if not front.any():
        return set()
    uv, _ = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), pp.K, pp.dist)
    uv = uv.reshape(n, m, 2)
    out = set()
    for i, name in enumerate(allnames):
        if not front[i] or (names is not None and name not in names):
            continue
        P = uv[i]
        if not np.isfinite(P).all():
            continue
        c = P.mean(0)
        if (P[:, 0].min() > margin_px and P[:, 0].max() < w - margin_px and P[:, 1].min() > margin_px
                and c[1] < h * (1 - jaw_frac) - 0.25 * (P[:, 1].max() - P[:, 1].min())):    # 3/4 of it above the jaws
            out.add(name)
    return out


def magnet_clear(pp, q, clear_mm=10.0, reach_mm=26.0):
    """By the arm model: the hanging magnet (and what it holds) is clear_mm above a king over any place within
    reach_mm of it (a piece's radius plus the cup's), and clear_mm above the mat elsewhere."""
    A = (pp.model_T05(q) @ np.r_[pp.v5, 1.0])[:3]
    face = pp.magnet_face_mm(q)
    if face < clear_mm:
        return False
    near = any(np.hypot(*(pp.base(XY, 0.0)[:2] - A[:2])) < reach_mm for _, XY in places(pp.spec))
    return (not near) or face >= pp.head_top(0, 2) + clear_mm


def plan_views(pp, max_views=8, aways=(170.0, 190.0, 210.0, 230.0, 250.0), heights=(60.0, 80.0, 110.0, 140.0, 170.0),
               clear_mm=10.0, reach=None):
    """Board-view poses (joint angles), fewest first, that together see every square and usable slot by the arm
    model, each with the hanging magnet at least clear_mm above a king (pp.magnet_face_mm). Returns
    (views, {place: index of the first view that sees it}, places seen by none)."""
    from .pickplace import PickPlace
    cands = []
    for name, XY in places(pp.spec):
        P = pp.base(XY, 0.0)
        for away in aways:
            q = PickPlace.look_pose(pp, P, away)
            if q is None or pp.S.envelope.problems(q) or not magnet_clear(pp, q, clear_mm):
                continue
            v = visible(pp, q)
            if v:
                cands.append((q, v))
    near_x = min(XY[0] for _, XY in places(pp.spec, slots=False))     # the row nearest the base
    grip_at = [XY for _, XY in places(pp.spec, slots=False)]
    grip_at += [np.array([near_x - d, y]) for d in (30.0, 50.0, 70.0) for y in (-100.0, -50.0, 0.0, 50.0, 100.0)]
    for XY in grip_at:                                        # and the gripper over the mat or between it and the base,
        for H in heights:                                     # looking out: the rows nearest the base
            for phi in range(-90, -24, 5):
                q = pp.pose_at(pp.base(XY, H), phi)
                if q is None or pp.S.envelope.problems(q) or not magnet_clear(pp, q, clear_mm):
                    continue
                v = visible(pp, q)
                if v:
                    cands.append((q, v))
    # and the arm folded back over its own base, camera looking down the mat: the only poses that show the row
    # nearest the base above the jaws with the magnet off the mat (2026-12-14: squares 26-32 were read from no view)
    for b in range(-60, 61, 10):
        for sh in range(130, 156, 5):
            for el in range(-115, -94, 5):
                for wr in range(-95, -74, 5):
                    q = np.array([b, sh, el, wr, 0.0], float)
                    try:
                        if pp.S.envelope.problems(q) or not magnet_clear(pp, q, clear_mm):
                            continue
                    except ValueError:                        # outside a joint's limits
                        continue
                    v = visible(pp, q)
                    if v:
                        cands.append((q, v))
    allp = {n for n, _ in places(pp.spec)}
    left, views, where = set(allp), [], {}
    while left and len(views) < max_views and cands:
        i = max(range(len(cands)), key=lambda k: len(cands[k][1] & left))
        q, v = cands[i]
        if not v & left:
            break
        if reach is not None and not reach(q):        # the arm cannot get there and back with the magnet clear
            cands.pop(i)
            continue
        views.append(q)
        for n in v & left:
            where[n] = len(views) - 1
        left -= v
    return views, where, sorted(left, key=str)
