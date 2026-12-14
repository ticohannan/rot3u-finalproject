"""Where a checkers piece is, from one picture of the gripper camera (DD-PREC, PP-3).

The piece (S40: a 25 mm band 12 mm tall with a 40 deg cone on a shoulder; a king is two stacked) is found by its
color. Its place is then fitted so that the outline the piece would have in the picture, from the camera's pose and
the piece's known shape, lies on the outline seen. Two cases:

    on_mat()    the piece stands on the play mat (or on another piece). The camera's pose comes from the mat's
                AprilTags in the same picture (targets.PoseMeter), so the answer is in the mat's own coordinates
                and does not depend on the arm model.
    in_hand()   the piece is between the jaws. The camera's pose against the gripper is its mount, so the answer
                is where the piece sits in the gripper: along it and across it, from where it should be.

Only outline points that belong to the piece are used: not those at the picture's edge (the piece is cut off
there) and not those where a finger covers it. The fit's leftover (rms, pixels) says how well an upright piece
explains the picture; a piece lying on its side leaves a large one.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import dataclasses
import math

import cv2
import numpy as np

from rot3u_demo4 import vision

S40 = dict(d=25.0, band=12.0, chamfer_bottom=0.4, chamfer_top=0.5, shoulder_d=21.0, tip_d=4.0, height=22.13, pitch=12.0)
# T40 rev B (studies/magnet-pickup/hanger/t40.py): the S40 for a #8-32 truss-head screw, head up. height: the tip flat
# (the plastic); head_top: the screw head's top; pitch = stack: one piece's lowest point to the next one's in a king
# (standing on its shoulders)
T40 = dict(d=25.0, band=13.90, chamfer_bottom=0.4, chamfer_top=0.5, shoulder_d=21.0, tip_d=10.26, height=20.30, pitch=13.90,
           head_d=9.66, head_top=22.90, stack=13.90)


def _ring(r, z, n):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[r * np.cos(a), r * np.sin(a), np.full(n, float(z))]


def parts(kind="single", piece=None, n=40):
    """The piece as convex parts (each a set of points, piece frame: origin at the bottom center, z up the axis):
    the band and the cone, twice for a king. Their outlines together are the piece's outline from any side."""
    p = dict(S40, **(piece or {}))
    r = p["d"] / 2.0
    band = np.vstack([_ring(r - p["chamfer_bottom"], 0.0, n), _ring(r, p["chamfer_bottom"], n),
                      _ring(r, p["band"] - p["chamfer_top"], n), _ring(r - p["chamfer_top"], p["band"], n)])
    cone = np.vstack([_ring(p["shoulder_d"] / 2.0, p["band"], n), _ring(p["tip_d"] / 2.0, p["height"], n)])
    out = [band, cone]
    if kind == "king":
        up = np.array([0.0, 0.0, p["pitch"]])
        out += [band + up, cone + up]
    return out


def outline(T_cam_piece, K, dist, kind="single", piece=None):
    """The piece's parts as polygons in the picture (list of N x 2); a part that reaches behind the lens (the top
    of a king held in the jaws) is left out; [] when no part is in front of it."""
    polys = []
    for P in parts(kind, piece):
        pc = (T_cam_piece @ np.c_[P, np.ones(len(P))].T)[:3].T
        if (pc[:, 2] < 12.0).any():
            continue
        uv, _ = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), K, dist)
        polys.append(cv2.convexHull(uv.reshape(-1, 2).astype(np.float32)).reshape(-1, 2))
    return polys


def _fill(polys, shape, shift=(0, 0)):
    m = np.zeros(shape, np.uint8)
    for p in polys:
        cv2.fillConvexPoly(m, np.round((p - np.asarray(shift)) * 16).astype(np.int32), 255, lineType=cv2.LINE_8, shift=4)
    return m


def _near_model(mask, polys, grow=0.45):
    """The mask, kept only around where the piece is expected (its modelled outline grown by `grow` of its size), so
    another piece of the same color beside it, or touching it in the picture, is not taken for part of it."""
    if not polys:
        return mask
    m = _fill(polys, mask.shape)
    r = int(max(6, grow * math.sqrt(max(cv2.countNonZero(m), 1))))
    return cv2.bitwise_and(mask, cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))))


def _blob(mask, near=None, min_area=120):
    """The piece's blob: the largest one, or the one nearest `near` (x, y) among those of at least a third its size."""
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        return None
    areas = stats[1:, cv2.CC_STAT_AREA].astype(float)
    big = [i for i in range(len(areas)) if areas[i] >= max(min_area, areas.max() / 3.0)]
    if not big:
        return None
    i = max(big, key=lambda k: areas[k]) if near is None else min(big, key=lambda k: np.hypot(*(cents[k + 1] - near)))
    return (labels == i + 1).astype(np.uint8) * 255, float(areas[i]), cents[i + 1].copy()


def _fit(mask, K, dist, pose_fn, x0, kind, piece, exclude=(), iters=10, step=0.4, sigma_mm=None):
    """Least squares on the signed distance from the seen outline's points to the modelled outline, over the
    numbers pose_fn(*x) -> T_cam_piece takes (two or three). sigma_mm: per number, how far from x0 it is expected to
    be (None: free); it keeps a number the outline hardly shows from running away. Returns (x, rms_px, points used,
    polygons)."""
    H, W = mask.shape
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return None
    pts = max(cs, key=len).reshape(-1, 2).astype(np.float32)
    keep = (pts[:, 0] > 2) & (pts[:, 0] < W - 3) & (pts[:, 1] > 2) & (pts[:, 1] < H - 3)
    for poly in exclude:
        hull = np.asarray(poly, np.float32).reshape(-1, 1, 2)
        keep &= np.array([cv2.pointPolygonTest(hull, (float(x), float(y)), True) < -3.0 for x, y in pts])
    pts = pts[keep]
    if len(pts) < 25:
        return None
    pts = pts[:: max(1, len(pts) // 240)]
    x0_, y0_ = np.floor(pts.min(0)).astype(int) - 40
    x1_, y1_ = np.ceil(pts.max(0)).astype(int) + 40
    shape = (int(y1_ - y0_), int(x1_ - x0_))

    def resid(x):
        polys = outline(pose_fn(*x), K, dist, kind, piece)
        if not polys:
            return None, polys
        m = _fill(polys, shape, (x0_, y0_))
        sd = cv2.distanceTransform(255 - m, cv2.DIST_L2, 5) - cv2.distanceTransform(m, cv2.DIST_L2, 5)
        r = cv2.remap(sd, (pts[:, 0] - x0_).astype(np.float32).reshape(-1, 1), (pts[:, 1] - y0_).astype(np.float32).reshape(-1, 1), cv2.INTER_LINEAR,
                      borderMode=cv2.BORDER_REPLICATE).ravel()
        return r.astype(float), polys

    x = np.asarray(x0, float)
    x00, n = x.copy(), len(x)
    r, polys = resid(x)
    if r is None:
        return None
    lam = np.array([0.0 if (sigma_mm is None or sg is None) else len(pts) / float(sg) ** 2 for sg in (sigma_mm or [None] * n)])
    for it in range(iters):
        J = np.zeros((len(r), n))
        for k in range(n):
            d = np.zeros(n); d[k] = step
            rp, _ = resid(x + d); rm, _ = resid(x - d)
            if rp is None or rm is None:
                return None
            J[:, k] = (rp - rm) / (2 * step)
        w = 1.0 / np.maximum(1.0, np.abs(r) / 2.5)                    # Huber: points far off the outline count less,
        if it >= 3:
            w = np.where(np.abs(r) > 6.0, 0.0, w)                      # and after a few rounds not at all (another
            if (w > 0).sum() < 20:                                     # piece touching this one in the picture)
                break
        A = J.T @ (J * w[:, None]) + 1e-6 * np.eye(n) + np.diag(lam)
        dx = np.linalg.solve(A, -J.T @ (w * r) - lam * (x - x00))
        dx = dx * min(1.0, 6.0 / (np.linalg.norm(dx) + 1e-9))
        rn, pn = resid(x + dx)
        if rn is None:
            break
        if np.sum(np.minimum(rn ** 2, 25.0)) > np.sum(np.minimum(r ** 2, 25.0)) + 1e-9 and np.linalg.norm(dx) < 0.05:
            break
        x, r, polys = x + dx, rn, pn
        if np.linalg.norm(dx) < 0.01:
            break
    used = np.abs(r) <= 6.0
    if used.sum() >= max(20, 0.6 * len(r)):                            # leftover over the points that belong to the piece
        return x, float(np.sqrt(np.mean(r[used] ** 2))), int(used.sum()), polys
    return x, float(np.sqrt(np.mean(np.minimum(r ** 2, 100.0)))), int(len(pts)), polys


def _T_board_piece(spec, XY, z_mm):
    """Piece frame -> the target frame of the mat (origin at a corner, z into the table): the piece upright at mat
    (X, Y), its bottom z_mm above the mat's face."""
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T[:3, 3] = spec.to_target([XY], z_mm)[0]
    return T


def _ray_to_plane(uv, K, dist, T_cam_frame, z_frame):
    """Where the picture point uv meets the plane z = z_frame of a frame (T_cam_frame: frame -> camera): (x, y) there."""
    n = cv2.undistortPoints(np.array([[uv]], np.float64), K, dist).ravel()
    T = np.linalg.inv(T_cam_frame)
    o, d = T[:3, 3], T[:3, :3] @ np.array([n[0], n[1], 1.0])
    s = (z_frame - o[2]) / d[2]
    return (o + s * d)[:2]


GATE_STD = (5.0, 28.0, 35.0)     # least spread (H, S, V) a piece's color is looked for with: see gate()


def gate(color):
    """The color to look for a piece with: the sampled color, its spread widened to at least GATE_STD. The mat is
    black, white and gray, so anything of roughly the piece's hue with real saturation is the piece; a range as
    tight as one sample's (hue +- 5) loses the lit rim and the shaded side, whose hue differs by up to 10 (seen on
    the arm 2026-12-07: middle of the piece hue 174, rim 176 to 1), and the outline then no longer fits."""
    if isinstance(color, vision.ColorModel):
        return dataclasses.replace(color, std=tuple(max(float(a), b) for a, b in zip(color.std, GATE_STD)))
    return color


MAT_PX_PER_MM = 4.0


def _mat_art(spec):
    """The mat's own picture (gray, target frame) and where it has something printed that the picture leaves out."""
    art = getattr(spec, "_art_cache", None)
    if art is None:
        art = spec.render(px_per_mm=MAT_PX_PER_MM)
        try:
            spec._art_cache = art
        except Exception:                                  # noqa: BLE001
            pass
    return art


def mat_expected(shape, res, spec, K, dist):
    """What the bare mat looks like from this frame's tag pose: (gray 0-255 as printed, valid) per picture pixel.
    valid is where the view ray meets the mat's printed area in front of the camera."""
    h, w = shape[:2]
    Tcb = np.asarray(res.T_cam_board, float)
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    n = cv2.undistortPoints(np.c_[u.ravel(), v.ravel()].reshape(-1, 1, 2), np.asarray(K, float), np.asarray(dist, float)).reshape(-1, 2)
    R, t = Tcb[:3, :3], Tcb[:3, 3]
    d = np.c_[n, np.ones(len(n))] @ R                      # ray directions in the target frame (R^T d_cam)
    o = -R.T @ t                                           # the camera in the target frame
    with np.errstate(divide="ignore", invalid="ignore"):
        k = -o[2] / d[:, 2]
    X = o[0] + k * d[:, 0]; Y = o[1] + k * d[:, 1]
    art = _mat_art(spec)
    mx = (X * MAT_PX_PER_MM).astype(np.float32).reshape(h, w); my = (Y * MAT_PX_PER_MM).astype(np.float32).reshape(h, w)
    ok = (np.isfinite(k) & (k > 0)).reshape(h, w) & (mx >= 0) & (my >= 0) & (mx < art.shape[1] - 1) & (my < art.shape[0] - 1)
    mx[~ok] = -1; my[~ok] = -1
    exp = cv2.remap(art, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    return exp, ok.astype(np.uint8) * 255


def mat_mask(frame, res, spec, K, dist, tol=0.30, sat_ab=16.0, red_a=9.0, edge_px=4):
    """Everything in the picture that is not the bare mat (PP-15): the mat's own picture is laid into the frame by
    the tag pose, its black and white are scaled to this frame's light, and a pixel counts when its brightness is
    outside what the mat has within edge_px of it (by more than tol of the black-to-white span) or when it is
    colored (the mat is black, white and gray). Works for a piece of any color; needs the tags."""
    exp, ok = mat_expected(frame.shape, res, spec, K, dist)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (2 * edge_px + 1, 2 * edge_px + 1))
    lo_e, hi_e = cv2.erode(exp, k), cv2.dilate(exp, k)
    flat = (ok > 0) & (hi_e.astype(int) - lo_e.astype(int) < 30)
    wsel, bsel = flat & (exp > 200), flat & (exp < 100)
    if wsel.sum() < 500 or bsel.sum() < 500:
        return np.zeros(frame.shape[:2], np.uint8)
    # Three printed levels, each measured in this frame: the tags' black, the squares' dark gray (2026-12-13: tags 13,
    # squares 40-56, paper 190 in Tico's pictures; taken as one black, every square read as "not mat") and the paper.
    tsel, gsel = flat & (exp < 30), flat & (exp >= 30) & (exp < 100)
    e_s = float(np.median(exp[gsel])) if gsel.sum() >= 500 else 0.0
    def level_of(ch, sel, fallback):
        if sel.sum() < 500:
            return fallback
        num = cv2.blur(np.where(sel, ch, 0).astype(np.float32), (121, 121)); den = cv2.blur(sel.astype(np.float32), (121, 121))
        return np.where(den > 0.02, num / np.maximum(den, 1e-6), float(np.median(ch[sel])))
    def med(ch, sel, fallback):
        return float(np.median(ch[sel])) if sel.sum() >= 500 else fallback
    def expect(ch, e, local=True):             # what the bare mat looks like in channel ch where its picture is e
        lv = level_of if local else med        # (color: one level for the whole picture, the camera's white balance;
        Wc = lv(ch, wsel, None)                # a piece's own color would pull a local level toward it)
        if e_s <= 0:
            Bc = lv(ch, bsel, None)
            return Bc + (Wc - Bc) * e / 255.0
        Gc = lv(ch, gsel, None)
        Tc = lv(ch, tsel, Gc)
        return np.where(e <= e_s, Tc + (Gc - Tc) * e / e_s, Gc + (Wc - Gc) * (e - e_s) / (255.0 - e_s))
    # the light changes across the picture (lens shading, the arm's shadow): the levels are per region
    lo_x, hi_x = expect(gray, lo_e.astype(np.float32)), expect(gray, hi_e.astype(np.float32))
    span = np.maximum(level_of(gray, wsel, None) - level_of(gray, bsel, None), 25.0)
    lo = np.minimum(lo_x, hi_x) - tol * span
    hi = np.maximum(lo_x, hi_x) + tol * span
    off = (gray < lo) | (gray > hi)
    # colored: away from the mat's OWN color here. The camera's white balance drifts (2026-12-13: the dark squares came
    # out green, saturation 85, and read as "not mat"), so the mat's chroma is measured in this frame on each printed
    # level, and a pixel counts when it is sat_ab off what the mat would be there.
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB).astype(np.float32)
    ef = exp.astype(np.float32)
    d2 = np.zeros(gray.shape, np.float32)
    da = lab[..., 1] - expect(lab[..., 1], ef, local=False)
    d2 += da ** 2 + (lab[..., 2] - expect(lab[..., 2], ef, local=False)) ** 2
    colored = (np.sqrt(d2) > sat_ab) & (hsv[..., 2] > 40)
    colored |= da > red_a                      # the red pieces' shaded sides are dark (L 40) but still red (a +15)
    m = ((off | colored) & (ok > 0)).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11)))


def on_mat(frame, res, spec, color, K, dist, guess=None, level=0, kind="single", piece=None, max_rms_px=3.2, finder="color",
           wide=False, wide_mm=18.0, mask=None):
    """The piece standing on the mat, from one frame and that frame's tag pose `res` (targets.PoseResult).
    guess: mat (X, Y) to look near (None: the largest blob). level: 0 on the mat's face, 1 on top of another
    piece. kind: "single" or "king" (the whole stack, level 0). finder: "color" masks the piece's sampled color;
    "mat" masks whatever is not the bare mat (mat_mask: any piece color, no sample). wide: when no upright piece is
    found at the guess, every blob in the picture is tried whole and the upright piece nearest the guess, within
    wide_mm of it, is returned (a piece the jaws pushed away). Returns a dict: found; XY (mat mm); rms_px; standing (an upright piece of this kind
    explains the outline); area_px; center_px; polys (for drawing); wide (True when the wide search found it)."""
    out = {"found": False, "standing": False, "XY": None, "rms_px": float("nan"), "why": ""}
    if res is None or not res.ok:
        out["why"] = "the mat's tags were not read in this picture"
        return out
    p = dict(S40, **(piece or {}))
    z0 = level * p["pitch"]
    Tcb = np.asarray(res.T_cam_board, float)
    what = "of the piece's color" if finder == "color" else "that is not the mat"
    full = mask if mask is not None else (
        vision.make_mask(frame, gate(color)) if finder == "color" else mat_mask(frame, res, spec, K, dist))
    mid = z0 + (p["height"] + (p["pitch"] if kind == "king" else 0.0)) / 2.0

    def fit_blob(b):
        o = dict(out)
        blob, area, cen = b
        start = spec.to_mat(np.r_[_ray_to_plane(cen, K, dist, Tcb, -mid * spec.scale), -mid * spec.scale].reshape(1, 3))[0][:2]
        fit = _fit(blob, K, dist, lambda X, Y: Tcb @ _T_board_piece(spec, (X, Y), z0), start, kind, piece)
        if fit is None:
            o["why"] = "too little of the piece's outline is in the picture"
            return o
        x, rms, n, polys = fit
        model_area = float(cv2.countNonZero(_fill(polys, frame.shape[:2])))
        o.update(found=True, XY=[float(x[0]), float(x[1])], rms_px=rms, n_points=n, area_px=area, center_px=[float(cen[0]), float(cen[1])],
                 polys=polys, area_ratio=area / max(model_area, 1.0))
        lim = max_rms_px + (0.7 if finder == "mat" else 0.0)       # (the mat mask's edge is rougher: shadow at the foot)
        o["standing"] = bool(rms <= lim and 0.6 <= o["area_ratio"] <= 1.4)
        if not o["standing"]:
            o["why"] = f"an upright {kind} piece does not explain the outline (rms {rms:.1f} px, area ratio {o['area_ratio']:.2f})"
        return o

    near, mask = None, full
    if guess is not None:
        pc = Tcb @ np.r_[spec.to_target([guess], z0 + p["band"] / 2)[0], 1.0]
        if pc[2] > 15:
            near = cv2.projectPoints(pc[:3].reshape(1, 3), np.zeros(3), np.zeros(3), K, dist)[0].ravel()
            mask = _near_model(full, outline(Tcb @ _T_board_piece(spec, guess, z0), K, dist, kind, piece))
    b = _blob(mask, near)
    first = dict(out, why=f"no blob {what}") if b is None else fit_blob(b)
    if first["standing"] or not wide or guess is None:
        return first
    # wide search: every blob of a piece's size, upright fits only, the nearest to the guess
    n, labels, stats, cents = cv2.connectedComponentsWithStats(full, connectivity=8)
    best = None
    order = sorted(range(1, n), key=lambda i: -stats[i, cv2.CC_STAT_AREA])[:12]
    for i in order:
        if stats[i, cv2.CC_STAT_AREA] < 300:
            continue
        o = fit_blob(((labels == i).astype(np.uint8) * 255, float(stats[i, cv2.CC_STAT_AREA]), cents[i].copy()))
        if o["standing"]:
            d = float(np.hypot(*(np.array(o["XY"]) - np.asarray(guess, float))))
            if d <= wide_mm and (best is None or d < best[0]):         # (farther is another square's piece)
                best = (d, o)
    if best is None:
        return first
    best[1].update(wide=True, moved_mm=best[0])
    return best[1]


TIP_MARK_HSV = ((72, 55, 55), (118, 255, 255))     # the blue tape on the jaw tips (hue 75 to 110 in the 2026-12-09 pictures)


def _marks(tape):
    """The tape mark in the picture's left half and the one in its right half (centers, px), or None."""
    w = tape.shape[1]
    marks = []
    for x0, x1 in ((0, w // 2), (w // 2, w)):
        part = np.zeros_like(tape); part[:, x0:x1] = tape[:, x0:x1]
        b = _blob(part, None, min_area=40)
        if b is None:
            return None
        marks.append(b[2])
    return marks


def jaw_view(frame, piece_mask=None, lower=0.5):
    """What the camera sees of the jaws and the piece between them (PP-17): the two tape marks (px, or None) and the
    piece's left and right edge in the picture's lower part (px, or None). For the closing study; no tags needed."""
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    tape = cv2.inRange(hsv, np.array(TIP_MARK_HSV[0], np.uint8), np.array(TIP_MARK_HSV[1], np.uint8))
    tape[: int(lower * h)] = 0
    marks = _marks(tape)
    piece = None
    if piece_mask is not None:
        pm = cv2.bitwise_and(piece_mask, cv2.bitwise_not(cv2.dilate(tape, np.ones((9, 9), np.uint8))))
        b = _blob(pm, np.array([w / 2.0, h * 0.8]), min_area=400)
        if b is not None:
            xs = np.nonzero(b[0].any(axis=0))[0]; ys = np.nonzero(b[0].any(axis=1))[0]
            piece = [float(xs.min()), float(xs.max()), float(ys.min())]
    return {"marks": None if marks is None else [m.tolist() for m in marks], "piece": piece}


def tip_offset(frame, piece_mask, sep_mm, lower=0.6):
    """Jaws open at grip height, with a colored tape mark on each jaw tip (PP-16): how far off the middle between
    the two marks the piece is, across the jaws. The marks are the largest tape-colored blob in the lower left and
    the lower right of the picture; the piece is the blob of piece_mask nearest the middle between them. sep_mm:
    the distance between the two marks (the jaw gap plus the tip width). Returns None when a mark or the piece is
    not seen, else a dict: off_px and off_mm (+ = the piece is nearer the mark on the picture's right), marks_px,
    piece_px. The piece is nearer the camera's axis than the marks, so off_mm is a few percent large; its sign and
    whether it is near 0 are what counts. Needs no tags and no camera mount."""
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    tape = cv2.inRange(hsv, np.array(TIP_MARK_HSV[0], np.uint8), np.array(TIP_MARK_HSV[1], np.uint8))
    tape[: int(lower * h)] = 0
    marks = _marks(tape)
    if marks is None:
        return None
    mid = (marks[0] + marks[1]) / 2.0
    pm = cv2.bitwise_and(piece_mask, cv2.bitwise_not(cv2.dilate(tape, np.ones((9, 9), np.uint8))))
    b = _blob(pm, mid, min_area=400)
    if b is None:
        return None
    blob = b[0]
    xs = np.nonzero(blob.any(axis=0))[0]
    if len(xs) < 20 or xs.min() <= marks[0][0] or xs.max() >= marks[1][0]:
        return None                                        # (the blob reaches a mark: not the piece alone)
    cx = (xs.min() + xs.max()) / 2.0                       # the middle of the piece's width: its top is cut off here
    span = float(marks[1][0] - marks[0][0])
    off_px = float(cx - mid[0])
    return {"off_px": off_px, "off_mm": off_px / span * float(sep_mm), "marks_px": [m.tolist() for m in marks],
            "piece_px": [float(xs.min()), float(xs.max())]}


def stack_kind(frame, res, spec, color, K, dist, guess=None, piece=None, **kw):
    """Is the stack at `guess` still a king? Fits a king and a single piece and returns ("king" or "single",
    king fit, single fit): the one with the smaller leftover. kw: on_mat's finder, max_rms_px."""
    k = on_mat(frame, res, spec, color, K, dist, guess, 0, "king", piece, **kw)
    s = on_mat(frame, res, spec, color, K, dist, guess, 0, "single", piece, **kw)
    if k["found"] and (not s["found"] or k["rms_px"] <= s["rms_px"]):
        return "king", k, s
    return "single", k, s


def _T_5_piece(axis_5, point_5, h_mm):
    """Piece frame -> frame 5: the piece's axis along axis_5, passing through point_5 at height h_mm on the piece."""
    z = np.asarray(axis_5, float); z = z / np.linalg.norm(z)
    x = np.cross([0.0, 1.0, 0.0], z); x = x / np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    T[:3, 3] = np.asarray(point_5, float) - h_mm * z
    return T


def in_hand(frame, color, K, dist, T_5_cam, axis_5, grasp_5, grasp_h_mm, kind="single", piece=None, fingers_5=(),
            max_rms_px=4.0, max_off_mm=8.0):
    """The piece between the jaws. axis_5: its axis in frame 5 (the upward direction at the pose it was picked in).
    grasp_5: the point of frame 5 its axis should pass through, grasp_h_mm up the piece. fingers_5: the finger
    boxes (gripper.JawModel.finger_boxes_5) so outline points they cover are left out. Returns a dict: found; held
    (a piece is there, within max_off_mm of its place); off_mm = (along the gripper, across it); height_off_mm (how
    much higher on the piece the pads sit than meant; weakly seen, held near 0); rms_px; polys."""
    out = {"found": False, "held": False, "off_mm": None, "rms_px": float("nan"), "why": ""}
    Tc5 = np.linalg.inv(np.asarray(T_5_cam, float))
    g = np.asarray(grasp_5, float)
    pc = Tc5 @ np.r_[g, 1.0]
    near = cv2.projectPoints(pc[:3].reshape(1, 3), np.zeros(3), np.zeros(3), K, dist)[0].ravel()
    b = _blob(_near_model(vision.make_mask(frame, gate(color)), outline(Tc5 @ _T_5_piece(axis_5, g, grasp_h_mm), K, dist, kind, piece), 0.2), near)
    if b is None:
        out["why"] = "no blob of the piece's color"
        return out
    blob, area, cen = b
    excl = []
    for lo, hi in fingers_5:
        C = np.array([[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        pcf = (Tc5 @ C.T)[:3].T
        if (pcf[:, 2] > 5).all():
            uv = cv2.projectPoints(pcf, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
            excl.append(cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2))
    pose = lambda a, c, dh: Tc5 @ _T_5_piece(axis_5, g + np.array([0.0, c, a]), grasp_h_mm + dh)
    fit = _fit(blob, K, dist, pose, (0.0, 0.0, 0.0), kind, piece, exclude=excl, sigma_mm=(None, None, 3.0))
    if fit is None:
        out["why"] = "too little of the piece's outline is in the picture"
        return out
    x, rms, n, polys = fit
    out.update(found=True, off_mm=[float(x[0]), float(x[1])], height_off_mm=float(x[2]), rms_px=rms, n_points=n, area_px=area, polys=polys)
    out["held"] = bool(rms <= max_rms_px and math.hypot(x[0], x[1]) <= max_off_mm)
    if not out["held"]:
        out["why"] = f"no piece at the jaws' grip point (fit {x[0]:+.1f}, {x[1]:+.1f} mm off, rms {rms:.1f} px)"
    return out


def draw(frame, m, text="", color=(0, 255, 0)):
    """The frame with the fitted outline (green: as expected; red: not) and a line of text."""
    img = frame.copy()
    good = m.get("standing") or m.get("held")
    for p in m.get("polys", []) or []:
        cv2.polylines(img, [np.round(p).astype(np.int32)], True, color if good else (0, 0, 255), 1, cv2.LINE_AA)
    if text:
        cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img
