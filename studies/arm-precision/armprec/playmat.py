"""The checkers play mat as the camera target, placed where the checkers game expects it (DD-PREC, PR-17 to PR-19).

The play mat (`tools/apriltag-checkerboard/v2.0.0`) carries 60 AprilTags 36h11: four 40 mm corner tags (ids 0-3)
and 56 small 14 mm tags (ids 200-255) in the light squares and spare storage cells. Its layout JSON gives every
tag's corners. With those, the camera's pose against the mat is measured exactly as against the grid board
(`targets.PoseMeter`), from any picture with three or more tags, and the measurements land in the coordinates the
game uses.

Frames, mm:

  mat (game)   the layout JSON's: origin at the checkers board's center on the printed face, +X toward the far
               edge, +Y to the left seen from the robot, Z up. Row 0 the far row.
  base         DH frame 0. Where the game puts the mat: centered on the base x axis, near edge `near_edge` from
               the base axis (126 mm in v2.0.0), so base x = X + near_edge + 100, base y = Y, base z = face height.
  target       what `PoseMeter` and `kinecal` use for every board: origin at a corner, z into the table, so
               (x, y, z) = (X - X0, Y1 - Y, -Z), with (X0, Y1) the mat's bounding box corner. Its center_mm() is
               the checkers board's center (the mat is symmetric about it).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import json
import math
import os

import cv2
import numpy as np

from .targets import DICT

LAYOUT = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "tools", "apriltag-checkerboard",
                                       "v2.1.0", "checkers_board_v2_1.json"))
# v2.1.0 is v2.0.0 with 12 more tags (20 mm, IDs 256-267) in the far margin; nothing of v2.0.0 moved, so a printed
# v2.0.0 mat is measured the same with this layout (its missing tags are simply never seen).


class PlayMatSpec:
    """A drop-in for targets.BoardSpec (PoseMeter, kinecal, simcam, intrinsics) built from the layout JSON.
    scale: the print's scale (the mat's 100 mm bar as measured / 100). near_edge_mm: where the mat really lies, the
    checkers board's near edge from the base axis (None: the layout's, 126 mm in v2.0.0, where the game puts it)."""

    def __init__(self, layout=None, scale=1.0, use=("big", "small", "margin"), near_edge_mm=None):
        self.path = layout if isinstance(layout, str) or layout is None else None
        d = json.load(open(layout or LAYOUT)) if not isinstance(layout, dict) else layout
        self.layout = d
        self.scale = float(scale)
        self.use = tuple(use)
        self.name = f"checkers play mat {d.get('version', '?')}"
        X0, Y0, X1, Y1 = d["bbox_X0_Y0_X1_Y1"]
        self.X0, self.Y1 = X0, Y1
        self._size = ((X1 - X0) * self.scale, (Y1 - Y0) * self.scale)
        self.tags = [t for t in d["tags"] if t["kind"] in self.use]
        self.ids = [int(t["id"]) for t in self.tags]
        self.square_mm = float(d["settings"]["square_mm"])
        self.near_edge_game = float(d["settings"]["near_edge_from_base_mm"])
        self.near_edge = self.near_edge_game if near_edge_mm is None else float(near_edge_mm)
        self.tag_mm = float(d["settings"]["small_tag_mm"]) * self.scale   # for printouts: the small tags
        self._side = {int(t["id"]): float(t["side_mm"]) * self.scale for t in self.tags}
        # attributes the grid board has, for code that prints them
        self.nx, self.ny, self.gap_mm, self.first_id = 8, 8, 0.0, min(self.ids)

    # ---------------------------------------------------------------- frames
    def to_target(self, XY, Z=0.0):
        """Mat (game) coordinates -> target frame (as printed, with the print's scale)."""
        XY = np.asarray(XY, float).reshape(-1, 2)
        s = self.scale
        return np.c_[(XY[:, 0] - self.X0) * s, (self.Y1 - XY[:, 1]) * s, -np.full(len(XY), float(Z)) * s]

    def to_mat(self, p_target):
        p = np.asarray(p_target, float).reshape(-1, 3)
        s = self.scale
        return np.c_[p[:, 0] / s + self.X0, self.Y1 - p[:, 1] / s, -p[:, 2] / s]

    def board_center_in_base(self):
        return np.array([self.near_edge + 4 * self.square_mm, 0.0])

    def T_0_board(self, face_z_mm):
        """Where the game puts the mat: target frame -> base frame (4 x 4)."""
        cx, cy = self.board_center_in_base()
        c = self.center_mm()
        T = np.eye(4)
        T[:3, :3] = np.diag([1.0, -1.0, -1.0])
        T[:3, 3] = (cx - c[0], cy + c[1], float(face_z_mm))
        return T

    def square_center(self, number):
        """Mat (X, Y) of a dark square by its checkers number (1-32)."""
        for s in self.layout["squares"]:
            if s.get("dark") and int(s.get("number", -1)) == int(number):
                return np.array(s["center"], float)
        raise KeyError(f"no dark square {number}")

    def dark_squares(self):
        return [(int(s["number"]), np.array(s["center"], float)) for s in self.layout["squares"] if s.get("dark")]

    # ------------------------------------------------- BoardSpec interface
    @property
    def size_mm(self):
        return self._size

    def center_mm(self):
        return np.array([self._size[0] / 2.0, self._size[1] / 2.0, 0.0])

    def board(self):
        obj = [self.to_target(t["corners"]).astype(np.float32) for t in self.tags]
        return cv2.aruco.Board(obj, cv2.aruco.getPredefinedDictionary(DICT), np.array(self.ids, np.int32))

    def tag_side(self, tag_id):
        return self._side.get(int(tag_id), self.tag_mm)

    def scaled(self, measured_mm, printed_mm=100.0):
        return PlayMatSpec(self.layout, self.scale * float(measured_mm) / printed_mm, self.use, self.near_edge)

    def to_dict(self):
        return {"kind": "playmat", "name": self.name, "layout": self.path or "(dict)", "scale": self.scale,
                "use": list(self.use), "near_edge_from_base_mm": self.near_edge}

    def describe(self):
        n_big = sum(t["kind"] == "big" for t in self.tags)
        return (f"{self.name}: {len(self.tags)} tags ({n_big} corner tags of {self.layout['settings']['big_tag_mm']:g} mm, "
                f"{len(self.tags) - n_big} of {self.layout['settings']['small_tag_mm']:g} mm), print scale {self.scale:.4f}; "
                f"placement: board center at base ({self.board_center_in_base()[0]:.0f}, 0), near edge "
                f"{self.near_edge:g} mm from the base axis"
                + ("" if self.near_edge == self.near_edge_game else f" (set; the game's default is {self.near_edge_game:g})"))

    def _draw_numbers(self, img, to_px, ppm):
        """The printed figures of v2.1.0 (settings square_numbers, row_numbers), so the mat's own picture matches the
        print where the piece finder compares them: white square numbers in each dark square's far-left corner,
        black row numbers outside a storage column. Sizes as printed (points -> mm), placed as the generator does."""
        st = self.layout.get("settings", {})
        S = self.square_mm
        font = cv2.FONT_HERSHEY_SIMPLEX
        def put(text, X, Y, pt, color):
            """Text centered across at Y, baseline at X, read with up toward the far edge (+X), as printed."""
            h_mm = 0.72 * pt * 25.4 / 72.0                         # figure height of a Helvetica digit
            scale = h_mm * ppm / 22.0
            th = max(1, int(round(0.22 * h_mm * ppm)))
            (w, hh), base = cv2.getTextSize(text, font, scale, th)
            patch = np.zeros((hh + base + 2 * th + 2, w + 2 * th + 2), np.uint8)
            cv2.putText(patch, text, (th + 1, hh + th + 1), font, scale, 255, th, cv2.LINE_AA)
            patch = patch[: hh + th + 2]                           # drop the descender room: digits have none
            patch = cv2.rotate(patch, cv2.ROTATE_90_CLOCKWISE)     # image +x is the mat's +X (paper up)
            u, v = to_px(self.to_target([[X + h_mm / 2.0, Y]]))[0]
            ph, pw = patch.shape
            r0, c0 = int(round(v - ph / 2)), int(round(u - pw / 2))
            r1, c1 = r0 + ph, c0 + pw
            if r0 < 0 or c0 < 0 or r1 > img.shape[0] or c1 > img.shape[1]:
                return
            reg = img[r0:r1, c0:c1].astype(np.float32)
            a = patch.astype(np.float32) / 255.0
            img[r0:r1, c0:c1] = np.clip(reg * (1 - a) + color * a, 0, 255).astype(np.uint8)
        if st.get("square_numbers"):
            for sq in self.layout["squares"]:
                if sq.get("dark"):
                    X, Y = sq["center"]
                    put(str(sq["number"]), X + S / 2 - 3.6, Y + S / 2 - 3.4, float(st.get("square_number_pt", 5.5)), 255)
        side = st.get("row_numbers")
        if side in ("left", "right"):
            Yr = (4 * S + int(st.get("storage_cols", 3)) * S + 8.0) * (1 if side == "left" else -1)
            pt = float(st.get("row_number_pt", 9.0))
            for r in range(8):
                put(str(r + 1), (3.5 - r) * S - 0.35 * pt * 25.4 / 72.0, Yr, pt, 0)    # baseline as the generator sets it

    def render(self, px_per_mm=10.0, margin_mm=0.0):
        """The mat's tags (and dark squares, gray) as a grayscale image in the target frame, as render_board."""
        w, h = self._size
        W, H = int(round((w + 2 * margin_mm) * px_per_mm)), int(round((h + 2 * margin_mm) * px_per_mm))
        img = np.full((H, W), 255, np.uint8)
        to_px = lambda p: ((p[:, :2] + margin_mm) * px_per_mm).astype(np.float32)
        half = self.square_mm / 2
        for s in self.layout["squares"]:
            if s.get("dark"):
                X, Y = s["center"]
                q = to_px(self.to_target([[X + half, Y + half], [X + half, Y - half], [X - half, Y - half], [X - half, Y + half]]))
                cv2.fillConvexPoly(img, q.astype(np.int32), 60, lineType=cv2.LINE_AA)
        self._draw_numbers(img, to_px, px_per_mm)
        d = cv2.aruco.getPredefinedDictionary(DICT)
        for t in self.tags:
            src_img = cv2.aruco.generateImageMarker(d, int(t["id"]), 8 * 16, borderBits=1)
            src = np.array([[0, 0], [8 * 16, 0], [8 * 16, 8 * 16], [0, 8 * 16]], np.float32)
            quiet = float(t["quiet_mm"]) / float(t["side_mm"])
            c = to_px(self.to_target(t["corners"]))
            ctr = c.mean(axis=0)
            cv2.fillConvexPoly(img, ((c - ctr) * (1 + 2 * quiet) + ctr).astype(np.int32), 255)
            M = cv2.getPerspectiveTransform(src, c)
            warped = cv2.warpPerspective(src_img, M, (W, H), flags=cv2.INTER_NEAREST, borderValue=255)
            mask = cv2.warpPerspective(np.full_like(src_img, 255), M, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
            img[mask > 0] = warped[mask > 0]
        return img


def visible_tags(Cb, q, T5c, K, dist, size, jaw_frac=0.2, min_tag_px=18.0):
    """Indices of the tags (corners Cb, base frame, tags x 4 x 3) the camera reads at joint angles q."""
    from rot3u_demo4 import geometry
    Tc0 = np.linalg.inv(geometry.frames(q)[5] @ T5c)
    P = (Tc0 @ np.c_[Cb.reshape(-1, 3), np.ones(len(Cb) * 4)].T)[:3].T
    k = set()
    if (P[:, 2] <= 30).all():
        return k
    for t in range(len(Cb)):
        p = P[4 * t:4 * t + 4]
        if (p[:, 2] <= 30).any() or (np.hypot(p[:, 0], p[:, 1]) / p[:, 2] > 1.2).any():
            continue
        uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), K, dist)
        uv = uv.reshape(4, 2)
        if (uv < 4).any() or (uv[:, 0] > size[0] - 4).any() or (uv[:, 1] > size[1] * (1.0 - jaw_frac)).any():
            continue
        if min(np.linalg.norm(uv[i] - uv[(i + 1) % 4]) for i in range(4)) >= min_tag_px:
            k.add(t)
    return k



# ============================================================================== poses
def game_poses(spec: PlayMatSpec, face_z_mm, mount, n=40, approach_mm=55.0, grip_above_mm=9.0, look_mm=110.0,
               intr=None, min_tags=4, min_tag_px=18.0, size=(640, 480), seed=0, envelope=None, jaw_frac=0.2,
               near_mm=170.0, n_near=None):
    """Measurement poses for the play mat, at the poses the game itself will use: for each dark square, the
    approach pose (grasp point approach_mm straight above where the piece is gripped, the steepest pitch that
    reaches both) and a look pose (camera aimed at the square from look_mm). Kept only if the camera is predicted
    to read min_tags tags (each side at least min_tag_px, with the lens model if intr is given). If there are
    more than n, the approach poses come first, then farthest-point selection in joint space. Returns a list of
    (name, q) like ik.board_view_poses, names "sq<N>_approach_p<pitch>" or "sq<N>_look_p<pitch>".

    The tags nearest the base (closer than near_mm to the base axis: the board's near row and the corner tags in
    front of it) are hardly seen from the game poses, so n_near poses (default n // 5) aim the camera at them
    ("tag<id>_near_p<pitch>"), each seeing that tag, and are always kept. A tag counts as readable only outside the
    bottom jaw_frac of the picture, where the jaw tips can be (the tilted bracket sees them)."""
    from rot3u_demo4 import geometry
    from . import ik, safety
    env = envelope or safety.Envelope()
    grip_env = safety.Envelope()                            # the grip pose is only checked as the game's reach check
                                                            # does (it is never visited here: the jaws would touch the mat)
    T0b = spec.T_0_board(face_z_mm)
    corners = np.array([spec.to_target(t["corners"]) for t in spec.tags])            # tags x 4 x 3, target frame
    Cb = (T0b @ np.c_[corners.reshape(-1, 3), np.ones(corners.shape[0] * 4)].T)[:3].T.reshape(-1, 4, 3)
    T5c = mount.T_5c()
    if intr is not None:
        K, dist = intr.Km(), intr.distv(); size = tuple(intr.size)
    else:
        f = mount.f_at(size[0]); K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1.0]]); dist = np.zeros(5)

    def seen_set(q):
        return visible_tags(Cb, q, T5c, K, dist, size, jaw_frac, min_tag_px)

    def tags_seen(q):
        return len(seen_set(q))

    def look_pose(tgt, phi, away):
        """Joint angles with the lens axis through tgt (base frame), dist from it, gripper pitch phi; None if out of reach."""
        yaw = math.atan2(tgt[1], tgt[0])
        f = math.radians(phi)
        for _ in range(4):
            z5 = np.array([math.cos(f) * math.cos(yaw), math.cos(f) * math.sin(yaw), math.sin(f)])
            x5 = np.array([-math.sin(f) * math.cos(yaw), -math.sin(f) * math.sin(yaw), math.cos(f)])
            R5 = np.column_stack([x5, np.cross(z5, x5), z5])
            cam = tgt - away * (R5 @ ax5)
            o5 = cam - R5 @ np.asarray(mount.pos_5, float)
            yaw = math.atan2(o5[1], o5[0])
        return ik.solve(*o5, float(phi), margin_deg=2.0)

    zg = face_z_mm + grip_above_mm
    first, other = [], []
    ax5 = mount.R_5c()[:, 2]                                 # the lens axis in frame 5
    for number, XY in spec.dark_squares():
        x, y = XY[0] + spec.board_center_in_base()[0], XY[1]
        for phi in range(-90, -24, 5):                       # approach pose: steepest that also reaches the grip
            qg = ik.solve(x, y, zg, float(phi), margin_deg=2.0)
            qa = ik.solve(x, y, zg + approach_mm, float(phi), margin_deg=2.0)
            if qg is None or qa is None or not grip_env.ok(qg) or not env.ok(qa):   # the grip itself is the game's
                continue
            if tags_seen(qa) >= min_tags:
                first.append((f"sq{number}_approach_p{phi}", qa))
            break
        tgt = np.array([x, y, face_z_mm])                    # look pose: lens axis through the square, look_mm away
        for phi in range(-90, -24, 5):
            q = look_pose(tgt, phi, look_mm)
            if q is not None and env.ok(q):
                if tags_seen(q) >= min_tags:
                    other.append((f"sq{number}_look_p{phi}", q))
                break
    n_near = max(3, n // 5) if n_near is None else int(n_near)
    near, covered = [], set()
    centers = Cb.mean(axis=1)
    order = [t for t in np.argsort(np.hypot(centers[:, 0], centers[:, 1])) if np.hypot(*centers[t, :2]) < near_mm]
    for t in order:                                          # nearest first; skip tags an earlier near pose already reads
        if len(near) >= n_near or t in covered:
            continue
        done = False
        for away in (look_mm, 0.8 * look_mm, 1.3 * look_mm):     # (not "dist": that is the lens distortion here)
            for phi in range(-90, -24, 5):
                q = look_pose(centers[t], phi, away)
                if q is None or not env.ok(q):
                    continue
                s_ = seen_set(q)
                if t in s_ and len(s_) >= min_tags:
                    near.append((f"tag{spec.ids[t]}_near_p{phi}", q)); covered |= s_; done = True
                    break
            if done:
                break
    if len(near) + len(first) >= n:                          # the near poses always; approach poses spread over the rest
        cands, keep = first, list(near)
    else:
        cands, keep = other, near + first
    if len(keep) + len(cands) <= n:
        return keep + cands
    Q = np.array([c[1][:4] for c in cands])
    d = np.full(len(cands), np.inf)
    for _, q in keep:
        d = np.minimum(d, np.linalg.norm(Q - np.asarray(q[:4]), axis=1))
    rng = np.random.default_rng(seed)
    pick = []
    if not keep:
        pick = [int(rng.integers(len(cands)))]; d = np.linalg.norm(Q - Q[pick[0]], axis=1)
    while len(keep) + len(pick) < n:
        k = int(np.argmax(d)); pick.append(k)
        d = np.minimum(d, np.linalg.norm(Q - Q[k], axis=1))
    return keep + [cands[k] for k in sorted(pick)]


# ============================================================================= errors
def game_errors(samples, names, spec: PlayMatSpec, face_z_mm, T_5_cam, offsets_deg=None, T_0_board=None):
    """For each measured pose: where the grasp point really was, against where the arm model puts it, in the
    game's mat coordinates (X far, Y left, Z up; mm). T_0_board None: the mat exactly where the game assumes it
    (the error the game will see); a fitted T_0_board: the mat where the fit found it (the arm model's own error).
    Returns a list of dicts: name, square (or None), real (X, Y, Z), model (X, Y, Z), error (dX, dY, dZ), error_mm.
    The camera does not see the grasp point: "real" is its measured pose plus T_5_cam, so an error of the mount's
    direction moves it about 1 mm per degree. Joint offsets fitted from these poses alone trade with the mat's place
    (the poses are much alike); the errors in the mat's coordinates do not depend on that split."""
    from . import kinecal
    T0b = spec.T_0_board(face_z_mm) if T_0_board is None else np.asarray(T_0_board, float)
    Tb0 = np.linalg.inv(T0b)
    out = []
    for (pulses, Tcb), name in zip(samples, names):
        real_t = kinecal.grasp_in_board(Tcb, T_5_cam)
        model_t = (Tb0 @ kinecal.model_T05(pulses, offsets_deg))[:3, 3]
        r, m = spec.to_mat(real_t)[0], spec.to_mat(model_t)[0]
        sq = int(name[2:name.index("_")]) if name.startswith("sq") and "_" in name else None
        e = r - m
        out.append({"name": name, "square": sq, "real": r.tolist(), "model": m.tolist(), "error": e.tolist(),
                    "error_mm": float(np.linalg.norm(e))})
    return out


def placement_text(spec: PlayMatSpec, face_z_mm, T_0_board_fit):
    """How far the fitted mat is from where the game assumes it: shift in X, Y (mat coordinates) and turn."""
    Tn = spec.T_0_board(face_z_mm)
    c = spec.center_mm()
    cn = (Tn @ np.r_[c, 1.0])[:3]; cf = (np.asarray(T_0_board_fit) @ np.r_[c, 1.0])[:3]
    d = cf - cn
    yaw = math.degrees(math.atan2(T_0_board_fit[1, 0], T_0_board_fit[0, 0]))
    return (f"mat as fitted vs where it is set (near edge {spec.near_edge:g} mm): board center {d[0]:+.1f} mm in X (toward the far edge), "
            f"{d[1]:+.1f} mm in Y (to the left), turned {yaw:+.2f} deg. The mat's taping and the arm's own errors both go "
            "into this (a base zero error turns the found mat about the base axis: 1 deg is about 4 mm in Y at the board's "
            "center); measure the near edge and the center line with a ruler to tell them apart")


def errors_text(errs):
    """Summary of game_errors: rms and worst, per square (approach poses), and the mean error vector."""
    if not errs:
        return "no poses"
    E = np.array([e["error"] for e in errs])
    n = np.linalg.norm(E, axis=1)
    lines = [f"{len(errs)} poses: grasp point {np.sqrt((n ** 2).mean()):.1f} mm rms from the model, worst {n.max():.1f} mm; "
             f"mean error X {E[:, 0].mean():+.1f} (far), Y {E[:, 1].mean():+.1f} (left), Z {E[:, 2].mean():+.1f} (up) mm"]
    worst = sorted(errs, key=lambda e: -e["error_mm"])[:5]
    lines.append("worst: " + ", ".join(f"{e['name']} {e['error_mm']:.1f}" for e in worst))
    return "\n".join(lines)


def error_map(errs, spec: PlayMatSpec, title=""):
    """Top view of the board with an arrow per measured pose from the model's grasp point to the real one
    (arrows drawn 5 x long). Returns the figure."""
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 6))
    s = spec.square_mm
    for q in spec.layout["squares"]:
        X, Y = q["center"]
        ax.add_patch(plt.Rectangle((-Y - s / 2, X - s / 2), s, s, color="0.75" if q.get("dark") else "0.97", lw=0))
        if q.get("dark"):
            ax.text(-Y, X + 8, str(q["number"]), ha="center", va="center", fontsize=6, color="0.35")
    for e in errs:
        m, r = np.array(e["model"]), np.array(e["real"])
        ax.annotate("", xy=(-(m[1] + 5 * (r[1] - m[1])), m[0] + 5 * (r[0] - m[0])), xytext=(-m[1], m[0]),
                    arrowprops=dict(arrowstyle="->", color="C3" if "approach" in e["name"] else "C0", lw=1.2))
        ax.plot(-m[1], m[0], ".", color="k", ms=3)
    ax.set_xlim(-130, 130); ax.set_ylim(-150, 150); ax.set_aspect("equal")
    ax.set_xlabel("-Y, mm (robot's right)"); ax.set_ylabel("X, mm (toward the far edge)")
    ax.set_title(title or "grasp point: model -> real (arrows 5 x); red approach poses, blue look poses", fontsize=9)
    fig.tight_layout()
    return fig


def fit_camera(samples, spec: PlayMatSpec, face_z_mm, mount, offsets_deg=None, zeros=False):
    """Camera direction (and, with zeros, the joint zeros) from measurements of the play mat at the game poses.
    The camera's position on the gripper stays as mount has it.

    zeros False: the joint offsets are held at offsets_deg (from the grid board, or none); the camera direction and
    the mat's place (x, y, turn) are fitted. The direction is pinned down by these poses; the mat's place is not
    used afterwards. zeros True: the mat is held exactly where the game puts it, and the camera direction and the
    base, shoulder, elbow and wrist zeros are fitted on top of offsets_deg: they then make the arm right against
    the mat as it lies, so a taping error ends up in them (redo after the mat moves)."""
    from . import kinecal
    pts = spec.to_target([[100, 100], [100, -100], [-100, -100], [-100, 100], [0, 0]])
    if zeros:
        return kinecal.fit(samples, spec.center_mm(), mount0=mount, fit_offsets=True, fix_mount_pos=True, pts_mm=pts,
                           offsets0_deg=offsets_deg, board_T=spec.T_0_board(face_z_mm))
    return kinecal.fit(samples, spec.center_mm(), mount0=mount, fit_offsets=False, board_on_table=True,
                       board_z_mm=face_z_mm, fix_mount_pos=True, pts_mm=pts, offsets0_deg=offsets_deg)


def direction_text(mount_before, T_5_cam_after):
    """How the fitted camera direction differs from the one in use: tilt down from the gripper axis, sideways, and
    the picture's turn about the optical axis."""
    def look(R):
        ax = R[:, 2]
        return math.degrees(math.atan2(-ax[0], ax[2])), math.degrees(math.atan2(ax[1], ax[2]))
    Rb = mount_before.R_5c(); Ra = np.asarray(T_5_cam_after, float)[:3, :3]
    b, a = look(Rb), look(Ra)
    ang = math.degrees(math.acos(np.clip(Rb[:, 2] @ Ra[:, 2], -1, 1)))
    roll = math.degrees(math.atan2(np.cross(Rb[:, 0], Ra[:, 0]) @ Ra[:, 2], Rb[:, 0] @ Ra[:, 0]))
    return (f"camera looks {a[0]:.1f} deg down from the gripper axis (was {b[0]:.1f}), {a[1]:+.1f} deg sideways "
            f"(was {b[1]:+.1f}); the optical axis moved {ang:.2f} deg, the picture turned {roll:+.2f} deg")
