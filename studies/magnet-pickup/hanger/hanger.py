"""The magnet hanger: the P20/15 electromagnet hung from the screw in one jaw tip of Sir Pinch-a-lot's gripper.

Two printed parts and one screw axle:

  tip bracket     an L: a plate held under the head of the jaw tip's screw (a longer screw of the same size), and a
                  tab square to it, on the jaw's outer side, reaching ahead of the tip, with the axle hole. The axle
                  runs across the jaws (frame 5 y), so the magnet hangs straight down at any gripper pitch.
  magnet hanger   a flat strip beside the tab with a slot for the axle at its top and a foot at its bottom that the
                  magnet screws to. The slot lets the magnet ride up when it lands on a piece: the arm keeps coming
                  down a few mm and nothing pushes the piece, whatever the arm's height error.

All lengths in mm, frame 5 of the ROT3U DH model (x5 toward the camera, y5 across the jaws, image right; z5 toward the
jaw tips; origin at the grasp point, 3 mm behind the tips with the jaws on a 25 mm piece).

    Design        the numbers that set the parts
    Rig           the arm model, the play mat, the camera; pick poses and what they clear and see
    search()      tries designs over every square and storage slot and ranks them

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, asdict, field
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "studies" / "arm-precision"))
from rot3u_demo4 import geometry, robot          # noqa: E402
from armprec import ik, safety                    # noqa: E402
from armprec.gripper import JawModel              # noqa: E402
from armprec.follow import elp_bracket_mount      # noqa: E402
from armprec.pickplace import R05                 # noqa: E402

CONFIG = REPO / "configs" / "rot3u_sir_pinch_a_lot_revB" / "robot_config.h"
LAYOUT = REPO / "tools" / "apriltag-checkerboard" / "v2.0.0" / "checkers_board_v2.json"

# ------------------------------------------------------------------ fixed facts
MAGNET_D, MAGNET_H, MAGNET_G = 20.0, 15.0, 22.7          # Adafruit 3872 (P20/15)
PIECE_D, PIECE_H, PIECE_TIP_D = 25.0, 22.90, 9.66          # T40 rev B checker with its truss head (t40.py): to the head top
KING_H = 36.8                                              # two T40 rev B stacked, standing on the shoulders
BOARD_Z = 9.35                                             # printed face above the table: 9.25 plexiglass + paper
NEAR_EDGE = 124.0                                          # board's near edge from the base axis, as laid (Tico, 12-07)
SQUARE = 25.0
CAM_POS5 = (29.2, -0.8, -34.7)                             # fitted from a grasp (gripper-findings.md)
CAM_TILT = 19.6                                            # lens axis below the gripper axis (section R)
CAM_K = np.array([[465.6, 0.0, 312.0], [0.0, 465.6, 257.0], [0.0, 0.0, 1.0]])
CAM_DIST = np.array([-0.364, 0.110, 0.0, 0.0, 0.0])        # runs/2026-11-22_elp lens file
CAM_SIZE = (640, 480)
MIN_TAG_PX = 18.0                                          # shortest side for a small tag to count as readable
ROLL_DEG = 0.0                                             # the roll trim levels the jaw tips, so y5 is level:
                                                           # modelled as roll 0


@dataclass
class Design:
    jaw_us: float = 1540.0          # the jaws stand 25 mm apart; a rubber band around both fingers pulls them closed
                                    # against the servo, which takes their play out (the pulse is set with the band on)
    side: int = -1                  # -1: the jaw on the picture's left (-y5), +1: the right
    ahead: float = 30.0             # axle ahead of the jaw tip (z5)
    below: float = 0.0              # axle below the bottom of the finger plates and the bracket's plate (-x5)
    hang: float = 38.0              # axle to the magnet's face, hanging free (the axle at the slot's upper end)
    slot: float = 14.0              # how far the magnet can ride up on the axle
    overtravel: float = 7.0         # the arm is sent this much lower than where the magnet just lands: the arm's height
                                    # may be 7 mm off either way and the magnet still lands and still has slot left
    mag_in: float = 11.0            # magnet axis from the strip's middle plane, toward the gripper's axis: keeps the
                                    # magnet's screw head clear of the strip
    plate_t: float = 3.0            # printed wall thickness
    screw_d: float = 3.0            # jaw tip screw (M3 assumed: check)
    axle_d: float = 3.0             # axle screw M3 with a nylon-insert nut
    magnet_screw_d: float = 4.0     # the magnet's tapped hole (M4 on most P20/15; the slot in the foot takes M3 too)
    jaw: JawModel = field(default_factory=JawModel, repr=False)

    # ---- points in frame 5
    def tip_center(self):
        """Center of the jaw tip's screw, on the bottom face of the finger plates."""
        j = self.jaw
        y = self.side * (self.jaw.gap(self.jaw_us) / 2.0 + j.tip_width_mm / 2.0)
        x = j.stack_mid_x5 - j.stack_mm / 2.0
        z = j.tip_z5(self.jaw_us) - j.screw_from_tip_mm
        return np.array([x, y, z])

    def tip_front(self):
        return self.jaw.tip_z5(self.jaw_us)

    def outer_y(self):
        """The jaw's outer face across the jaws."""
        return self.side * (self.jaw.gap(self.jaw_us) / 2.0 + self.jaw.tip_width_mm)

    def axle(self):
        """Axle center in frame 5. The tab lies against the jaw's outer face; the axle is at the tab's middle."""
        c = self.tip_center()
        y = self.outer_y() + self.side * self.plate_t / 2.0
        return np.array([c[0] - self.plate_t - self.below, y, self.tip_front() + self.ahead])

    def strip_y(self):
        """The hanger strip's middle plane, outside the tab (one washer, 0.5 mm, between them)."""
        return self.axle()[1] + self.side * (self.plate_t + 0.5)

    def magnet_5(self):
        """The point of frame 5 straight above the magnet's axis at the axle's height (the axle moved across)."""
        a = self.axle().copy()
        a[1] = self.strip_y() - self.side * self.mag_in
        return a

    def to_dict(self):
        d = asdict(self); d.pop("jaw", None)
        return d


def down_in_5(R):
    return R.T @ np.array([0.0, 0.0, -1.0])


class Rig:
    def __init__(self, layout=LAYOUT, near_edge=NEAR_EDGE):
        robot.load_config(str(CONFIG))
        self.env = safety.Envelope()
        self.layout = json.loads(Path(layout).read_text())
        self.d = near_edge + 4 * SQUARE                        # mat X to base x
        self.mount = elp_bracket_mount(CAM_TILT)
        self.mount = geometry.CameraMount(pos_5=CAM_POS5, up_5=self.mount.up_5, right_5=self.mount.right_5,
                                          f_px=CAM_K[0, 0], ref_width=640)
        self.T5c = self.mount.T_5c()
        self.tags = [t for t in self.layout["tags"]]
        self.tag_corners = [np.array([[c[0] + self.d, c[1], BOARD_Z] for c in t["corners"]]) for t in self.tags]
        self.tag_kind = [t["kind"] for t in self.tags]
        env5 = json.loads((REPO / "studies/arm-precision/armprec/data/rot3u_envelope.json").read_text())
        self.boxes5 = [(np.array(b["lo"]), np.array(b["hi"])) for b in env5["links"]["5"]]
        self.cam_box5 = [(np.array(e["lo"]), np.array(e["hi"])) for e in env5["extra"] if "camera" in e["part"]]

    # ---- places
    def squares(self):
        return [(f"{s['number']}", np.array([s["center"][0] + self.d, s["center"][1]]))
                for s in self.layout["squares"] if s["dark"]]

    def slots(self):
        return [(s["name"], np.array([s["center"][0] + self.d, s["center"][1]]), s["usable"]) for s in self.layout["slots"]]

    def neighbours(self, xy, radius=40.0):
        """Dark squares and slots within radius of xy (where other pieces may stand), less xy itself."""
        pts = [p for _, p in self.squares()] + [p for _, p, _ in self.slots()]
        return [p for p in pts if 1.0 < np.linalg.norm(p - xy) < radius]

    # ---- poses
    def pose(self, P, phi, v5):
        yaw = math.atan2(P[1], P[0])
        for _ in range(4):
            o = P - R05(yaw, phi, ROLL_DEG) @ v5
            yaw = math.atan2(o[1], o[0])
        return ik.solve(o[0], o[1], o[2], float(phi), roll_deg=ROLL_DEG, margin_deg=2.0)

    def gripper_points(self, ds: Design):
        """Points of the gripper, camera, fingers at the design's pulse and the tip bracket, frame 5 (no hanger)."""
        pts = []
        for lo, hi in self.boxes5 + self.cam_box5:
            if "finger" in str(lo):
                continue
            pts += [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
        for (x0, y0, z0), (x1, y1, z1) in [((b[0][0], b[0][1], b[0][2]), (b[1][0], b[1][1], b[1][2]))
                                           for b in ds.jaw.finger_boxes_5(ds.jaw_us)]:
            pts += [[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        pts += [list(p) for p in self.tip_bracket_points(ds)]
        return np.array(pts, float)

    def tip_bracket_points(self, ds: Design):
        c, a = ds.tip_center(), ds.axle()
        t = ds.plate_t
        r = 4.5                                                   # material around the axle hole
        x_lo = a[0] - r
        ys = sorted([ds.outer_y(), ds.outer_y() + ds.side * t])
        z_lo, z_hi = c[2] - 6.0, a[2] + r
        tab = [[x, y, z] for x in (x_lo, c[0]) for y in ys for z in (z_lo, z_hi)]
        yp = sorted([c[1] - 6.0, c[1] + 6.0, ds.outer_y()])
        plate = [[x, y, z] for x in (c[0] - t, c[0]) for y in (yp[0], yp[-1]) for z in (z_lo, c[2] + 6.0)]
        return np.array(tab + plate, float)

    def T05(self, q):
        return geometry.frames(q)[5]

    def place(self, ds: Design, xy, top_z, phi, seated=True):
        """Pose with the magnet resting on a surface at top_z over xy (seated: the arm has come down the overtravel,
        the magnet riding up the slot); or hanging free just above it (seated False)."""
        A_world_z = top_z + ds.hang - (ds.overtravel if seated else -2.0)
        P = np.array([xy[0], xy[1], A_world_z])
        return self.pose(P, phi, ds.magnet_5())

    def magnet_world(self, ds: Design, q, top_z, seated=True):
        """Axle, the hanger's bottom, the magnet's face center, in the base frame (magnet hanging straight down)."""
        T = self.T05(q)
        A = T[:3, :3] @ ds.axle() + T[:3, 3]
        C = T[:3, :3] @ ds.magnet_5() + T[:3, 3]
        S = T[:3, :3] @ np.array([0.0, ds.strip_y() - ds.axle()[1], 0.0])     # strip plane offset across the axle
        face_z = top_z if seated else A[2] - ds.hang
        M = np.array([C[0], C[1], face_z])
        return A, S, M

    # ---- camera
    def project(self, q, P, margin=0.0):
        import cv2
        T = self.T05(q) @ self.T5c
        Pc = (np.linalg.inv(T) @ np.c_[P, np.ones(len(P))].T)[:3].T
        if (Pc[:, 2] <= 5).any():
            return None
        rn = np.hypot(Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2])
        if (rn > 1.2).any():
            return None
        uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), CAM_K, CAM_DIST)
        uv = uv.reshape(-1, 2)
        w, h = CAM_SIZE
        if (uv[:, 0] < margin).any() or (uv[:, 0] > w - margin).any() or (uv[:, 1] < margin).any() or (uv[:, 1] > h - margin).any():
            return None
        return uv

    def hanger_T(self, ds, q, lift=0.0):
        """Hanging frame of the magnet hanger in the base frame: origin at the axle raised by lift (how far the magnet
        has ridden up the slot), Y along the axle, Z up."""
        T = self.T05(q)
        A = T[:3, :3] @ ds.axle() + T[:3, 3]
        y = T[:3, 1].copy(); y[2] = 0.0; y /= np.linalg.norm(y)
        z = np.array([0.0, 0.0, 1.0]); x = np.cross(y, z)
        H = np.eye(4); H[:3, :3] = np.column_stack([x, y, z]); H[:3, 3] = A + [0, 0, lift]
        return H

    def part_points(self, ds):
        if getattr(self, "_pp", None) is None or self._pp[0] != ds.to_dict():
            import parts
            tb = parts.mesh(parts.tip_bracket(ds))[0]
            hg = parts.mesh(parts.magnet_hanger(ds))[0]
            self._pp = (ds.to_dict(), tb, hg)
        return self._pp[1], self._pp[2]

    def occluders(self, ds, q, top_z, xy, seated=True):
        """Picture outlines (convex hulls) of the magnet, the hanger and the tip bracket at pose q."""
        import cv2
        A, S, M = self.magnet_world(ds, q, top_z, seated)
        out = []
        tb, hg = self.part_points(ds)
        T = self.T05(q)
        H = self.hanger_T(ds, q, lift=ds.overtravel if seated else 0.0)
        for P in ((T[:3, :3] @ tb.T).T + T[:3, 3], (H[:3, :3] @ hg.T).T + H[:3, 3]):
            uv = self.project(q, P, margin=-2000)
            if uv is not None:
                out.append(cv2.convexHull(uv.astype(np.float32)))
        th = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        ring = lambda c, r, z: np.c_[c[0] + r * np.cos(th), c[1] + r * np.sin(th), np.full(16, z)]
        mag = np.vstack([ring(M, MAGNET_D / 2, M[2]), ring(M, MAGNET_D / 2, M[2] + MAGNET_H), [A]])
        for P in (mag,):
            uv = self.project(q, P, margin=-2000)
            if uv is not None:
                out.append(cv2.convexHull(uv.astype(np.float32)))
        return out

    def tags_seen(self, ds, q, top_z, xy):
        import cv2
        occ = self.occluders(ds, q, top_z, xy)
        n = 0
        ids = []
        for t, C, k in zip(self.tags, self.tag_corners, self.tag_kind):
            uv = self.project(q, C, margin=4)
            if uv is None:
                continue
            side = min(float(np.linalg.norm(uv[i] - uv[(i + 1) % 4])) for i in range(4))
            if side < (MIN_TAG_PX if k == "small" else MIN_TAG_PX):
                continue
            if any(cv2.pointPolygonTest(h, (float(u), float(v)), False) >= 0 for h in occ for u, v in uv):
                continue
            n += 1; ids.append(int(t["id"]))
        return n, ids

    def low_clear(self, ds, q, top_z, xy):
        """Lowest gripper point (no hanger) above the tallest neighbour top, where it is over a neighbour."""
        T = self.T05(q)
        P = (T[:3, :3] @ self.gripper_points(ds).T).T + T[:3, 3]
        worst = np.inf
        for nb in self.neighbours(xy, 60.0):
            near = np.hypot(P[:, 0] - nb[0], P[:, 1] - nb[1]) < PIECE_D / 2 + 3.0
            if near.any():
                worst = min(worst, float(P[near, 2].min()) - (BOARD_Z + KING_H))
        table = float(P[:, 2].min()) - BOARD_Z
        return worst, table

    def evaluate(self, ds: Design, xy, phis=range(-90, -9, 5), top_h=PIECE_H, need_clear=4.0):
        """Best pitch for picking at xy: reachable seated and hanging free 30 mm higher, arm envelope clear, gripper
        clear of a king on every neighbouring place by need_clear, piece and magnet in the picture; most tags."""
        top_z = BOARD_Z + top_h
        best = None
        for phi in phis:
            q = self.place(ds, xy, top_z, phi)
            if q is None or not self.env.ok(q):
                continue
            qa = self.pose(np.array([xy[0], xy[1], top_z + ds.hang + 30.0]), phi, ds.magnet_5())
            if qa is None or not self.env.ok(qa):
                continue
            nb_clear, table = self.low_clear(ds, q, top_z, xy)
            if nb_clear < need_clear or table < 8.0:
                continue
            A, S, M = self.magnet_world(ds, q, top_z)
            # the hanger must hang clear of the finger: the magnet's rim and the strip stay ahead of the tip
            Rt = self.T05(q)[:3, :3]
            down5 = down_in_5(Rt)
            ang = math.degrees(math.atan2(down5[2], -down5[0]))      # 0: straight under (-x5), 90: straight ahead (+z5)
            if ang < 10.0 or ang > 100.0:
                continue
            piece = self.project(q, np.array([[xy[0], xy[1], BOARD_Z + 6.0], [xy[0], xy[1], top_z]]), margin=20)
            mag = self.project(q, np.array([M + [0, 0, MAGNET_H / 2]]), margin=10)
            if piece is None or mag is None:
                continue
            n, ids = self.tags_seen(ds, q, top_z, xy)
            na, _ = self.tags_seen(ds, qa, top_z, xy)
            score = min(n, na) + 0.02 * phi * 0                  # tags first
            cand = dict(phi=phi, q=[round(float(v), 2) for v in q], qa=[round(float(v), 2) for v in qa],
                        tags=n, tags_above=na, nb_clear=round(nb_clear, 1), table=round(table, 1),
                        hang_angle=round(ang, 1), piece_px=[round(float(v), 1) for v in piece[1]],
                        magnet_px=[round(float(v), 1) for v in mag[0]], tag_ids=ids)
            if best is None or (min(n, na), n) > (min(best["tags"], best["tags_above"]), best["tags"]):
                best = cand
        return best

    def why_not(self, ds: Design, xy, phis=range(-90, -9, 5), top_h=PIECE_H, need_clear=4.0):
        """In words, why evaluate() finds no pose at xy: the first test each pitch fails, the most common first."""
        top_z = BOARD_Z + top_h
        fails = {}
        for phi in phis:
            q = self.place(ds, xy, top_z, phi)
            if q is None:
                k = "no joint angles put the magnet there"
            elif not self.env.ok(q):
                k = "the arm would hit itself or the table"
            else:
                qa = self.pose(np.array([xy[0], xy[1], top_z + ds.hang + 30.0]), phi, ds.magnet_5())
                nb, table = self.low_clear(ds, q, top_z, xy)
                if qa is None or not self.env.ok(qa):
                    k = "the hover 30 mm above is out of reach"
                elif nb < need_clear or table < 8.0:
                    k = f"the gripper would come down onto a king on a neighbouring place"
                else:
                    k = "the piece or the magnet would be out of the camera's picture"
            fails.setdefault(k, []).append(phi)
        parts = sorted(fails.items(), key=lambda kv: -len(kv[1]))
        return "; ".join(f"{k} (pitch {min(v)} to {max(v)} deg)" if len(v) > 1 else f"{k} (pitch {v[0]} deg)"
                         for k, v in parts)

    def survey(self, ds: Design, slots=True, top_h=PIECE_H):
        rows = []
        for name, xy in self.squares():
            rows.append(dict(name=name, xy=[round(float(v), 1) for v in xy], usable=True, best=self.evaluate(ds, xy, top_h=top_h)))
        if slots:
            for name, xy, usable in self.slots():
                rows.append(dict(name=name, xy=[round(float(v), 1) for v in xy], usable=usable,
                                 best=self.evaluate(ds, xy, top_h=top_h)))
        return rows


def summary(rows):
    sq = [r for r in rows if not r["name"][0] in "LR"]
    sl = [r for r in rows if r["name"][0] in "LR" and r["usable"]]
    ok_sq = [r for r in sq if r["best"]]
    ok_sl = [r for r in sl if r["best"]]
    tags = [min(r["best"]["tags"], r["best"]["tags_above"]) for r in ok_sq]
    return dict(squares=len(ok_sq), n_squares=len(sq), slots=len(ok_sl), n_slots=len(sl),
                min_tags=min(tags) if tags else 0, mean_tags=round(float(np.mean(tags)), 1) if tags else 0.0,
                failed=[r["name"] for r in sq + sl if not r["best"]],
                few_tags=sorted([(min(r["best"]["tags"], r["best"]["tags_above"]), r["name"]) for r in ok_sq])[:6])


def search(rig: Rig = None, say=print):
    rig = rig or Rig()
    out = []
    for jaw_us in (1150.0, 1400.0, 1560.0):
        for side in (-1, 1):
            for ahead in (6.0, 12.0, 18.0):
                for below in (2.0, 8.0):
                    for hang in (40.0, 50.0, 60.0):
                        ds = Design(jaw_us=jaw_us, side=side, ahead=ahead, below=below, hang=hang)
                        s = summary(rig.survey(ds))
                        out.append((ds.to_dict(), s))
                        say(f"jaw {jaw_us:.0f} side {side:+d} ahead {ahead:.0f} below {below:.0f} hang {hang:.0f}: squares "
                            f"{s['squares']}/{s['n_squares']} slots {s['slots']}/{s['n_slots']} tags min {s['min_tags']} "
                            f"mean {s['mean_tags']} failed {s['failed'][:6]}")
    return out


if __name__ == "__main__":
    search()
