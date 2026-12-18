"""Pick and place with the hung electromagnet (magnet hanger 0.3.0, studies/magnet-pickup/hanger) and T40 pieces.

The magnet hangs straight down from an axle on the left jaw tip; it rides up a slot when it lands. A pick:

    look      from the look pose: where the piece really is (the camera and the tags, PickPlace.look)
    hover     the magnet hanging `hover_mm` above the piece's screw head; the tags there give the arm model's error
              at this place, which is added to every target that follows (PickPlace._tag_shift)
    swing     wait for the magnet to stop swinging
    down      slowly, to `overtravel_mm` below where the magnet just lands: the arm's height may be that far off
              either way and the magnet still lands, riding up its slot instead of pushing the piece
    on        magnet on, a short dwell
    up        back to the hover height; the piece hangs from the magnet by its head
The held pieces are not looked at: from the gripper camera they hang below the picture (Tico, 2026-12-12). After a
move (pick and place) the board views (armprec.boardcheck: poses where the hanging magnet is clear of every stack) read
both places: the first must be empty, the second must hold a piece. A missed pick is tried once more; a piece left
behind, a king split in two or a piece dropped on the way stops the run with what is wrong.

A place is the same in reverse (down until the carried piece stands on the mat or on the piece under it, magnet off,
up), then an optional look at where it stands.

Steps of the checkers game (checkers_game.game.Step: kind "move" | "remove" | "crown", square, to, checkers, color)
are run with do_step(); captured stacks go to their color's tray (storage slots), and a crown is a piece taken from
its color's tray and set on top of the piece on the square.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, asdict

import numpy as np

import cv2

from rot3u_demo4 import robot

from . import boardcheck, pickplace, piecevision, playmat
from .pickplace import RunStop

T40 = piecevision.T40


@dataclass
class MagnetTool:
    """Where the magnet is, from the hanger's design (studies/magnet-pickup/hanger, Design 0.3.0). magnet_5: the point
    of DH frame 5 on the magnet's axis at the axle's height (the magnet's face hangs `hang_mm` straight below it)."""
    magnet_5: tuple = (-8.72, -17.17, 33.07)
    hang_mm: float = 38.0             # axle to the magnet's face, hanging free
    slot_mm: float = 14.0             # how far the magnet can ride up its slot
    overtravel_mm: float = 7.0        # how far below where the magnet just lands the arm is sent
    capture_mm: float = 5.0           # the cup's cone (0.4.0) leads a piece this far off center
    jaw_us: float = 1540.0            # the gripper's pulse while the magnet is in use (pads 25 mm apart, rubber band)
    cup_mm: float = 8.4               # the cup's rim below the magnet's face (cone cup 0.4.0; 0.3.0: 3.0)
    trim: tuple = (0.0, 0.0)          # aim correction (mm): out from the base along the reach (+), to the arm's left (+);
                                      # the hanger's real pivot against its design, from the aim check (M6)
    lean: tuple = ()                  # ((reach mm, deg), ...): how far the magnet and what it holds lean from plumb,
                                      # bottom away from the base (+), at that reach of the axle from the base axis.
                                      # The magnet's leads push it (Tico, 2026-12-12: near and high mostly plumb,
                                      # far leaning out). Empty: plumb. fit_lean() makes it from measured places

    def lean_deg(self, reach_mm):
        if not self.lean:
            return 0.0
        r, d = zip(*sorted(self.lean))
        return float(np.interp(reach_mm, r, d))

    def to_dict(self):
        return asdict(self)

    def hang(self, floor_mm=None):
        """For safety.Envelope(hang=...): the magnet's lowest point (the cup's rim) below the axle point; floor_mm: the
        height above the table it must keep (over the pieces)."""
        h = {"point_5": list(self.magnet_5), "drop_mm": self.hang_mm + self.cup_mm}
        if floor_mm is not None:
            h["floor_mm"] = float(floor_mm)
        return h


@dataclass
class Trays:
    """Storage slots per color, filled in order; `stacks` holds what each slot has: (color, checkers)."""
    slots: dict = field(default_factory=lambda: {
        # the weak slots (fewest tags in view: R3, R6, R12) last; L2 and R1 are crossed out on the mat
        "blue": ["R2", "R4", "R5", "R7", "R8", "R9", "R10", "R11", "R3", "R6", "R12"],
        "red": ["L1", "L3", "L4", "L5", "L6", "L7", "L8", "L9", "L10", "L11", "L12"]})
    stacks: dict = field(default_factory=dict)

    def free(self, color):
        for s in self.slots[color]:
            if s not in self.stacks:
                return s
        raise RunStop(f"the {color} tray is full")

    def filled(self, color):
        """The last slot of a color that holds a single piece (where a piece for a crown is taken from). A captured
        king stays a stack in its slot: the magnet lifts a stack as one (the lower head is pulled onto the upper
        screw), so it cannot take one piece off it."""
        for s in reversed(self.slots[color]):
            if self.stacks.get(s, (None, 0))[1] == 1:
                return s
        raise RunStop(f"no single {color} piece in its tray to crown with: put one in slot {self.slots[color][0]} "
                      f"and record it with trays.put")

    def put(self, slot, color, checkers=1):
        self.stacks[slot] = (color, int(checkers))

    def take(self, slot):
        color, n = self.stacks[slot]
        if n > 1:
            self.stacks[slot] = (color, n - 1)
        else:
            del self.stacks[slot]
        return color


PITCHES_M = tuple(range(-90, -9, 5))


_VIEWS = {}   # board views planned in this kernel, by mat place, arm offsets and travel height


class MagnetPickPlace(pickplace.PickPlace):
    def __init__(self, session, spec, meter, intr, mount, jaw, color, face_z_mm, tool: MagnetTool = None, trays: Trays = None,
                 hover_mm=30.0, carry_clear_mm=10.0, swing_s=2.0, magnet_dwell_s=0.4, prefer_pitch=-50.0,
                 check_pick=True, measure_place=True, piece=None, **kw):
        self.tool = tool or MagnetTool()
        kw.setdefault("grip", dict(open=self.tool.jaw_us, hold=self.tool.jaw_us, release=self.tool.jaw_us,
                                   approach=self.tool.jaw_us))
        super().__init__(session, spec, meter, intr, mount, jaw, color, face_z_mm, piece=dict(T40, **(piece or {})), **kw)
        self.v5 = np.asarray(self.tool.magnet_5, float)
        self.trays = trays or Trays()
        self.hover_mm, self.carry_clear, self.swing_s = float(hover_mm), float(carry_clear_mm), float(swing_s)
        self.magnet_dwell, self.prefer_pitch = float(magnet_dwell_s), float(prefer_pitch)
        self.check_pick, self.measure_place = bool(check_pick), bool(measure_place)
        self.look_clear = 10.0                    # magnet face over a king at the look pose, mm
        self.travel_clear = 9.2                   # the hanging magnet (or what it holds) this far over a king when it moves
        self.step_mm = 3.0                        # vertical moves over a place in steps this long (mm)
        self.recheck_mm = 10.0                    # the tags read again this high over a place (None: not)
        self.tag_max_dz = 20.0                    # the tags' height correction is 8-12 mm on Tico's arm (2026-12-17): at the
                                                  # places the old 12 mm limit threw it away, and they landed 6-12 mm off
        self.found_ok_mm = 12.0                   # a place measured within this of its target counts as there
        self.bump_cross = 3.0                     # the magnet's looks come from more pitches than the gripper's: the arm
                                                  # model differs more between them (10 mm in the simulator's quick tour)
        self.S.envelope.hang = None               # set by _hang_check below
        self._Cb = None
        self.enough_tags = 8                      # more tags than this add nothing to a pitch's score
        self.corr_room_mm = 8.0                   # a chosen pitch must allow the tags' correction this far toward or
                                                  # away from the base
        self.check_moves = bool(check_pick)       # read the board after every move (boardcheck)
        self.look_enabled = True                  # the fine look before a pick and after a place (False: grey pieces)
        self.sweep_deg = (0.0, -8.0, 8.0, -15.0, 15.0)   # base turns tried when a place is hidden or unclear
        self.board = None                         # {place: checkers} expected on the mat, when known (set_board)
        self._views = None
        self.magnet_need_s = 25.0
        self._hang_check()                        # every move keeps the hanging magnet over the pieces (safety)                 # heat budget a pick-to-place carry needs (servo_bridge 0.6), s
        self.two_view = False                     # the gripper's checks do not apply to the magnet
        self.grasp_trim = False

    # ================================================================== heights (above the mat's face)
    def head_top(self, level=0, checkers=1):
        """Height of the screw head on top of a stack of `checkers` pieces whose lowest piece stands at `level`."""
        return (level + checkers - 1) * self.piece["stack"] + self.piece["head_top"]

    def held_height(self):
        h = self.held or {}
        return (h.get("checkers", 1) - 1) * self.piece["stack"] + self.piece["head_top"]

    def magnet_target(self, XY, face_h, dz=0.0):
        """Base-frame target of the magnet point (magnet_5) for the magnet's face at face_h above the mat, hanging free,
        then dz higher. With a lean (MagnetTool.lean), the axle is moved toward the base so that the bottom of what
        hangs (the magnet's face, or the bottom of the stack it holds) is over XY."""
        P = self.base(XY, face_h + self.tool.hang_mm + dz)
        tr, tl = self.tool.trim
        if tr or tl:                                   # the aim check's correction, turning with the arm
            r = P[:2] / max(np.hypot(*P[:2]), 1e-9)
            P[:2] += tr * r + tl * np.array([-r[1], r[0]])
        if not self.tool.lean:
            return P
        L = self.tool.hang_mm + (self.held_height() if self.held is not None else 0.0)
        r = P[:2] / max(np.hypot(*P[:2]), 1e-9)
        for _ in range(2):                                  # the lean depends on where the axle ends up
            a = np.radians(self.tool.lean_deg(float(np.hypot(*P[:2]))))
            P = self.base(XY, face_h + self.tool.hang_mm * np.cos(a) + dz)
            P[:2] -= L * np.sin(a) * r
            if tr or tl:
                P[:2] += tr * r + tl * np.array([-r[1], r[0]])
        return P

    def fit_lean(self, records=None, bins=(0.0, 190.0, 250.0, 1e9), min_n=2):
        """The lean table from measured places: each place with a measured offset gives the lean at its reach as
        asin(radial offset / length to the bottom of the stack); the median per reach bin. Returns ((reach, deg), ...)
        to put in MagnetTool.lean (added to the lean already in use)."""
        rows = []
        for r in (self.records if records is None else records):
            if r.get("what") != "place" or r.get("off_mm") is None:
                continue
            P = self.base(np.asarray(r["XY"], float), 0.0)
            u = P[:2] / max(np.hypot(*P[:2]), 1e-9)
            off_b = self._mat_dir_to_base(r["off_mm"])
            e = float(off_b @ u)                            # outward from the base, mm
            L = self.tool.hang_mm + (r.get("checkers", 1) - 1) * self.piece["stack"] + self.piece["head_top"]
            reach = float(np.hypot(*P[:2]))
            rows.append((reach, np.degrees(np.arcsin(np.clip(e / L, -1, 1))) + self.tool.lean_deg(reach)))
        out = []
        for lo, hi in zip(bins, bins[1:]):
            sel = [(rr, d) for rr, d in rows if lo <= rr < hi]
            if len(sel) >= min_n:
                out.append((round(float(np.median([x[0] for x in sel])), 0), round(float(np.median([x[1] for x in sel])), 2)))
        self.log("fit_lean", n=len(rows), table=out)
        return tuple(out)

    def _mat_dir_to_base(self, v):
        """A mat-frame (X, Y) direction as a base-frame (x, y) one."""
        a, b = self.base(np.zeros(2), 0.0), self.base(np.asarray(v, float), 0.0)
        return (b - a)[:2]

    def pitch_for(self, XY, face_h, hover, min_hover=10.0):
        """(pitch, hover) for a pick or place at XY: among the pitches with the hover pose and the landing pose
        (`overtravel` below contact) in reach and clear of the arm's own parts, with room for the tags' correction,
        the one whose hover picture is best: the target in view beside the cup first, then the most tags read
        (view_score); prefer_pitch breaks ties. At the hover height asked for or, where the arm cannot reach that
        high (the rows nearest the base), the highest one down to min_hover that it can."""
        for room, h in [(r, x) for r in (self.corr_room_mm, self.corr_room_mm / 2.0, 0.0)
                        for x in [hover] + [y for y in np.arange(hover - 5.0, min_hover - 0.1, -5.0)]]:
            best = None
            for phi in PITCHES_M:
                ok = True
                for dz in (h, -self.tool.overtravel_mm):
                    P = self.magnet_target(XY, face_h, dz)
                    r = P[:2] / max(np.hypot(*P[:2]), 1e-9)
                    for d in (np.zeros(3), np.r_[-room * r, -0.75 * room], np.r_[room * r, 0.0]):
                        q = self.pose_at(P + d, phi, self.v5)          # room for the tags' correction (it moved a
                        if q is None:                                  # near-row pose into the base's margin)
                            ok = False
                        elif dz < 0:
                            with self._landing():                      # landing: the magnet rests on the piece
                                ok = not self.S.envelope.problems(q)
                        else:
                            with self._near_target():                  # the hover: straight over the target
                                ok = not self.S.envelope.problems(q)
                        if not ok:
                            break
                    if not ok:
                        break
                if not ok:
                    continue
                qh = self.pose_at(self.magnet_target(XY, face_h, h), phi, self.v5)
                seen, tags = self.view_score(qh, XY)
                key = (seen, min(tags, self.enough_tags), -abs(phi - self.prefer_pitch))
                if best is None or key > best[0]:
                    best = (key, phi, tags)
            if best is not None:
                (seen, _, _), phi, tags = best
                self.log("pitch_choice", XY=list(map(float, XY)), phi=phi, hover=float(h), target_in_view=seen, tags=tags,
                         lowered=h < hover, room_mm=room)
                if room < self.corr_room_mm:
                    self.say(f"mat X {XY[0]:+.0f} Y {XY[1]:+.0f}: at the edge of reach, {room:.0f} mm left for the tags' correction")
                return phi, float(h)
        raise RunStop(f"no gripper pitch puts the magnet over mat X {XY[0]:+.0f} Y {XY[1]:+.0f}")

    def view_score(self, q, XY):
        """By the arm model at q: (is the place XY in the usable picture, not behind the hanging cup?, how many tags
        are read)."""
        from rot3u_demo4 import geometry
        if self._Cb is None:
            corners = np.array([self.spec.to_target(t["corners"]) for t in self.spec.tags])
            self._Cb = (self.T0b @ np.c_[corners.reshape(-1, 3), np.ones(corners.shape[0] * 4)].T)[:3].T.reshape(-1, 4, 3)
        qm = list(np.asarray(q, float)[:5] + self.off)
        tags = len(playmat.visible_tags(self._Cb, qm, self.T5c, self.K, self.dist, self.intr.size, jaw_frac=boardcheck.JAW_FRAC))
        w, h = self.intr.size
        Tc0 = np.linalg.inv(geometry.frames(qm)[5] @ self.T5c)
        Tcb = Tc0 @ self.T0b
        _, polys = boardcheck._outline(Tcb, self.spec, self.K, self.dist, XY, self.piece)
        if not polys:
            return False, tags
        tgt = boardcheck._poly_mask(polys, (h, w))
        A = (self.model_T05(q) @ np.r_[self.v5, 1.0])[:3]            # the cup and magnet: a cylinder under the axle
        face = A[2] - self.tool.hang_mm
        ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        ring = np.c_[np.cos(ang), np.sin(ang)] * (self.piece["d"] / 2.0)
        pts = np.vstack([np.c_[A[0] + ring[:, 0], A[1] + ring[:, 1], np.full(len(ring), z)]
                         for z in (face - self.tool.cup_mm, face, face + 15.0)])
        pc = (Tc0 @ np.c_[pts, np.ones(len(pts))].T)[:3].T
        cup = np.zeros((h, w), np.uint8)
        if (pc[:, 2] > 12).all():
            uv, _ = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), self.K, self.dist)
            cv2.fillConvexPoly(cup, np.round(cv2.convexHull(uv.reshape(-1, 2).astype(np.float32)).reshape(-1, 2)).astype(np.int32), 255)
        cup[int(h * (1 - boardcheck.JAW_FRAC)):] = 255
        n = int(np.count_nonzero(tgt))
        free = int(np.count_nonzero(cv2.bitwise_and(tgt, cv2.bitwise_not(cup))))
        return bool(n > 150 and free >= 0.6 * n), tags

    def magnet_face_mm(self, q):
        """By the arm model: how high the hanging magnet's face (or the bottom of what it holds) is above the mat."""
        A = self.model_T05(q) @ np.r_[self.v5, 1.0]
        h = A[2] - self.tool.hang_mm - self.face
        return h - (self.held_height() if self.held is not None else 0.0)

    def look_pose(self, P, away=None, phi=None):
        """As the gripper's look pose, but the hanging magnet (and what it holds) must stay `look_clear_mm` above a
        king anywhere under it: the gripper's look pose swings the magnet down to the mat beside the piece. The lens
        is moved farther back along its axis until it does (Tico, 2026-12-12: from the gripper camera the held pieces
        hang below the picture, so the look pose is where the mat is checked)."""
        base = self.look_mm if away is None else away
        for extra in (0.0, 20.0, 40.0, 60.0, 80.0, 100.0):
            q = super().look_pose(P, base + extra, phi)
            if q is not None and boardcheck.magnet_clear(self, q, self.look_clear) and not self.S.envelope.problems(q):
                return q
        return None

    def _look_or_center(self, where, level, kind):
        """The fine look at a piece where a magnet-clear look pose exists; else the place's center (the cup leads in a
        piece up to about 5 mm off)."""
        from .safety import Blocked
        try:
            m = self.look(where, level=level, kind=kind)
        except RunStop as e:
            if "no clear pose" not in str(e):
                raise
            self.log("look_skipped", where=where, why=str(e))
            return None
        except Blocked as e:                           # no way there that keeps the magnet over the pieces: skip it
            self.log("look_skipped", where=where, why=str(e))
            return None
        return m

    # ================================================================== the board check
    def board_views(self):
        """Board-view poses (planned once, by the arm model) and which place each one reads."""
        if self._views is None:
            key = self._views_key()
            if key in _VIEWS:                          # planned already in this kernel for this mat place and arm
                self._views = _VIEWS[key]
                return self._views
            self.say("planning the board views (about 10 s, once per mat place)...")
            self._views = _VIEWS[key] = boardcheck.plan_views(self, reach=self._reach)
            v, where, unseen = self._views
            self.log("board_views", n=len(v), unseen=[str(u) for u in unseen])
            if unseen:
                self.say(f"board check: {len(v)} views; not seen from any (not checked): {', '.join(map(str, unseen))}")
        return self._views

    def _views_key(self):
        env = self.S.envelope
        return (tuple(np.round(np.asarray(self.T0b, float)[:3, :], 2).ravel()),
                tuple(np.round(np.asarray(env.offsets, float), 2)), repr(sorted((env.hang or {}).items())),
                float(self.look_clear), id(self.spec))

    def read_board(self, names=None, expected=None):
        """{place: (state, share)} for `names` (default: every place), from the board views that see them."""
        views, where, unseen = self.board_views()
        want = set(where) if names is None else {n for n in names if n in where}
        idx = sorted({where[n] for n in want})
        readings = []
        for i in idx:
            if not self._try_goto(views[i]):
                continue
            self._settle()
            f, res = self.frame_pose()
            if not res.ok:
                self.log("board_read", view=i, ok=False, n_tags=res.n_tags)
                continue
            r = boardcheck.read(f, res, self.spec, self.K, self.dist, self.piece, expected,
                                names={n for n in want if where[n] == i})        # each place from its planned view
            readings.append(r)
            self.log("board_read", view=i, n_tags=res.n_tags, states={str(k): v for k, v in r.items()})
        out = boardcheck.combine(readings)
        again = {n for n in want if out.get(n, ("hidden",))[0] in ("hidden", "unclear")}
        for d in (self.sweep_deg if again else ()):    # turn the base a little each way: a place hidden behind the
            for i in sorted({where[n] for n in again}):  # magnet or the jaws comes out from behind them
                q = np.array(views[i], float); q[0] += d
                if self.S.envelope.problems(q) or not boardcheck.magnet_clear(self, q):
                    continue
                if not self._try_goto(q):
                    continue
                self._settle()
                f, res = self.frame_pose()
                if not res.ok:
                    continue
                r = boardcheck.read(f, res, self.spec, self.K, self.dist, self.piece, expected,
                                    names={n for n in again if where[n] == i})
                self.log("board_read", view=i, sweep_deg=d, n_tags=res.n_tags, states={str(k): v for k, v in r.items()})
                for n, v in r.items():
                    if v[0] in ("occupied", "empty"):
                        out[n] = v
                        again.discard(n)
            if not again:
                break
        for n in (names or []):
            if n not in where:
                out[n] = ("unseen", 0.0)
        return out

    def verify(self, empty=(), full=()):
        """Reads the places named and returns the list of what is not as expected: (place, "should be empty" | "should
        hold a piece", state). Places not seen from any view are left out."""
        names = list(empty) + list(full)
        st = self.read_board(names, expected=self.board)
        bad = []
        for n in empty:
            if st.get(n, ("unseen",))[0] in ("occupied", "unclear"):
                bad.append((n, "should be empty", st[n][0]))
        for n in full:
            if st.get(n, ("unseen",))[0] in ("empty", "unclear"):
                bad.append((n, "should hold a piece", st[n][0]))
        self.log("verify", empty=[str(n) for n in empty], full=[str(n) for n in full], bad=[list(map(str, b)) for b in bad])
        return bad

    def _descend(self, P, phi, us, heights, v5=None, corr=None, **kw):
        """As the gripper's descent; where the tags' correction would take the arm into its safety margin (the near
        corner, next to the base), half of it and then none is tried: the cup leads in a piece up to 5 mm off."""
        c = np.zeros(3) if corr is None else np.asarray(corr, float)
        for k in (1.0, 0.5, 0.0):
            try:
                out = super()._descend(P, phi, us, heights, v5=v5, corr=c * k, **kw)
                if k < 1.0:
                    self.say(f"descent with {int(k * 100)} % of the tags' correction ({np.round(c, 1).tolist()} mm): "
                             "the whole of it would take the arm into its safety margin")
                    self.log("corr_scaled", k=k, corr=c.tolist())
                return out
            except RunStop as e:
                if "within" not in str(e) or k == 0.0 or not c.any():
                    raise

    def _goto(self, q, us, slow=False, pre=False, guard=None):
        """As the gripper's, but the approach from below (pre) is left out where it would take the hanging magnet
        under its travel height: every joint backed off a little can swing the magnet 20 mm lower."""
        from .safety import Blocked, us_to_q
        if pre:
            target = robot.pose_us(list(q), us)
            p = [min(robot.MAX_US[c], max(robot.MIN_US[c], u - self.approach_us)) if c < 5 else u for c, u in enumerate(target)]
            if self.S.envelope.problems(us_to_q(p)):
                pre = False
        try:
            return super()._goto(q, us, slow=slow, pre=pre, guard=guard)
        except Blocked as e:
            if "of the way" not in str(e) or self.last_target is None:
                raise                                  # the target itself is refused: nothing to route around
            self.log("route_up", why=str(e))
        # the straight move would swing the hanging magnet low over the pieces: by way of a pose high over the middle of
        # the mat (quick), else up, across and down through poses 10 mm apart
        qa, qb = us_to_q(self.last_target), np.asarray(q, float)
        path = self._by_hub(qa, qb)
        if path is None:
            self.say("routing the magnet over the pieces (up to 10 s)...")
            path = self._route(qa, qb)
        if path is None:
            return super()._goto(q, us, slow=slow, pre=pre, guard=guard)   # (raises the guard's reason)
        for x in path[:-1]:
            super()._goto(x, us)
        return super()._goto(q, us, slow=slow, pre=False, guard=guard)

    def _point(self, q):
        from rot3u_demo4 import geometry
        F = geometry.frames(list(np.asarray(q, float)[:5] + self.S.envelope.offsets))
        return (F[5] @ np.r_[self.v5, 1.0])[:3]

    def _route(self, qa, qb, step_mm=10.0):
        """Poses from qa to qb that keep the hanging magnet clear: straight up from qa, across at one height, straight
        down to qb. None if no height works."""
        import time
        key = (tuple(np.round(qa, 1)), tuple(np.round(qb, 1)), "line")
        bad = self.__dict__.setdefault("_no_way", set())
        if key in bad:
            return None
        t_end = time.time() + 10.0
        A, B = self._point(qa), self._point(qb)
        env = self.S.envelope
        for dz in range(0, 90, 10):
            if time.time() > t_end:
                break
            z = max(A[2], B[2]) + dz
            pts = []
            for P0, P1 in ((A, np.r_[A[:2], z]), (np.r_[A[:2], z], np.r_[B[:2], z]), (np.r_[B[:2], z], B)):
                n = max(1, int(np.ceil(np.linalg.norm(P1 - P0) / step_mm)))
                pts += [P0 + (P1 - P0) * (i / n) for i in range(1, n + 1)]
            path, prev, ok = [], np.asarray(qa, float), True
            for P in pts[:-1]:
                x = None
                for ph in sorted(PITCHES_M, key=lambda p_: abs(p_ - getattr(self, "_route_phi", 0.0))):
                    c = self.pose_at(P, ph, self.v5)
                    if c is not None and not env.problems(c, 1.5) and env.path_problem(prev, c, slack=1.5) is None:
                        x = np.asarray(c, float); self._route_phi = ph; break
                if x is None:
                    ok = False; break
                path.append(x); prev = x
            if ok and env.path_problem(prev, qb, slack=1.5) is None:
                self.log("route", height_mm=float(z), poses=len(path) + 1)
                return path + [np.asarray(qb, float)]
        bad.add(key)
        return None

    def _by_hub(self, qa, qb):
        """qa -> a high pose over the middle of the mat -> qb (or through two of them), or None. Failures are kept, so a
        pair that does not work is not searched again."""
        key = (tuple(np.round(qa, 1)), tuple(np.round(qb, 1)))
        bad = self.__dict__.setdefault("_no_way", set())
        if key in bad:
            return None
        hubs = self._hubs()
        for h in hubs:
            if self._can(qa, h) and self._can(h, qb):
                self.log("route", by="hub", hub=[float(v) for v in h])
                return [h, np.asarray(qb, float)]
        for h1 in hubs:
            if not self._can(qa, h1):
                continue
            for h2 in hubs:
                if h2 is not h1 and self._can(h1, h2) and self._can(h2, qb):
                    self.log("route", by="hubs")
                    return [h1, h2, np.asarray(qb, float)]
        bad.add(key)
        return None

    def _reach(self, q):
        """The arm can go from the high pose over the mat to q and back with the magnet clear."""
        return any(self._can(h, q) and self._can(q, h) for h in self._hubs())

    def _can(self, qa, qb):
        """The guard would let the arm go from qa to qb (directly, by its via pose or one joint at a time)."""
        from .safety import Blocked, q_to_us
        g = self.S.guard
        say, n = g.say, len(g.refused)
        g.say = lambda *a, **k: None
        try:
            g.plan(q_to_us(qa, self.tool.jaw_us), q_to_us(qb, self.tool.jaw_us))
            return True
        except Blocked:
            del g.refused[n:]
            return False
        finally:
            g.say = say

    def _hubs(self):
        if getattr(self, "_hub_poses", None) is None:
            c = np.zeros(2)                            # the middle of the board (xy() is measured from it)
            out = []
            for dz in (70.0, 90.0, 110.0, 130.0):
                for ph in PITCHES_M:
                    x = self.pose_at(self.magnet_target(np.asarray(c, float), self.face, dz), ph, self.v5)
                    if x is not None and self.S.envelope.ok(x):
                        out.append(np.asarray(x, float)); break
            self._hub_poses = out
        return self._hub_poses

    def _try_goto(self, q):
        """To a look or board-view pose; False (nothing moved) where every way there would take the magnet low over
        the pieces."""
        from .safety import Blocked
        try:
            self._goto(q, self.tool.jaw_us, pre=True)
            return True
        except Blocked as e:
            self.log("view_skipped", why=str(e))
            return False

    def _hang_check(self):
        """The envelope's hanging part: the cup's rim, or the bottom of the stack the magnet holds."""
        h = self.tool.hang(self.face + self.head_top(0, 2) + self.travel_clear)
        h["over_x_mm"] = min(float(self.base(XY, 0.0)[0]) for _, XY in boardcheck.places(self.spec)) - 30.0
        if self.held is not None:                     # (nearer the base than every place: the travel height is not needed)
            h["drop_mm"] = self.tool.hang_mm + max(self.tool.cup_mm, self.held_height())
        self.S.envelope.hang = h

    def _near_target(self):
        """Moves straight up or down over the target place: the magnet only has to clear the mat (the piece under it
        is the one being picked or set down; its neighbours are a square away)."""
        import contextlib

        @contextlib.contextmanager
        def ctx():
            keep = self.S.envelope.hang
            if keep:
                self.S.envelope.hang = dict(keep, floor_mm=self.S.envelope.floor)
            try:
                yield
            finally:
                self.S.envelope.hang = keep
        return ctx()

    def _clear_above(self, XY, face_h, phi, corr, dz0):
        """A pose straight above the target at least dz0 over it, high enough to travel (the magnet over the pieces)."""
        env = self.S.envelope
        keep = env.hang
        if keep:                                           # 2 mm spare: the arm gets whole microseconds, not this q
            env.hang = dict(keep, floor_mm=float(keep.get("floor_mm", env.floor)) + 2.0)
        try:
            for dz in np.arange(dz0, dz0 + 81.0, 5.0):     # the lowest one that is clear, at this pitch or the
                for p in sorted(PITCHES_M, key=lambda x: abs(x - phi)):   # nearest one that reaches that high
                    q = self.pose_at(self.magnet_target(XY, face_h, dz) + corr, p, self.v5)
                    if q is not None and env.ok(q):
                        return q
            return None
        finally:
            env.hang = keep

    def _landing(self):
        """The slow vertical moves onto a piece or the mat: the magnet (or the stack it holds) rests and rides up its
        slot, so its free-hanging lowest point may be below the floor; the heights are set by the piece's top."""
        import contextlib

        @contextlib.contextmanager
        def ctx():
            keep = self.S.envelope.hang
            self.S.envelope.hang = None
            try:
                yield
            finally:
                self.S.envelope.hang = keep
        return ctx()

    # ================================================================== the magnet
    def _magnet(self, on):
        self._check()
        if on:                                     # enough heat budget for a whole carry, or wait off until there is
            self.S.magnet()
            left = self.S.magnet_left_s
            if left is None and not self.S.sim:
                raise RunStop("the magnet pick-up needs servo_bridge 0.6 (its heat limit): upload studies/arm-precision/"
                              "firmware/servo_bridge/servo_bridge.ino with the Arduino IDE, close the Serial Monitor, "
                              "and connect again")
            if left is not None and left < self.magnet_need_s:
                wait = self.magnet_need_s - left + 1.0
                self.say(f"magnet cooling: {left:.0f} s of its 60 s budget left, a carry needs {self.magnet_need_s:.0f}: "
                         f"waiting {wait:.0f} s with it off")
                self.log("magnet_wait", left_s=left, wait_s=wait)
                self._sleep(wait)
        state = self.S.magnet(bool(on))
        self.log("magnet", on=bool(on), state=state)
        return state

    def _swing(self):
        self._sleep(self.swing_s)

    def _hover(self, XY, face_h, phi, hover):
        """To the hover pose (coming down onto it from higher on the same vertical) and the tags' correction there."""
        P = self.magnet_target(XY, face_h, hover)
        qh = self._clear_above(XY, face_h, phi, np.zeros(3), hover)   # travel high, then straight down
        q = self.pose_at(P, phi, self.v5)
        if q is None:
            raise RunStop("hover pose out of reach")
        if qh is not None:
            self._goto(qh, self.tool.jaw_us)
            with self._near_target():
                self._goto(q, self.tool.jaw_us, slow=True)
        else:
            with self._near_target():
                self._goto(q, self.tool.jaw_us, pre=True)
        self._settle()
        corr = self._tag_shift(q, P, self.v5)
        self.log("hover", XY=list(map(float, XY)), face_h=face_h, phi=phi, corr=None if corr is None else corr.tolist())
        return q, (np.zeros(3) if corr is None else corr), corr is not None

    def _steps(self, from_dz, to_dz):
        """Heights for a straight vertical move between two heights: step_mm apart (each a short move of all joints
        together, so the magnet stays over the place; one long move swings it sideways along an arc: 2026-12-17)."""
        n = max(1, int(np.ceil(abs(from_dz - to_dz) / self.step_mm)))
        return tuple(float(from_dz + (to_dz - from_dz) * k / n) for k in range(1, n + 1))

    def _lift_from(self, XY_now, face_h_now, phi, corr, to_dz):
        """Straight up from where the magnet is to `to_dz` above face_h_now (less, down to 10 mm, where the arm cannot
        reach that high at this pitch), in step_mm steps."""
        q = None
        for dz in self._steps(-self.tool.overtravel_mm, min(to_dz, 15.0))[:-1]:   # the first 15 mm: off the piece
            qs = self.pose_at(self.magnet_target(XY_now, face_h_now, dz) + corr, phi, self.v5)
            if qs is not None and not self.S.envelope.problems(qs):
                with self._near_target():
                    self._goto(qs, self.tool.jaw_us, slow=True)
        with self._near_target():
            for dz in np.arange(to_dz, 9.9, -5.0):
                q = self.pose_at(self.magnet_target(XY_now, face_h_now, dz) + corr, phi, self.v5)
                if q is not None and not self.S.envelope.problems(q):
                    break
            else:
                raise RunStop("cannot lift from here")
            self._goto(q, self.tool.jaw_us, slow=True)
        self._hang_check()                             # what it holds now counts for the travel height
        qc = self._clear_above(XY_now, face_h_now, phi, corr, to_dz)
        if qc is None:
            raise RunStop(f"cannot rise to travel height here (the magnet's cup {self.travel_clear:.0f} mm over a king): "
                          "lower MAGNET_TRAVEL_MM or keep kings away from this place")
        with self._near_target():                      # up to the travel height, still straight up
            self._goto(qc, self.tool.jaw_us, slow=True)
        return qc

    # ================================================================== pick and place
    def pick(self, where, level=0, checkers=1, look=True, **_):
        """Pick the stack of `checkers` pieces (2: a king) whose lowest piece stands at `level` on `where` (a square
        1-32 or a slot name). Returns the record."""
        if self.held is not None:
            raise RunStop(f"the magnet already holds a piece (from {self.held['from']})")
        XY0 = self.xy(where)
        XY, m = XY0, None
        if look and self.look_enabled:
            m = self._look_or_center(where, level, "king" if checkers == 2 else "single")
            if level == 0 and not (m and m.get("standing")):   # unsure: the left-right sweep, before the center
                r = self.recognize(where)
                if r.get("kind") in ("single", "king") and r.get("XY") is not None:
                    m = {"found": True, "standing": True, "XY": r["XY"], "why": f"sweep {r.get('sweep_deg', 0):+.0f} deg"}
            if m is not None and m.get("found") and m.get("standing") and np.hypot(*(np.asarray(m["XY"]) - XY0)) < 12.0:
                XY = np.asarray(m["XY"], float)
            elif m is not None:                            # the square's center: the cup leads in a piece 5 mm off, an
                self.log("look_unsure", where=where, why=m.get("why", ""))      # empty square is cleared (7.5 mm),
                self.say(f"look at {where}: {m.get('why', 'not sure')}; going to the square's center")   # the board
                                                           # check after the move finds a miss
        top = self.head_top(level, checkers)
        hover = max(self.hover_mm, 10.0)
        phi, hover = self.pitch_for(XY, top, hover)
        q, corr, tagged = self._hover(XY, top, phi, hover)
        self._swing()
        P = self.magnet_target(XY, top)
        with self._landing():
            q, corr = self._descend(P, phi, self.tool.jaw_us, self._steps(hover, -self.tool.overtravel_mm), v5=self.v5,
                                    corr=corr, recheck_mm=self.recheck_mm)
        self._magnet(True)
        self._sleep(self.magnet_dwell)
        self.held = dict(kind="king" if checkers == 2 else "single", checkers=checkers, color=None, **{"from": where},
                         XY=XY.tolist(), level=level)
        with self._landing():
            self._lift_from(XY, top, phi, corr, hover)
        self._hang_check()
        self._settle(look=False)                      # (no picture here: no wait for the camera)
        rec = dict(what="pick", where=where, XY=XY.tolist(), level=level, checkers=checkers, phi=phi, tags=tagged,
                   corr=corr.tolist(), look=None if m is None else {k: m.get(k) for k in ("XY", "n_tags", "picture")})
        self.records.append(self.log(**rec))
        return rec

    def place(self, where, on_level=0, look=True, **_):
        """Set the held stack down on `where`, standing on the mat (on_level 0) or on the piece there (1). Returns the
        record, with the placed piece's offset from the target when measured."""
        if self.held is None:
            raise RunStop("nothing held")
        XY = self.xy(where)
        n = self.held["checkers"]
        face_h = self.head_top(on_level, n)                       # the magnet's face when the carried stack stands there
        need = self.held_height() + self.head_top(0, 2) + self.carry_clear - face_h       # the carried piece clears a king
        hover = max(self.hover_mm, need)
        phi, hover = self.pitch_for(XY, face_h, hover)
        q, corr, tagged = self._hover(XY, face_h, phi, hover)
        self._swing()
        P = self.magnet_target(XY, face_h)
        with self._landing():
            q, corr = self._descend(P, phi, self.tool.jaw_us, self._steps(hover, -self.tool.overtravel_mm), v5=self.v5,
                                    corr=corr, recheck_mm=self.recheck_mm)
        self._magnet(False)
        self._sleep(self.magnet_dwell)
        held, self.held = self.held, None
        self._hang_check()
        with self._landing():
            self._lift_from(XY, face_h, phi, corr, max(self.hover_mm, 10.0))
        rec = dict(what="place", where=where, **{"from": held["from"]}, XY=XY.tolist(), on_level=on_level, checkers=n,
                   phi=phi, tags=tagged, corr=corr.tolist())
        if look and self.measure_place and self.look_enabled:
            m = self._look_or_center(where, on_level, "single") or {}
            if m.get("found"):
                d = np.asarray(m["XY"], float) - XY
                rec.update(placed_XY=m["XY"], error_mm=float(np.hypot(*d)), off_mm=d.tolist(), picture=m.get("picture"))
        self.records.append(self.log(**rec))
        return rec

    def move(self, a, b, checkers=1, on_level=0, label="", level=0, check=None, retries=1):
        """Pick the stack on a, set it on b, then read both places from the board views (check, default
        self.check_moves): a must be empty (or keep its lower pieces), b must hold a piece. A missed pick (a still
        full, b empty) is tried again `retries` times; anything else stops the run, saying what is wrong."""
        check = self.check_moves if check is None else check
        for attempt in range(retries + 1):
            r1 = self.pick(a, level=level, checkers=checkers)
            r2 = self.place(b, on_level=on_level)
            rec = dict(r2, label=label, pick=r1, attempt=attempt)
            if not check:
                break
            bad = self.verify(empty=[a] if level == 0 else [], full=[b] if level == 0 else [a, b])
            if r2.get("error_mm") is not None and r2["error_mm"] < self.found_ok_mm:   # the place's own picture found it
                bad = [x for x in bad if not (x[0] == b and x[2] == "unclear")]       # (off center, the board read
            rec["check"] = bad                                                        # is only "unclear": 2026-12-17)
            if not bad:
                break
            if level > 0 and any(n == a and why == "should hold a piece" for n, why, _ in bad):
                raise RunStop(f"{a} -> {b}: the lower piece came along (the magnet lifts a stack as one: it cannot take "
                              f"the top piece off)")
            missed = {n for n, why, _ in bad} == {a, b} or (bad == [(b, "should hold a piece", "empty")])
            a_full = any(n == a for n, _, _ in bad)
            if a_full and any(n == b for n, _, _ in bad) and attempt < retries:
                self.say(f"{a} -> {b}: the piece was not picked up (still on {a}); trying again")
                continue
            if a_full and checkers == 2:
                raise RunStop(f"{a} -> {b}: the lower piece of the king stayed on {a} (only the top one came to {b})")
            if a_full:
                raise RunStop(f"{a} -> {b}: the piece is still on {a}" + ("" if missed else " and something is on " + str(b)))
            raise RunStop(f"{a} -> {b}: nothing is on {b} after the place (dropped on the way, or fell off): "
                          f"look on the mat and put it on {b} by hand")
        if self.board is not None:
            self.board[b] = self.board.get(b, 0) + checkers
            if level == 0:
                self.board.pop(a, None)
            else:
                self.board[a] = level
        return rec

    # ================================================================== the game's steps
    def do_step(self, step):
        """Run one checkers_game Step (or a dict with its fields). Returns a line of text."""
        get = (lambda k, d=None: step.get(k, d)) if isinstance(step, dict) else (lambda k, d=None: getattr(step, k, d))
        kind, sq, to, n, color = get("kind"), get("square"), get("to"), int(get("checkers", 1) or 1), get("color", "")
        if kind == "move":
            r = self.move(sq, to, checkers=n)
            e = r.get("error_mm")
            return f"moved {n} from {sq} to {to}" + ("" if e is None else f", {e:.1f} mm off")
        if kind == "remove":
            slot = self.trays.free(color)
            self.move(sq, slot, checkers=n)
            self.trays.put(slot, color, n)
            return f"took {n} {color} from {sq} to tray slot {slot}"
        if kind == "crown":
            slot = self.trays.filled(color)
            self.move(slot, sq, on_level=1)                       # a single piece from the tray onto the square
            self.trays.take(slot)
            return f"crowned {sq} with a {color} piece from slot {slot}"
        raise ValueError(f"unknown step kind {kind!r}")

    def recognize(self, where):
        """Look at `where` from a magnet-clear look pose and say what stands there: "king", "single" or "nothing", with
        both outline fits (rms px) and the saved picture. The check before trusting kings to the board."""
        XY = self.xy(where)
        q = self.look_pose(self.base(XY, self.piece["band"] / 2.0))
        if q is None or where not in boardcheck.visible(self, q, names=[where]):
            views, at, _ = self.board_views()          # the board view that reads this place (its own look pose
            q = views[at[where]] if where in at else q   # would hide it behind the jaws or leave it out of the picture)
        if q is None:
            return {"where": where, "kind": "unseen", "why": "no pose sees it with the magnet clear"}
        tries = []
        for d in self.sweep_deg:                       # straight on, then the base turned a little each way: a piece
            qd = np.array(q, float); qd[0] += d          # behind the magnet or the jaws comes out from behind them
            if d and (self.S.envelope.problems(qd) or not boardcheck.magnet_clear(self, qd)
                      or where not in boardcheck.visible(self, qd, names=[where])):
                continue
            if not self._try_goto(qd):
                continue
            self._settle()
            f, res = self.frame_pose()
            if not res.ok:
                continue
            kind, k, s = piecevision.stack_kind(f, res, self.spec, self.color, self.K, self.dist, XY, self.piece,
                                                finder=self.finder, max_rms_px=self.max_rms_px)
            if not (k.get("standing") or s.get("standing")):
                kind = "nothing"
            if self.finder == "mat":                   # by height, as the board check reads a place (2026-12-13: the
                r = boardcheck.read(f, res, self.spec, self.K, self.dist, self.piece, names=None)   # outline fits
                st = r.get(where, ("out", 0.0))         # missed 6 of 6 red and white pieces among a full set)
                if st[0] == "empty":
                    kind = "nothing" if res.n_tags >= self.enough_tags else "unread"   # few tags: the mat's place
                elif st[0] == "occupied":                                              # in the picture is a guess
                    kk = boardcheck.kinds(f, res, self.spec, self.K, self.dist, self.piece, names=[where], readings=r)
                    kind = {"king": "king", "single": "single"}.get(kk.get(where, ("hidden",))[0], "unread")   # a piece,
                    # its height not seen (2026-12-15: square 25 was reported "nothing" with its place 0.78 occupied)
                    k = dict(k, up_share=kk.get(where, (None, None))[1]); s = dict(s, up_share=k["up_share"])
                else:
                    kind = "unread"                    # out of the picture, hidden or unclear: not "nothing"
                k["place"] = s["place"] = st
            best = k if kind == "king" else s
            tries.append((kind in ("king", "single"), -min(np.nan_to_num(k.get("rms_px"), nan=99), np.nan_to_num(s.get("rms_px"), nan=99)),
                          d, kind, k, s, best, f, res))
            if kind in ("king", "single") or (kind == "nothing" and self.finder == "mat"):
                break
        if not tries:
            return {"where": where, "kind": "unseen", "why": "no tags"}
        _, _, d, kind, k, s, best, f, res = max(tries, key=lambda t: (t[0], t[1]))
        out = {"where": where, "kind": kind, "king_rms_px": k.get("rms_px"), "single_rms_px": s.get("rms_px"),
               "place": k.get("place"), "up_share": k.get("up_share"),
               "XY": best.get("XY"), "n_tags": res.n_tags, "sweep_deg": d, "tries": len(tries),
               "picture": self._save(f, f"recognize_{where}", best if best.get("found") else None, f"{where}: {kind}")}
        self.log("recognize", **{k_: v for k_, v in out.items() if k_ != "picture"})
        return out

    def aim_check(self, squares, ask=input, gap_mm=5.0):
        """With a piece standing on each square, one at a time: the magnet (off) hovers gap_mm above its screw head and
        Tico says, by eye or ruler, where the cup's center is against the head: mm toward the mat's far edge (+) or
        near edge (-), and to the left (+) or right (-) as seen from behind the arm. Returns the rows and the trim
        (MagnetTool.trim: out along the reach, to the arm's left) that cancels the mean offset."""
        rows = []
        for sq in squares:
            XY = self.xy(sq)
            top = self.head_top(0, 1)
            try:
                phi, hover = self.pitch_for(XY, top, 30.0)
            except RunStop as e:
                self.say(f"{sq}: {e}"); continue
            ans = ask(f"Put a piece on {sq} and press Enter (s: skip this square): ")
            if ans.strip().lower().startswith("s"):
                continue
            q, corr, tagged = self._hover(XY, top, phi, hover)
            self._swing()
            P = self.magnet_target(XY, top)
            with self._landing():
                self._descend(P, phi, self.tool.jaw_us, (10.0, gap_mm), v5=self.v5, corr=corr)
            self._settle(); self._swing()
            ans = ask(f"{sq}: cup center vs the screw head: mm toward the far edge (+) / near (-), then to the left (+) / "
                      f"right (-), e.g. 3 -5 (Enter: centered, s: skip): ").strip().lower()
            with self._landing():
                self._lift_from(XY, top, phi, corr, hover)
            if ans.startswith("s"):
                continue
            dx, dy = (0.0, 0.0) if not ans else (float(v) for v in ans.replace(",", " ").split()[:2])
            Pb = self.base(XY, 0.0)
            r = Pb[:2] / max(np.hypot(*Pb[:2]), 1e-9); left = np.array([-r[1], r[0]])
            ob = self._mat_dir_to_base((dx, dy))
            row = {"square": sq, "far_mm": dx, "left_mm": dy, "out_mm": float(ob @ r), "arm_left_mm": float(ob @ left),
                   "reach_mm": float(np.hypot(*Pb[:2])), "phi": phi, "tags": tagged, "corr": np.round(corr, 1).tolist()}
            rows.append(row)
            self.log("aim_check", **row)
        if not rows:
            return rows, self.tool.trim
        t0 = self.tool.trim
        trim = (round(t0[0] - float(np.mean([r["out_mm"] for r in rows])), 1),
                round(t0[1] - float(np.mean([r["arm_left_mm"] for r in rows])), 1))
        self.log("aim_trim", trim=trim, n=len(rows))
        return rows, trim

    def set_board(self, board):
        """The pieces expected on the mat: {place: checkers}, or a checkers_game board string (32 characters, "."
        empty, upper case a king) for the squares."""
        if isinstance(board, str):
            board = {i + 1: (2 if c.isupper() else 1) for i, c in enumerate(board) if c not in ". "}
        self.board = dict(board)

    def check_all(self):
        """Read every place the board views see and compare with self.board. Returns the differences:
        [(place, expected checkers, state)]."""
        st = self.read_board(None, expected=self.board)
        out = []
        for n, (state, _) in st.items():
            want = (self.board or {}).get(n, 0)
            if (want and state == "empty") or (not want and state == "occupied") or state == "unclear":
                out.append((n, want, state))
        self.log("check_all", diff=[list(map(str, d)) for d in out])
        return out

    def survey(self, expected, look_again=True):
        """What stands on every square, against `expected` {square: 1 single | 2 king} (squares not named: empty).
        Each board view reads every place it sees (occupied or empty; king or single by height, boardcheck.kinds);
        where the views disagree with each other, leave a square unread or read it wrong, the square is looked at from
        its own look pose (recognize) when look_again. Returns rows (square, want, seen, how, share) and the count
        right. The test of the full set: Tico, 2026-12-13."""
        views, where, unseen = self.board_views()
        seen = {}
        for i in range(len(views)):
            for d in [0.0] + [x for x in self.sweep_deg if x]:
                q = np.array(views[i], float); q[0] += d
                if d and (self.S.envelope.problems(q) or not boardcheck.magnet_clear(self, q)):
                    continue
                if not self._try_goto(q):
                    continue
                self._settle()
                f, res = self.frame_pose()
                if not res.ok:
                    continue
                r = boardcheck.read(f, res, self.spec, self.K, self.dist, self.piece)
                kk = boardcheck.kinds(f, res, self.spec, self.K, self.dist, self.piece, readings=r)
                self._save(f, f"survey_view{i}_{d:+.0f}", None, f"view {i} {d:+.0f} deg")
                for n_, (st, sh) in r.items():
                    if not isinstance(n_, int) or st in ("out", "hidden"):
                        continue
                    k = "nothing" if st == "empty" else kk.get(n_, ("unclear", sh))[0] if st == "occupied" else "unclear"
                    if k in ("hidden",):
                        k = "unclear"
                    seen.setdefault(n_, []).append((k, kk.get(n_, (None, sh))[1] if st == "occupied" else sh))
                self.log("survey_view", view=i, sweep_deg=d, n_tags=res.n_tags,
                         seen={str(a): b for a, b in r.items() if isinstance(a, int)},
                         kinds={str(a): b for a, b in kk.items()})
                break                                    # this view read: the sweep is only for an unread view
        name = {0: "nothing", 1: "single", 2: "king"}
        rows, ok = [], 0
        for sq in range(1, 33):
            want = name[int((expected or {}).get(sq, 0))]
            votes = [k for k, _ in seen.get(sq, []) if k != "unclear"]
            got = max(set(votes), key=votes.count) if votes else "unread"
            how = "views"
            if len(set(votes)) > 1 or got == "unread" or (look_again and got != want):
                r = self.recognize(sq)
                if r["kind"] in ("king", "single", "nothing"):
                    got, how = r["kind"], "look"
            share = [round(float(sh), 2) for _, sh in seen.get(sq, []) if sh is not None]
            rows.append((sq, want, got, how, share))
            ok += got == want
        self.log("survey", rows=[list(map(str, r_)) for r_ in rows], right=ok)
        return rows, ok

    QUICK = [22, 1, 4, 29, 32, 31, "L1", "L12", "R2", "R12", "R3"]

    def tour_jobs(self, start=22, slots=True, quick=False, checkers=1):
        """One piece carried through every square (in the order of pickplace.TOUR, rows alternating) and then every
        usable storage slot, and back to `start`: the motion study before the full set is printed (about 37 min on
        the arm). quick: only the hardest places (far and near corners, square 31, the end slots and R3): 11 moves,
        about 8 min. A list of {"a", "b"} jobs for move() or pickplace.Runner(step=...)."""
        from .pickplace import TOUR
        if quick:
            order = [start] + [p for p in self.QUICK if p != start]
            order.append(start)
            return [{"a": a, "b": b, "checkers": checkers} for a, b in zip(order, order[1:])]
        order = [n for n in dict.fromkeys([start] + list(TOUR) + list(range(1, 33)))]
        if slots:
            order += [s["name"] for s in self.spec.layout["slots"] if s.get("usable", True)]
        order.append(start)
        return [{"a": a, "b": b, "checkers": checkers} for a, b in zip(order, order[1:])]

    def run_job(self, job):
        """For pickplace.Runner(pp, jobs, step=lambda pp, j: pp.run_job(j)): one tour move, as a line of text."""
        n = int(job.get("checkers", 1))
        r = self.move(job["a"], job["b"], checkers=n)
        e = r.get("error_mm")
        return ("king " if n == 2 else "") + f"{job['a']} -> {job['b']}" + ("" if e is None else f": placed {e:.1f} mm off") + \
            ("" if not r.get("attempt") else f" (picked on try {r['attempt'] + 1})")

    def play(self, steps):
        return [self.do_step(s) for s in steps]
