"""Picking up, carrying and releasing checkers pieces on the play mat, with the gripper camera measuring every
step (DD-PREC, PP-1 to PP-10).

    pp = PickPlace(S, spec, meter, intr, mount, jaw, color, face_z_mm, ...)
    pp.refind_mat()                     where the mat lies now (camera and joint zeros held)
    pp.move(22, 18)                     look at the piece on 22, pick it, carry it to 18, release, step back, measure
    pp.pick(22); pp.place(18)           the same in two halves
    Runner(pp, jobs).start()            a list of moves in the background, with pause, resume and stop

How a pick is aimed: the piece is measured in the mat's coordinates from the tags in the same picture. The arm
goes to the approach pose above it; from there the tags give where the jaws really are over the mat, and the
descent is shifted by the difference (`pick_correct="tags"`), so the arm model's error over the work area (6 to
8 mm) does not decide whether the jaws close on the piece. How a place is aimed: the target square through the
mat's place (as found by refind_mat), by the arm model alone (`correct="none"`: the placement error then shows what
the model is worth), or corrected the same way from the tags (`correct="tags"`). The height above the mat is
always taken from the tags when they are in view, for picking and for placing: the mat does not give way.

Every measured position is in the mat's coordinates, from the tags in the picture it was measured in, so the
placement errors reported do not depend on the arm model.

A held piece keeps the direction it had in the gripper when it was picked. Pitch turns the gripper about the
line the jaws close along, so a piece picked at pitch p1 and released at p2 is tilted by p2 - p1. Its bottom center
is aimed at the target and its lowest edge is brought to `release_mm` above the surface.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import time

import cv2
import numpy as np

from rot3u_demo4 import geometry, robot, vision
from . import follow, ik, kinecal, piecevision, playmat, safety, trials
from .gripper import JawModel, PIECE_D

TOUR = [5, 1, 6, 2, 7, 3, 8, 4, 8, 12, 16, 11, 15, 10, 14, 9, 13, 17, 21, 17, 22, 18, 23, 19, 24, 20, 24, 28, 32, 27, 31, 26, 30, 25, 29]
PITCHES = tuple(range(-90, -24, 5))


class Stopped(KeyboardInterrupt):
    """The Stop button. A KeyboardInterrupt, so a move in progress stops the arm where it is (robot.goto)."""


class RunStop(RuntimeError):
    """A run must not go on by itself: grasp failed, piece lost or toppled, error over the limit, mat moved."""


class GripEnvelope(safety.Envelope):
    """The collision boxes for the descent to a piece: the gripper's own floor check (a box around fully open jaws,
    5 mm or more above the table) is replaced by the jaw model's lowest point against the mat's face, with the jaws
    as they are and closed to the hold pulse (closing swings the tips forward, which is down when the gripper points
    down)."""

    def __init__(self, base: safety.Envelope, jaw: JawModel, face_z_mm, clearance_mm, grip_us_fn):
        super().__init__(base.path, base.margin, base.floor)
        self.offsets = base.offsets
        self.jaw, self.face, self.clear, self.us = jaw, float(face_z_mm), float(clearance_mm), grip_us_fn

    def problems(self, q_deg, slack=0.0):
        out = [p for p in super().problems(q_deg, slack) if not (p.startswith("gripper or camera") and "above the table" in p)]
        T = geometry.frames(list(np.asarray(q_deg, float)[:5] + self.offsets))[5]
        phi = math.degrees(math.asin(max(-1.0, min(1.0, float(T[2, 2])))))
        low = min(self.jaw.lowest_mm(float(T[2, 3]), phi, u) for u in self.us())   # as they are, and closed on a piece
        if low < self.face + self.clear - 0.05:
            out.append(f"jaws {low - self.face:.1f} mm above the mat's face (needs {self.clear:g})")
        return out


def R05(yaw, phi_deg, roll_deg=0.0):
    """Frame 5's axes in the base frame for a gripper pointing along `yaw` (rad) at pitch phi (deg), turned roll_deg
    about its own axis (the roll joint's angle)."""
    f = math.radians(phi_deg)
    z = np.array([math.cos(f) * math.cos(yaw), math.cos(f) * math.sin(yaw), math.sin(f)])
    x = np.array([-math.sin(f) * math.cos(yaw), -math.sin(f) * math.sin(yaw), math.cos(f)])
    R = np.column_stack([x, np.cross(z, x), z])
    if roll_deg:
        c, sn = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
        R = R @ np.array([[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]])
    return R


def tour_is_diagonal(path=TOUR):
    from_sq = lambda s: ((s - 1) // 4, 2 * ((s - 1) % 4) + (1 if ((s - 1) // 4) % 2 == 0 else 0))
    return all(abs(from_sq(a)[0] - from_sq(b)[0]) == 1 and abs(from_sq(a)[1] - from_sq(b)[1]) == 1 for a, b in zip(path, path[1:]))


def row_of(square):
    return (int(square) - 1) // 4


class PickPlace:
    def __init__(self, session, spec, meter, intr, mount, jaw: JawModel, color, face_z_mm, offsets_deg=None, piece=None,
                 grip=None, grasp_above_mm=7.0, approach_mm=55.0, look_mm=110.0, clearance_mm=1.5, release_mm=1.0,
                 open_for="wide", side_clear_mm=4.0, hold_margin_us=30.0, use_in_hand=True, correct="none", pick_correct="tags",
                 v=300.0, a=1200.0, v_slow=60.0, a_slow=240.0, approach_us=40.0, dwell_s=0.6, frames=3, still=None,
                 error_limit_mm=10.0, in_hand_limit_mm=6.0, bump_mm=5.0, log_dir=None, say=print, settings=None):
        self.S, self.spec, self.meter, self.intr, self.mount, self.jaw, self.color = session, spec, meter, intr, mount, jaw, color
        self.face = float(face_z_mm)
        self.off = np.zeros(5) if offsets_deg is None else np.asarray(offsets_deg, float)[:5]
        self.roll_deg = 0.0                           # the roll angle every pose is made with (set_roll_trim)
        self.stop_at_grasp = False                    # True: wait for Tico at the grasp pose (_at_grasp)
        self.max_rms_px = 3.2                         # outline fit above this: the piece is not standing (PP-3). On the arm an
                                                      # upright piece fits at 2.2 to 2.7 px, a piece on its side far above
        self.two_view = True                          # fit the piece again from the approach pose (PP-19)
        self.two_view_mm = 8.0                        # the two views this far apart: the piece is not upright
        self.finder = "color"                         # how a piece on the mat is found: "color" (sampled) or "mat" (PP-15)
        self.wide = True                              # a piece not at the place asked is looked for in the whole picture
        self.tip_marks = True                         # steer across the jaws by the tape marks on the jaw tips (PP-16)
        self.pre_close_mm = 14.0                      # center once more with the jaws this much wider than the piece (0: no)
        self._z_trims = []                            # height corrections the tags gave at grip height, newest last (PP-25)
        self.regrasps = 2                             # a piece held off its place along the jaws is set down and gripped again
        self.regrasp_mm = 3.5                         # ... when it is farther off than this (PP-24)
        self.piece_trim = False                       # at grip height without tags: X and Y from the piece in the picture (PP-23).
                                                      # Off: with the jaws at the right height only the top third of the piece is
                                                      # in the picture and the outline fits badly (rms 8 to 9 px, 2026-12-10)
        self.piece_trim_min_mm = 3.0                  # ... when it is farther than this from the jaws' grasp point
        self.grasp_trim = True                        # read the tags at grip height and move onto the piece (PP-14)
        self.recheck_mm = 12.0                        # height (mm above the grip point) at which the tags are read once more on
                                                      # the way down; None: only the reading at the approach pose (PP-13)
        session.envelope.offsets = self.off            # the guards check where the arm really is
        self.piece = dict(piecevision.S40, **(piece or {}))
        g = dict(open=robot.GRIP_OPEN_US, hold=robot.GRIP_HOLD_US, release=None, approach=None)
        if session.sim and not (grip or {}).get("hold"):              # the simulated jaws are the jaw model's
            g["hold"] = min(robot.MAX_US[5] - 5, jaw.us_for_gap(PIECE_D) + hold_margin_us)
        g.update({k: v_ for k, v_ in (grip or {}).items() if v_ is not None})
        self.grip = g
        self.grasp_above, self.approach_mm, self.look_mm = float(grasp_above_mm), float(approach_mm), float(look_mm)
        self.clear, self.release_mm = float(clearance_mm), float(release_mm)
        self.open_for, self.side_clear, self.hold_margin = open_for, float(side_clear_mm), float(hold_margin_us)
        self.use_in_hand, self.correct, self.pick_correct = bool(use_in_hand), correct, pick_correct
        self.v, self.a, self.v_slow, self.a_slow, self.approach_us = v, a, v_slow, a_slow, approach_us
        self.dwell, self.frames, self.still = dwell_s, int(frames), still
        self.error_limit, self.in_hand_limit, self.bump_mm = error_limit_mm, in_hand_limit_mm, bump_mm
        self.say = say
        self.K, self.dist = intr.Km(), intr.distv()
        self.T5c = mount.T_5c()
        self.T0b_set = spec.T_0_board(self.face)
        self.T0b = self.T0b_set.copy()
        self.mat = {"found": False}
        self.held = None
        self.pending = None                        # where a held piece was going when a run stopped
        self.records = []
        self._mat_resid = []
        self._n = 0
        self._pic = 0
        self._check = lambda: None                 # the runner's pause / stop point
        self.dir = log_dir
        self._us_now = float(self.grip["open"])
        self.env_grip = GripEnvelope(session.envelope, jaw, self.face, self.clear,
                                     lambda: (self._us_now, self.grip["hold"] or robot.GRIP_HOLD_US))
        self.guard_grip = safety.Guard(self.env_grip, say=say)
        if log_dir:
            os.makedirs(os.path.join(log_dir, "frames"), exist_ok=True)
            self._session_file(settings or {})

    # ================================================================== logging
    def _session_file(self, settings):
        import armprec
        txt = open(robot.CONFIG_PATH, encoding="utf-8").read() if getattr(robot, "CONFIG_PATH", None) and os.path.exists(robot.CONFIG_PATH) else ""
        d = {"when": time.strftime("%Y-%m-%d %H:%M:%S"), "armprec": armprec.__version__, "robot": robot.ROBOT_NAME,
             "sketch": getattr(getattr(self.S, "lk", None), "hello", None),
             "robot_config": {"path": getattr(robot, "CONFIG_PATH", ""), "sha256": hashlib.sha256(txt.encode()).hexdigest(), "text": txt},
             "lens": {"K": self.K.tolist(), "dist": self.dist.tolist(), "size": list(self.intr.size)},
             "mount": self.mount.to_dict(), "offsets_deg": self.off.tolist(), "mat": self.spec.to_dict(),
             "mat_face_mm": self.face, "T_0_board_set": self.T0b_set.tolist(), "jaws": self.jaw.to_dict(), "grip": self.grip,
             "piece": self.piece, "settings": settings}
        with open(os.path.join(self.dir, "session.json"), "w") as f:
            json.dump(d, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))

    def log(self, what, **kw):
        rec = {"t": time.time(), "n": self._n, "what": what, **kw}
        self._n += 1
        if self.dir:
            with open(os.path.join(self.dir, "moves.jsonl"), "a") as f:
                f.write(json.dumps(rec, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)) + "\n")
        return rec

    def _save(self, frame, name, m=None, text=""):
        self.last_view = piecevision.draw(frame, m, text) if m else frame
        cb = getattr(self, "on_view", None)               # a Runner shows every saved picture while it runs
        if cb is not None:
            try:
                cb()
            except Exception:                             # noqa: BLE001  (a picture not shown must not stop a move)
                pass
        if not self.dir:
            return None
        self._pic += 1
        p = os.path.join(self.dir, "frames", f"{self._pic:04d}_{name}.jpg")
        cv2.imwrite(p, self.last_view, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if m:                                             # the picture as the camera gave it, for looking into a failed look later
            cv2.imwrite(p[:-4] + "_raw.jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
        return os.path.basename(p)

    # ================================================================== places
    def xy(self, where):
        """Mat (X, Y) of a square number (1-32), a storage slot's name ("L4"), or an (X, Y) pair."""
        if isinstance(where, str):
            for s in self.spec.layout["slots"]:
                if s["name"] == where:
                    return np.array(s["center"], float)
            raise KeyError(f"no slot {where}")
        if np.ndim(where) == 0:
            return self.spec.square_center(int(where))
        return np.asarray(where, float)

    def base(self, XY, z_above_face=0.0):
        """Mat (X, Y), z above the mat's face -> the base frame, with the mat where it was found."""
        return (self.T0b @ np.r_[self.spec.to_target([XY], z_above_face)[0], 1.0])[:3]

    def model_T05(self, q_cmd):
        return kinecal.model_T05(robot.pose_us(list(q_cmd))[:5], self.off)

    def pose_at(self, P, phi, v5=None, margin_deg=2.0):
        """Joint angles that put the point v5 of frame 5 (default: the jaws' grasp point) at base point P with the
        gripper's pitch phi; None when out of reach."""
        v5 = self.jaw.grasp_5() if v5 is None else np.asarray(v5, float)
        P = np.asarray(P, float)
        yaw = math.atan2(P[1], P[0])
        for _ in range(4):
            o = P - R05(yaw, phi, self.roll_deg) @ v5
            yaw = math.atan2(o[1], o[0])
        return self.command(ik.solve(o[0], o[1], o[2], float(phi), roll_deg=self.roll_deg, margin_deg=-1e3), margin_deg)

    def set_roll_trim(self, deg):
        """Turn the gripper about its own axis by deg at every pose (to level the jaw tips). It is a real roll angle
        of the arm model (PP-22): the camera turns with the gripper, and the model has to turn it too, or the mat
        seems turned by as much (0.9.9 to 0.9.12 kept the trim as the roll's zero: section 2 then found the mat turned
        5 deg with a trim of -5.5). Refused outside the roll's pulse limits in the robot file."""
        lo, hi = ik.joint_range_deg(4)
        if not lo - 1e-6 <= deg - self.off[4] <= hi + 1e-6:
            raise ValueError(f"a roll trim of {deg:+.1f} deg is outside the roll's pulse limits ({lo:+.1f} to {hi:+.1f} deg, "
                             f"{robot.MIN_US[4]} to {robot.MAX_US[4]} us)")
        self.roll_deg = float(deg)

    def command(self, q_true, margin_deg=2.0):
        """The joint angles to send for the arm to be at q_true (the arm model's angles): q_true less the joint zeros,
        or None when that is outside a joint's limits (less margin_deg; roll none, its 0 is its limit by design).
        Every pose this class moves to goes through here: the zeros move the pulses, so the limits are checked on
        what is sent, not on q_true."""
        if q_true is None:
            return None
        q = [float(a - b) for a, b in zip(q_true, self.off)]
        for j in range(5):
            lo, hi = ik.joint_range_deg(j)
            m = margin_deg if j < 4 else 0.0
            if not lo + m <= q[j] <= hi - m:
                return None
        return q

    def grasp_h(self, phi, want=None):
        """Height on the piece (above its bottom) where the pads' middle goes: `want`, raised as far as needed for
        the jaws' lowest point to clear the surface the piece stands on."""
        want = self.grasp_above if want is None else float(want)
        f = math.radians(phi)
        g = self.jaw.grasp_5()
        hold = self.grip["hold"] or robot.GRIP_HOLD_US
        low = min(x * math.cos(f) + z * math.sin(f) for x, z in self.jaw.low_points(hold)) - (g[0] * math.cos(f) + g[2] * math.sin(f))
        return max(want, self.clear + 0.4 - low)                       # (0.4: pulses are whole microseconds)

    def reach_ok(self, P, phi, v5=None, corr=None):
        """Can the point v5 be brought down to P at pitch phi: the approach pose and every stop on the way down clear
        of the arm's own parts, and the jaws clear of the mat? corr: the shift the tags gave for the arm model's
        target here (its height part moves the mat's face in the model by as much)."""
        corr = np.zeros(3) if corr is None else np.asarray(corr, float)
        P = np.asarray(P, float) + corr
        qa = self.pose_at(P + np.array([0, 0, self.approach_mm]), phi, v5)
        if qa is None or self.S.envelope.problems(qa):
            return False
        face = self.env_grip.face
        self.env_grip.face = self.face + float(corr[2])
        try:
            for dz in (25.0, 15.0, 12.0, 5.0, 0.0):
                q = self.pose_at(P + np.array([0, 0, dz]), phi, v5)
                if q is None or self.env_grip.problems(q):
                    return False
        finally:
            self.env_grip.face = face
        return True

    def pitches(self, where, level=0, want_h=None):
        """The gripper pitches (5 deg steps) at which a piece at `where` can be gripped and approached from above."""
        XY = self.xy(where)
        z0 = level * self.piece["pitch"]
        out = []
        for phi in PITCHES:
            h = self.grasp_h(phi, want_h)
            if h > self.piece["band"] - 2.0 and level == 0 and want_h is None:
                continue
            if self.reach_ok(self.base(XY, z0 + h), phi):
                out.append(phi)
        return out

    def pitch_pair(self, a, b, level_b=0):
        """Pitches for picking at a and releasing at b with the least change (ties: the steeper pick)."""
        pa, pb = self.pitches(a), self.pitches(b, level_b)
        if not pa or not pb:
            raise RunStop(f"no reachable gripper pitch at {a if not pa else b}")
        return min(((x, y) for x in pa for y in pb), key=lambda t: (abs(t[0] - t[1]), t[0]))

    def look_pose(self, P, away=None, phi=None):
        """Joint angles with the lens axis through base point P from `away` mm, at the steepest pitch that is clear
        (or at pitch phi only)."""
        away = self.look_mm if away is None else away
        ax5 = self.mount.R_5c()[:, 2]
        for phi in (PITCHES if phi is None else (phi,)):
            yaw = math.atan2(P[1], P[0])
            for _ in range(4):
                R = R05(yaw, phi, self.roll_deg)
                o5 = P - away * (R @ ax5) - R @ np.asarray(self.mount.pos_5, float)
                yaw = math.atan2(o5[1], o5[0])
            q = self.command(ik.solve(o5[0], o5[1], o5[2], float(phi), roll_deg=self.roll_deg, margin_deg=-1e3))
            if q is not None and self.S.envelope.ok(q):
                return q
        return None

    # ================================================================== motion
    def _sleep(self, s):
        self._check()
        self.S.sleep(s)

    def _goto(self, q, us, slow=False, pre=False, guard=None):
        self._check()
        lk = self.S.arm_on()
        target = robot.pose_us(list(q), us)
        old = robot.MOTION_GUARD
        if guard is not None:
            robot.MOTION_GUARD = guard
        try:
            if pre:
                p = [min(robot.MAX_US[c], max(robot.MIN_US[c], u - self.approach_us)) if c < 5 else u for c, u in enumerate(target)]
                robot.goto(lk, p, v=self.v, a=self.a, sleep=self._sleep)
                robot.goto(lk, target, v=100.0, a=400.0, sleep=self._sleep)
            else:
                robot.goto(lk, target, v=self.v_slow if slow else self.v, a=self.a_slow if slow else self.a, sleep=self._sleep)
        finally:
            robot.MOTION_GUARD = old
        self._us_now = float(us)
        self.last_target = [float(u) for u in target]
        return target

    def _grip(self, q, us):
        """Change only the gripper (slowly), then wait."""
        self._us_now = min(self._us_now, float(us))                 # the wider of the two while it moves
        t = self._goto(q, us, slow=True, guard=self.guard_grip)
        self._us_now = float(us)
        self._sleep(self.dwell)
        return t

    def _settle(self, look=True):
        """After a move: the settle time, then (before a picture) until the camera stops swaying."""
        self._sleep(self.S.settle_s)
        if self.still and look:
            return trials.wait_still(self.S.cam, self.meter, **self.still)
        return 0.0, None

    def open_us(self, neighbours=False):
        """The gripper pulse for coming down over a piece: fully open, or just wider than the piece when there are
        pieces on the squares around it (`open_for="tight"`, or neighbours=True)."""
        if self.grip.get("approach") is not None:
            return float(self.grip["approach"])
        if self.open_for == "tight" or neighbours:
            return float(max(self.grip["open"], self.jaw.clear_us(PIECE_D, self.side_clear)))
        return float(self.grip["open"])

    def release_us(self):
        """The gripper pulse for letting a piece go: the one set, else the smallest opening at which the jaws clear
        the piece whichever way their play sits (a wider opening swings the tips farther, and takes longer)."""
        if self.grip.get("release") is not None:
            return float(self.grip["release"])
        return float(max(self.grip["open"], self.jaw.clear_us(PIECE_D, 1.5)))

    # ================================================================== seeing
    def frame_pose(self):
        f = self.S.frame()
        return f, self.meter.measure(f)

    def see_piece(self, guess=None, level=0, kind="single", name="look"):
        """The piece on the mat from the pose the arm is in: the median of `frames` fits. Returns the measurement
        dict of piecevision.on_mat plus n_tags and the saved picture's name."""
        ms, last = [], None
        for _ in range(self.frames):
            f, res = self.frame_pose()
            m = piecevision.on_mat(f, res, self.spec, self.color, self.K, self.dist, guess, level, kind, self.piece,
                                   finder=self.finder, wide=self.wide, max_rms_px=self.max_rms_px)
            m["n_tags"] = res.n_tags; m["T_cam_board"] = res.T_cam_board if res.ok else None
            last = (f, m)
            if m["found"]:
                ms.append((f, m))
        if not ms:
            f, m = last
            m["picture"] = self._save(f, name + "_none", None, m["why"])
            return m
        XY = np.median([m["XY"] for _, m in ms], axis=0)
        f, m = min(ms, key=lambda t: np.hypot(*(np.array(t[1]["XY"]) - XY)))
        m = dict(m, XY=[float(XY[0]), float(XY[1])], standing=bool(sum(x["standing"] for _, x in ms) * 2 > len(ms)))
        m["picture"] = self._save(f, name, m, f"piece at X {XY[0]:+.1f} Y {XY[1]:+.1f} mm" + ("" if m["standing"] else "  NOT STANDING"))
        return m

    def look(self, where, level=0, kind="single", name="look", z=None):
        """Go to the look pose over `where` (jaws open) and measure the piece there."""
        XY = self.xy(where)
        P = self.base(XY, (level * self.piece["pitch"] + self.piece["band"] / 2) if z is None else z)
        q = self.look_pose(P)
        if q is None:
            raise RunStop(f"no clear pose looks at {where}")
        self._goto(q, self.grip["open"], pre=True)
        still = self._settle()
        m = self.see_piece(XY, level, kind, name)
        m["q_look"], m["still_s"] = q, still[0]
        if not m.get("standing") and level == 0:                      # not here: say where a standing piece is seen
            try:
                f, res = self.frame_pose()
                o = piecevision.on_mat(f, res, self.spec, self.color, self.K, self.dist, XY, 0, kind, self.piece,
                                       finder=self.finder, wide=True, wide_mm=400.0, max_rms_px=self.max_rms_px)
                if o.get("standing") and o.get("wide"):
                    n = min(range(1, 33), key=lambda k: np.hypot(*(self.spec.square_center(k) - np.array(o["XY"]))))
                    d = float(np.hypot(*(self.spec.square_center(n) - np.array(o["XY"]))))
                    m["elsewhere"] = {"square": n, "XY": o["XY"], "from_center_mm": d}
                    m["why"] = (m.get("why") or "") + (f". A standing piece IS seen {o['moved_mm']:.0f} mm from there, "
                                + (f"on square {n}" if d < 9 else f"nearest square {n} ({d:.0f} mm from its center)"))
            except Exception:                                          # noqa: BLE001  (only a hint for the message)
                pass
        self._mat_check(q, m.get("T_cam_board"))
        return m

    def see_in_hand(self, q, name="in_hand", max_off=None):
        h = self.held
        fs = []
        for _ in range(self.frames):
            f = self.S.frame()
            m = piecevision.in_hand(f, self.color, self.K, self.dist, self.T5c, h["axis_5"], self.jaw.grasp_5(), h["h"], h["kind"],
                                    self.piece, self.jaw.finger_boxes_5(self._us_now), max_rms_px=7.0 if h["kind"] == "king" else 4.0,
                                    max_off_mm=2 * self.in_hand_limit if max_off is None else max_off)
            fs.append((f, m))
        good = [t for t in fs if t[1]["found"]]
        if not good:
            f, m = fs[-1]
            m["picture"] = self._save(f, name + "_none", None, m["why"])
            return m
        off = np.median([m["off_mm"] for _, m in good], axis=0)
        f, m = min(good, key=lambda t: np.hypot(*(np.array(t[1]["off_mm"]) - off)))
        m = dict(m, off_mm=[float(off[0]), float(off[1])], held=bool(sum(x["held"] for _, x in good) * 2 > len(good)))
        m["picture"] = self._save(f, name, m, f"in hand: {off[0]:+.1f} mm along, {off[1]:+.1f} mm across" + ("" if m["held"] else "  NOT HELD"))
        return m

    # ================================================================== the mat's place
    def refind_poses(self, n=6):
        """Look poses spread over the mat: the corners of the board, its middle and the near corner tags."""
        s = 3.5 * self.spec.square_mm
        pts = [(s, s), (s, -s), (-s, -s), (-s, s), (0.0, 0.0), (-s - 30.0, 0.0), (s, 0.0), (0.0, s), (0.0, -s)]
        out = []
        for XY in pts:
            for k in (1.25, 1.45, 1.65, 1.85, 2.1, 2.4):          # farther back where something hangs from the gripper
                q = self.look_pose(self.base(XY, 0.0), away=k * self.look_mm)   # (the magnet: Envelope.hang)
                if q is not None:
                    out.append((f"mat_{XY[0]:+.0f}_{XY[1]:+.0f}", q))
                    break
        return out[:max(3, n)]

    def refind_mat(self, n=6, shift_mm=2.0, turn_deg=0.5, stop_mm=15.0, stop_deg=3.0, show=None):
        """Where the mat lies now: the camera mount and the joint zeros are held, the mat's x, y and turn are fitted
        from a few pictures of its tags. Beyond shift_mm or turn_deg from where it is set, the found place is used
        for every target from now on. Returns a dict: shift (X, Y, mm in the mat's own axes), turn (deg), moved,
        rms_mm, poses."""
        samples, names = [], []
        for name, q in self.refind_poses(n):
            try:
                self._goto(q, self.grip["open"], pre=True)
            except Exception as e:                     # the guard refused this view (nothing moved): use the others
                if type(e).__name__ != "Blocked":
                    raise
                self.say(f"  {name}: skipped ({str(e).split(' refused: ')[-1]})"); continue
            self._settle()
            T, info = trials.measure(self.S.cam, self.meter, max(5, self.frames))
            if T is None:
                self.say(f"  {name}: mat not read"); continue
            samples.append((robot.pose_us(q)[:5], T)); names.append(name)
            self.say(f"  {name}: {info['n_tags']} tags, {info['reproj_px']:.2f} px")
            if show is not None:                       # the picture from this pose, with the tags found in it
                f, res = self.frame_pose()
                show(f, res, name)
        if len(samples) < 3:
            raise RunStop(f"the mat's tags were read from only {len(samples)} poses: is the mat in place and lit?")
        pts = self.spec.to_target([[100, 100], [100, -100], [-100, -100], [-100, 100], [0, 0]])
        cal = kinecal.fit(samples, self.spec.center_mm(), mount0=self.mount, fit_offsets=False, board_on_table=True,
                          board_z_mm=self.face, fix_mount=True, pts_mm=pts, offsets0_deg=self.off)
        c = self.spec.center_mm()
        d0 = (cal.T_0_board @ np.r_[c, 1.0])[:3] - (self.T0b_set @ np.r_[c, 1.0])[:3]
        d = self.T0b_set[:3, :3].T @ d0                                # in the target's axes: x = mat X, y = -mat Y
        turn = math.degrees(math.atan2(cal.T_0_board[1, 0], cal.T_0_board[0, 0]) - math.atan2(self.T0b_set[1, 0], self.T0b_set[0, 0]))
        shift = [float(d[0]), float(-d[1])]
        moved = bool(math.hypot(*shift) > shift_mm or abs(turn) > turn_deg)
        self.mat = {"found": True, "shift_mm": shift, "turn_deg": turn, "moved": moved, "rms_mm": cal.rms_mm, "poses": len(samples),
                    "T_0_board": cal.T_0_board.tolist(), "too_far": bool(math.hypot(*shift) > stop_mm or abs(turn) > stop_deg)}
        self.T0b = cal.T_0_board.copy() if moved else self.T0b_set.copy()
        self._mat_resid = []
        self.log("mat", **self.mat)
        return self.mat

    def mat_text(self):
        m = self.mat
        if not m.get("found"):
            return f"mat: where it is set (near edge {self.spec.near_edge:g} mm from the waist axis); not looked for yet"
        t = (f"mat found from {m['poses']} poses (fit {m['rms_mm']:.1f} mm rms): {m['shift_mm'][0]:+.1f} mm toward the far edge, "
             f"{m['shift_mm'][1]:+.1f} mm to the left, turned {m['turn_deg']:+.2f} deg from where it is set (near edge {self.spec.near_edge:g} mm)")
        if m["too_far"]:
            return t + ". THAT IS FAR: tape it back, or set PLAYMAT_NEAR_EDGE_MM, before going on"
        return t + (": MAT MOVED, the found place is used for every target" if m["moved"] else ": within limits, the set place is used")

    def _mat_check(self, q, Tcb):
        """A sudden jump in where the tags put the mat, against the arm model at this pose: the mat was bumped."""
        if Tcb is None:
            return
        T = self.model_T05(q) @ self.T5c @ np.asarray(Tcb, float)
        r = (T @ np.r_[self.spec.center_mm(), 1.0])[:2] - (self.T0b @ np.r_[self.spec.center_mm(), 1.0])[:2]
        # compared with the last look from the SAME pose (PP-21): between two different poses the arm model itself is off
        # by several mm (7 mm between the looks at two squares 35 mm apart on 2026-12-10, with the mat untouched), so
        # only a jump of 2 x bump_mm counts from one pose to another. The arm also comes
        # to one pose up to 9-12 mm apart depending on where it came from, so bump_mm below that gives false alarms
        key = tuple(int(round(v)) for v in q[:4])
        hist = {k: v for k, v in self._mat_resid} if self._mat_resid else {}
        last = self._mat_resid[-1][1] if self._mat_resid else None
        same = hist.get(key)
        self._mat_resid = [kv for kv in self._mat_resid if kv[0] != key] + [(key, r)]
        jump = None
        if same is not None and np.hypot(*(r - same)) > self.bump_mm:
            jump = float(np.hypot(*(r - same)))
        elif same is None and last is not None and np.hypot(*(r - last)) > getattr(self, "bump_cross", 2.0) * self.bump_mm:
            jump = float(np.hypot(*(r - last)))
        if jump is not None:
            self.log("mat_jump", jump_mm=jump)
            self._mat_resid = []
            raise RunStop(f"the mat appears {jump:.0f} mm from where it was a moment ago: it may have been bumped. "
                          "Run section 2 (re-find the mat), then start again")

    def _tag_shift(self, q, P, v5):
        """With the arm at q, where the tags put the point v5 of frame 5 against where it should be (P, base frame,
        through the mat's place in use): the shift (x, y, z) to add to a target near here, or None without tags or
        when the shift is implausible (over 25 mm sideways or 12 mm in height)."""
        ts = []
        for _ in range(self.frames):
            f, res = self.frame_pose()
            if res.ok:
                true = (self.T0b @ np.linalg.inv(res.T_cam_board) @ np.linalg.inv(self.T5c) @ np.r_[v5, 1.0])[:3]
                ts.append(np.asarray(P, float) - true)
        if not ts:
            return None
        d = np.median(ts, axis=0)
        if np.hypot(*d[:2]) > 25.0 or abs(d[2]) > getattr(self, "tag_max_dz", 12.0):
            self.log("tag_shift_rejected", shift=d.tolist())
            return None
        return d

    def _look_shift(self, m, XY, z, P):
        """The same shift from the look pose: the piece as the camera saw it there, through the arm model at that
        pose and the mount, against P. Less sure than _tag_shift (the arm moves farther after it)."""
        if m.get("T_cam_board") is None:
            return None
        p_cam = np.asarray(m["T_cam_board"], float) @ np.r_[self.spec.to_target([XY], z)[0], 1.0]
        d = (self.model_T05(m["q_look"]) @ self.T5c @ p_cam)[:3] - np.asarray(P, float)
        return None if (np.hypot(*d[:2]) > 25.0 or abs(d[2]) > 12.0) else d

    # ================================================================== clearance sweep above the mat
    def clearance_points(self, what="squares"):
        """(name, mat XY) of the places the jaws are held over: every dark square, the near row first and row by row
        outward (the arm is stretched least near the base), then with "squares+slots" the usable storage slots."""
        out = []
        for i, r in enumerate(range(7, -1, -1)):
            row = [n for n in range(1, 33) if row_of(n) == r]
            out += [(f"sq{n}", self.spec.square_center(n)) for n in (row if i % 2 == 0 else row[::-1])]
        if "slots" in what:
            sl = [s for s in self.spec.layout["slots"] if s.get("usable", True)]
            out += [(s["name"], np.array(s["center"], float)) for s in sorted(sl, key=lambda s: (-s["center"][0], s["center"][1]))]
        return out

    def hover_pose(self, XY, h_mm, us, env=None, phis=None):
        """Joint angles that hold the jaws' lowest point h_mm above the mat's face over mat (X, Y), by the arm model
        (the grasp point is over XY): the steepest pitch that is in reach and clear. Returns (q, pitch) or None."""
        for phi in (phis or PITCHES):
            P = self.base(XY, h_mm)
            q = None
            for _ in range(3):
                q = self.pose_at(P, phi)
                if q is None:
                    break
                P[2] += self.face + h_mm - self.jaw.lowest_mm(self.model_T05(q)[2, 3], phi, us)
            if q is not None and not (env or self.S.envelope).problems(q):
                return q, phi
        return None

    def jaw_height(self, us=None):
        """From the picture, without the arm model: how high the jaws' lowest point really is above the mat's face
        and the gripper's real pitch, from the mat's tags and the camera's place on the gripper. Returns
        (height mm, pitch deg, tags, frame) or (None, None, 0, frame) without tags. One tag is enough here (over the
        far row hardly any are in view); the height is then good to a few mm, which is what a clearance check needs."""
        us = self._us_now if us is None else us
        hs, ps, n, f = [], [], 0, None
        for _ in range(self.frames):
            keep, self.meter.min_tags = self.meter.min_tags, 1
            try:
                f, res = self.frame_pose()
            finally:
                self.meter.min_tags = keep
            if not res.ok:
                continue
            T = np.linalg.inv(res.T_cam_board) @ np.linalg.inv(self.T5c)          # frame 5 in the mat's frame (z into the table)
            ux, uz = -T[2, 0], -T[2, 2]                                            # how much x5 and z5 point up
            hs.append(-T[2, 3] + min(x * ux + z * uz for x, z in self.jaw.low_points(us)))
            ps.append(math.degrees(math.atan2(uz, ux))); n = res.n_tags
        if not hs:
            return None, None, 0, f
        return float(np.median(hs)), float(np.median(ps)), n, f

    def hover(self, name, XY, h_mm, prev=None, min_clear_mm=10.0, stop_frac=0.5, lift_mm=30.0, out=None):
        """One point of the clearance sweep: hold the open jaws h_mm above the mat over XY (by the arm model) and
        measure from the tags how high they really are. Below 40 mm the point is first approached lift_mm higher and
        measured there; the jaws go down only if that predicts at least min_clear_mm left. prev: {name: mm the jaws
        were lower than the model} from the sweep one level higher; a point whose drop there would leave less than
        min_clear_mm here is not visited (for a point not measured there the drop is taken from the plane through
        that sweep's errors, and never less than its largest: clearance_drops).
        Raises RunStop when the jaws are really below stop_frac of the height asked for. Returns the record."""
        us = float(self.grip["open"])
        XY = np.asarray(XY, float)
        rec = {"name": name, "XY": XY.tolist(), "h": float(h_mm), "outcome": "ok", "real_mm": None, "drop_mm": None,
               "pitch": None, "real_pitch": None, "n_tags": 0}

        def done(outcome=None):
            if outcome:
                rec["outcome"] = outcome
            self.log("clearance", **rec)
            if out is not None:
                out.append(rec)
            return rec

        if prev is not None:
            d = predicted_drop(prev, name, XY)
            if d is None:
                return done("not visited: nothing was measured one level higher")
            if h_mm - d < min_clear_mm:
                return done(f"not visited: {d:+.0f} mm lower than the model one level higher, which would leave {h_mm - d:.0f} mm here")
        hp = self.hover_pose(XY, h_mm, us)
        if hp is None:
            return done("out of reach at this height")
        q, phi = hp
        rec["pitch"] = float(phi)
        if h_mm < 40.0:
            g = (self.model_T05(q) @ np.r_[self.jaw.grasp_5(), 1.0])[:3]          # same pitch, straight above
            qa = self.pose_at(g + np.array([0.0, 0.0, lift_mm]), phi)
            if qa is None or self.S.envelope.problems(qa):
                return done("no clear pose above this point to come down from")
            try:
                self._goto(qa, us)
            except safety.Blocked as ex:
                return done(f"not visited: {ex}")
            self._settle()
            r, _, n, f = self.jaw_height(us)
            if r is None:
                return done("not lowered: no tags read from above, so the height cannot be checked")
            if r - lift_mm < min_clear_mm:
                rec.update(real_mm=r - lift_mm, drop_mm=h_mm - (r - lift_mm), n_tags=n)
                return done(f"not lowered: {h_mm + lift_mm - r:+.0f} mm lower than the model above it, which would leave {r - lift_mm:.0f} mm")
        try:
            self._goto(q, us, slow=h_mm < 40.0)
        except safety.Blocked as ex:
            return done(f"not visited: {ex}")
        self._settle()
        r, rp, n, f = self.jaw_height(us)
        if f is not None:
            v = f.copy()
            cv2.putText(v, f"{name}: asked {h_mm:.0f} mm, " + ("no tags" if r is None else f"measured {r:.0f} mm"), (8, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            rec["picture"] = self._save(v, f"clear{h_mm:.0f}_{name}")
        if r is None:
            return done("no tags read: height not measured")
        rec.update(real_mm=r, drop_mm=h_mm - r, real_pitch=rp, n_tags=n)
        done()
        if r < stop_frac * h_mm:
            raise RunStop(f"{name}: the jaws are {r:.0f} mm above the mat where the arm model says {h_mm:.0f}: stopped")
        return rec

    # ================================================================== pick
    def _approach(self, P, phi, us, v5=None, over_mm=25.0):
        """To the approach pose above P, arriving from higher up on the same vertical line, so every joint keeps
        turning the way it will on the way down and its play sits the same way (the tags are read in between)."""
        qa = self.pose_at(P + np.array([0, 0, self.approach_mm]), phi, v5)
        qh = self.pose_at(P + np.array([0, 0, self.approach_mm + over_mm]), phi, v5)
        if qh is not None and self.S.envelope.ok(qh):
            self._goto(qh, us)
            self._goto(qa, us, slow=True)
        else:
            self._goto(qa, us, pre=True)
        return qa

    def _descend(self, P, phi, us, heights, v5=None, corr=None, recheck_mm=None, height_only=False):
        """Down (or up) through the heights above P, slowly. P is where the point v5 should really be; corr is the
        shift added to the arm model's target to get it there (from the tags). recheck_mm: at that height the tags
        are read once more and corr is brought up to date (the last centimetre is where the jaws must be right).
        Returns (the last pose, corr)."""
        P = np.asarray(P, float)
        corr = np.zeros(3) if corr is None else np.asarray(corr, float).copy()
        q = None
        before = None                                                  # corr as it was before the last re-reading
        for dz in heights:
            for c_ in ([corr] if before is None else [corr, before]):
                q = self.pose_at(P + c_ + np.array([0.0, 0.0, dz]), phi, v5)
                self.env_grip.face = self.face + float(c_[2])          # the model's heights are off by this much here
                if q is not None and not self.env_grip.problems(q):
                    corr = c_
                    break
            else:                                                      # (a re-read correction that the arm's own parts
                why = "out of reach" if q is None else self.env_grip.problems(q)[0]    # do not allow is dropped again)
                raise RunStop(f"cannot go {dz:g} mm above the grip point at pitch {phi}: {why}")
            try:
                self._goto(q, us, slow=True, guard=self.guard_grip)
            except safety.Blocked as ex:                               # the guard checks the whole-microsecond pulses: a
                if "above the mat's face" not in str(ex):              # pose a few tenths of a mm inside the clearance by
                    raise                                              # them goes 0.5 mm higher (nothing moved yet)
                q = self.pose_at(P + corr + np.array([0.0, 0.0, dz + 0.5]), phi, v5)
                if q is None:
                    raise
                self._goto(q, us, slow=True, guard=self.guard_grip)
            if recheck_mm is not None and abs(dz - recheck_mm) < 1e-6:
                self._sleep(self.S.settle_s)
                e = self._tag_shift(q, P + np.array([0.0, 0.0, dz]), self.jaw.grasp_5() if v5 is None else v5)
                if e is not None and np.linalg.norm(e) < 8.0:
                    if height_only:
                        e[:2] = 0.0
                    before = corr
                    corr = corr + e
                    self._rechecked = e.tolist()
        return q, corr

    def pick(self, where, phi=None, level=0, kind="single", grip="lower", neighbours=False, m0=None):
        """Look at the piece at `where`, pick it up and measure it in the jaws. kind "king": a stack of two, gripped
        on the lower piece's band (grip="lower") or across the two pieces (grip="seam"). Returns the record."""
        if self.held is not None:
            raise RunStop("the jaws already hold a piece: place it first")
        self.jaw.require_measured("picking a piece", sim=self.S.sim)
        if self.grip.get("hold") is None:
            raise RunStop("no hold pulse for the gripper yet: run the gripper calibration (calibrate_grip)")
        XY0 = self.xy(where)
        m = m0 or self.look(XY0, level, kind, "before_pick")
        rec = {"where": where if np.ndim(where) == 0 or isinstance(where, str) else list(map(float, XY0)), "kind": kind, "level": level,
               "seen": {k: m.get(k) for k in ("found", "standing", "XY", "rms_px", "n_tags", "picture", "why")}}
        if not m["found"] or not m["standing"]:
            self.log("pick", outcome="piece not found" if not m["found"] else "piece not standing", **rec)
            raise RunStop(f"no standing piece seen at {where}: {m['why']}")
        XY = np.array(m["XY"])
        want_h = self.piece["pitch"] if (kind == "king" and grip == "seam") else None
        feas = self.pitches(XY, level, want_h)
        if not feas:
            self.log("pick", outcome="no reachable pitch", **rec)
            raise RunStop(f"the piece at {where} (seen at X {XY[0]:+.0f}, Y {XY[1]:+.0f}) cannot be gripped at any pitch")
        phi = min(feas) if phi is None else min(feas, key=lambda p: (abs(p - phi), p))    # where it really stands, the nearest that reaches
        z0 = level * self.piece["pitch"]
        h = self.grasp_h(phi, want_h)
        P = self.base(XY, z0 + h)                                      # the grip point, through the mat's place
        us_open = self.open_us(neighbours)
        qa = self.pose_at(P + np.array([0, 0, self.approach_mm]), phi)
        if qa is None or self.pose_at(P, phi) is None:
            self.log("pick", outcome="out of reach", **rec)
            raise RunStop(f"the piece at {where} is out of reach at pitch {phi}")
        self._approach(P, phi, us_open)
        self._settle()
        if level == 0:
            self._second_view(XY, kind)
        corr = np.zeros(3)
        if self.pick_correct == "tags":                                # the arm model's error here, from the tags seen from here
            d = self._tag_shift(qa, P + np.array([0, 0, self.approach_mm]), self.jaw.grasp_5())
            rec["correction"] = "tags at the approach pose"
            if d is None:                                              # no tags from here (far row): look again from a pose
                q2 = self.look_pose(self.base(XY, z0 + h), phi=phi)    # at the grip's own pitch, close to the grasp pose
                m2 = m
                if q2 is not None:
                    self._goto(q2, us_open, pre=True); self._settle()
                    m2 = self.see_piece(XY, level, kind, "before_pick_close")
                    m2["q_look"] = q2
                    if not m2["found"]:
                        m2 = m
                d = self._look_shift(m2, np.array(m2["XY"]), z0 + h, P)
                rec["correction"] = "a look at the grip's pitch (no tags at the approach pose)"
                self._approach(P, phi, us_open)
                self._settle()
            rec["correction_mm"] = None if d is None else d.tolist()
            if d is not None:
                corr = d
        if not self.reach_ok(P, phi, corr=corr):                       # the corrected target is out of this pitch's reach
            other = [p for p in sorted(feas, key=lambda p: abs(p - phi)) if p != phi and self.reach_ok(P, p, corr=corr)]
            if not other:
                self.log("pick", outcome="out of reach", **rec)
                raise RunStop(f"the piece at {where} is out of reach once the arm model's error there ({np.round(corr, 1).tolist()} mm) is allowed for")
            phi = other[0]
            h2 = self.grasp_h(phi, want_h)
            P = P + np.array([0.0, 0.0, h2 - h]); h = h2
            qa = self._approach(P + corr, phi, us_open)
            self._settle()
            d = self._tag_shift(qa, P + corr + np.array([0, 0, self.approach_mm]), self.jaw.grasp_5()) if self.pick_correct == "tags" else None
            if d is not None:
                corr = corr + d
            qa = self.pose_at(P + corr + np.array([0, 0, self.approach_mm]), phi)
        try:
            self._rechecked = None
            qg, corr = self._descend(P, phi, us_open, (25.0, 12.0, 0.0), corr=corr, recheck_mm=self.recheck_mm if self.pick_correct == "tags" else None)
            rec["recheck_mm"] = self._rechecked
            qg, corr, rec["trim_mm"] = self._trim_at_grasp(qg, P, phi, us_open, corr, piece_view=(kind == "single" and level == 0))
            low = self.jaw.lowest_mm(float(self.model_T05(qg)[2, 3]), phi, self.grip["hold"]) - self.env_grip.face - z0
            self._grip(qg, self.grip["hold"])
            q15, _ = self._descend(P, phi, self.grip["hold"], (5.0, 15.0), corr=corr)
        finally:
            self.env_grip.face = self.face
        axis_5 = (self.model_T05(qg)[:3, :3].T @ np.array([0.0, 0.0, 1.0]))
        self.held = {"axis_5": axis_5, "phi": float(phi), "h": float(h), "kind": kind, "from": XY.tolist(), "off": [0.0, 0.0]}
        ih = None
        if self.regrasps and kind == "single" and level == 0:          # first look 15 mm up: a piece held badly is found
            self._sleep(0.6)                                           # before it is carried high, where it turns and falls
            ih = self.see_in_hand(q15, name="in_hand_low")
            if not (ih.get("held") and ih.get("off_mm") is not None and abs(ih["off_mm"][0]) > self.regrasp_mm):
                ih = None                                              # fine (or not seen from here): judged up at the approach pose
        if ih is None:
            self._goto(qa, self.grip["hold"])
            self._settle()
            ih = self.see_in_hand(qa)
        rec.update(phi=float(phi), grasp_h_mm=float(h), jaws_above_surface_mm=float(low), q_grasp=qg, us_open=us_open,
                   us_hold=float(self.grip["hold"]), base_xyz=P.tolist(),
                   in_hand={k: ih.get(k) for k in ("found", "held", "off_mm", "rms_px", "picture", "why")})
        hold = self.grip["hold"]
        for n in range(self.regrasps if (kind == "single" and level == 0) else 0):
            # held, but not where it should be along the jaws (PP-24): a piece held near the pads' front end turns under
            # its own weight and slips out. This reading is the piece against the jaws in the picture, whatever put it
            # there (jaws too high or too short of the piece). Set it down, move the jaws along their own axis by the
            # miss, grip again
            a = float(ih["off_mm"][0]) if ih.get("held") and ih.get("off_mm") is not None else None
            if a is None or abs(a) <= self.regrasp_mm:
                break
            a = float(np.clip(a, -8.0, 8.0))
            self.say(f"  held {a:+.1f} mm along the jaws from its place: setting it down and gripping again {abs(a):.1f} mm "
                     + ("deeper" if a > 0 else "less deep"))
            face_eff = self.face + float(corr[2]); corr0 = corr.copy()
            # The piece stood on the mat when the jaws closed on it, so a piece found toward the jaw tips means the pads
            # were that much too high on it: the mat is lower against the jaws than the arm model has it. The mat's
            # believed height is lowered by 0.8 of the miss's vertical part, never more than 9 mm below where section 2
            # put it (the clearance sweep found the model up to 10 mm off in height).
            if a > 0:
                drop = 0.8 * a * abs(math.sin(math.radians(phi)))
                face_eff = max(face_eff - drop, self.face - 9.0)
                rec["mat_lower_mm"] = float(self.face + float(corr[2]) - face_eff)
            self.env_grip.face = face_eff
            try:
                qd, _ = self._descend(P, phi, hold, (15.0, 5.0, 0.0), corr=corr)
                self._grip(qd, us_open)
                c2 = corr + self.model_T05(qd)[:3, 2] * a
                q2 = self.pose_at(P + c2, phi)
                if q2 is not None:
                    low2 = self.jaw.lowest_mm(float(self.model_T05(q2)[2, 3]), phi, hold) - face_eff - z0
                    if low2 < self.clear + 1.0:                        # not into the mat: what cannot go down goes without
                        c2 = c2 + np.array([0.0, 0.0, self.clear + 1.0 - low2])
                        q2 = self.pose_at(P + c2, phi)
                if q2 is None or self.env_grip.problems(q2):
                    q2, c2 = qd, corr
                try:
                    self._goto(q2, us_open, slow=True, guard=self.guard_grip)
                except safety.Blocked:                                 # refused by a hair: grip where it was set down
                    q2, c2 = qd, corr
                qg, corr = q2, c2
                low = self.jaw.lowest_mm(float(self.model_T05(qg)[2, 3]), phi, hold) - face_eff - z0
                try:
                    self._grip(qg, hold)
                except safety.Blocked:                                 # closed, the jaws would be too near the mat there:
                    qg, corr = qd, corr0                               # back to where it was set down
                    self._goto(qg, us_open, slow=True, guard=self.guard_grip)
                    self._grip(qg, hold)
                q15, _ = self._descend(P, phi, hold, (5.0, 15.0), corr=corr)
            finally:
                self.env_grip.face = self.face
            self.held["axis_5"] = (self.model_T05(qg)[:3, :3].T @ np.array([0.0, 0.0, 1.0]))
            self._sleep(0.6)
            ih = self.see_in_hand(q15, name="in_hand_low")
            if not (ih.get("held") and ih.get("off_mm") is not None and abs(ih["off_mm"][0]) > self.regrasp_mm) or n + 1 >= self.regrasps:
                self._goto(qa, hold)
                self._settle()
                ih = self.see_in_hand(qa)
            rec.update(regrasps=n + 1, q_grasp=qg, jaws_above_surface_mm=float(low),
                       in_hand={k: ih.get(k) for k in ("found", "held", "off_mm", "rms_px", "picture", "why")})
        if not ih["held"]:
            self.held = None
            self._goto(qa, self.grip["open"], slow=True)
            self.log("pick", outcome="grasp failed", **rec)
            raise RunStop(f"grasp failed at {where}: {ih['why']}")
        self.held["off"] = ih["off_mm"]
        rec["outcome"] = "ok"
        self.log("pick", **rec)
        return rec

    # ================================================================== place
    def place(self, where, phi=None, on_level=0, correct=None, measure=True):
        """Carry the held piece to `where`, release it and (measure=True) step back and measure where it stands.
        on_level 1: onto the piece standing there (making a king). Returns the record."""
        if self.held is None:
            raise RunStop("the jaws hold nothing")
        h = self.held
        XY = self.xy(where)
        self.pending = {"where": where, "on_level": on_level}
        if phi is None:
            feas = self.pitches(XY, on_level)
            if not feas:
                raise RunStop(f"no reachable gripper pitch at {where}")
            phi = min(feas, key=lambda p: (abs(p - h["phi"]), p))
        correct = self.correct if correct is None else correct
        surface = on_level * self.piece["pitch"]
        r = self.piece["d"] / 2.0
        off = np.array([0.0, h["off"][1], h["off"][0]]) if self.use_in_hand else np.zeros(3)
        v5 = self.jaw.grasp_5()

        def target(phi):
            tilt = float(phi) - h["phi"]
            c = self.base(XY, surface + self.release_mm + r * abs(math.sin(math.radians(tilt))))     # the piece's bottom center
            yaw = math.atan2(c[1], c[0])
            for _ in range(4):
                R = R05(yaw, phi)
                side = R @ off; side[2] = 0.0                                 # where the piece sits in the jaws, sideways only:
                P = c + h["h"] * (R @ h["axis_5"]) - side                     # its height in them is as it was picked up
                o = P - R @ v5
                yaw = math.atan2(o[1], o[0])
            return P
        tries = [phi] + sorted((p for p in self.pitches(XY, on_level) if p != phi), key=lambda p: abs(p - h["phi"]))
        for phi in tries:                                              # the pitch asked for, else the nearest one that reaches
            P = target(phi)
            qa = self.pose_at(P + np.array([0, 0, self.approach_mm]), phi, v5)
            if self.reach_ok(P, phi, v5):
                break
        else:
            raise RunStop(f"{where} is out of reach with the piece as it is held (tried pitches {tries})")
        tilt = float(phi) - h["phi"]
        self._approach(P, phi, self.grip["hold"], v5)
        still = self._settle()
        ih = self.see_in_hand(qa, "in_hand_carried")
        rec = {"where": where if np.ndim(where) == 0 or isinstance(where, str) else list(map(float, XY)), "target_XY": XY.tolist(),
               "phi": float(phi), "phi_pick": h["phi"], "tilt_deg": tilt, "on_level": on_level, "kind": h["kind"], "correct": correct,
               "still_s": still[0], "in_hand_before_release": {k: ih.get(k) for k in ("found", "held", "off_mm", "rms_px", "picture")}}
        if not ih["found"] or not ih["held"]:
            self.log("place", outcome="piece lost from the jaws", **rec)
            self.held = None
            raise RunStop("the piece is no longer in the jaws")
        rec["slip_mm"] = [float(a - b) for a, b in zip(ih["off_mm"], h["off"])]
        corr = np.zeros(3)
        d = self._tag_shift(qa, P + np.array([0, 0, self.approach_mm]), v5)      # the arm model's error here, from the tags
        if d is not None:
            if correct != "tags":
                d[:2] = 0.0                                            # height always (the mat is hard); sideways only when asked
            rec["correction_mm"] = d.tolist()
            corr = d
        us_rel = self.release_us()
        if not self.reach_ok(P, phi, v5, corr):                        # the corrected target is out of this pitch's reach
            other = [p for p in tries if p != phi and self.reach_ok(target(p), p, v5, corr)]
            if not other:
                raise RunStop(f"{where} is out of reach once the arm model's error there ({np.round(corr, 1).tolist()} mm) is allowed for")
            phi = other[0]; tilt = float(phi) - h["phi"]
            P = target(phi)
            rec.update(phi=float(phi), tilt_deg=tilt)
            qa = self._approach(P + corr, phi, self.grip["hold"], v5)
            self._settle()
        try:
            self._rechecked = None
            qp, corr = self._descend(P, phi, self.grip["hold"], (25.0, 12.0, 0.0), v5, corr, recheck_mm=self.recheck_mm, height_only=(correct != "tags"))
            rec["recheck_mm"] = self._rechecked
            self._grip(qp, us_rel)
            self._descend(P, phi, us_rel, (5.0, 15.0), v5, corr)
        finally:
            self.env_grip.face = self.face
        self._goto(qa, us_rel, slow=True)
        self.held, self.pending = None, None
        rec.update(q_place=qp, us_release=us_rel, base_xyz=P.tolist())
        if measure:
            kind = "king" if (h["kind"] == "king" or on_level) else "single"
            m = self.look(XY, 0, kind, "after_place")
            rec["measured"] = {k: m.get(k) for k in ("found", "standing", "XY", "rms_px", "n_tags", "picture", "why")}
            if kind == "king" and m["found"]:
                f, res = self.frame_pose()
                rec["stack"] = piecevision.stack_kind(f, res, self.spec, self.color, self.K, self.dist, XY, self.piece)[0]
            if m["found"]:
                e = np.array(m["XY"]) - XY
                b = self.base(XY)[:2]; rad = b / (np.linalg.norm(b) + 1e-9)
                R = self.T0b[:3, :3] @ np.diag([1.0, -1.0, -1.0])       # mat axes in the base frame
                eb = (R @ np.r_[e, 0.0])[:2]
                rec.update(error=e.tolist(), error_mm=float(np.hypot(*e)), along_mm=float(eb @ rad),
                           across_mm=float(eb @ np.array([-rad[1], rad[0]])))
            rec["outcome"] = ("piece not seen" if not m["found"] else "toppled" if not m["standing"] else
                              "not seated" if rec.get("stack") == "single" and kind == "king" else "ok")
        else:
            rec["outcome"] = "released"
        self.log("place", **rec)
        return rec

    def move(self, a, b, phi_a=None, phi_b=None, kind="single", grip="lower", on_level=0, label="", neighbours=False, retries=1):
        """One whole move: look, pick at a, carry, release at b, step back, measure. phi None: the pair of pitches with
        the least change. A missed grasp is tried again `retries` times (the piece is looked at afresh). Returns the
        record (also appended to self.records); raises RunStop when the run must stop."""
        if phi_a is None and phi_b is None:
            want_h = self.piece["pitch"] if (kind == "king" and grip == "seam") else None
            pa, pb = self.pitches(a, 0, want_h), self.pitches(b, on_level)
            if not pa or not pb:
                raise RunStop(f"no reachable gripper pitch at {a if not pa else b}")
            phi_a, phi_b = min(((x, y) for x in pa for y in pb), key=lambda t: (abs(t[0] - t[1]), t[0]))
        t0 = time.time()
        rec = {"from": a, "to": b, "label": label, "kind": kind, "grip": grip}
        try:
            for k in range(retries + 1):
                try:
                    rec["pick"] = self.pick(a, phi_a, 0, kind, grip, neighbours)
                    break
                except RunStop as e:                                   # a missed grasp: look again and try once more
                    if "grasp failed" not in str(e) or k == retries:
                        raise
                    rec["retries"] = k + 1
            rec["place"] = self.place(b, phi_b, on_level)
        except RunStop as e:
            rec["outcome"] = str(e)
            self.records.append(rec); self.log("move", **{k: v for k, v in rec.items() if k not in ("pick", "place")})
            raise
        p = rec["place"]
        rec.update(outcome=p["outcome"], error_mm=p.get("error_mm"), error=p.get("error"), along_mm=p.get("along_mm"),
                   across_mm=p.get("across_mm"), tilt_deg=p["tilt_deg"], rows=abs(row_of(b) - row_of(a)) if np.ndim(a) == 0 and np.ndim(b) == 0
                   and not isinstance(a, str) and not isinstance(b, str) else None, seconds=time.time() - t0,
                   in_hand=rec["pick"]["in_hand"]["off_mm"], slip_mm=p.get("slip_mm"), target_XY=p["target_XY"], retries=rec.get("retries", 0),
                   measured_XY=(p.get("measured") or {}).get("XY"))
        self.records.append(rec)
        self.log("move", **{k: v for k, v in rec.items() if k not in ("pick", "place")})
        if rec["outcome"] != "ok":
            raise RunStop(f"{a} -> {b}: {rec['outcome']}")
        if rec["error_mm"] is not None and rec["error_mm"] > self.error_limit:
            raise RunStop(f"{a} -> {b}: the piece stands {rec['error_mm']:.1f} mm from the target (limit {self.error_limit:g})")
        if np.hypot(*rec["in_hand"]) > self.in_hand_limit:
            raise RunStop(f"{a} -> {b}: the piece sat {np.hypot(*rec['in_hand']):.1f} mm from its place in the jaws (limit {self.in_hand_limit:g})")
        return rec

    def sample_color(self, where, name, aways=(1.0, 0.8, 1.25), frac=0.09, k=(2.5, 2.5, 3.0)):
        """The piece's color from the gripper camera, hands-free: the lens is aimed at the piece standing at `where`
        from a few distances. With the mat's tags read, the whole piece is sampled where the tags put a piece standing
        on that square (its outline, drawn in a little), so the lit rim counts and an arm that aims some mm off does
        not matter; without tags, the box in the middle of the picture (colorcal). Returns (color model or None,
        the pictures)."""
        from . import colorcal
        P = self.base(self.xy(where), self.piece["band"])
        samples, shots = [], []
        for f_ in aways:
            q = self.look_pose(P, away=f_ * self.look_mm)
            if q is None:
                continue
            self._goto(q, self.grip["open"], pre=True); self._settle()
            frame, res = self.frame_pose()
            area = None
            if res.ok:
                T = np.asarray(res.T_cam_board, float) @ piecevision._T_board_piece(self.spec, self.xy(where), 0.0)
                area = piecevision._fill(piecevision.outline(T, self.K, self.dist, "single", self.piece), frame.shape[:2])
                r = math.sqrt(cv2.countNonZero(area) / math.pi)
                area = cv2.erode(area, np.ones((2 * max(2, int(0.12 * r)) + 1,) * 2, np.uint8))
            sm = colorcal.sample(frame, frac, like=samples[0]["mean"][0] if samples else None, mask=area)
            self.say(f"  from {f_ * self.look_mm:.0f} mm ({'the piece by the tags' if area is not None else 'middle of the picture'}): "
                     + ("sampled" if sm["ok"] else "not taken: " + sm["why"]))
            if sm["ok"]:
                samples.append(sm); shots.append(frame)
        if not samples:
            return None, shots
        return colorcal.pool(samples, name, k), shots

    def _left_on_mat(self, XY, within_mm=4.0):
        """From the pose the arm is in: does a piece still stand on the mat at XY? (None: the tags are not in view.)"""
        f, res = self.frame_pose()
        if not res.ok:
            return None
        m = piecevision.on_mat(f, res, self.spec, self.color, self.K, self.dist, XY, 0, "single", self.piece, finder=self.finder, max_rms_px=self.max_rms_px)
        return bool(m["found"] and m["standing"] and np.hypot(*(np.array(m["XY"]) - XY)) <= within_mm)

    def park(self, pose="level_view"):
        self._goto(self.S.poses[pose], self._us_now)

    # ================================================================== gripper calibration on a piece
    def _tip_offset(self, us):
        """Across the jaws, by the tape marks on the jaw tips (piecevision.tip_offset), from the picture now; None when
        the marks or the piece are not seen."""
        f = self.S.frame()
        if self.color is not None:
            pm = vision.make_mask(f, piecevision.gate(self.color))
        else:
            res = self.meter.measure(f)
            if not res.ok:
                return None
            pm = piecevision.mat_mask(f, res, self.spec, self.K, self.dist)
        return piecevision.tip_offset(f, pm, self.jaw.gap(us) + self.jaw.tip_width_mm)

    def _piece_offset(self, f, q, v5):
        """Jaws open near grip height: where the piece stands against the jaws' grasp point, from the picture alone
        (PP-23). The camera is fixed to the gripper, so the arm model is only asked which way is down: its pose puts
        the mat's plane into the picture, the piece's outline is fitted on it, and the piece's place is compared with
        the grasp point in that same model, where the arm's position error cancels. No tags needed (on two pictures
        of 2026-12-09 it agreed with the tags to 0.6 mm). Returns (dx, dy) in the base frame, piece minus grasp point,
        or None when the piece is not seen well enough."""
        import types
        pm = self._piece_mask(f)
        if pm is None:
            return None
        T05 = self.model_T05(q)
        res = types.SimpleNamespace(ok=True, T_cam_board=np.linalg.inv(T05 @ self.T5c) @ self.T0b)
        G = (T05 @ np.r_[v5, 1.0])[:3]
        g = self.spec.to_mat((np.linalg.inv(self.T0b) @ np.r_[G, 1.0])[:3].reshape(1, 3))[0][:2]
        m = piecevision.on_mat(f, res, self.spec, None, self.K, self.dist, g, 0, "single", self.piece, mask=pm, max_rms_px=4.5)
        if not m["found"] or not m["standing"]:
            return None
        Sb = (self.T0b @ np.r_[self.spec.to_target([m["XY"]])[0], 1.0])[:3]
        d = Sb[:2] - G[:2]
        return None if np.hypot(*d) > 15.0 else d

    def _center_by_marks(self, q, P, phi, us, corr, v5, steps_max=6, what="jaws open", tol=1.5):
        """Across the jaws, by the tape marks on the tips (PP-16): move until the piece is in the middle between them
        (within 1.5 mm; off by up to 9 mm). A sideways move of a few mm is mostly the base, whose dead band eats it:
        the leftover is asked for again, up to steps_max times; a move that makes it worse is undone. Returns (q, corr)."""
        tip = first = self._tip_offset(us) if self.tip_marks else None
        steps, stuck = 0, False
        while tip is not None and tol < abs(tip["off_mm"]) <= 9.0 and steps < steps_max:
            ask = tip["off_mm"]
            if stuck:                                                  # the last move did not show (dead band): what was
                ask = math.copysign(min(abs(ask), 1.0), ask)           # asked is still wound up in the joint, so only 1 mm
            ax = self.T5c[:3, 0] * ask                                 # more is added, not the whole miss a second time
            sh = self.model_T05(q)[:3, :3] @ ax; sh[2] = 0.0           # (asking twice in full threw the jaws 7 mm, 12-10)
            c2 = corr + sh
            q2 = self.pose_at(P + c2, phi, v5)
            if q2 is None or self.env_grip.problems(q2):
                break
            self._goto(q2, us, slow=True, guard=self.guard_grip)
            self._settle()
            after = self._tip_offset(us)
            if after is not None and abs(after["off_mm"]) > abs(tip["off_mm"]) + 1.0:    # it got worse: undo, stop
                self._goto(q, us, slow=True, guard=self.guard_grip)
                self.say("  (a move by the tip marks made it worse: moved back)")
                break
            stuck = after is not None and abs(tip["off_mm"] - after["off_mm"]) < 0.3 * abs(ask)
            q, corr, tip = q2, c2, after
            steps += 1
        if first is not None:
            self.say(f"  tip marks, {what}: the piece is {first['off_mm']:+.1f} mm off the middle between the jaws"
                     + ("" if not steps else f"; after {steps} move(s) across: " + ("not seen" if tip is None else f"{tip['off_mm']:+.1f} mm")))
        self._tip = tip
        return q, corr

    def _trim_at_grasp(self, q, P, phi, us, corr, v5=None, tries=3, tol_mm=1.5, piece_view=True):
        """At grip height, jaws open: move the grasp point onto the piece, up to `tries` times, until it is within
        tol_mm (PP-14, PP-23): by the tags when 3 or more are read; without them, once, in X and Y by the piece's
        own place in the picture (single pieces on the mat, a miss over piece_trim_min_mm). The tags at grip height agreed with a ruler to about 3 mm on 2026-12-09,
        where the arm stopped 6 to 7 mm off after the move down. A reading from fewer than 3 tags, or one over 15 mm,
        is not used. Returns (pose, corr, the shifts applied)."""
        v5 = self.jaw.grasp_5() if v5 is None else v5
        corr = np.asarray(corr, float).copy(); done = []; how = set()
        for _ in range(tries if self.grasp_trim else 0):
            self._settle()
            ts, ds = [], []
            for _ in range(self.frames):
                f, res = self.frame_pose()                             # (3 tags or more: with 2, seen at a slant, the pose
                if res.ok and res.n_tags >= 3:                         # can flip: -14 mm of height once, 2026-12-10)
                    ts.append((self.T0b @ np.linalg.inv(res.T_cam_board) @ np.linalg.inv(self.T5c) @ np.r_[v5, 1.0])[:3])
                d = self._piece_offset(f, q, v5) if (self.piece_trim and piece_view) else None
                if d is not None:
                    ds.append(d)
            off = np.zeros(3)                                          # how far the grasp point is from the piece
            if ts:
                off = np.median(ts, axis=0) - np.asarray(P, float); how.add("tags")
            elif ds and "piece" not in how:                            # without tags: the piece's own place in the picture,
                off[:2] = -np.median(ds, axis=0)                       # once, and only for a miss it can tell from its own
                self._piece_seen = [round(float(v), 2) for v in -off[:2]]   # error (the model's idea of "down": about
                if np.hypot(*off[:2]) <= self.piece_trim_min_mm:       # 1 mm per degree with the lens 60 mm up)
                    break
                tip = self._tip_offset(us) if self.tip_marks else None
                if tip is not None:                                    # the tape marks see the same thing across the jaws,
                    right0 = (self.model_T05(q)[:3, :3] @ self.T5c[:3, 0])[:2]   # with nothing but the picture: when the two
                    across = float(np.dot(-off[:2], right0))           # differ, the outline fit is wrong (it moved the jaws
                    if abs(across - tip["off_mm"]) > 3.0:              # 7.7 mm sideways at square 1 on 2026-12-10)
                        self.say(f"  the piece's outline puts it {across:+.1f} mm across the jaws, the tip marks {tip['off_mm']:+.1f} mm: "
                                 "the outline is not used")
                        break
                how.add("piece")
            elif not how and len(self._z_trims) >= 2 and piece_view:
                # no tags here: the height the tags asked for at the last picks where they were read (it has been the
                # same way each time, the jaws arriving a few mm high) is used instead of nothing (PP-25)
                off[2] = float(np.median(self._z_trims[-5:]))
                how.add("memory")
                self.say(f"  at grip height no 3 tags are read: lowering by what the tags asked for at earlier picks ({-off[2]:+.1f} mm up)")
            else:
                if not ds and not how:
                    self.say("  at grip height neither 3 tags nor the piece are seen: the jaws were not moved onto the piece")
                break
            if np.linalg.norm(off) <= tol_mm or np.linalg.norm(off) > 15.0:
                break
            if np.linalg.norm(off) > 8.0:                              # one reading is not trusted for more than 8 mm:
                off = off * (8.0 / np.linalg.norm(off))                # the next one is taken from nearer (a single reading
            c2 = corr - off                                            # of -13 mm in height came back +4 the next time)
            q2 = self.pose_at(P + c2, phi, v5)
            self.env_grip.face = self.face + float(c2[2])
            hold = self.grip["hold"] or robot.GRIP_HOLD_US                 # the jaws must still clear the mat once closed
            if q2 is not None:
                low = self.jaw.lowest_mm(float(self.model_T05(q2)[2, 3]), phi, hold) - self.env_grip.face
                if low < self.clear + 0.4:
                    c2 = c2 + np.array([0.0, 0.0, self.clear + 0.4 - low])
                    q2 = self.pose_at(P + c2, phi, v5)
            if q2 is None or self.env_grip.problems(q2):
                self.env_grip.face = self.face + float(corr[2])
                break
            self._goto(q2, us, slow=True, guard=self.guard_grip)
            q, corr = q2, c2; done.append([round(float(v), 2) for v in off])
        if "tags" in how and done and piece_view:                      # what the tags asked for in height, in all
            self._z_trims.append(float(sum(d[2] for d in done)))       # (off = grasp point above its place: + = too high)
        self._trim_how = sorted(how)
        try:                                                           # what the camera saw last, for the record
            f, res = self.frame_pose()
            self.log("at_grasp", picture=self._save(f, "at_grasp"), n_tags=int(getattr(res, "n_tags", 0) or 0), P=list(map(float, P)),
                     corr=list(map(float, corr)), q=list(q), pitch=float(phi), moved=done, by=self._trim_how)
        except Exception:                                              # noqa: BLE001
            pass
        q, corr = self._center_by_marks(q, P, phi, us, corr, v5)
        pre = self.jaw.us_for_gap(PIECE_D + self.pre_close_mm)           # then with the jaws most of the way in (PP-20):
        if self.tip_marks and self.pre_close_mm and pre > us + 30:       # the marks are nearer the piece, and what one
            try:                                                         # jaw gains on the other while closing shows
                self._goto(q, pre, slow=True, guard=self.guard_grip)
                self._sleep(0.5)
                q, corr = self._center_by_marks(q, P, phi, pre, corr, v5, what="jaws nearly closed", tol=2.5)
                if self._tip is not None and abs(self._tip["off_mm"]) > 3.0:     # still off to one side: not gripped like this.
                    self._goto(q, us, slow=True, guard=self.guard_grip)          # Open, center again, come back in
                    q, corr = self._center_by_marks(q, P, phi, us, corr, v5, what="jaws open again")
                    self._goto(q, pre, slow=True, guard=self.guard_grip); self._sleep(0.5)
                    self._tip = self._tip_offset(pre)
                    if self._tip is not None:
                        self.say(f"  tip marks, jaws nearly closed again: {self._tip['off_mm']:+.1f} mm")
            except safety.Blocked:
                pass
        if done:
            self.say(f"  at grip height the jaws were moved by {', '.join(str([-v for v in d]) for d in done)} mm (X, Y, up), by "
                     + " and ".join({"tags": "the tags", "piece": "the piece in the picture (under 3 tags in view)",
                                    "memory": "the height of earlier picks"}[k] for k in self._trim_how))
        return q, corr, done

    def _at_grasp(self, name, q, P, phi, h, corr):
        """At the grasp pose, jaws open, before they close: save the picture and the pose (the only picture in which
        the piece and the jaw tips are seen together at grip height), and with stop_at_grasp wait for Tico to look:
        Enter goes on, s stops."""
        self._settle()
        f, res = self.frame_pose()
        pic = self._save(f, f"{name}_at_grasp")
        seen = lens_h = None                                           # where the tags put the grasp point now, against P
        if res.ok:
            lens_h = float((self.T0b @ np.linalg.inv(res.T_cam_board))[2, 3] - self.face)
            true = (self.T0b @ np.linalg.inv(res.T_cam_board) @ np.linalg.inv(self.T5c) @ np.r_[self.jaw.grasp_5(), 1.0])[:3]
            seen = (true - np.asarray(P, float)).tolist()
        self.log(f"{name}_at_grasp", q=list(q), pulses=getattr(self, "last_target", None), P=P, pitch=phi, grasp_h_mm=h,
                 corr=corr, rechecked=getattr(self, "_rechecked", None), seen_off_mm=seen, lens_above_mat_mm=lens_h,
                 tip_marks=getattr(self, "_tip", None),
                 n_tags=res.n_tags, picture=pic)
        self.say(f"  {name}: correction from the tags {np.round(corr, 1).tolist()} mm"
                 + ("" if seen is None else f"; the tags now put the grasp point {seen[0]:+.1f}, {seen[1]:+.1f}, "
                    f"{seen[2]:+.1f} mm (X, Y, up) from the piece's middle at {h:.1f} mm up, from {res.n_tags} tags; they put the "
                    f"camera lens {lens_h:.0f} mm above the mat (measure it: a ruler from the mat to the lens's front)"))
        if self.stop_at_grasp and not self.S.sim:
            a = input(f"{name}: jaws open at grip height ({pic}). Look at where the piece sits between the jaw tips; "
                      "Enter goes on, s stops: ").strip().lower()
            if a.startswith("s"):
                raise RunStop(f"{name}: stopped at the grasp pose")

    def _second_view(self, XY, kind="single", level=0):
        """From the approach pose, fit the piece again (PP-19). An upright piece is the same shape from any side, so
        the second fit lands where the first did; a piece on its side or upside down can pass one view (seen along
        its axis its outline is nearly an upright piece's) but not both. Says what it finds; raises RunStop only when
        the two views are far apart (over two_view_mm) or the second fit is very poor. Returns the measurement."""
        if not self.two_view:
            return None
        m = self.see_piece(XY, level, kind, "second_view")
        if not m["found"]:
            return m                                               # (not in this picture: nothing to compare)
        d = float(np.hypot(*(np.array(m["XY"]) - np.asarray(XY, float))))
        bad = d > self.two_view_mm or m["rms_px"] > 2.0 * self.max_rms_px
        if bad or d > 3.0 or not m["standing"]:
            self.say(f"  from the approach pose the piece fits {d:.1f} mm from where the first look had it (rms {m['rms_px']:.1f} px)"
                     + (": it does not look upright" if bad else ""))
        if bad:
            raise RunStop(f"the piece does not look upright from a second side ({d:.1f} mm between the two views, rms "
                          f"{m['rms_px']:.1f} px): is it on its side or upside down? Stand it up and run again")
        return m

    def _piece_mask(self, f):
        if self.color is not None:
            return vision.make_mask(f, piecevision.gate(self.color))
        res = self.meter.measure(f)
        return piecevision.mat_mask(f, res, self.spec, self.K, self.dist) if res.ok else None

    def closing_study(self, where, step_us=20.0, stop_us=None, phi=None):
        """Jaws wide at grip height over the piece at `where`, then closed step_us at a time up to stop_us (default:
        20 us short of where the jaw model has the pads touch) without lifting; at each step a picture, the two tape
        marks and the piece's edges (PP-17). Nothing is corrected by the tip marks here: this shows what the jaws do.
        Then the jaws open, the arm backs up and looks where the piece is. Returns a dict: rows (one per pulse: us,
        left and right mark x and y (px), the piece's left and right edge (px), the clearance from each pad's mark to
        the piece's nearer edge (mm), how far the piece's middle is from the middle between the marks (mm, + toward the
        picture's right), how far the piece's middle has moved in the picture since the first row (mm)); travel of
        each mark per 100 us (mm); mid_drift_mm (the middle between the marks at the last step against the first);
        piece_moved_mm (mat X, Y, by the look afterwards). The mm come from the first row's distance between the marks
        and the jaw model's gap there, so they are for comparing left with right, not absolute to better than 10 %."""
        self.jaw.require_measured("the closing study", sim=self.S.sim)
        m = self.look(self.xy(where), 0, "single", "closing_look")
        if not m["found"] or not m["standing"]:
            raise RunStop(f"no standing piece seen at {where}: {m['why']}")
        XY = np.array(m["XY"])
        feas = self.pitches(XY)
        if not feas:
            raise RunStop(f"the piece at {where} cannot be gripped")
        phi = feas[len(feas) // 2] if phi is None else phi
        h = self.grasp_h(phi); us_open = float(self.grip["open"])
        P = self.base(XY, h)
        qa = self.pose_at(P + np.array([0, 0, self.approach_mm]), phi)
        if qa is None or self.pose_at(P, phi) is None:
            raise RunStop(f"the piece at {where} is out of reach at pitch {phi}")
        self._approach(P, phi, us_open); self._settle()
        self._second_view(XY)
        d = self._tag_shift(qa, P + np.array([0, 0, self.approach_mm]), self.jaw.grasp_5())
        if d is None:
            d = self._look_shift(m, XY, h, P)
        self._rechecked = None
        qg, corr = self._descend(P, phi, us_open, (25.0, 12.0, 0.0), corr=d, recheck_mm=self.recheck_mm)
        keep, self.tip_marks = self.tip_marks, False
        try:
            qg, corr, _ = self._trim_at_grasp(qg, P, phi, us_open, corr)
        finally:
            self.tip_marks = keep
        stop_us = self.jaw.us_for_gap(PIECE_D) - 20.0 if stop_us is None else float(stop_us)
        rows, scale, x0 = [], None, None
        us = us_open
        try:
            while us <= stop_us + 0.5:
                try:
                    self._goto(qg, us, slow=True, guard=self.guard_grip)
                except safety.Blocked as ex:
                    self.say(f"  {us:.0f} us: not closed further ({ex})"); break
                self._sleep(0.6)
                f = self.S.frame()
                v = piecevision.jaw_view(f, self._piece_mask(f))
                pic = self._save(f, f"closing_{us:.0f}")
                row = {"us": float(us), "picture": pic, "left": None, "right": None, "piece": v["piece"]}
                if v["marks"] is not None:
                    (lx, ly), (rx, ry) = v["marks"]
                    if scale is None:
                        scale = (self.jaw.gap(us) + self.jaw.tip_width_mm) / max(rx - lx, 1.0)      # mm per px at the tips
                    row.update(left=[lx, ly], right=[rx, ry], mid_px=(lx + rx) / 2.0)
                    if v["piece"] is not None:
                        pl, pr = v["piece"][:2]; pc = (pl + pr) / 2.0
                        x0 = pc if x0 is None else x0
                        row.update(clear_left_mm=(pl - lx) * scale - self.jaw.tip_width_mm / 2.0,
                                   clear_right_mm=(rx - pr) * scale - self.jaw.tip_width_mm / 2.0,
                                   off_mm=(pc - (lx + rx) / 2.0) * scale, piece_shift_mm=(pc - x0) * scale)
                rows.append(row)
                t = "marks not seen" if row["left"] is None else (
                    f"marks x {row['left'][0]:.0f} / {row['right'][0]:.0f} px" + ("" if "off_mm" not in row else
                    f"; pad to piece: left {row['clear_left_mm']:+.1f}, right {row['clear_right_mm']:+.1f} mm; piece "
                    f"{row['off_mm']:+.1f} mm off the middle; piece moved {row['piece_shift_mm']:+.1f} mm"))
                self.say(f"  {us:.0f} us: {t}")
                us += step_us
        finally:
            self._goto(qg, us_open, slow=True, guard=self.guard_grip)
            self._goto(qa, us_open, slow=True, guard=self.guard_grip)
        out = {"where": where, "pitch": float(phi), "rows": rows, "mm_per_px": scale}
        seen = [r for r in rows if r["left"] is not None]
        if len(seen) >= 2 and scale:
            a, b = seen[0], seen[-1]; du = (b["us"] - a["us"]) / 100.0
            out["left_travel_mm_per_100us"] = (b["left"][0] - a["left"][0]) * scale / du
            out["right_travel_mm_per_100us"] = (a["right"][0] - b["right"][0]) * scale / du
            out["mid_drift_mm"] = (b["mid_px"] - a["mid_px"]) * scale
            out["mid_drift_from_us"] = [a["us"], b["us"]]
            self.say(f"closing {a['us']:.0f} to {b['us']:.0f} us: the left mark came in {out['left_travel_mm_per_100us']:.1f} mm "
                     f"per 100 us, the right one {out['right_travel_mm_per_100us']:.1f}; the middle between them moved "
                     f"{out['mid_drift_mm']:+.1f} mm (+ = toward the picture's right)")
        free = [r for r in rows if "off_mm" in r and abs(r["piece_shift_mm"]) < 0.5 and min(r["clear_left_mm"], r["clear_right_mm"]) > 1.0]
        if len(free) >= 3:
            out["middle_right_mm"] = float(np.median([r["off_mm"] for r in free[-3:]]))
            self.say(f"before either pad touched, the piece was {out['middle_right_mm']:+.1f} mm from the middle between the jaws "
                     "(+ = toward the picture's right) with the jaws brought over it by the tags")
        touched = [r for r in rows if "off_mm" in r and abs(r["piece_shift_mm"]) >= 1.0]
        if touched:
            out["pushed_from_us"] = touched[0]["us"]
            self.say(f"the piece was first pushed at {touched[0]['us']:.0f} us ({touched[0]['piece_shift_mm']:+.1f} mm in the picture)")
        after = self.look(XY, 0, "single", "closing_after")
        if after["found"]:
            mv = np.array(after["XY"]) - XY
            out.update(piece_moved_mm=mv.tolist(), still_standing=bool(after["standing"]))
            self.say(f"afterwards the piece is {mv[0]:+.1f}, {mv[1]:+.1f} mm (mat X, Y) from where it stood; standing: {after['standing']}")
        else:
            out.update(piece_moved_mm=None, still_standing=False)
            self.say(f"afterwards the piece is not seen near where it stood ({after['why']})")
        self.log("closing_study", **{k: v for k, v in out.items()})
        return out

    def roll_sweep(self, where, trims=(0.0, 1.0, 2.0, 3.0, 4.0, 5.0), h_mm=15.0, ask=True):
        """Jaws open, their lowest point h_mm above the mat over `where` (no piece there), at each roll trim in turn
        (PP-18): from the tags, how much higher one jaw tip is than the other (the camera is fixed to the gripper, so
        the mat's tilt in its picture is the gripper's), and with ask a stop to look at the tips. Leaves the trim that
        was set before; returns {"rows": [(trim, tip height difference mm or None)], "best": trim or None}. + = the
        tip on the picture's right is higher. A roll turns the gripper about its own axis: with the gripper pointing
        60 deg down, 1 deg of roll lifts one tip about 0.5 mm against the other and also turns the jaws 0.9 deg about
        the vertical."""
        XY = self.xy(where)
        us = float(self.grip["open"]); before = float(self.roll_deg); rows = []
        feas = self.pitches(XY)                                        # at the pitch a piece there is gripped at: the
        phis = [feas[len(feas) // 2]] if feas else None                # steeper the gripper, the less a roll tilts the tips
        sep = self.jaw.gap(us) + self.jaw.tip_width_mm
        up = None
        try:
            for t in trims:
                try:
                    self.set_roll_trim(t)
                except ValueError:
                    self.say(f"  roll trim {t:+.1f} deg: outside the roll's pulse limits ({robot.MIN_US[4]} to {robot.MAX_US[4]} us), skipped")
                    continue
                self.env_grip.face = self.face
                hp = self.hover_pose(XY, h_mm, us, env=self.env_grip, phis=phis)
                if hp is None:
                    self.say(f"  roll trim {t:+.1f} deg: out of reach"); rows.append((float(t), None)); continue
                q, phi = hp
                hi = self.hover_pose(XY, h_mm + 30.0, us, phis=phis)   # the tilt is read 30 mm higher, where more tags
                ds, f = [], None                                       # are in view; it is the same lower down
                for qq, low in (((hi[0] if hi is not None else None), False), (q, True)):
                    if qq is None:
                        continue
                    self._goto(qq, us, slow=True, guard=self.guard_grip); self._settle()
                    up = hi[0] if hi is not None else None
                    if ds:
                        f = self.S.frame(); continue
                    keep, self.meter.min_tags = self.meter.min_tags, 2
                    try:
                        for _ in range(self.frames):
                            f, res = self.frame_pose()
                            if res.ok:
                                T05 = self.T0b @ np.linalg.inv(res.T_cam_board) @ np.linalg.inv(self.T5c)
                                ds.append(float((T05[:3, :3] @ self.T5c[:3, 0])[2] * sep))   # picture-right, in the base
                    finally:
                        self.meter.min_tags = keep
                d = float(np.median(ds)) if ds else None
                self._save(f, f"roll_{t:+.0f}")
                rows.append((float(t), d))
                self.say(f"  roll trim {t:+.1f} deg: " + ("tags not read" if d is None else
                         f"the right tip is {d:+.1f} mm higher than the left (by the tags)"))
                if ask and not self.S.sim:
                    if input(f"  look at the two jaw tips over the mat at trim {t:+.1f}; Enter goes on, s stops: ").strip().lower() == "s":
                        break
        finally:
            if up is not None:
                self._goto(up, us, slow=True, guard=self.guard_grip)      # back up before anything else moves
            self.set_roll_trim(before)
        got = [(t, d) for t, d in rows if d is not None]
        best = min(got, key=lambda r: abs(r[1]))[0] if got else None
        if len(got) >= 2:
            k = np.polyfit([g[0] for g in got], [g[1] for g in got], 1)
            if abs(k[0]) > 0.2:
                z = float(-k[1] / k[0])
                lo = ik.joint_range_deg(4)[0]
                self.say(f"level by the tags at a trim of {z:+.1f} deg" + ("" if z >= lo else
                         f" (the roll's lowest pulse in use, {robot.MIN_US[4]} us, allows {lo:+.1f} deg)"))
        self.log("roll_sweep", rows=rows, best=best)
        return {"rows": rows, "best": best}

    def calibrate_grip(self, where, step_us=10.0, lift_mm=25.0, shake_deg=20.0, path=None):
        """Find the gripper pulses on a real piece standing at `where` (PP-2): the pulse at which the jaws first lift
        it (contact), hold = contact + hold_margin_us, the smallest opening that lets it go (release), how it sits in
        the jaws, and whether it slips when the base swings. Leaves the piece where it was. Returns and saves a dict."""
        self.jaw.require_measured("the gripper calibration", sim=self.S.sim)
        XY0 = self.xy(where)
        m = self.look(XY0, 0, "single", "gripcal_look")
        if not m["found"] or not m["standing"]:
            raise RunStop(f"no standing piece seen at {where}: {m['why']}")
        XY = np.array(m["XY"])
        feas = self.pitches(XY)
        if not feas:
            raise RunStop(f"the piece at {where} cannot be gripped")
        phi = feas[len(feas) // 2]
        h = self.grasp_h(phi)
        us_open = float(self.grip["open"])

        def aim(m, XY, stop):
            """Jaws open, down onto the piece seen at XY: (P, approach pose, grasp pose, corr, lifted pose)."""
            P = self.base(XY, h)
            qa = self.pose_at(P + np.array([0, 0, self.approach_mm]), phi)
            if qa is None or self.pose_at(P, phi) is None:
                raise RunStop(f"the piece (now at X {XY[0]:+.0f}, Y {XY[1]:+.0f}) is out of reach at pitch {phi}")
            self._approach(P, phi, us_open); self._settle()
            self._second_view(XY)
            d = self._tag_shift(qa, P + np.array([0, 0, self.approach_mm]), self.jaw.grasp_5())
            if d is None:
                d = self._look_shift(m, XY, h, P)
            self._rechecked = None
            qg, corr = self._descend(P, phi, us_open, (25.0, 12.0, 0.0), corr=d, recheck_mm=self.recheck_mm)
            qg, corr, _ = self._trim_at_grasp(qg, P, phi, us_open, corr)
            if stop:
                self._at_grasp("gripcal", qg, P, phi, h, corr)
            ql = self.pose_at(P + corr + np.array([0, 0, lift_mm]), phi)
            return P, qa, qg, corr, ql

        P, qa, qg, corr, ql = aim(m, XY, True)
        axis_5 = self.model_T05(qg)[:3, :3].T @ np.array([0.0, 0.0, 1.0])
        self.held = {"axis_5": axis_5, "phi": float(phi), "h": float(h), "kind": "single", "from": XY.tolist(), "off": [0.0, 0.0]}
        tries, contact, reaims = [], None, 0
        # start just under where the jaw model has the pads touch the piece: every try that closes loosely and lifts
        # can drag the piece, so there are as few of them as possible
        us = math.floor((self.jaw.us_for_gap(PIECE_D) - 15.0) / step_us) * step_us
        top = min(robot.MAX_US[5] - 5, us + 200.0)
        try:
            while us <= top:
                self._grip(qg, us)
                self._goto(ql, us, slow=True, guard=self.guard_grip); self._sleep(self.dwell)
                ih = self.see_in_hand(ql, f"gripcal_{us:.0f}", max_off=8.0)
                ih["held"] = bool(ih["held"] and not self._left_on_mat(XY))
                tries.append({"us": us, "lifted": bool(ih["held"]), "off_mm": ih.get("off_mm")})
                self.say(f"  {us:.0f} us: " + ("lifts the piece" if ih["held"] else "does not lift it"))
                if ih["held"]:
                    contact = us
                    break
                self._grip(ql, us_open)                                # open wide up here before going down again,
                us += step_us                                          # so the jaws do not push the piece on the way
                if self._left_on_mat(XY, within_mm=2.0) is not False:
                    self._goto(qg, us_open, slow=True, guard=self.guard_grip)
                    continue
                if reaims >= 4:
                    raise RunStop("the piece was moved 5 times by tries that did not lift it: put it back and run again")
                reaims += 1                                            # the try moved the piece: look where it is now
                self.held = None
                m = self.look(XY, 0, "single", f"gripcal_reaim{reaims}")
                if not m["found"] or not m["standing"]:
                    raise RunStop(f"after the try at {us - step_us:.0f} us the piece is not seen standing near where it was "
                                  f"({m['why']}): put it back and run again")
                moved = np.array(m["XY"]) - XY
                XY = np.array(m["XY"])
                self.say(f"  the piece moved {moved[0]:+.1f}, {moved[1]:+.1f} mm (mat X, Y): aiming at it again")
                P, qa, qg, corr, ql = aim(m, XY, False)
                axis_5 = self.model_T05(qg)[:3, :3].T @ np.array([0.0, 0.0, 1.0])
                self.held = {"axis_5": axis_5, "phi": float(phi), "h": float(h), "kind": "single", "from": XY.tolist(), "off": [0.0, 0.0]}
            if contact is None:
                raise RunStop(f"the jaws did not lift the piece up to {top:.0f} us")
            hold = min(robot.MAX_US[5] - 5, contact + self.hold_margin)
            self._grip(ql, hold)
            self._goto(qa, hold); self._settle()
            ref = self.see_in_hand(qa, "gripcal_reference")
            shaken = None
            if shake_deg:
                for s in (1, -1, 0):
                    q = list(qa); q[0] += s * shake_deg
                    if self.S.envelope.ok(q):
                        self._goto(q, hold)
                self._settle()
                after = self.see_in_hand(qa, "gripcal_shaken")
                shaken = None if not (after["found"] and ref["found"]) else [float(a_ - b_) for a_, b_ in zip(after["off_mm"], ref["off_mm"])]
            # release: back down to 1 mm above the mat, open step by step
            Pr = P + np.array([0, 0, self.release_mm])
            qr, _ = self._descend(Pr, phi, hold, (25.0, 10.0, 0.0), corr=corr)
            qrl = self.pose_at(Pr + corr + np.array([0, 0, lift_mm]), phi)
            release, us = None, hold - step_us
            while us >= robot.MIN_US[5] + 5 and us >= hold - 250:
                self._grip(qr, us)
                self._goto(qrl, us, slow=True, guard=self.guard_grip); self._sleep(self.dwell)
                ih = self.see_in_hand(qrl, f"gripcal_release_{us:.0f}", max_off=8.0)
                ih["held"] = bool(ih["held"] and not self._left_on_mat(XY, 8.0))
                self.say(f"  {us:.0f} us: " + ("still holds it" if ih["held"] else "lets it go"))
                if not ih["held"]:
                    release = us
                    break
                self._goto(qr, us, slow=True, guard=self.guard_grip)
                us -= step_us
        finally:
            self.held = None
            self.env_grip.face = self.face
        self._goto(qa, us_open, slow=True)
        end = self.look(XY, 0, "single", "gripcal_after")
        out = {"when": time.strftime("%Y-%m-%d %H:%M"), "robot": robot.ROBOT_NAME, "piece": "S40", "square": where, "pitch": phi,
               "contact_us": contact, "hold_us": hold, "release_us": release, "open_us": us_open,
               "approach_tight_us": float(self.jaw.clear_us(PIECE_D, self.side_clear)), "tries": tries,
               "in_hand_reference_mm": ref.get("off_mm"), "reference_picture": ref.get("picture"), "shake_slip_mm": shaken,
               "still_standing": bool(end["found"] and end["standing"]), "jaws": self.jaw.to_dict()}
        self.grip.update(hold=hold)
        if release is not None:                                        # well clear of where it let go, play included
            self.grip["release"] = float(max(robot.MIN_US[5], min(release - step_us, self.jaw.clear_us(PIECE_D, 1.5))))
            out["release_used_us"] = self.grip["release"]
        if path:
            with open(path, "w") as f:
                json.dump(out, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        self.log("gripcal", **{k: v for k, v in out.items() if k != "jaws"})
        return out


# ====================================================================== job lists
def hover_text(rec):
    """One line for a point of the clearance sweep."""
    if rec["real_mm"] is None:
        return f"{rec['name']}: {rec['outcome']}"
    t = f"{rec['name']}: asked {rec['h']:.0f} mm, measured {rec['real_mm']:.0f} mm ({-rec['drop_mm']:+.0f})"
    if rec.get("real_pitch") is not None:
        t += f", pitch {rec['real_pitch']:+.0f} deg (asked {rec['pitch']:+.0f}), {rec['n_tags']} tags"
    return t + ("" if rec["outcome"] == "ok" else "; " + rec["outcome"])


def clearance_drops(records):
    """What a finished sweep says for the next level down: how many mm the jaws were lower than the arm model at each
    measured point, the plane through those errors over the mat, and how far the points lie from that plane."""
    ok = [r for r in records if r.get("drop_mm") is not None]
    out = {"by_name": {r["name"]: float(r["drop_mm"]) for r in ok}, "plane": None, "spread": 0.0,
           "worst": max((float(r["drop_mm"]) for r in ok), default=None)}
    if len(ok) >= 4:
        A = np.c_[np.array([r["XY"] for r in ok]), np.ones(len(ok))]; d = np.array([r["drop_mm"] for r in ok])
        c = np.linalg.lstsq(A, d, rcond=None)[0]
        out.update(plane=c.tolist(), spread=float(np.abs(d - A @ c).max()))
    return out


def predicted_drop(prev, name, XY):
    """How much lower than the model the jaws are expected at a point, from clearance_drops of the level above: the
    measured value, or for a point not measured there the plane's value plus the spread, never under the largest
    measured (the far row, where few tags are in view from high up, is where the arm hangs lowest). None: nothing
    was measured."""
    if name in prev["by_name"]:
        return prev["by_name"][name]
    if prev["worst"] is None:
        return None
    if prev["plane"] is None:
        return prev["worst"]
    c = prev["plane"]
    return max(prev["worst"], c[0] * XY[0] + c[1] * XY[1] + c[2] + prev["spread"])


def clearance_text(records, min_clear_mm=10.0, next_h=None):
    """Summary of one level of the clearance sweep: how far the jaws were from the height asked for, how the error
    tilts over the mat (a plane through the measured errors), and what the next level down would leave."""
    ok = [r for r in records if r.get("drop_mm") is not None]
    if not ok:
        return "no point was measured"
    h = records[0]["h"]
    d = np.array([-r["drop_mm"] for r in ok]); XY = np.array([r["XY"] for r in ok])
    lines = [f"{len(ok)} of {len(records)} points measured at {h:g} mm: the jaws were {d.mean():+.1f} mm from the height asked for on average "
             f"(+ higher, - lower), from {d.min():+.1f} ({ok[int(np.argmin(d))]['name']}) to {d.max():+.1f} ({ok[int(np.argmax(d))]['name']})"]
    if len(ok) >= 4:
        c = np.linalg.lstsq(np.c_[XY, np.ones(len(ok))], d, rcond=None)[0]
        lines.append(f"across the mat the error changes by {100 * c[0]:+.1f} mm per 100 mm toward the far edge and {100 * c[1]:+.1f} mm per 100 mm "
                     f"to the left; left over after that: {float(np.std(d - np.c_[XY, np.ones(len(ok))] @ c)):.1f} mm")
    other = [r for r in records if r.get("drop_mm") is None]
    if other:
        lines.append("not measured: " + "; ".join(f"{r['name']} ({r['outcome']})" for r in other[:12]) + (" ..." if len(other) > 12 else ""))
    if next_h is not None:
        low = [r["name"] for r in ok if next_h - r["drop_mm"] < min_clear_mm]
        lines.append(f"at {next_h:g} mm the lowest point would be left with {next_h + d.min():.0f} mm" +
                     (f"; not visited there (under {min_clear_mm:g} mm): {', '.join(low)}" if low else "; every measured point can be visited"))
    return "\n".join(lines)


def tour_jobs(start=None, slots=(), path=TOUR):
    """Moves that take one piece over every dark square, one diagonal step at a time; then to each named slot and back."""
    path = list(path)
    if start is not None and start in path:
        i = path.index(start); path = path[i:] + path[:i][::-1] if i else path
    jobs = [dict(a=a, b=b, label="tour") for a, b in zip(path, path[1:])]
    here = path[-1]
    for s in slots:
        jobs += [dict(a=here, b=s, label="slot"), dict(a=s, b=here, label="slot")]
    return jobs


def _square(row, col):
    return None if not (0 <= row < 8 and 0 <= col < 8) or (row + col) % 2 == 0 else row * 4 + col // 2 + 1


def carry_jobs(pp: PickPlace, rows=(1, 2, 3, 5, 7), set_down=(None, 1, 2, 3), reps=1, col=3):
    """Moves for the carry study: from the near row up `rows` rows and back, straight (whatever pitch change that
    needs) and with set-downs every k rows; where the two ends share a pitch, also once with that pitch."""
    jobs = []
    sq = lambda r: _square(r, col if (r + col) % 2 else col - 1)
    for _ in range(reps):
        for d in rows:
            a, b = sq(7), sq(7 - d)
            for k in set_down:
                if k is None:
                    jobs += [dict(a=a, b=b, label=f"up {d} straight"), dict(a=b, b=a, label=f"down {d} straight")]
                    common = sorted(set(pp.pitches(a)) & set(pp.pitches(b)))
                    if common and pp.pitch_pair(a, b)[0] != pp.pitch_pair(a, b)[1]:
                        jobs += [dict(a=a, b=b, phi_a=common[0], phi_b=common[0], label=f"up {d} one pitch"),
                                 dict(a=b, b=a, phi_a=common[0], phi_b=common[0], label=f"down {d} one pitch")]
                elif k < d:
                    stops = [sq(r) for r in range(7, 7 - d, -k)] + [b]
                    jobs += [dict(a=x, b=y, label=f"up {d} by {k}") for x, y in zip(stops, stops[1:])]
                    jobs += [dict(a=y, b=x, label=f"down {d} by {k}") for x, y in zip(stops[::-1][1:], stops[::-1])][::1]
    return jobs


def pitch_jobs(pp: PickPlace, square=18, deltas=(5, 10, 15, 20), reps=1):
    """Pick at one pitch and release on the same square at another: the tilt a released piece tolerates."""
    feas = pp.pitches(square)
    jobs = []
    for _ in range(reps):
        for d in deltas:
            for p0 in feas:
                for s in (1, -1):
                    if p0 + s * d in feas:
                        jobs.append(dict(a=square, b=square, phi_a=p0, phi_b=p0 + s * d, label=f"pitch {s * d:+d}"))
                        break
                else:
                    continue
                break
    return jobs


def summary(records, by="label"):
    """Rows of (group, moves, ok, mean error, worst error, mean |tilt|) over the finished moves."""
    groups = {}
    for r in records:
        key = (r.get(by) if by != "tilt" else f"{5 * round(abs(r.get('tilt_deg') or 0) / 5):.0f} deg") or "-"
        groups.setdefault(key, []).append(r)
    rows = []
    for key, rs in groups.items():
        e = [r["error_mm"] for r in rs if r.get("error_mm") is not None]
        rows.append({"group": key, "moves": len(rs), "ok": sum(r.get("outcome") == "ok" for r in rs),
                     "error_mean": float(np.mean(e)) if e else float("nan"), "error_worst": float(np.max(e)) if e else float("nan"),
                     "tilt_mean": float(np.mean([abs(r.get("tilt_deg") or 0.0) for r in rs]))})
    return rows


def summary_text(records, by="label"):
    rows = summary(records, by)
    if not rows:
        return "no moves yet"
    out = [f"{'group':<22}{'moves':>6}{'ok':>5}{'mean mm':>9}{'worst mm':>10}{'tilt deg':>10}"]
    out += [f"{str(r['group']):<22}{r['moves']:>6}{r['ok']:>5}{r['error_mean']:>9.1f}{r['error_worst']:>10.1f}{r['tilt_mean']:>10.1f}" for r in rows]
    e = [r["error_mm"] for r in records if r.get("error_mm") is not None]
    ok = sum(r.get("outcome") == "ok" for r in records)
    out.append(f"all: {len(records)} moves, {ok} ok" + (f"; placement error {np.mean(e):.1f} mm mean, {np.sqrt(np.mean(np.square(e))):.1f} rms, "
                                                         f"{np.max(e):.1f} worst" if e else ""))
    return "\n".join(out)


def error_map(records, spec, title=""):
    """Top view of the board with an arrow per move from the target to where the piece stood (arrows 5 x)."""
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 6))
    s = spec.square_mm
    for q in spec.layout["squares"]:
        X, Y = q["center"]
        ax.add_patch(plt.Rectangle((-Y - s / 2, X - s / 2), s, s, color="0.75" if q.get("dark") else "0.97", lw=0))
        if q.get("dark"):
            ax.text(-Y, X + 8, str(q["number"]), ha="center", va="center", fontsize=6, color="0.35")
    for r in records:
        if r.get("measured_XY") is None:
            continue
        t, m = np.array(r["target_XY"]), np.array(r["measured_XY"])
        ax.annotate("", xy=(-(t[1] + 5 * (m[1] - t[1])), t[0] + 5 * (m[0] - t[0])), xytext=(-t[1], t[0]),
                    arrowprops=dict(arrowstyle="->", color="C3" if r.get("outcome") == "ok" else "k", lw=1.2))
        ax.plot(-t[1], t[0], ".", color="k", ms=3)
    ax.set_xlim(-130, 130); ax.set_ylim(-150, 150); ax.set_aspect("equal")
    ax.set_xlabel("-Y, mm (robot's right)"); ax.set_ylabel("X, mm (toward the far edge)")
    ax.set_title(title or "where the piece stood against its target (arrows 5 x)", fontsize=9)
    fig.tight_layout()
    return fig


def load_records(log_dir):
    """The finished moves of a saved run (moves.jsonl), for resuming and for looking at a run again."""
    p = os.path.join(log_dir, "moves.jsonl")
    if not os.path.exists(p):
        return []
    return [r for r in (json.loads(l) for l in open(p) if l.strip()) if r.get("what") == "move"]


# ====================================================================== background run
class Runner:
    """A list of moves run in a background thread, with Start, Pause, Resume and Stop (the pattern of FollowPanel).
    Pause takes effect at the end of the leg being moved; Stop stops the arm at once (it holds). Start after a stop
    goes on with the first move not yet done (a piece left in the jaws is first put down where it was going).
    Only this thread writes to the arm while it runs."""

    def __init__(self, pp: PickPlace, jobs, name="tour", done=0, width=640, step=None, unit="moves"):
        follow.stop_all()
        self.pp, self.jobs, self.name, self.width = pp, list(jobs), name, width
        self.step, self.unit = step, unit          # step(pp, job) -> a line of text: runs jobs that are not moves
        self.marks = []
        self.done = int(done)
        self.error = None
        self.reason = ""
        self._thread = None
        self._stop = threading.Event()
        self._paused = False
        self._msgs = []
        self._w = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    @property
    def state(self):
        return "STOPPED" if not self.running else "PAUSED" if self._paused else "RUNNING"

    def say(self, text):
        self._msgs.append(text)
        if self._w is not None:
            try:
                self._w["out"].append_stdout(text + "\n")
            except Exception:                      # noqa: BLE001
                pass

    def _checkpoint(self):
        while self._paused and not self._stop.is_set():
            time.sleep(0.05)
        if self._stop.is_set():
            raise Stopped()

    def start(self):
        if self.running:
            return False
        follow.stop_all()
        self._stop.clear(); self._paused = False; self.error = None; self.reason = ""
        self.pp._check = self._checkpoint
        self.pp.on_view = self._show
        self._thread = threading.Thread(target=self._loop, name="pickplace", daemon=True)
        follow._RUNNING.append(self)
        self._thread.start()
        self._buttons()
        return True

    def pause(self):
        if self.running:
            self._paused = True; self._buttons()

    def resume(self):
        if self.running:
            self._paused = False; self._buttons()

    def stop(self, wait=True):
        t = self._thread
        self._stop.set()
        if t is not None and wait and t is not threading.current_thread():
            t.join(timeout=30.0)
        self._buttons()

    def mark(self, note=""):
        """Note the moment (the Mark button): the job in hand, the pulses last sent, and a few words. Goes into the
        log as "mark" and into .marks; the run goes on."""
        job = self.jobs[self.done] if self.done < len(self.jobs) else None
        m = {"run": self.name, "state": self.state, "done": self.done, "note": str(note),
             "job": None if job is None else {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in job.items()},
             "pulses": getattr(self.pp, "last_target", None)}
        self.marks.append(self.pp.log("mark", **m))
        self.say(f"MARK at {self.unit[:-1]} {self.done + 1}" + (f" ({job.get('name', '')})" if job and job.get("name") else "") + (f": {note}" if note else ""))
        return m

    def wait(self, timeout=3600.0):
        """Block until the run ends (scripts and tests). True if every move is done."""
        t = self._thread
        if t is not None:
            t.join(timeout)
        return self.done >= len(self.jobs)

    def _loop(self):
        pp = self.pp
        try:
            while self.step is not None and self.done < len(self.jobs):
                self._checkpoint()
                text = self.step(pp, self.jobs[self.done])
                self.done += 1
                self.say(f"{self.done}/{len(self.jobs)}  {text}")
                self._show()
            if pp.held is not None and pp.pending is not None:
                self.say(f"putting down the piece left in the jaws at {pp.pending['where']}")
                pp.place(pp.pending["where"], on_level=pp.pending["on_level"])
            while self.done < len(self.jobs):
                self._checkpoint()
                j = dict(self.jobs[self.done])
                a, b = j.pop("a"), j.pop("b")
                r = pp.move(a, b, **j)
                self.done += 1
                self.say(f"{self.done}/{len(self.jobs)}  {a} -> {b}: {r['error_mm']:.1f} mm off ({r['along_mm']:+.1f} along, "
                         f"{r['across_mm']:+.1f} across), tilt {r['tilt_deg']:+.0f} deg, {r['seconds']:.0f} s")
                self._show()
            self.reason = "finished"
        except Stopped:
            self.reason = "stopped by the Stop button"
        except (RunStop, safety.Blocked) as ex:
            self.reason = str(ex)
            if "stands" in self.reason or "sat" in self.reason:
                self.done += 1                     # the move itself was made; the run stops for its result
        except Exception as ex:                    # noqa: BLE001
            self.error = ex
            self.reason = f"{type(ex).__name__}: {ex}"
        finally:
            try:
                pp.S.lk.stop()
            except Exception:                      # noqa: BLE001
                pass
            pp._check = lambda: None
            pp.on_view = None
            if self in follow._RUNNING:
                follow._RUNNING.remove(self)
            self.say(f"{self.name}: {self.reason} ({self.done} of {len(self.jobs)} {self.unit} done)")
            self._show(); self._buttons()

    # ------------------------------------------------------------------ widgets
    def _show(self):
        w = self._w
        if w is None:
            return
        v = getattr(self.pp, "last_view", None)
        if v is not None:
            w["img"].value = vision.to_jpeg(v, 70)
        w["status"].value = f"<b>{self.state}</b> &nbsp; {self.done} of {len(self.jobs)} {self.unit}" + (f" &nbsp; {self.reason}" if self.reason else "")

    def _buttons(self):
        w = self._w
        if w is None:
            return
        run = self.running and not self._stop.is_set()
        w["start"].disabled = run
        w["stop"].disabled = not run
        w["pause"].disabled = not run
        w["pause"].description = "Resume" if self._paused else "Pause"
        self._show()

    def show(self):
        import ipywidgets as W
        from IPython.display import display
        lay = W.Layout(width="110px")
        w = {"start": W.Button(description="Start", button_style="success", layout=lay),
             "pause": W.Button(description="Pause", button_style="warning", layout=lay, disabled=True),
             "stop": W.Button(description="Stop", button_style="danger", layout=lay, disabled=True),
             "mark": W.Button(description="Mark", button_style="info", layout=lay),
             "note": W.Text(placeholder="what you saw (optional), then Mark", layout=W.Layout(width="330px")),
             "status": W.HTML("<b>STOPPED</b>"), "img": W.Image(format="jpeg", width=self.width),
             "out": W.Output(layout=W.Layout(max_height="260px", overflow="auto"))}
        w["start"].on_click(lambda b: self.start())
        w["pause"].on_click(lambda b: self.resume() if self._paused else self.pause())
        w["stop"].on_click(lambda b: self.stop(wait=False))

        def _mark(b):
            self.mark(w["note"].value); w["note"].value = ""
        w["mark"].on_click(_mark)
        self._w = w
        display(W.VBox([W.HBox([w["start"], w["pause"], w["stop"], w["mark"], w["note"]]), w["status"], w["img"], w["out"]]))
        self._buttons()
        return self
