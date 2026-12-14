"""Collision checks for every arm move (DD-PREC PR-13).

The arm's parts are boxes in their own links' DH frames (armprec/data/rot3u_envelope.json, from the CAD). A pose
is refused when a point of the wrist, gripper or camera comes within `margin_mm` of the base (a cylinder about
the waist axis: platform, tower, waist servo) or of the waist bracket and shoulder servo (link 1: it turns with
the waist, so it is checked in the arm's own plane), when the gripper folds back onto the upper arm, or when any
part of links 2-5 comes closer than `floor_mm` to the table.

A move is checked along its path: robot.goto makes every channel arrive at the same time (rot3u_demo4 0.3.2),
so the path is a straight line in joint space; it is sampled every 2 deg of the largest joint change. A move
whose straight path is blocked goes through the via pose (robot_config.h VIA_DEG: up, with base and roll
unchanged; base and roll turn there; then down), as ik_demo does (IK-S3). If that is blocked too, nothing moves.

Session installs Guard as rot3u_demo4.robot.MOTION_GUARD, so every move of the notebook and of trials.py,
intrinsics.py and find_board passes through it.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np
from rot3u_demo4 import geometry, robot

DATA = Path(__file__).resolve().parent / "data" / "rot3u_envelope.json"
VIA_DEFAULT = (90.0, -30.0, -60.0)              # theta2, theta3, theta4 of the via pose (ik_demo VIA_DEG)


class Blocked(RuntimeError):
    """A pose or a move that would hit the robot itself or the table. Nothing was moved."""


def _surface(lo, hi, step=8.0):
    """Points on the faces of the box lo..hi, about `step` apart (corners and edges included)."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    ax = [np.linspace(lo[i], hi[i], max(2, int(np.ceil((hi[i] - lo[i]) / step)) + 1)) for i in range(3)]
    pts = []
    for i in range(3):
        j, k = [a for a in range(3) if a != i]
        A, B = np.meshgrid(ax[j], ax[k], indexing="ij")
        for v in (lo[i], hi[i]):
            P = np.zeros((A.size, 3)); P[:, i] = v; P[:, j] = A.ravel(); P[:, k] = B.ravel()
            pts.append(P)
    return np.unique(np.round(np.vstack(pts), 2), axis=0)


class Envelope:
    def __init__(self, path=DATA, margin_mm=10.0, floor_mm=5.0, hang=None):
        """hang: something hanging free from the gripper, as {"point_5": (x, y, z) in frame 5 where it hangs from,
        "drop_mm": how far its lowest point hangs straight below that}: the magnet hanger (MAGNET_HANG in the
        notebooks; with "floor_mm": the height above the table its lowest point must keep, e.g. over the tallest king,
        else floor_mm like every other part)."""
        d = json.loads(Path(path).read_text())
        self.path, self.margin, self.floor = str(path), float(margin_mm), float(floor_mm)
        self.hang = dict(hang) if hang else None
        self.offsets = np.zeros(5)      # joint zeros (deg) the arm model leaves out: the arm really is at q + offsets
        links = {int(k): list(v) for k, v in d["links"].items()}
        for e in d.get("extra", []):
            links.setdefault(int(e["link"]), []).append(e)
        self.boxes = links
        self.cyl = d.get("static_cylinders", [])
        # moving parts as surface points, per link, in the link's own frame (homogeneous)
        self.pts = {}
        for k in (2, 3, 4, 5):
            if links.get(k):
                p = np.vstack([_surface(b["lo"], b["hi"]) for b in links[k]])
                self.pts[k] = np.c_[p, np.ones(len(p))]
        m = self.margin
        # obstacles: link 1 boxes in the arm plane (= base frame at theta1 = 0), grown by the margin
        self.l1 = [(np.asarray(b["lo"]) - m, np.asarray(b["hi"]) + m, b["part"]) for b in links.get(1, [])]
        # link 2 (upper arm) boxes in frame 2, for the gripper folding back
        self.l2 = [(np.asarray(b["lo"]) - m, np.asarray(b["hi"]) + m, b["part"]) for b in links.get(2, [])]

    # ------------------------------------------------------------------ poses
    def problems(self, q_deg, slack=0.0):
        """What the pose q (5 joint angles, deg, as commanded) would hit: a list of short texts, empty when clear.
        The arm is taken to be at q + offsets. slack (mm): how much lower the hanging magnet may be than its travel
        height here (the guard's: poses planned at that height come back a little lower through whole microseconds)."""
        F = geometry.frames(list(np.asarray(q_deg, float)[:5] + self.offsets))
        out = []
        P = {k: (F[k] @ self.pts[k].T).T[:, :3] for k in self.pts}
        for k, p in P.items():                                       # table
            zmin = float(p[:, 2].min())
            if zmin < self.floor:
                out.append(f"{_LINK[k]} {zmin:.0f} mm above the table (needs {self.floor:.0f})")
        z = self.hang_low(F)
        need = float(self.hang.get("floor_mm", self.floor)) if self.hang else self.floor
        if self.hang and self.hang.get("over_x_mm") is not None and self.hang_xy(F)[0] < float(self.hang["over_x_mm"]):
            need = self.floor                  # nearer the base than the mat and its slots: no pieces under it there
        if z is not None and z < need - slack:
            out.append(f"the hanging magnet's lowest point {z:.0f} mm above the table (needs {need:.0f}: clear of the pieces)")
        moving = np.vstack([P[k] for k in (4, 5) if k in P])         # wrist, gripper, camera
        r = np.hypot(moving[:, 0], moving[:, 1])
        for c in self.cyl:                                           # base: platform, tower, waist servo
            hit = (r < c["r"] + self.margin) & (moving[:, 2] < c["z1"] + self.margin) & (moving[:, 2] > c["z0"] - self.margin)
            if hit.any():
                out.append(f"wrist or gripper within {self.margin:.0f} mm of the base ({c['what']}): "
                           f"{float(r[hit].min()):.0f} mm from the waist axis at {float(moving[hit][:, 2].min()):.0f} mm high")
        t1 = np.radians(q_deg[0])
        c1, s1 = np.cos(-t1), np.sin(-t1)
        plane = moving @ np.array([[c1, s1, 0], [-s1, c1, 0], [0, 0, 1.0]])       # rotate by -theta1
        for lo, hi, name in self.l1:                                 # waist bracket, shoulder servo (turn with the waist)
            if np.all((plane >= lo) & (plane <= hi), axis=1).any():
                out.append(f"wrist or gripper within {self.margin:.0f} mm of {_name(name)} (waist bracket / shoulder)")
                break
        if 5 in P and self.l2:                                       # gripper folded back onto the upper arm
            g2 = (np.linalg.inv(F[2]) @ np.c_[P[5], np.ones(len(P[5]))].T).T[:, :3]
            for lo, hi, name in self.l2:
                if np.all((g2 >= lo) & (g2 <= hi), axis=1).any():
                    out.append(f"gripper within {self.margin:.0f} mm of the upper arm ({_name(name)})")
                    break
        return out

    def hang_low(self, F):
        """The lowest point of what hangs from the gripper, above the table (mm), or None."""
        if not self.hang:
            return None
        A = F[5] @ np.r_[np.asarray(self.hang["point_5"], float), 1.0]
        return float(A[2] - float(self.hang["drop_mm"]))

    def hang_xy(self, F):
        """Where the hanging magnet is over the table (base x, y, mm)."""
        A = F[5] @ np.r_[np.asarray(self.hang["point_5"], float), 1.0]
        return A[:2]

    def table_low(self, q_deg):
        """The lowest point of the checked parts above the table at pose q (mm)."""
        F = geometry.frames(list(np.asarray(q_deg, float)[:5] + self.offsets))
        low = float(min((F[k] @ self.pts[k].T).T[:, 2].min() for k in self.pts))
        z = self.hang_low(F)
        return low if z is None else min(low, z)

    def ok(self, q_deg):
        return not self.problems(q_deg)

    # ------------------------------------------------------------------ moves
    def path_problem(self, qa, qb, step_deg=2.0, slack=0.0):
        """First problem on the straight joint-space path qa -> qb (qa itself is where the arm already is):
        (fraction, [texts]) or None when the whole path is clear."""
        qa, qb = np.asarray(qa, float), np.asarray(qb, float)
        n = max(1, int(np.ceil(np.abs(qb - qa).max() / step_deg)))
        for i in range(1, n + 1):
            f = i / n
            p = self.problems(qa + (qb - qa) * f, slack)
            if p:
                return f, p
        return None


_LINK = {2: "upper arm", 3: "forearm", 4: "wrist", 5: "gripper or camera"}


def _name(part):
    return part.split("#")[0].replace("_", " ")


def us_to_q(us):
    return [robot.us_to_deg(j, float(us[j])) for j in range(5)]


def q_to_us(q, grip):
    return [robot.deg_to_us(j, q[j]) for j in range(5)] + [grip]


class Guard:
    """robot.MOTION_GUARD: plan(from_us, to_us) returns the waypoints to send (pulses), or raises Blocked."""

    def __init__(self, env: Envelope = None, via=None, say=print, enabled=True):
        self.env = env or Envelope()
        self.via = tuple(via or getattr(robot, "VIA_DEG", None) or VIA_DEFAULT)
        self.say, self.enabled = say, enabled
        self.hang_slack = 1.5      # mm: the magnet's travel height is a king + 9 mm; poses planned right at it arrive
                                   # up to a few mm lower (whole microseconds, a different pitch's IK): still clear
        self.refused = []

    def check_pose(self, us):
        """Raise Blocked if the pose (6 pulses) hits something."""
        if not self.enabled:
            return
        p = self.env.problems(us_to_q(us))
        if p:
            self._refuse(f"pose {[int(round(u)) for u in us[:5]]} refused: " + "; ".join(p))

    def plan(self, from_us, to_us):
        if not self.enabled:
            return [to_us]
        to_us = [f if t is None else t for f, t in zip(from_us, to_us)]
        qa, qb = us_to_q(from_us), us_to_q(to_us)
        p = self.env.problems(qb, self.hang_slack)
        if p:
            self._refuse(f"target {[round(v) for v in qb]} deg refused: " + "; ".join(p))
        hit = self.env.path_problem(qa, qb, slack=self.hang_slack)
        if hit is None:
            return [to_us]
        va = [qa[0], *self.via, qa[4]]
        vb = [qb[0], *self.via, qb[4]]
        legs = [(qa, va), (va, vb), (vb, qb)]
        if self.env.ok(va) and self.env.ok(vb) and all(self.env.path_problem(a, b, slack=self.hang_slack) is None for a, b in legs):
            self.say(f"the direct move would {hit[1][0]} at {hit[0]:.0%} of the way: going up through the via pose")
            g = to_us[5]
            return [q_to_us(va, from_us[5]), q_to_us(vb, g), to_us]
        # The arm may stand lower than the clearance already (left near the mat when a run stopped): going up from
        # there is allowed as long as nothing gets lower than it is now and nothing else is hit (PR-13).
        low = self.env.table_low(qa)
        if low < self.env.floor and self.env.ok(va) and self.env.ok(vb) and self.env.path_problem(va, vb) is None \
                and self.env.path_problem(vb, qb) is None:
            keep = self.env.floor
            mids = [None] + [[*qa[:j], va[j], *qa[j + 1:]] for j in (1, 3, 2)]      # straight, or one joint first:
            try:                                                                    # shoulder, wrist, elbow
                self.env.floor = max(low - 0.5, 0.5)
                for mid in mids:
                    path = [qa, va] if mid is None else [qa, mid, va]
                    if all(self.env.path_problem(x, y) is None for x, y in zip(path[:-1], path[1:])):
                        self.say(f"the arm stands {low:.0f} mm above the table, under the {keep:.0f} mm kept free: going up "
                                 "from there to the via pose first")
                        return [q_to_us(x, from_us[5]) for x in path[1:]] + [q_to_us(vb, to_us[5]), to_us]
            finally:
                self.env.floor = keep
        # One joint at a time, in the order that keeps everything clear (the hanging magnet over the pieces: lift it
        # first, swing, then lower: which joint does that depends on the poses).
        import itertools
        for order in itertools.permutations((1, 2, 3, 0)):
            path, q = [qa], np.array(qa, float)
            for j in order:
                if abs(qb[j] - q[j]) < 1e-6:
                    continue
                q = q.copy(); q[j] = qb[j]
                path.append(q)
            path[-1] = np.array(qb, float)
            if all(self.env.problems(x, self.hang_slack) == [] for x in path[1:]) and \
                    all(self.env.path_problem(x, y, slack=self.hang_slack) is None for x, y in zip(path[:-1], path[1:])):
                self.say(f"the direct move would {hit[1][0]} at {hit[0]:.0%} of the way: one joint at a time instead")
                return [q_to_us(x, to_us[5]) for x in path[1:-1]] + [to_us]
        self._refuse(f"move refused at {hit[0]:.0%} of the way: " + "; ".join(hit[1]) + ". The via pose does not "
                     "clear it either; move the arm by hand-picked poses (S.go) or move the board farther out")

    def _refuse(self, text):
        self.refused.append(text)
        raise Blocked(text + ". Nothing moved.")


def safe_poses(poses, env: Envelope = None, say=None):
    """Keep the (name, q) poses that clear everything; report how many were dropped."""
    env = env or Envelope()
    keep = [(n, q) for n, q in poses if env.ok(q)]
    if say and len(keep) < len(poses):
        say(f"{len(poses) - len(keep)} of {len(poses)} poses dropped: too close to the base, the shoulder or the table")
    return keep
