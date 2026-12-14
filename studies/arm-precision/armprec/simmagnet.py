"""T40 pieces and the hung magnet for the simulated arm (armprec.magnet): what the magnet does to the pieces, and how
they look to the simulated gripper camera (simcam.SimBoardCamera(pieces=...)).

Rules, deliberately simple:

  hanging    the magnet's face hangs `hang_mm` straight below its axle point; over a piece it rests on the top screw
             head and rides up its slot (up to `slot_mm`; beyond that it pushes the stack down, which is logged).
  picked     with the magnet on and resting on a head no more than `capture_mm` off its axis (the cup's cone), the
             top piece is lifted, centered on the magnet; the pieces under it come too when `lift_stack` (the T40's
             screws touch, steel to steel).
  carried    a lifted stack hangs straight under the magnet; let down onto the mat or a piece, it stands there and the
             magnet rides up its slot.
  released   magnet off: the stack drops straight down onto the mat or seats on the piece under it (axis within
             `seat_mm`; else it slides off and lies beside it).

The board's magnet state is read from the simulated board (world.arm.magnet, servo_bridge 0.6 MAG, with its heat limit).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import numpy as np

from . import piecevision
from .simpiece import Piece, PieceSim, _upright

T40 = piecevision.T40
R = T40["d"] / 2.0


class MagnetSim(PieceSim):
    def __init__(self, face_z_mm, world, magnet_5=(-8.72, -17.17, 33.07), hang_mm=38.0, slot_mm=14.0, capture_mm=5.0,
                 lift_stack=True, seat_mm=4.0, lean=None, **kw):
        super().__init__(face_z_mm, seat_mm=seat_mm, **kw)
        self.world = world
        self.m5 = np.r_[np.asarray(magnet_5, float), 1.0]
        self.hang, self.slot, self.capture = float(hang_mm), float(slot_mm), float(capture_mm)
        self.lift_stack = bool(lift_stack)
        self.held = []                     # lifted pieces, lowest first
        self.face_z = None                 # where the magnet's face is now (base frame)
        self.lean = lean                   # reach (mm) -> deg from plumb, bottom away from the base: the leads' push

    def add(self, x, y, on=None, name=None):
        p = Piece(name or f"p{len(self.pieces) + 1}", _upright(x, y, self.face))
        if on is not None:
            p.T = _upright(on.T[0, 3], on.T[1, 3], on.T[2, 3] + T40["stack"]); p.on = on
        self.pieces.append(p)
        return p

    def _stack_at(self, xy, exclude=()):
        """The top piece standing within R of xy, or None."""
        best = None
        for p in self.pieces:
            if p.state != "standing" or p in exclude or self.top_of(p) is not None:
                continue
            if np.hypot(*(p.xy - xy)) < R and (best is None or p.T[2, 3] > best.T[2, 3]):
                best = p
        return best

    def _magnet_on(self):
        return bool(getattr(self.world.arm, "magnet", False))

    def step(self, T05, grip_us):
        A = (np.asarray(T05, float) @ self.m5)[:3]
        a = np.radians(self.lean(float(np.hypot(*A[:2])))) if self.lean else 0.0
        out = A[:2] / max(np.hypot(*A[:2]), 1e-9)
        xy = A[:2] + self.hang * np.sin(a) * out              # under the magnet's face
        free = A[2] - self.hang * np.cos(a)
        if self.held:
            low = self.held[0]
            h = (len(self.held) - 1) * T40["stack"] + T40["head_top"]
            xy = A[:2] + (self.hang + h) * np.sin(a) * out    # under the bottom of the held stack
            under = self._stack_at(xy, exclude=self.held)
            floor = self.face if under is None else under.T[2, 3] + T40["stack"]
            base = max(free - h, floor)
            if free - h < floor - self.slot:
                self._say(low, "the arm pushed the carried stack down past the slot")
            for k, p in enumerate(self.held):
                p.T = _upright(xy[0], xy[1], base + k * T40["stack"])
            self.face_z = base + h
            if not self._magnet_on():
                self._drop(xy, base, under, floor)
            return
        top = self._stack_at(xy)
        face = free
        if top is not None:
            head = top.T[2, 3] + T40["head_top"]
            if free < head:
                face = head
                if free < head - self.slot:
                    self._say(top, "the arm pushed the magnet down past its slot onto the piece")
                if self._magnet_on() and np.hypot(*(top.xy - xy)) <= self.capture and free <= head + 1.0:
                    stack = [top]
                    if self.lift_stack:
                        while stack[0].on is not None:
                            stack.insert(0, stack[0].on)
                    for p in stack:
                        p.state = "held"
                    if stack[0].on is not None:
                        stack[0].on = None
                    self.held = stack
                    self._say(top, f"picked by the magnet ({np.hypot(*(top.xy - xy)):.1f} mm off its axis, {len(stack)} piece(s))")
            elif self._magnet_on() and free < head + 1.0 and np.hypot(*(top.xy - xy)) > self.capture:
                pass
        self.face_z = face

    def _drop(self, xy, base, under, floor):
        xy = xy + self.rng.normal(0, self.noise, 2)
        low = self.held[0]
        on = None
        if under is not None:
            off = float(np.hypot(*(under.xy - xy)))
            if off <= self.seat_mm:
                xy, on = under.xy.copy(), under
            else:
                d = (xy - under.xy) / (off + 1e-9)
                xy = under.xy + d * (2 * R + 2)
                for p in self.held:
                    p.state = "standing"; p.on = None
                self._fall(low, f"slid off {under.name} ({off:.1f} mm off center)")
                self.held = []
                return
        z = self.face if on is None else on.T[2, 3] + T40["stack"]
        prev = on
        for k, p in enumerate(self.held):
            p.state = "standing"
            p.T = _upright(xy[0], xy[1], z + k * T40["stack"])
            p.on = prev
            prev = p
        self._say(low, f"set down {'on ' + on.name if on else 'on the mat'}")
        self.held = []

    def draw(self, img, T_cam_0, K, T05, grip_us):
        import cv2
        dist = np.zeros(5)

        def bgr(v_scale):
            h, s, v = self.color_hsv
            return tuple(int(x) for x in cv2.cvtColor(np.uint8([[[h, s, int(v * v_scale)]]]), cv2.COLOR_HSV2BGR)[0, 0])
        T = {"standing": None}

        def paint(p):
            Tcp = T_cam_0 @ p.T
            if p.state == "toppled":
                lay = np.eye(4); lay[:3, :3] = cv2.Rodrigues(np.array([np.pi / 2, 0, 0]))[0]; lay[2, 3] = R
                Tcp = T_cam_0 @ _upright(p.T[0, 3], p.T[1, 3], self.face) @ lay
            for poly, shade in zip(piecevision.outline(Tcp, K, dist, piece=T40), (0.8, 1.0)):
                cv2.fillConvexPoly(img, np.round(poly * 16).astype(np.int32), bgr(shade), lineType=cv2.LINE_AA, shift=4)
        for p in sorted(self.pieces, key=lambda p: float((T_cam_0 @ p.T)[2, 3]), reverse=True):
            paint(p)
        return img


def make_sim(squares=(22,), stacks=(), offsets=(0, 0, 0, 0, 0), robot_config=None, log_dir=None, say=None, lean=None, **kw):
    """A simulated Sir Pinch-a-lot (Rev B) with the hung magnet over play mat v2.1.0 (near edge 124 mm, face 9.35 mm)
    and T40 pieces on `squares` (numbers or slot names; `stacks`: kings). offsets: joint zero errors the arm model
    does not know (deg). lean: reach (mm) -> deg, the simulated magnet's lean from plumb. Returns (session, MagnetPickPlace, MagnetSim, mat spec)."""
    from pathlib import Path
    from rot3u_demo4 import robot, sim, vision
    from . import follow, gripper, magnet, playmat, session, simcam, targets
    here = Path(__file__).resolve().parents[3]
    robot.load_config(str(robot_config or here / "configs" / "rot3u_sir_pinch_a_lot_revB" / "robot_config.h"))
    face = 9.35
    spec = playmat.PlayMatSpec(near_edge_mm=124.0)
    mount = follow.elp_bracket_mount(20, f_px=466.0, ref_width=640)
    intr = targets.Intrinsics.nominal(640, 480, 466.0)
    w = sim.SimWorld(pose="TABLE", clutter=False)
    T0B = spec.T_0_board(face)
    pieces = MagnetSim(face, w, jaw=gripper.JawModel(), lean=lean)
    for s in list(squares) + list(stacks):
        where = spec.square_center(s) if isinstance(s, int) else next(np.array(x["center"], float)
                                                                      for x in spec.layout["slots"] if x["name"] == s)
        p = (T0B @ np.r_[spec.to_target([where])[0], 1])[:3]
        low = pieces.add(p[0], p[1], name=f"{s}")
        if s in stacks:
            pieces.add(p[0], p[1], on=low, name=f"{s}top")
    camf = lambda w_: simcam.SimBoardCamera(w_, spec, intr, T0B, mount, offsets_deg=offsets, px_per_mm=6.0, pieces=pieces)
    quiet = say or (lambda s: None)
    S = session.Session("SIM", dict(width=640, height=480), "sim", settle_s=0.3, mount=mount, sim_world=w,
                        sim_camera_factory=camf, safety_cfg=dict(margin_mm=10.0, floor_mm=5.0 + face), say=quiet)
    S.camera_on(); S.go("level_view")
    pp = magnet.MagnetPickPlace(S, spec, targets.PoseMeter(spec, intr, min_tags=3), intr, mount, gripper.JawModel(),
                                vision.PRESETS["red"], face, say=quiet, log_dir=log_dir, **kw)
    return S, pp, pieces, spec
