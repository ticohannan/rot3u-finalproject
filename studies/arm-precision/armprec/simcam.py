"""Simulated gripper camera looking at the target board on the table, for the tests and the notebook
with PORT = "SIM" (DD-PREC PR-9). The arm's true joint positions come from rot3u_demo4.sim (servo dead
band, backlash, wobble); a hidden 'true' calibration error (joint offsets) and a 'true' mount make the
model wrong in a known way.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import numpy as np
import cv2
from rot3u_demo4 import geometry
from .targets import BoardSpec, Intrinsics, render_board


def true_frames(q_deg, d1=None, r2=None, r3=None):
    """geometry.frames with link lengths of the simulated arm (default: robot_config.h's)."""
    from rot3u_demo4 import robot
    R, D = geometry.dh_table()
    R = [0.0, robot.R2 if r2 is None else r2, robot.R3 if r3 is None else r3, 0.0, 0.0]
    D = [robot.D1 if d1 is None else d1, 0.0, 0.0, 0.0, robot.D5]
    T = [np.eye(4)]
    for i in range(5):
        T.append(T[-1] @ geometry.dh(q_deg[i] + geometry.THETA_OFFSET[i], D[i], R[i], geometry.ALPHA[i]))
    return T


class SimBoardCamera:
    def __init__(self, world, spec: BoardSpec, intr: Intrinsics, T_0_board, mount: geometry.CameraMount = None,
                 offsets_deg=(0, 0, 0, 0, 0), noise=2.0, px_per_mm=8.0, margin_mm=8.0, seed=3,
                 gains=(1, 1, 1, 1, 1), links=None, pivot_deg=(0, 0, 0, 0, 0), pieces=None):
        """gains: true angle = angle by robot_config.h + (gain - 1) x (that angle - pivot) + offset, per joint
        (a slope error that is zero at the pivot).
        links: dict(d1=, r2=, r3=) true link lengths, mm (default: those of robot_config.h).
        pieces: a simpiece.PieceSim: checkers pieces on the mat that the jaws can pick up; they are kept up to date
        every time the simulated world moves on, and painted into the picture (with the jaw tips)."""
        self.w, self.spec, self.intr = world, spec, intr
        self.T_0_board = np.asarray(T_0_board, float)
        self.mount = mount or geometry.CameraMount()
        self.offsets = np.asarray(offsets_deg, float)
        self.gains = np.asarray(gains, float)
        self.pivot = np.asarray(pivot_deg, float)
        self.links = dict(links or {})
        self.noise = noise
        self.ppm, self.m = px_per_mm, margin_mm
        self.raster = render_board(spec, px_per_mm, margin_mm)
        self.rng = np.random.default_rng(seed)
        self.width, self.height = intr.size
        self.name = "simulated board camera"
        self.n = 0
        self.fps_measured = 30.0
        self.pieces = pieces
        if pieces is not None and getattr(world, "_piece_hook", None) is None:
            advance = world.advance

            def advance_with_pieces(dt, _advance=advance):
                _advance(dt)
                world._piece_hook.pieces.step(world._piece_hook.true_T05(), world.y[5])
            world.advance = advance_with_pieces
        if pieces is not None:
            world._piece_hook = self

    def true_T05(self):
        qc = np.array(geometry.q_from_pulses(self.w.y), float)
        q = qc + (self.gains - 1.0) * (qc - self.pivot) + self.offsets
        return true_frames(q, **self.links)[5]

    def true_T_cam_board(self):
        T0c = self.true_T05() @ self.mount.T_5c()
        return np.linalg.inv(T0c) @ self.T_0_board

    def render(self):
        T = self.true_T_cam_board()
        K = self.intr.Km()
        S = np.array([[1 / self.ppm, 0, 0.5 / self.ppm - self.m], [0, 1 / self.ppm, 0.5 / self.ppm - self.m], [0, 0, 1]])
        H = K @ np.column_stack([T[:3, 0], T[:3, 1], T[:3, 3]]) @ S
        img = cv2.warpPerspective(self.raster, H, (self.width, self.height), flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=110)
        img = img.astype(np.float32) + self.rng.normal(0, self.noise, img.shape).astype(np.float32)
        img = cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        if self.pieces is not None:
            T05 = self.true_T05()
            self.pieces.step(T05, self.w.y[5])
            self.pieces.draw(img, np.linalg.inv(T05 @ self.mount.T_5c()), K, T05, self.w.y[5])
        return img

    def read(self, timeout=1.0):
        if self.w.realtime:
            import time
            time.sleep(1 / 30.0); self.w.sync()
        else:
            self.w.advance(1 / 30.0)
        self.n += 1
        return self.render(), self.w.t, self.n

    def status(self):
        return f"{self.name}: {self.width} x {self.height}"

    def close(self):
        pass
