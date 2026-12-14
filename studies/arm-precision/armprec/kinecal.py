"""Where the camera sits on the gripper and where the board lies, from many arm poses (DD-PREC PR-4);
optionally also the joint zero offsets (PR-5).

For pose i the arm reports pulses q_i (model: T_0_5(q_i)) and the camera measures T_cam_board_i. With
the camera mount T_5_cam and the board's place T_0_board unknown, every pose must satisfy

    T_0_5(q_i) . T_5_cam . T_cam_board_i  =  T_0_board.

fit() solves for both by Gauss-Newton on the board's corner points in the base frame (mm), starting
from the nominal mount. With fit_offsets, it also fits a constant angle offset for the shoulder and the
elbow: the calibration error of US0 seen at the gripper. The residual after the fit is the arm's pose
error that a constant model cannot explain: repeatability plus backlash plus sag.

What the camera cannot tell apart (so it is not fitted):
  - a base offset from a turn of the board about the base axis (harmless: positions are taken in board
    coordinates);
  - a wrist-pitch or roll offset from the camera mount: everything after joint 4 moves rigidly with the
    camera. The camera's own pose is still right, but the grasp point then follows the mount, which is only
    as good as the bracket measurement. A touch check (grasp point on known board points) pins that down.
Pulses are taken as the PCA9685 really outputs them (rounded to 4.89 us counts).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np
import cv2
from rot3u_demo4 import geometry, robot


def _T(rvec, t):
    T = np.eye(4); T[:3, :3] = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))[0]; T[:3, 3] = t
    return T


def _rt(T):
    return np.r_[cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3]]


@dataclass
class KineCal:
    T_5_cam: np.ndarray
    T_0_board: np.ndarray
    offsets_deg: np.ndarray            # added to the model's joint angles (base, shoulder, elbow, wrist, roll)
    rms_mm: float
    worst_mm: float
    per_pose_mm: np.ndarray
    n: int

    def mount(self, f_px=720.0, ref_width=640):
        """As a geometry.CameraMount (lens position and image axes in frame 5)."""
        R = self.T_5_cam[:3, :3]
        return geometry.CameraMount(pos_5=tuple(float(v) for v in self.T_5_cam[:3, 3]), up_5=tuple(float(v) for v in -R[:, 1]),
                                    right_5=tuple(float(v) for v in R[:, 0]), f_px=f_px, ref_width=ref_width)

    def report(self):
        p = self.T_5_cam[:3, 3]
        lines = [f"{self.n} poses: residual {self.rms_mm:.2f} mm rms, worst {self.worst_mm:.2f} mm (board corners, base frame)",
                 f"camera in frame 5: ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm; optical axis vs z5: "
                 f"{np.degrees(np.arccos(np.clip(self.T_5_cam[2, 2], -1, 1))):.1f} deg",
                 f"board origin in the base frame: ({self.T_0_board[0, 3]:.1f}, {self.T_0_board[1, 3]:.1f}, {self.T_0_board[2, 3]:.1f}) mm"]
        if np.any(self.offsets_deg):
            lines.append("joint offsets (deg): " + ", ".join(f"{n} {v:+.2f}" for n, v in zip(robot.JOINT_NAMES, self.offsets_deg)))
        return "\n".join(lines)


US_PER_COUNT = 1e6 * (131 + 1) / 27e6          # PCA9685 at prescale 131 (servo_bridge, servo_tester)


def quantize(pulses):
    """The pulse the PCA9685 really puts out for each commanded pulse."""
    return [math.floor(float(u) / US_PER_COUNT + 0.5) * US_PER_COUNT for u in pulses]   # as the bridge: (int)(x + 0.5)


def model_T05(pulses, offsets_deg=None):
    q = np.array(geometry.q_from_pulses(quantize(pulses)), float)
    if offsets_deg is not None:
        q = q + np.asarray(offsets_deg, float)
    return geometry.frames(q)[5]


_FLIP = np.diag([1.0, -1.0, -1.0])               # board z axis pointing down into the table


def _Rz(a):
    ca, sa = np.cos(a), np.sin(a)
    return np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1.0]])


def fit(samples, spec_center_mm, mount0: geometry.CameraMount = None, fit_offsets=False, iters=30, board_on_table=False,
        board_z_mm=0.0, fix_mount_pos=False, pts_mm=None, offsets0_deg=None, board_T=None, fix_mount=False):
    """samples: list of (pulses for ch 0-4, T_cam_board 4x4). spec_center_mm: board center (BoardSpec.center_mm()).

    Fits T_5_cam (6), T_0_board (6, or 3 with board_on_table) and, with fit_offsets, the shoulder and elbow
    offsets (2). board_on_table: the board lies flat on the table (z = 0, face up), so only its x, y and turn
    are fitted; board_z_mm is the height of its printed face above the table (a board on plexiglass). Without it the fit can trade the board's height and tilt against the camera mount and the
    offsets (2026-11-22: the board came out 38 mm above the table). fix_mount_pos: keep the camera's position on
    the gripper at mount0.pos_5 (measured on the arm) and fit only its direction; otherwise the position trades
    against the joint offsets (2026-11-27: fitted 2.9, -3.5, -32.5 mm against about 34, -1, -52 measured). With fit_offsets
    it then also fits the wrist offset, which a free mount absorbs. pts_mm: the board points (board frame) at
    which the residual is taken; None: the board's four corners and its center (for the play mat, pass the
    checkers board's corners and center, not the whole mat's). offsets0_deg: joint offsets held (5 values, deg);
    fitted offsets are added to them, and the result's offsets_deg is the sum. board_T: the board's pose in the
    base frame, held (the play mat at its game place); with fit_offsets the base offset is then fitted too (a
    held board fixes the base's zero; with a free board the base offset and the board's turn are the same thing).
    fix_mount: keep the whole camera mount (position and direction) at mount0, so only the board's place (and any
    offsets asked for) are fitted: finding a play mat that may have moved, from a few pictures.
    Needs at least 6 poses that differ in all joints; 15-25 spread over the work area is better."""
    if len(samples) < (3 if fix_mount else 6):
        raise ValueError("need at least 6 poses (3 with the camera mount held)")
    mount0 = mount0 or geometry.CameraMount()
    T5c = mount0.T_5c()
    # start: board pose from the first sample with the nominal mount
    q0, Tcb0 = samples[0]
    T0b = model_T05(q0) @ T5c @ np.asarray(Tcb0, float)
    c = np.asarray(spec_center_mm, float)
    pts = (np.array([[0, 0, 0], [2 * c[0], 0, 0], [0, 2 * c[1], 0], [2 * c[0], 2 * c[1], 0], c], float)   # corners + center
           if pts_mm is None else np.asarray(pts_mm, float))
    P = np.c_[pts, np.ones(len(pts))].T
    if fit_offsets:   # held mount: the wrist offset no longer hides in it; held board: nor does the base's
        jidx = ([0] if board_T is not None else []) + ([1, 2, 3] if fix_mount_pos else [1, 2])
    else:
        jidx = []
    nj = len(jidx)
    off0 = np.zeros(5) if offsets0_deg is None else np.asarray(offsets0_deg, float)
    if board_T is not None:
        nb, b0 = 0, []
    else:
        nb = 3 if board_on_table else 6
        b0 = [T0b[0, 3], T0b[1, 3], np.arctan2(-T0b[0, 1], T0b[0, 0])] if board_on_table else list(_rt(T0b))
    x = np.r_[_rt(T5c), b0, np.zeros(nj)]

    def offs(x):
        o = off0.copy()
        o[jidx] += x[6 + nb:6 + nb + nj]
        return o

    def board(xb):
        if board_T is not None:
            return np.asarray(board_T, float)
        if not board_on_table:
            return _T(xb[0:3], xb[3:6])
        T = np.eye(4); T[:3, :3] = _Rz(xb[2]) @ _FLIP; T[:3, 3] = (xb[0], xb[1], float(board_z_mm))
        return T

    def resid(x):
        T5c = _T(x[0:3], x[3:6]); T0b = board(x[6:6 + nb])
        off = offs(x)
        out = []
        for q, Tcb in samples:
            A = model_T05(q, off) @ T5c @ np.asarray(Tcb, float) @ P
            B = T0b @ P
            out.append((A[:3] - B[:3]).T.ravel())
        return np.concatenate(out)

    lam = 1e-3
    r = resid(x); cost = r @ r
    for _ in range(iters):
        J = np.zeros((len(r), len(x)))
        for k in range(len(x)):
            if (fix_mount_pos and 3 <= k < 6) or (fix_mount and k < 6):
                continue
            h = 1e-4 if k < 6 + nb else 1e-3
            dx = np.zeros(len(x)); dx[k] = h
            J[:, k] = (resid(x + dx) - r) / h
        A = J.T @ J; g = J.T @ r
        while True:
            step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9) + (np.diag([1, 1, 1, 1, 1, 1] + [0] * (len(x) - 6)) if fix_mount else np.diag([0, 0, 0, 1, 1, 1] + [0] * (len(x) - 6)) if fix_mount_pos else 0), -g)
            xn = x + step; rn = resid(xn); cn = rn @ rn
            if cn < cost:
                x, r, cost = xn, rn, cn; lam = max(lam / 3, 1e-9); break
            lam *= 5
            if lam > 1e8:
                break
        if np.linalg.norm(step) < 1e-7:
            break
    per = np.sqrt(np.mean(r.reshape(len(samples), -1, 3) ** 2 * 3, axis=(1, 2)) if len(samples) else [])
    off = offs(x)
    e = np.linalg.norm(r.reshape(-1, 3), axis=1)
    return KineCal(_T(x[0:3], x[3:6]), board(x[6:6 + nb]), off, float(np.sqrt(np.mean(e ** 2))), float(e.max()), per, len(samples))


def angle_check(samples, min_base_deg=3.0, min_pitch_deg=3.0):
    """Joint angles against the camera, with no arm model and no mount: for pairs of poses, the camera's own
    rotation between them (from the board) against the commanded change.

    base: pairs that differ mainly in the base angle; the camera turns about the board normal by the base
    change (in-plane: insensitive to the lens's focal length). pitch: pairs with the same base angle; the
    camera tilts by the change of theta2 + theta3 + theta4 (a lens whose field of view is misjudged reads tilts
    wrong, and so does a joint whose us/deg slope is wrong). Returns a dict with the measured/commanded ratio
    for each (1.0 is right), the pitch gains of shoulder, elbow and wrist from a least-squares fit, and the
    number of pairs."""
    import itertools
    q = [np.array(geometry.q_from_pulses(quantize(p)), float) for p, _ in samples]
    Tbc = [np.linalg.inv(np.asarray(T, float)) for _, T in samples]
    base, pitch, A, y = [], [], [], []
    for i, j in itertools.combinations(range(len(samples)), 2):
        d = q[j] - q[i]
        R = Tbc[j][:3, :3] @ Tbc[i][:3, :3].T
        rv = cv2.Rodrigues(R)[0].ravel()
        if abs(d[0]) >= min_base_deg and np.all(np.abs(d[1:4]) < 2.0):
            base.append(abs(np.degrees(rv[2])) / abs(d[0]))
        elif abs(d[0]) < 0.5 and abs(d[1] + d[2] + d[3]) >= min_pitch_deg:
            m = np.degrees(np.hypot(rv[0], rv[1]))         # tilt about an axis in the board's plane (x for the grid
                                                           # board as it lies, y for the play mat; only its size is used)
            pitch.append(abs(m) / abs(d[1] + d[2] + d[3])); A.append(d[1:4]); y.append(m)
    out = {"base_ratio": float(np.median(base)) if base else None, "base_pairs": len(base),
           "pitch_ratio": float(np.median(pitch)) if pitch else None, "pitch_pairs": len(pitch)}
    if len(y) >= 6:
        g = np.linalg.lstsq(np.array(A), np.abs(np.array(y)) * np.sign(np.array(A).sum(1)), rcond=None)[0]
        out["pitch_gains"] = [float(v) for v in g]
    return out


def angle_check_text(chk):
    lines = []
    if chk["base_ratio"] is not None:
        lines.append(f"base: the camera turned {chk['base_ratio']:.3f} x the commanded base change ({chk['base_pairs']} pairs)")
    if chk["pitch_ratio"] is not None:
        lines.append(f"pitch: the camera tilted {chk['pitch_ratio']:.3f} x the commanded change of theta2+theta3+theta4 "
                     f"({chk['pitch_pairs']} pairs)" + (f"; per joint (shoulder, elbow, wrist) {np.round(chk['pitch_gains'], 3).tolist()}"
                                                        if "pitch_gains" in chk else ""))
    if chk["pitch_ratio"] is not None and abs(chk["pitch_ratio"] - 1) > 0.05:
        lines.append("  pitch off by more than 5 %: either the joints turn less (or more) than robot_config.h says, or the lens "
                     "calibration misjudges the field of view. Tell them apart with a level on the gripper (S.go between "
                     "two pitches 20 deg apart) or a ruler at a known distance in front of the camera")
    return "\n".join(lines)


def grasp_in_board(T_cam_board, T_5_cam):
    """Where the grasp point (origin of frame 5) is, in board coordinates (mm), from one camera measurement."""
    T_board_5 = np.linalg.inv(np.asarray(T_cam_board, float)) @ np.linalg.inv(T_5_cam)
    return T_board_5[:3, 3]


def predicted_grasp_in_board(pulses, cal: KineCal):
    """Where the model (with the fitted offsets) says the grasp point is, in board coordinates."""
    T = np.linalg.inv(cal.T_0_board) @ model_T05(pulses, cal.offsets_deg)
    return T[:3, 3]


def locate_board(pulses, T_cam_board, center_board_mm, mount: geometry.CameraMount = None):
    """Where the board lies, from one camera measurement and the arm model with the nominal mount:
    (center x, center y, turn in deg of the board's x axis from the base x axis). Good to about a centimetre
    (the mount and joint offsets are not fitted yet); enough to choose measurement poses."""
    mount = mount or geometry.CameraMount()
    T0b = model_T05(pulses) @ mount.T_5c() @ np.asarray(T_cam_board, float)
    c = T0b @ np.r_[np.asarray(center_board_mm, float), 1.0]
    yaw = float(np.degrees(np.arctan2(T0b[1, 0], T0b[0, 0])))
    return float(c[0]), float(c[1]), yaw
