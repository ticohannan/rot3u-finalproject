"""Printed targets and camera pose measurement (DD-PREC PR-2, PR-3).

Target board: a grid of AprilTag 36h11 tags (the family the team's board detection uses), printed on one
sheet and laid flat on the table. The gripper camera looks at it; solvePnP on every tag corner gives the
camera's pose relative to the board, T_cam_board, to well under a millimetre at 15-30 cm.

Board frame (OpenCV GridBoard): origin at the outer top-left corner of the first tag (id first_id),
x to the right along the first row, y down the page, z into the table (right-handed). Units mm.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import json
from dataclasses import dataclass, asdict, field
import numpy as np
import cv2

DICT = cv2.aruco.DICT_APRILTAG_36h11


@dataclass
class BoardSpec:
    """A printed AprilTag grid. tag_mm and gap_mm are the sizes AS PRINTED (measure the scale bar)."""
    nx: int = 5                     # tags per row
    ny: int = 6                     # rows
    tag_mm: float = 30.0            # outer black square of one tag
    gap_mm: float = 8.0             # white space between tags
    first_id: int = 100            # ids 100-129: clear of the checkers board tool's corner tags (tag36h11 ids 0-3)
    name: str = "apriltag36h11_5x6_30mm"

    def board(self):
        d = cv2.aruco.getPredefinedDictionary(DICT)
        ids = np.arange(self.first_id, self.first_id + self.nx * self.ny, dtype=np.int32)
        return cv2.aruco.GridBoard((self.nx, self.ny), float(self.tag_mm), float(self.gap_mm), d, ids)

    @property
    def size_mm(self):
        return (self.nx * self.tag_mm + (self.nx - 1) * self.gap_mm, self.ny * self.tag_mm + (self.ny - 1) * self.gap_mm)

    def center_mm(self):
        w, h = self.size_mm
        return np.array([w / 2, h / 2, 0.0])

    def scaled(self, measured_mm, printed_mm=100.0):
        """The same board after printing at a slightly different scale: measured_mm is what the
        100 mm scale bar measures on paper."""
        k = float(measured_mm) / printed_mm
        return BoardSpec(self.nx, self.ny, self.tag_mm * k, self.gap_mm * k, self.first_id, self.name)

    def to_dict(self):
        return asdict(self)

    @staticmethod
    def from_dict(d):
        return BoardSpec(**d)


def render_board(spec: BoardSpec, px_per_mm=10.0, margin_mm=0.0):
    """The board as a grayscale image, px_per_mm pixels per mm, with margin_mm of white around it.
    Pixel (u, v) of the result is board point ((u + 0.5) / px_per_mm - margin_mm, (v + 0.5) / px_per_mm - margin_mm)."""
    if hasattr(spec, "render"):                       # another kind of target (the checkers play mat)
        return spec.render(px_per_mm, margin_mm)
    w, h = spec.size_mm
    W, H = int(round((w + 2 * margin_mm) * px_per_mm)), int(round((h + 2 * margin_mm) * px_per_mm))
    img = np.full((H, W), 255, np.uint8)
    d = cv2.aruco.getPredefinedDictionary(DICT)
    side = int(round(spec.tag_mm * px_per_mm))
    for j in range(spec.ny):
        for i in range(spec.nx):
            tag = cv2.aruco.generateImageMarker(d, spec.first_id + j * spec.nx + i, side, borderBits=1)
            x0 = int(round((margin_mm + i * (spec.tag_mm + spec.gap_mm)) * px_per_mm))
            y0 = int(round((margin_mm + j * (spec.tag_mm + spec.gap_mm)) * px_per_mm))
            img[y0:y0 + side, x0:x0 + side] = tag
    return img


def save_printable(spec: BoardSpec, path, dpi=300, title=None):
    """A letter-size page (PDF or PNG by extension) with the board at true size, a 100 mm scale bar and a
    note. Print at 100% ("actual size"), then measure the scale bar and use spec.scaled(measured)."""
    import matplotlib
    import matplotlib.pyplot as plt
    w, h = spec.size_mm
    fig = plt.figure(figsize=(8.5, 11.0), dpi=dpi)
    mm = 25.4
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 8.5 * mm); ax.set_ylim(11.0 * mm, 0); ax.axis("off")
    x0, y0 = (8.5 * mm - w) / 2, 22.0
    ax.imshow(render_board(spec, 12.0), cmap="gray", extent=(x0, x0 + w, y0 + h, y0), interpolation="nearest", vmin=0, vmax=255)
    yb = y0 + h + 12
    ax.plot([x0, x0 + 100], [yb, yb], "k-", lw=2)
    for k in range(0, 101, 10):
        ax.plot([x0 + k, x0 + k], [yb - (3 if k % 50 else 5), yb], "k-", lw=1)
    ax.text(x0, yb + 6, "100 mm scale bar: measure it after printing", fontsize=8, va="top")
    ax.text(x0, 12, title or f"{spec.name}: AprilTag 36h11 ids {spec.first_id}-{spec.first_id + spec.nx * spec.ny - 1}, "
            f"{spec.nx} x {spec.ny} tags, tag {spec.tag_mm:g} mm, gap {spec.gap_mm:g} mm. Print at 100% (actual size). "
            "Origin: top-left corner of the top-left tag; x right, y down.", fontsize=7, va="top", wrap=True)
    fig.savefig(path, dpi=dpi)
    plt.close(fig)
    return path


@dataclass
class Intrinsics:
    """Pinhole camera with distortion, for one image size (and one rotate/flip setting)."""
    K: list
    dist: list
    size: tuple                      # (width, height)
    rms_px: float = float("nan")
    n_views: int = 0
    note: str = ""

    def Km(self):
        return np.asarray(self.K, float)

    def distv(self):
        return np.asarray(self.dist, float).ravel()

    @property
    def f_px(self):
        K = self.Km()
        return 0.5 * (K[0, 0] + K[1, 1])

    @staticmethod
    def nominal(width=640, height=480, f_px=720.0):
        """No calibration yet: center principal point, no distortion."""
        return Intrinsics([[f_px, 0, width / 2], [0, f_px, height / 2], [0, 0, 1]], [0, 0, 0, 0, 0], (width, height),
                          note="nominal (not calibrated)")

    def save(self, path):
        with open(path, "w") as f:
            json.dump(asdict(self), f, indent=1)

    @staticmethod
    def load(path):
        with open(path) as f:
            d = json.load(f)
        d["size"] = tuple(d["size"])
        return Intrinsics(**d)


@dataclass
class PoseResult:
    ok: bool
    T_cam_board: np.ndarray = None   # 4x4: board point (mm) -> camera point (mm)
    n_tags: int = 0
    reproj_px: float = float("nan")
    corners: list = field(default_factory=list)
    ids: list = field(default_factory=list)
    foreign: list = field(default_factory=list)   # ids seen that are not on this target (another board in view)

    @property
    def cam_in_board(self):
        """Camera center in board coordinates (mm)."""
        T = np.linalg.inv(self.T_cam_board)
        return T[:3, 3]


class PoseMeter:
    """Detect the board's tags in a frame and solve the camera pose (OpenCV ArucoDetector + solvePnP)."""

    def __init__(self, spec: BoardSpec, intr: Intrinsics, min_tags=4):
        self.spec, self.intr, self.min_tags = spec, intr, int(min_tags)
        self.board = spec.board()
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT), params)

    def measure(self, frame) -> PoseResult:
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None:
            return PoseResult(False)
        mine = set(int(v) for v in np.asarray(self.board.getIds()).ravel())
        seen = ids.ravel().tolist()
        foreign = sorted(set(seen) - mine)
        if len(ids) < self.min_tags:
            return PoseResult(False, n_tags=len(ids), corners=list(corners), ids=seen, foreign=foreign)
        obj, img = self.board.matchImagePoints(corners, ids)
        if obj is None or len(obj) < 4 * self.min_tags:
            return PoseResult(False, n_tags=len(ids), corners=list(corners), ids=seen, foreign=foreign)
        obj = obj.reshape(-1, 3).astype(np.float64); img = img.reshape(-1, 2).astype(np.float64)
        K, dist = self.intr.Km(), self.intr.distv()
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return PoseResult(False, n_tags=len(ids))
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        T = np.eye(4); T[:3, :3] = cv2.Rodrigues(rvec)[0]; T[:3, 3] = tvec.ravel()
        return PoseResult(True, T, len(ids), err, corners, seen, foreign)

    def target_ids_text(self):
        return id_ranges(np.asarray(self.board.getIds()).ravel())

    def foreign_text(self, res: PoseResult):
        """Why a picture with tags in it did not give the board, when the tags belong to another target."""
        if not res.foreign:
            return ""
        return (f"{len(res.foreign)} of the {res.n_tags} tags seen are not on this target (seen ids {id_ranges(res.foreign)}; "
                f"this target has ids {self.target_ids_text()})")

    def draw(self, frame, res: PoseResult, axis_mm=40.0):
        out = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        if res.corners:
            cv2.aruco.drawDetectedMarkers(out, res.corners, np.array(res.ids, np.int32).reshape(-1, 1))
        if res.ok:
            rvec = cv2.Rodrigues(res.T_cam_board[:3, :3])[0]
            cv2.drawFrameAxes(out, self.intr.Km(), self.intr.distv(), rvec, res.T_cam_board[:3, 3], axis_mm, 2)
            c = res.cam_in_board
            cv2.putText(out, f"{res.n_tags} tags, reproj {res.reproj_px:.2f} px | camera at board ({c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f}) mm",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        else:
            n_own = res.n_tags - len([i for i in res.ids if i in set(res.foreign)])
            txt = f"board not found ({res.n_tags} tags" + (f", {n_own} of them on this target)" if res.foreign else ")")
            cv2.putText(out, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        return out


def id_ranges(ids):
    """[0, 1, 2, 3, 200, 201, 203] -> "0-3, 200-201, 203"."""
    v = sorted(set(int(i) for i in ids))
    out, a = [], None
    for i, x in enumerate(v):
        if a is None:
            a = x
        if i + 1 == len(v) or v[i + 1] != x + 1:
            out.append(f"{a}" if a == x else f"{a}-{x}"); a = None
    return ", ".join(out) or "none"


def mean_pose(Ts):
    """Average of nearby 4x4 poses: mean translation, rotation from the mean rotation vector about the first."""
    Ts = [np.asarray(T, float) for T in Ts]
    R0 = Ts[0][:3, :3]
    rv = np.mean([cv2.Rodrigues(R0.T @ T[:3, :3])[0].ravel() for T in Ts], axis=0)
    out = np.eye(4)
    out[:3, :3] = R0 @ cv2.Rodrigues(rv)[0]
    out[:3, 3] = np.mean([T[:3, 3] for T in Ts], axis=0)
    return out
