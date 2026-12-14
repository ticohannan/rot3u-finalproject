"""Camera intrinsics from a printed chessboard (DD-PREC PR-1).

Hold the printed chessboard in front of the gripper camera at 15-40 cm, in 15-25 different places and
tilts (corners of the picture too), one still frame each; calibrate() fits the focal lengths, the
principal point and the lens distortion. Calibrate at the size and rotate/flip used for measuring.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import time
import numpy as np
import cv2
from .targets import Intrinsics


class Chessboard:
    """inner corners (cols, rows) and the square size as printed (mm)."""

    def __init__(self, cols=9, rows=6, square_mm=25.0):
        self.cols, self.rows, self.square_mm = int(cols), int(rows), float(square_mm)

    def object_points(self):
        g = np.zeros((self.rows * self.cols, 3), np.float32)
        g[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * self.square_mm
        return g

    def image(self, px_per_mm=10.0, margin_mm=10.0):
        """(cols + 1) x (rows + 1) squares, white margin. Pixel center convention as targets.render_board."""
        s = self.square_mm * px_per_mm
        m = int(round(margin_mm * px_per_mm))
        W, H = int(round((self.cols + 1) * s)) + 2 * m, int(round((self.rows + 1) * s)) + 2 * m
        img = np.full((H, W), 255, np.uint8)
        for j in range(self.rows + 1):
            for i in range(self.cols + 1):
                if (i + j) % 2 == 0:
                    img[m + int(round(j * s)):m + int(round((j + 1) * s)), m + int(round(i * s)):m + int(round((i + 1) * s))] = 0
        return img

    def save_printable(self, path, dpi=300):
        import matplotlib.pyplot as plt
        mm = 25.4
        fig = plt.figure(figsize=(11.0, 8.5), dpi=dpi)        # landscape letter
        ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 11.0 * mm); ax.set_ylim(8.5 * mm, 0); ax.axis("off")
        w, h = (self.cols + 1) * self.square_mm, (self.rows + 1) * self.square_mm
        x0, y0 = (11.0 * mm - w) / 2, 18.0
        ax.imshow(self.image(12.0, 0.0), cmap="gray", extent=(x0, x0 + w, y0 + h, y0), interpolation="nearest", vmin=0, vmax=255)
        ax.text(x0, 10, f"Chessboard {self.cols} x {self.rows} inner corners, squares {self.square_mm:g} mm. Print at 100%; "
                "measure 4 squares and tape the sheet flat on stiff card.", fontsize=8, va="top")
        fig.savefig(path, dpi=dpi)
        plt.close(fig)
        return path

    def find(self, frame):
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ok, c = cv2.findChessboardCornersSB(gray, (self.cols, self.rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        return (c.reshape(-1, 2) if ok else None)


def calibrate(views, board: Chessboard, size, note=""):
    """views: list of corner arrays from Chessboard.find. Returns Intrinsics (with rms reprojection error)
    and the per-view errors (px), so bad views can be dropped."""
    if len(views) < 6:
        raise ValueError(f"{len(views)} views: take at least 10 (15-25 is better)")
    obj = [board.object_points() for _ in views]
    img = [np.asarray(v, np.float32).reshape(-1, 1, 2) for v in views]
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj, img, tuple(size), None, None)
    per = []
    for o, i, r, t in zip(obj, img, rvecs, tvecs):
        p, _ = cv2.projectPoints(o, r, t, K, dist)
        per.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
    return Intrinsics(K.tolist(), dist.ravel().tolist(), tuple(int(v) for v in size), float(rms), len(views), note), per


def coverage(views, size, grid=4):
    """Fraction of a grid x grid split of the picture that some view's corners reached (aim for > 0.8)."""
    W, H = size
    hit = np.zeros((grid, grid), bool)
    for v in views:
        for x, y in v:
            hit[min(grid - 1, int(y / H * grid)), min(grid - 1, int(x / W * grid))] = True
    return float(hit.mean())


class Collector:
    """Live collection for a notebook: grab() takes a frame; it is kept when the chessboard is found and the
    view differs enough from the ones kept (moved by more than min_shift_px on average)."""

    def __init__(self, camera, board: Chessboard, min_shift_px=25.0):
        self.cam, self.board, self.min_shift = camera, board, float(min_shift_px)
        self.views, self.frames = [], []

    def grab(self):
        f, _, _ = self.cam.read()
        c = self.board.find(f)
        if c is None:
            return False, "chessboard not found: all of it in the picture, flat, well lit"
        if self.views and min(float(np.mean(np.linalg.norm(c - v, axis=1))) for v in self.views) < self.min_shift:
            return False, "too similar to a view already kept: move or tilt the sheet"
        self.views.append(c); self.frames.append(f)
        size = (f.shape[1], f.shape[0])
        return True, f"kept view {len(self.views)}; coverage {100 * coverage(self.views, size):.0f}% of the picture"

    def auto(self, n=20, interval_s=1.5, timeout_s=180, say=print, show=True, width=480):
        """Keep views automatically while someone moves the sheet around in front of the camera.

        With show, a live picture in the notebook (updated in place, about 4 times a second): the corners drawn
        when the chessboard is found, and a status line. A status message is also printed every 5 s while
        nothing is being kept. The notebook's stop button ends it early and keeps the views so far."""
        disp = None
        if show:
            from IPython.display import display, Image
            from rot3u_demo4 import vision
            disp = display(Image(data=vision.to_jpeg(np.zeros((60, 320, 3), np.uint8))), display_id=True)
        t0 = time.time(); last = 0.0; last_say = time.time(); last_show = 0.0
        msg = "hold the whole chessboard in front of the camera, 30-50 cm away"
        say(f"collecting {n} views for up to {timeout_s:.0f} s: {msg}")
        try:
            while len(self.views) < n and time.time() - t0 < timeout_s:
                f, _, _ = self.cam.read()
                c = self.board.find(f) if (time.time() - last >= interval_s or show) else None
                if c is not None and time.time() - last >= interval_s:
                    close = self.views and min(float(np.mean(np.linalg.norm(c - v, axis=1))) for v in self.views) < self.min_shift
                    if close:
                        msg = "too similar to a view already kept: move or tilt the sheet"
                    else:
                        self.views.append(c); self.frames.append(f); last = time.time()
                        msg = f"kept view {len(self.views)} of {n}; coverage {100 * coverage(self.views, (f.shape[1], f.shape[0])):.0f}% of the picture"
                        say(msg); last_say = time.time()
                elif c is None:
                    msg = "chessboard not found: all of it in the picture, flat, well lit, not too close"
                if time.time() - last_say > 5:
                    say(f"  {time.time() - t0:3.0f} s: {msg}"); last_say = time.time()
                if disp is not None and time.time() - last_show > 0.25:
                    v = f.copy()
                    if c is not None:
                        cv2.drawChessboardCorners(v, (self.board.cols, self.board.rows), c.reshape(-1, 1, 2).astype(np.float32), True)
                    for old in self.views:                    # where kept views were, faintly
                        x0, y0 = old.min(axis=0); x1, y1 = old.max(axis=0)
                        cv2.rectangle(v, (int(x0), int(y0)), (int(x1), int(y1)), (0, 160, 0), 1)
                    cv2.putText(v, f"{len(self.views)}/{n} | {msg}"[:90], (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
                    from rot3u_demo4 import vision
                    from IPython.display import Image
                    disp.update(Image(data=vision.to_jpeg(cv2.resize(v, (width, int(v.shape[0] * width / v.shape[1]))))))
                    last_show = time.time()
        except KeyboardInterrupt:
            say("stopped: keeping the views so far")
        say(f"{len(self.views)} views kept")
        return len(self.views)

    def calibrate(self, note=""):
        if not self.frames:
            raise ValueError("no views kept: the chessboard was never found (see the live picture and the messages)")
        size = (self.frames[0].shape[1], self.frames[0].shape[0])
        return calibrate(self.views, self.board, size, note)


def center_scale(frame, meter, tag_mm=None):
    """Pixels per mm of the tag nearest the middle of the picture (mean of its four sides), with how far its
    center is from the middle (px). For focal_check: the board square to the camera, the tag near the middle,
    where the lens's distortion is smallest. Returns (px_per_mm, offset_px, tag id) or None if no tag is seen."""
    gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = meter.det.detectMarkers(gray)
    if ids is None or len(ids) == 0:
        return None
    h, w = gray.shape[:2]
    mid = np.array([w / 2.0, h / 2.0])
    best = min(range(len(ids)), key=lambda i: np.linalg.norm(corners[i].reshape(4, 2).mean(0) - mid))
    c = corners[best].reshape(4, 2)
    side = np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)])
    tid = int(np.ravel(ids)[best])
    size = tag_mm or (meter.spec.tag_side(tid) if hasattr(meter.spec, "tag_side") else meter.spec.tag_mm)
    return float(side / float(size)), float(np.linalg.norm(c.mean(0) - mid)), tid


def center_view(frame, meter, max_offset_px=40.0):
    """The picture with a crosshair in the middle and the tag nearest it outlined (green when its center is
    within max_offset_px of the middle, red otherwise), for lining up the board. Returns (image, center_scale
    result or None)."""
    img = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    h, w = img.shape[:2]
    cv2.line(img, (w // 2 - 25, h // 2), (w // 2 + 25, h // 2), (0, 0, 255), 1)
    cv2.line(img, (w // 2, h // 2 - 25), (w // 2, h // 2 + 25), (0, 0, 255), 1)
    r = center_scale(frame, meter)
    if r is not None:
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = meter.det.detectMarkers(gray)
        i = list(np.ravel(ids)).index(r[2])
        ok = r[1] <= max_offset_px
        cv2.polylines(img, [corners[i].reshape(4, 2).astype(np.int32)], True, (0, 200, 0) if ok else (0, 0, 255), 2)
        cv2.putText(img, f"tag {r[2]}: {r[1]:.0f} px from the middle, {r[0]:.3f} px/mm", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0) if ok else (0, 0, 255), 2)
    return img, r


def focal_check(readings):
    """Focal length from the board standing square to the camera at two or more distances along a ruler.

    readings: [(ruler distance mm, px_per_mm from center_scale)]. With Z the true distance from the lens's
    optical center, px_per_mm = f / Z, and Z = ruler + an unknown constant (where the ruler starts against the
    lens), so 1 / px_per_mm = ruler / f + const: a straight line whose slope is 1 / f. Only differences of the
    ruler readings matter. Returns (f_px, constant_mm, rms_mm of the line fit)."""
    d = np.array([r for r, _ in readings], float)
    inv = np.array([1.0 / s for _, s in readings], float)
    if len(d) < 2 or np.ptp(d) < 30:
        raise ValueError("need two or more readings at least 30 mm apart")
    A = np.c_[d, np.ones(len(d))]
    (a, b), *_ = np.linalg.lstsq(A, inv, rcond=None)
    f = 1.0 / a
    resid = (inv - A @ np.array([a, b])) * f
    return float(f), float(b * f), float(np.sqrt(np.mean(resid ** 2)))


class CameraLost(RuntimeError):
    """The camera stopped during a run. The views kept so far are in the `done` dict that was passed in."""


def board_views(session, meter, poses, min_tags=6, say=print, done=None):
    """Intrinsics without a chessboard: the arm visits poses over the AprilTag board and keeps, from each,
    the tag corners with their board coordinates. Returns [(object points N x 3, image points N x 2)].

    done: a dict {pose name: view or None} kept between runs. Poses already in it are not visited again, so
    after the camera drops out (cable pulled by the wrist roll, a USB hub port) the cell continues where it
    stopped. If the camera stops, raises CameraLost; what was collected stays in `done`."""
    from .safety import Blocked
    done = {} if done is None else done
    todo = [(n, q) for n, q in poses if n not in done]
    if len(todo) < len(poses):
        say(f"{len(poses) - len(todo)} views already taken earlier, {len(todo)} to go")
    for name, q in todo:
        try:
            session.go(q)
        except Blocked as e:
            say(f"{name}: skipped, {e}"); done[name] = None; continue
        try:
            f = session.frame()
        except Exception as e:                                # noqa: BLE001
            kept = sum(v is not None for v in done.values())
            ev = getattr(session.cam, "events", None) if session.cam is not None else None
            raise CameraLost(f"the camera stopped at {name} ({kept} views kept so far; {e}). Check the camera cable "
                             "(slack for the wrist roll?), replug the camera if S.list_cameras() no longer shows it, "
                             "then run this cell again: it continues from here" + (f". Camera events: {ev[-3:]}" if ev else "")) from None
        gray = f if f.ndim == 2 else cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = meter.det.detectMarkers(gray)
        if ids is None or len(ids) < min_tags:
            br = float(gray[::8, ::8].mean())
            say(f"{name}: {0 if ids is None else len(ids)} tags: skipped" + (f" (picture nearly black, brightness {br:.0f})" if br < 15 else ""))
            done[name] = None; continue
        obj, img = meter.board.matchImagePoints(corners, ids)
        done[name] = (obj.reshape(-1, 3).astype(np.float32), img.reshape(-1, 2).astype(np.float32))
        say(f"{name}: {len(ids)} tags kept")
    return [done[n] for n, _ in poses if done.get(n) is not None]


def calibrate_from_board(views, size, note=""):
    """calibrateCamera on AprilTag board views (planar target). k3 is held at 0: a 640 x 480 webcam with
    15-25 views does not pin it down."""
    if len(views) < 8:
        raise ValueError(f"{len(views)} views: need 8 or more (15-25 is better)")
    obj = [v[0] for v in views]; img = [v[1].reshape(-1, 1, 2) for v in views]
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj, img, tuple(size), None, None, flags=cv2.CALIB_FIX_K3)
    per = []
    for o, i, r, t in zip(obj, img, rvecs, tvecs):
        p, _ = cv2.projectPoints(o, r, t, K, dist)
        per.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
    return Intrinsics(K.tolist(), dist.ravel().tolist(), tuple(int(v) for v in size), float(rms), len(views), note), per


def board_view_set(poses, n=10, rolls=(0.0, 60.0, 120.0), env=None):
    """Poses for board_views: n of the measurement poses, each at several wrist rolls. Turning the camera about
    its axis is what pins down the principal point (without it the center came out about 8 px off in the
    simulator; with it, within 1 px). Rolls outside the roll joint's range are left out.
    Only poses that clear the base, the shoulder and the table at every roll are used (turning the wrist
    swings the jaws and the gripper servo), and the highest grasp points first: the camera is farther from the
    board and the gripper farther from everything else."""
    from . import ik, safety
    from rot3u_demo4 import geometry
    env = env or safety.Envelope()
    lo, hi = ik.joint_range_deg(4)
    rs = [float(r) for r in rolls if lo <= r <= hi]
    ok = [(name, q) for name, q in poses if all(env.ok(list(q[:4]) + [r]) for r in rs)]
    ok.sort(key=lambda nq: -geometry.frames(list(nq[1][:4]) + [0.0])[5][2, 3])
    base = ok[:n]
    return [(f"{name}_roll{r:.0f}", list(q[:4]) + [r]) for name, q in base for r in rs]
