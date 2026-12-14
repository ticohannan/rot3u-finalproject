"""Use the Calibrate Camera web tool's results in Python (NumPy only; SciPy only for MAT-files).

    import calcam
    cam = calcam.load("photo-camera.json")          # or a saved session: "photo-session.json"
    uv  = cam.project([[10, 20, 0]])                 # world -> pixels (0-based, as OpenCV and NumPy index them)
    xyz = cam.pixel_to_plane([[320, 240]], z=0.0)    # pixels -> world points on the plane z = 0
    cv2.projectPoints(pts, cam.rvec, cam.t, cam.K, cam.dist)   # the same numbers work in OpenCV

Conventions. The web tool and MATLAB count pixels from 1 and give [column, row]; this module returns and
takes 0-based (u right, v down) pixels, like OpenCV. Camera frame: x right, y down, z forward;
x_cam = R @ x_world + t. World units are whatever was chosen in the tool (cam.units).

tsai() is a NumPy port of the linear method in calibrateCamera.m ("Calibrate Camera with one Photo",
Aaron T. Becker's Robot Swarm Lab), with MATLAB's conventions, for checking against MATLAB or the web tool.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import json
from dataclasses import dataclass, field
import numpy as np

__version__ = "1.0.0"


@dataclass
class Camera:
    K: np.ndarray                      # 3x3, pixels 0-based
    dist: np.ndarray                   # k1, k2, p1, p2, k3 (OpenCV order); only k1, k2 are ever non-zero
    R: np.ndarray                      # world -> camera
    t: np.ndarray                      # x_cam = R @ x_world + t
    size: tuple = (0, 0)               # image width, height the numbers are for
    units: str = ""
    model: str = ""
    rmse_px: float = float("nan")
    plane: dict = field(default_factory=dict)

    @property
    def position(self):
        """Camera position in the world frame."""
        return -self.R.T @ self.t

    @property
    def rvec(self):
        """Rotation vector (axis * angle), as cv2.Rodrigues(R)[0] would give."""
        c = np.clip((np.trace(self.R) - 1) / 2, -1, 1)
        th = np.arccos(c)
        v = np.array([self.R[2, 1] - self.R[1, 2], self.R[0, 2] - self.R[2, 0], self.R[1, 0] - self.R[0, 1]])
        if th < 1e-9:
            return v / 2
        if np.pi - th < 1e-6:
            a = np.sqrt(np.maximum(0, (np.diag(self.R) + 1) / 2))
            m = int(np.argmax(a))
            for i in range(3):
                if i != m and self.R[m, i] + self.R[i, m] < 0:
                    a[i] = -a[i]
            return (a if a @ v >= 0 else -a) * th
        return v * th / (2 * np.sin(th))

    def project(self, xyz):
        """World points (N, 3) -> pixels (N, 2), 0-based."""
        c = np.atleast_2d(np.asarray(xyz, float)) @ self.R.T + self.t
        x, y = c[:, 0] / c[:, 2], c[:, 1] / c[:, 2]
        r2 = x * x + y * y
        s = 1 + self.dist[0] * r2 + self.dist[1] * r2 * r2
        return np.column_stack([self.K[0, 0] * x * s + self.K[0, 2], self.K[1, 1] * y * s + self.K[1, 2]])

    def rays(self, uv):
        """Pixels (N, 2), 0-based -> unit viewing directions in the world frame (distortion removed)."""
        uv = np.atleast_2d(np.asarray(uv, float))
        xd, yd = (uv[:, 0] - self.K[0, 2]) / self.K[0, 0], (uv[:, 1] - self.K[1, 2]) / self.K[1, 1]
        x, y = xd.copy(), yd.copy()
        for _ in range(20):
            r2 = x * x + y * y
            s = 1 + self.dist[0] * r2 + self.dist[1] * r2 * r2
            x, y = xd / s, yd / s
        d = np.column_stack([x, y, np.ones_like(x)]) @ self.R
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def pixel_to_plane(self, uv, z=0.0):
        """Pixels (N, 2), 0-based -> world points on the horizontal plane at height z."""
        d = self.rays(uv)
        k = (z - self.position[2]) / d[:, 2]
        return self.position + k[:, None] * d

    def fov_deg(self):
        """Horizontal, vertical field of view in degrees."""
        w, h = self.size
        return 2 * np.degrees(np.arctan(w / (2 * self.K[0, 0]))), 2 * np.degrees(np.arctan(h / (2 * self.K[1, 1])))

    def scaled(self, width):
        """The same camera at another image width WITH THE SAME ASPECT RATIO (a plain resize). A mode with a
        different aspect ratio usually crops the sensor differently and needs its own calibration."""
        s = float(width) / self.size[0]
        K = self.K.copy()
        K[0, 0] *= s; K[1, 1] *= s
        K[0, 2] = (K[0, 2] + 0.5) * s - 0.5; K[1, 2] = (K[1, 2] + 0.5) * s - 0.5
        return Camera(K, self.dist.copy(), self.R.copy(), self.t.copy(), (int(round(self.size[0] * s)), int(round(self.size[1] * s))),
                      self.units, self.model, self.rmse_px, dict(self.plane))


def load(path):
    """Read a camera file ("...-camera.json") or a saved session ("...-session.json") from the web tool."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    if d.get("format") == "calibrate-camera-web":            # a session: the camera is inside it
        if not d.get("camera"):
            raise ValueError(f"{path}: the session holds no calibration yet (open it in the tool and run Calibrate)")
        d = d["camera"]
    if d.get("format") != "calibrate-camera-web camera" or not d.get("opencv"):
        raise ValueError(f"{path}: not a camera file from the Calibrate Camera web tool")
    o = d["opencv"]
    return Camera(np.array(o["K"], float), np.array(o["dist"], float), np.array(o["R"], float), np.array(o["tvec"], float),
                  (d["image"]["width"], d["image"]["height"]), d.get("units", ""), d.get("model", ""),
                  float(d.get("rmse_px", "nan")), d.get("plane") or {})


def load_session(path):
    """A saved session as arrays: rcVal (N, 2; MATLAB pixels, [column, row]), DataXYZ (N, 3), labels, orthoc, units."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    if d.get("format") != "calibrate-camera-web":
        raise ValueError(f"{path}: not a session from the Calibrate Camera web tool")
    return {"rcVal": np.array(d.get("rcVal") or [], float).reshape(-1, 2), "DataXYZ": np.array(d.get("DataXYZ") or [], float).reshape(-1, 3),
            "labels": [r[3] for r in d.get("DataW") or []], "orthoc": None if d.get("orthoc") is None else np.array(d["orthoc"], float),
            "units": d.get("units", ""), "imageFilename": d.get("imageFilename", ""), "imageSize": tuple(d.get("imageSize") or (0, 0))}


def tsai(rcVal, DataXYZ, orthoc):
    """The linear method of calibrateCamera.m. rcVal: (N, 2) [column, row], MATLAB pixels; orthoc: [column, row].
    Returns T_est, R_est, fxe, fye, oc, or with MATLAB's meaning (fxe goes with rows, fye with columns)."""
    rc, w = np.asarray(rcVal, float), np.asarray(DataXYZ, float)
    n = min(len(rc), len(w)); rc, w = rc[:n], w[:n]
    oc, orr = float(orthoc[0]), float(orthoc[1])
    rP, cP = -rc[:, 1] + orr, rc[:, 0] - oc
    A = np.column_stack([rP[:, None] * w, rP, -cP[:, None] * w, -cP])
    xbar = np.linalg.svd(A, full_matrices=True)[2][-1]
    k_abs = np.linalg.norm(xbar[0:3]); alpha = np.linalg.norm(xbar[4:7]) / k_abs
    k = -k_abs if np.sum(rP / (w @ xbar[4:7] + xbar[7])) > 0 else k_abs
    r1, r2 = xbar[4:7] / (alpha * k), xbar[0:3] / k
    U, _, Vt = np.linalg.svd(np.vstack([r1, r2, np.cross(r1, r2)]))
    R = U @ Vt
    Ty, Tx = xbar[3] / k, xbar[7] / (alpha * k)
    C = np.column_stack([rP, w @ R[0] + Tx]); d = -rP * (w @ R[2])
    Tz, fxe = np.linalg.lstsq(C, d, rcond=None)[0]
    return {"T_est": -R.T @ np.array([Tx, Ty, Tz]), "R_est": R, "fxe": float(fxe), "fye": float(fxe / alpha), "oc": oc, "or": orr}


def camera_from_tsai(p, size=(0, 0), units=""):
    """A Camera from tsai()'s result (or from the variables MATLAB saves in ...Param.mat)."""
    Rb, T = np.asarray(p["R_est"], float), np.asarray(p["T_est"], float).ravel()
    R = np.vstack([-Rb[1], Rb[0], Rb[2]])
    K = np.array([[p["fye"], 0, p["oc"] - 1], [0, p["fxe"], p["or"] - 1], [0, 0, 1]], float)
    return Camera(K, np.zeros(5), R, -R @ T, tuple(size), units, "linear")


def load_mat(path):
    """Variables of a MAT-file written by MATLAB or by the web tool (needs SciPy)."""
    from scipy.io import loadmat
    return {k: v for k, v in loadmat(path, squeeze_me=False).items() if not k.startswith("__")}
