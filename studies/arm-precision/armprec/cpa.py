"""Joint calibration by sweeps (circle point analysis), from one placement of the tag board (DD-PREC PR-16).

The board lies flat on the table, in view. From one pose q0 that looks at it, each joint in turn sweeps
through a few angles, up and then back down, with the others still, and the camera measures its own pose
against the board at each stop. For one joint's sweep:

- the camera's rotation between stops is a rotation about that joint's axis: its angle against the commanded
  pulses gives the joint's real slope (us/deg) and, up against down, its dead band;
- the camera's positions lie on circles about the axis: their center gives where the axis is, and the angle
  they turn through is a second reading of the slope that does not use the camera's tilt readings;
- the axes of all the joints, all found at the same q0, give the arm's geometry: the base axis against the
  board, the shoulder's height above the table (d1), the shoulder-elbow and elbow-wrist distances (r2, r3),
  and the shoulder's and elbow's true angles at q0 (so their offsets).

New robot_config.h rows follow from it: each joint's slope, and US0 for the shoulder and elbow from their
true angles; the base and wrist keep their angle at q0 (a base offset only turns the board; a wrist offset
cannot be told from the camera mount).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field, asdict
import numpy as np
import cv2
from rot3u_demo4 import robot, geometry
from . import kinecal, safety, ik


@dataclass
class Stop:
    joint: int
    way: str                 # "up" or "down"
    angle_cmd: float         # commanded joint angle, deg (robot_config.h)
    cmd_us: list
    T_cam_board: list
    reproj_px: float = 0.0
    noise_mm: float = 0.0


def plan(q0, center_xy, mount=None, spans=(12.0, 10.0, 12.0, 14.0, 30.0), n=7, env=None, frac=0.75, board_z_mm=0.0):
    """For each joint, the largest span (deg, up to spans[j]) of a sweep q0[j] - span .. q0[j] + span that stays
    inside the joint's range, clear of the arm and the table, and keeps the board's center in the middle
    `frac` of the picture (focal length: mount.f_px, which the notebook sets from the lens calibration).
    board_z_mm: height of the board's face above the table. Returns {joint: list of commanded angles}."""
    env = env or safety.Envelope()
    mount = mount or geometry.CameraMount()
    out = {}
    for j, span in enumerate(spans):
        lo, hi = ik.joint_range_deg(j)
        s = float(span)
        while s >= 2.0:
            angs = list(np.linspace(q0[j] - s, q0[j] + s, n))
            ok = True
            for a in angs + [q0[j] - s - 3.0, q0[j] + s + 3.0]:
                q = list(q0); q[j] = a
                if not (lo + 1 <= a <= hi - 1) or not env.ok(q) or not ik.sees(q, (center_xy[0], center_xy[1], board_z_mm), mount, frac=frac):
                    ok = False; break
            if ok:
                out[j] = [float(a) for a in angs]
                break
            s -= 1.0
    return out


def choose_q0(center_xy, mount=None, spans=(12.0, 10.0, 12.0, 14.0, 30.0), env=None, say=None, board_z_mm=0.0):
    """The pose to sweep from: looks at the board's center from 200-320 mm, clear of everything, and lets every
    joint sweep as far as possible (sum over joints of span / wanted span, best first). Returns
    (q0, sweeps) as for plan()."""
    env = env or safety.Envelope()
    mount = mount or geometry.CameraMount()
    cx, cy = center_xy
    t1 = math.atan2(cy, cx)
    lim = [ik.joint_range_deg(j) for j in range(5)]
    cands = []
    for h in range(60, 241, 20):
        for phi in range(-85, -24, 5):
            for back in range(0, 221, 20):
                x, y = cx - back * math.cos(t1), cy - back * math.sin(t1)
                q = ik.solve(x, y, float(h), float(phi))
                if q is None or not env.ok(q) or not ik.sees(q, (cx, cy, board_z_mm), mount, frac=0.4, z_range=(200.0, 320.0)):
                    continue
                margin = min(min(q[j] - lim[j][0], lim[j][1] - q[j]) / spans[j] for j in range(1, 4))
                cands.append((margin, q))
    cands.sort(key=lambda c: -c[0])
    best = None
    for _, q in cands[:30]:
        sw = plan(q, center_xy, mount, spans, env=env, board_z_mm=board_z_mm)
        score = sum(min(1.0, (np.ptp(sw[j]) / 2) / spans[j]) if j in sw else 0.0 for j in range(5))
        if best is None or score > best[0]:
            best = (score, q, sw)
    if best is None:
        raise RuntimeError("no pose sees the board's center from 200-320 mm without coming near the arm or the table: "
                           "move the board (center 22-30 cm from the waist axis)")
    if say:
        say(f"sweep pose {[round(v, 1) for v in best[1]]}: " + ", ".join(
            f"{robot.JOINT_NAMES[j]} +-{np.ptp(best[2][j]) / 2:.0f} deg" if j in best[2] else f"{robot.JOINT_NAMES[j]} none"
            for j in range(5)))
    return best[1], best[2]


def run(session, meter, q0, sweeps, frames=8, approach_deg=3.0, say=print, done=None):
    """Visit every stop of every sweep: up (each stop approached from below) then down (from above).
    done: a list kept between runs (stops already taken are skipped; a rerun after an interruption goes on).
    Returns the list of Stops."""
    from .trials import measure
    done = [] if done is None else done
    have = {(s.joint, s.way, round(s.angle_cmd, 3)) for s in done}
    for j, angs in sweeps.items():
        for way, seq, pre in (("up", angs, -approach_deg), ("down", angs[::-1], approach_deg)):
            first = True
            for a in seq:
                if (j, way, round(a, 3)) in have:
                    first = False; continue
                q = list(q0); q[j] = a
                if first:                                   # come to the first stop from the sweep's side
                    p = list(q); p[j] = a + pre
                    session.go(p)
                    first = False
                session.go(q, v=100, a=400)                 # slow last leg: less wobble to wait out
                T, info = measure(session.cam, meter, frames)
                if T is None:
                    say(f"{robot.JOINT_NAMES[j]} {way} {a:+.1f}: board not seen, skipped"); continue
                st = session.lk.get_state()                 # the pulses the bridge holds (whole us), not the float asked for
                done.append(Stop(j, way, float(a), [float(u) for u in st.pos[:5]], np.asarray(T).tolist(),
                                 info.get("reproj_px", 0.0), info.get("noise_mm", 0.0)))
            say(f"{robot.JOINT_NAMES[j]:8s} {way:4s}: {sum(1 for s in done if s.joint == j and s.way == way)} stops")
        session.go(q0)
    return done


def _rotvec(R):
    return cv2.Rodrigues(np.asarray(R, float))[0].ravel()


def fit_joint(stops, joint):
    """One joint's sweep -> dict: axis (unit, board frame), point on it (board frame), slope from rotations and
    from positions (deg per us, measured), the configured slope, gain = measured / configured (from the
    rotations), dead band (deg and us, full gap up against down), rms of the line fits (deg)."""
    S = [s for s in stops if s.joint == joint]
    if len(S) < 4:
        return None
    Tbc = [np.linalg.inv(np.asarray(s.T_cam_board, float)) for s in S]     # camera pose in the board frame
    u = np.array([kinecal.quantize(s.cmd_us)[joint] for s in S], float)
    i0 = int(np.argmin(u))
    R0, c0 = Tbc[i0][:3, :3], Tbc[i0][:3, 3]
    rv = np.array([_rotvec(T[:3, :3] @ R0.T) for T in Tbc])
    big = rv[np.argmax(np.linalg.norm(rv, axis=1))]
    n = big / (np.linalg.norm(big) + 1e-12)
    phi = np.degrees(rv @ n)                                               # signed angle about n
    # axis point: c_k = R_k (c_0 - p) + p  ->  (I - R_k) p = c_k - R_k c_0
    A, b = [], []
    for T in Tbc:
        Rk = T[:3, :3] @ R0.T
        A.append(np.eye(3) - Rk); b.append(T[:3, 3] - Rk @ c0)
    p = np.linalg.lstsq(np.vstack(A), np.concatenate(b), rcond=None)[0]
    p = p - n * (n @ (p - c0))                                             # the point nearest the first camera position
    # angle from the camera positions about the axis
    e1 = (c0 - p) - n * (n @ (c0 - p)); e1 /= np.linalg.norm(e1) + 1e-12
    e2 = np.cross(n, e1)
    psi = np.array([math.degrees(math.atan2((T[:3, 3] - p) @ e2, (T[:3, 3] - p) @ e1)) for T in Tbc])
    up = np.array([s.way == "up" for s in S])
    X = np.c_[u, up.astype(float), np.ones(len(u))]                       # angle = slope * u + gap * up + c
    (k, gap, c), *_ = np.linalg.lstsq(X, phi, rcond=None)
    (kp, gapp, cp), *_ = np.linalg.lstsq(X, psi, rcond=None)
    rms = float(np.sqrt(np.mean((X @ np.array([k, gap, c]) - phi) ** 2)))
    k_cfg = 1.0 / float(robot.USPD[joint])
    sgn = np.sign(k * k_cfg) or 1.0
    radius = float(np.mean([np.linalg.norm((T[:3, 3] - p) - n * (n @ (T[:3, 3] - p))) for T in Tbc]))
    return {"joint": joint, "name": robot.JOINT_NAMES[joint], "n": len(S),
            "axis": (n * sgn).tolist(), "point": p.tolist(), "radius_mm": radius,
            "slope_deg_per_us": float(k * sgn), "slope_pos_deg_per_us": float(kp * sgn), "slope_cfg_deg_per_us": k_cfg,
            "gain": float(abs(k / k_cfg)), "gain_pos": float(abs(kp / k_cfg)),
            "deadband_deg": float(abs(gap)), "deadband_us": float(abs(gap / k)) if k else 0.0,
            "fit_rms_deg": rms, "span_deg": float(np.ptp([s.angle_cmd for s in S]))}


def _line_dist(p1, n1, p2, n2):
    """Distance between two (nearly parallel) lines."""
    n = (n1 + np.sign(n1 @ n2) * n2); n /= np.linalg.norm(n)
    d = p2 - p1
    return float(np.linalg.norm(d - n * (n @ d)))


def analyze(stops, q0, board_thickness_mm=0.0):
    """All sweeps -> per-joint fits, the arm geometry they show, and new robot_config.h values."""
    J = {j: fit_joint(stops, j) for j in sorted({s.joint for s in stops})}
    J = {j: f for j, f in J.items() if f}
    out = {"joints": J, "q0": list(map(float, q0))}
    g = {}
    up = np.array([0.0, 0.0, -1.0])                                         # board z points down into the table
    if 0 in J:
        n0 = np.array(J[0]["axis"]); n0 = n0 * np.sign(n0 @ up)
        g["base_axis_tilt_deg"] = float(np.degrees(np.arccos(min(1.0, abs(n0 @ up)))))
        p0 = np.array(J[0]["point"]); t = -p0[2] / n0[2] if abs(n0[2]) > 1e-6 else 0.0
        g["base_axis_on_board_mm"] = (p0 + t * n0)[:2].tolist()
    if 1 in J:
        p1, n1 = np.array(J[1]["point"]), np.array(J[1]["axis"])
        g["d1_mm"] = float(-(p1[2]) + board_thickness_mm)                  # height of the shoulder axis above the table
        g["shoulder_axis_tilt_deg"] = float(np.degrees(np.arcsin(min(1.0, abs(n1 @ up)))))
    if 1 in J and 2 in J:
        g["r2_mm"] = _line_dist(np.array(J[1]["point"]), np.array(J[1]["axis"]), np.array(J[2]["point"]), np.array(J[2]["axis"]))
    if 2 in J and 3 in J:
        g["r3_mm"] = _line_dist(np.array(J[2]["point"]), np.array(J[2]["axis"]), np.array(J[3]["point"]), np.array(J[3]["axis"]))
    # true shoulder and elbow angles at q0, in the arm's plane (DH: theta2 from horizontal outward, up positive)
    if all(j in J for j in (0, 1, 2, 3)):
        n1 = np.array(J[1]["axis"])
        P = {}
        for j in (1, 2, 3):                                               # points on the axes, in the plane through the shoulder axis point
            p, n = np.array(J[j]["point"]), np.array(J[j]["axis"])
            P[j] = p - n * (n @ (p - np.array(J[1]["point"])))
        base_pt = np.r_[g["base_axis_on_board_mm"], 0.0]
        cams = [np.linalg.inv(np.asarray(s.T_cam_board, float))[:3, 3] for s in stops]
        h = np.mean(cams, axis=0) - base_pt                                 # outward: from the base axis toward the camera
        h = h - up * (up @ h); h -= n1 * (n1 @ h); h /= np.linalg.norm(h)
        def ang(v):
            return math.degrees(math.atan2(v @ up, v @ h))
        t2 = ang(P[2] - P[1]); t23 = ang(P[3] - P[2])
        g["theta2_true_deg"] = t2
        g["theta3_true_deg"] = t23 - t2
        # the configured model's angles for the same pose, measured the same way (sign conventions of the DH)
        F = geometry.frames(q0)
        hm = F[1][:3, 3] * 0 + np.array([math.cos(math.radians(q0[0])), math.sin(math.radians(q0[0])), 0.0])
        def angm(v):
            return math.degrees(math.atan2(v[2], v @ hm))
        t2m = angm(F[2][:3, 3] - F[1][:3, 3]); t23m = angm(F[3][:3, 3] - F[2][:3, 3])
        g["theta2_model_deg"] = t2m; g["theta3_model_deg"] = t23m - t2m
        g["offset_shoulder_deg"] = t2 - t2m
        g["offset_elbow_deg"] = (t23 - t2) - (t23m - t2m)
    out["geometry"] = g
    # new config rows
    rows = []
    for j in range(5):
        us0, uspd = float(robot.US0[j]), float(robot.USPD[j])
        if j in J:
            uspd_new = uspd / J[j]["gain"]
            u_at = us0 + uspd * q0[j]                                      # pulse at q0
            true_at = q0[j] + (g.get("offset_shoulder_deg", 0.0) if j == 1 else g.get("offset_elbow_deg", 0.0) if j == 2 else 0.0)
            us0_new = u_at - uspd_new * true_at
        else:
            uspd_new, us0_new = uspd, us0
        rows.append({"joint": robot.JOINT_NAMES[j], "US0": round(us0_new, 1), "USPD": round(uspd_new, 3),
                     "US0_was": us0, "USPD_was": uspd,
                     "half_deadband_us": round(J[j]["deadband_us"] / 2, 1) if j in J else None})
    out["config"] = rows
    return out


def apply(res, say=print):
    """Use the new slopes and zeros in this Python session (robot.US0 / robot.USPD), so the sections after this
    one work with them. robot_config.h itself is not changed: config_text() gives the lines to paste."""
    for j, r in enumerate(res["config"]):
        robot.US0[j], robot.USPD[j] = r["US0"], r["USPD"]
    say("new slopes and zeros in use for this session; paste config_text() into robot_config.h to keep them")


def config_text(res):
    """The JOINTS lines of robot_config.h with the new US0 and USPD (limits, LASH and LOAD as configured;
    LASH filled with the measured half dead band; LOAD as the ROT3U arms have it: shoulder, elbow, wrist)."""
    L = ["  //  ch  type     US0      USPD    MIN   MAX   LASH  LOAD  name"]
    for j, r in enumerate(res["config"]):
        lash = r["half_deadband_us"] if r["half_deadband_us"] is not None else 0.0
        L.append(f"  {{  {j}, J_ROT, {r['US0']:7.1f}, {r['USPD']:8.3f}, {int(robot.MIN_US[j]):4d}, {int(robot.MAX_US[j]):4d}, "
                 f"{lash:5.2f}, {(0, 1, 1, 1, 0)[j]}, \"{r['joint']}\" }},")
    g = res.get("geometry", {})
    if "r2_mm" in g:
        L.append(f"  // measured by the sweeps: d1 {g.get('d1_mm', float('nan')):.1f}, r2 {g['r2_mm']:.1f}, "
                 f"r3 {g.get('r3_mm', float('nan')):.1f} mm (robot_config.h: {robot.D1:.0f}, {robot.R2:.0f}, {robot.R3:.0f})")
    return "\n".join(L)


def check(stops, spec_center_mm, mount0=None, board_z_mm=0.0, half_deadband_us=None):
    """Kinematic calibration (kinecal.fit, board flat on the table) over all the sweep stops with the slopes and
    zeros now in robot: residual in mm. Low (about 1-2 mm) means the new values describe the arm.
    half_deadband_us (one per joint, or the analyze() result): the swept joint lags its command by this much in
    the direction it came from, so each stop's pulse is moved back by it. On Sir Pinch-a-lot, 2026-11-27, this
    took the residual from 6.5 to 4.3 mm (3.8 with the new slopes): the dead band is most of the error."""
    if isinstance(half_deadband_us, dict):
        half_deadband_us = [r["half_deadband_us"] or 0.0 for r in half_deadband_us["config"]]
    samples = []
    for s in stops:
        u = [float(v) for v in s.cmd_us]
        if half_deadband_us is not None:
            way = 1.0 if s.way == "up" else -1.0                      # up: commanded angle increasing
            u[s.joint] -= way * math.copysign(1.0, robot.USPD[s.joint]) * float(half_deadband_us[s.joint])
        samples.append((u, np.asarray(s.T_cam_board, float)))
    return kinecal.fit(samples, spec_center_mm, mount0, fit_offsets=False, board_on_table=True, board_z_mm=board_z_mm)


def report(res, spec=None):
    """spec: the target measured (a play mat gives the ruler check in the game's terms)."""
    L = []
    for j, f in res["joints"].items():
        L.append(f"{f['name']:8s}: slope x{f['gain']:.3f} of robot_config.h (from positions x{f['gain_pos']:.3f}), "
                 f"dead band {f['deadband_us']:.1f} us ({f['deadband_deg']:.2f} deg), fit {f['fit_rms_deg']:.2f} deg rms, "
                 f"{f['n']} stops over {f['span_deg']:.0f} deg")
    g = res["geometry"]
    if "base_axis_on_board_mm" in g:
        bx, by = g["base_axis_on_board_mm"]
        if spec is not None and hasattr(spec, "to_mat"):     # play mat: in the game's terms, against its game placement
            X, Y = spec.to_mat([[bx, by, 0.0]])[0][:2]
            half = 4 * spec.square_mm
            L.append(f"ruler check: the waist axis is {-half - X:.1f} mm from the checkers board's near edge (set at "
                     f"{spec.near_edge:g}) and {abs(Y):.1f} mm to the {'left' if Y > 0 else 'right'} of the board's "
                     f"center line (should be 0), as the arm model sees it. Measure both with a ruler: what the ruler "
                     f"does not explain is the arm model's")
        else:
            L.append(f"ruler check: the waist axis is {math.hypot(bx, by):.0f} mm from the outer corner of tag {res.get('first_id', 100)} "
                     f"(the board's origin; {abs(bx):.0f} mm along the tag rows, {abs(by):.0f} mm along the columns)")
    if g:
        L.append("geometry: " + ", ".join(f"{k} {v:.1f}" if isinstance(v, float) else f"{k} {np.round(v, 1).tolist()}"
                                          for k, v in g.items()))
    L.append("new rows for robot_config.h (ch, type, US0, USPD, ...): ")
    for j, r in enumerate(res["config"]):
        L.append(f"  {{ {j}, J_ROT, {r['US0']:7.1f}, {r['USPD']:9.3f}, ... \"{r['joint']}\" }}   "
                 f"// was {r['US0_was']:.1f}, {r['USPD_was']:.3f}"
                 + (f"; half dead band {r['half_deadband_us']} us" if r['half_deadband_us'] is not None else ""))
    return "\n".join(L)


def save(stops, path):
    import json
    with open(path, "w") as f:
        json.dump([asdict(s) for s in stops], f)


def load(path):
    import json
    return [Stop(**d) for d in json.load(open(path))]
