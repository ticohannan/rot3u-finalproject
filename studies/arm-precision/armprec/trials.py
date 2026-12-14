"""Measurement runs and their statistics (DD-PREC PR-6 to PR-8).

measure()          one camera pose measurement, averaged over n frames
collect_kinecal()  visit poses, measure each: the samples for kinecal.fit
repeatability()    visit each pose many times, arriving from different directions; record each visit
summarize()        per pose and overall: scatter (repeatability), direction effect (hysteresis), rotation
                   scatter, and, with a kinematic calibration, the error against the model (accuracy)

Positions are reported for the grasp point (origin of DH frame 5) in board coordinates, so they are the
numbers that matter for placing a piece. Without a mount calibration the nominal mount is used.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import csv, json, time
from dataclasses import dataclass, asdict, field
import numpy as np
import cv2
from rot3u_demo4 import robot
from .targets import PoseMeter, mean_pose
from . import kinecal, safety

DIRECTIONS = {"all+": (1, 1, 1, 1, 1), "all-": (-1, -1, -1, -1, -1), "alt+": (1, -1, 1, -1, 1), "alt-": (-1, 1, -1, 1, -1)}


# Wait for the arm to stop wobbling before measuring (Tico, 2026-11-28: the structure often still sways after the
# servos stop). Still = over the last `window` frames, the camera position smoothed over 3 frames (to take out
# frame noise) has stayed within `mm`. timeout_s: measure anyway after this long. None: no wait.
STILL = dict(mm=0.4, window=12, timeout_s=5.0)
SCAN_GRIP_US = None          # gripper pulse while measuring (None: the robot file's hold pulse). The notebooks set the open
                             # pulse: the closed jaw tips cover the bottom of the picture with the tilted camera bracket


def wait_still(camera, meter: PoseMeter, mm=0.4, window=12, timeout_s=5.0, now=time.monotonic):
    """Read frames until the arm is still (see STILL) or timeout_s passes. Returns (seconds waited, spread in mm
    of the smoothed position over the last window)."""
    t0 = now()
    pos, spread = [], float("inf")
    while True:
        f, _, _ = camera.read()
        r = meter.measure(f)
        if r.ok:
            pos.append(np.linalg.inv(r.T_cam_board)[:3, 3])
            pos = pos[-(window + 2):]
            if len(pos) == window + 2:
                P = np.array(pos)
                S = (P[:-2] + P[1:-1] + P[2:]) / 3.0
                spread = float(np.linalg.norm(S.max(axis=0) - S.min(axis=0)))
                if spread < mm:
                    return now() - t0, spread
        if now() - t0 > timeout_s:
            return now() - t0, spread


def measure(camera, meter: PoseMeter, frames=10, max_tries=None):
    """Average pose over `frames` good frames, after the arm is still (STILL). Returns (T_cam_board mean, info
    dict) or (None, info). info["still_s"]: seconds waited for the wobble to die down."""
    still_s, still_mm = 0.0, None
    if STILL:
        still_s, still_mm = wait_still(camera, meter, **STILL)
    Ts, errs, ntag = [], [], []
    tries = 0
    max_tries = max_tries or 3 * frames
    while len(Ts) < frames and tries < max_tries:
        f, _, _ = camera.read()
        tries += 1
        r = meter.measure(f)
        if r.ok:
            Ts.append(r.T_cam_board); errs.append(r.reproj_px); ntag.append(r.n_tags)
    if len(Ts) < max(3, frames // 2):
        return None, {"frames": len(Ts), "tries": tries, "still_s": still_s}
    T = mean_pose(Ts)
    cams = np.array([np.linalg.inv(t)[:3, 3] for t in Ts])
    return T, {"frames": len(Ts), "tries": tries, "reproj_px": float(np.mean(errs)), "n_tags": int(np.median(ntag)),
               "noise_mm": float(np.sqrt(np.mean(np.sum((cams - cams.mean(axis=0)) ** 2, axis=1)))),
               "still_s": still_s, "still_mm": still_mm}


def _goto(link, target6, v, a, sleep):
    return robot.goto(link, target6, v=v, a=a, sleep=sleep)


def _with_grip(q_deg, grip_us=None):
    return robot.pose_us(q_deg, SCAN_GRIP_US if grip_us is None else grip_us)


@dataclass
class Visit:
    pose: str
    rep: int
    direction: str
    cmd_us: list
    pos_us: list
    T_cam_board: list
    frames: int
    reproj_px: float
    noise_mm: float
    t: float = 0.0
    extra: dict = field(default_factory=dict)


def collect_kinecal(link, camera, meter, poses, approach_us=40.0, settle_s=1.0, frames=10, v=300, a=1200,
                    sleep=time.sleep, say=print, final_v=100, final_a=400):
    """Visit each (name, q_deg) once (always arriving from below in pulse, so the play sits the same way)
    and measure. Returns the samples for kinecal.fit and the visits."""
    samples, visits = [], []
    for name, q in poses:
        target = _with_grip(q)
        pre = [min(robot.MAX_US[c], max(robot.MIN_US[c], u - approach_us)) if c < 5 else u for c, u in enumerate(target)]
        try:
            _goto(link, pre, v, a, sleep); _goto(link, target, final_v, final_a, sleep)
        except safety.Blocked as e:
            say(f"{name}: skipped, {e}"); continue
        sleep(settle_s)
        T, info = measure(camera, meter, frames)
        st = link.get_state()
        if T is None:
            say(f"{name}: board not seen ({info['frames']} good frames): skipped")
            continue
        samples.append((list(target[:5]), T))
        visits.append(Visit(name, 0, "all+", list(target), list(st.pos), T.tolist(), info["frames"], info["reproj_px"], info["noise_mm"],
                            extra={"still_s": info["still_s"]}))
        say(f"{name}: {info['n_tags']} tags, reproj {info['reproj_px']:.2f} px, frame noise {info['noise_mm']:.2f} mm, "
            f"still after {settle_s + info['still_s']:.1f} s")
    return samples, visits


def approach_points(q_deg, approach_us, directions=tuple(DIRECTIONS)):
    """The pre-poses repeatability() moves through for pose q (6 pulses each), one per direction."""
    target = _with_grip(q_deg)
    out = {}
    for dname in directions:
        sign = DIRECTIONS[dname]
        out[dname] = [min(robot.MAX_US[c] - 5, max(robot.MIN_US[c] + 5, u + sign[c] * approach_us)) if c < 5 else u
                      for c, u in enumerate(target)]
    return out


def repeat_poses(poses, n=4, approach_us=60.0, directions=tuple(DIRECTIONS), env=None, say=print):
    """n poses spread over `poses` whose pose and every approach point (one per direction) clear the arm's own
    parts and the table, so each pose gets every direction (2026-11-22: two of four poses lost their all+
    visits to the base keep-out)."""
    from . import safety
    env = env or safety.Envelope()
    ok = [(name, q) for name, q in poses
          if env.ok(q) and all(env.ok(safety.us_to_q(u)) for u in approach_points(q, approach_us, directions).values())]
    if len(ok) < len(poses):
        say(f"{len(poses) - len(ok)} of {len(poses)} poses left out: an approach point comes too near the base or the table")
    if not ok:
        return []
    idx = np.unique(np.linspace(0, len(ok) - 1, min(n, len(ok))).astype(int))
    return [ok[i] for i in idx]


def repeatability(link, camera, meter, poses, reps=3, directions=("all+", "all-", "alt+", "alt-"), approach_us=60.0,
                  settle_s=1.0, frames=10, v=300, a=1200, sleep=time.sleep, say=print, log_path=None, now=time.time,
                  final_v=100, final_a=400):
    """For rep in reps, for each direction, for each pose: move to pose + sign * approach_us per joint, then
    to the pose, wait settle_s, measure. The order goes pose by pose inside each direction, so every visit
    arrives from somewhere else. Returns the visits (and writes them as JSON lines to log_path)."""
    visits, waits = [], []
    f = open(log_path, "a") if log_path else None
    try:
        for rep in range(reps):
            for dname in directions:
                sign = DIRECTIONS[dname]
                for name, q in poses:
                    target = _with_grip(q)
                    pre = [min(robot.MAX_US[c] - 5, max(robot.MIN_US[c] + 5, u + sign[c] * approach_us)) if c < 5 else u
                           for c, u in enumerate(target)]
                    try:
                        _goto(link, pre, v, a, sleep); _goto(link, target, final_v, final_a, sleep)
                    except safety.Blocked as e:
                        say(f"rep {rep} {dname} {name}: skipped, {e}"); continue
                    sleep(settle_s)
                    T, info = measure(camera, meter, frames)
                    st = link.get_state()
                    if T is None:
                        say(f"rep {rep} {dname} {name}: board not seen"); continue
                    vis = Visit(name, rep, dname, list(target), list(st.pos), T.tolist(), info["frames"], info["reproj_px"],
                                info["noise_mm"], now(), extra={"still_s": info["still_s"]})
                    visits.append(vis); waits.append(info["still_s"])
                    if f:
                        f.write(json.dumps(asdict(vis)) + "\n"); f.flush()
                w = waits[-len(poses):]
                say(f"rep {rep + 1}/{reps}, from {dname}: {len(poses)} poses done"
                    + (f", still after {settle_s + max(w):.1f} s at most" if w else ""))
    finally:
        if f:
            f.close()
    return visits


def load_visits(path):
    with open(path) as f:
        return [Visit(**json.loads(l)) for l in f if l.strip()]


def _rot_deg(Ra, Rb):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(Ra.T @ Rb)[0])))


def summarize(visits, T_5_cam, cal: "kinecal.KineCal" = None):
    """Statistics per pose and overall. Distances in mm, at the grasp point, in board coordinates.

    repeat_rms   RMS distance of the visits from their mean (all directions together)
    repeat_95    95th percentile of that distance
    hysteresis   largest distance between the means of two arrival directions
    within_dir   RMS scatter inside one direction (what is left when the arrival is always the same)
    rot_rms      RMS rotation of the camera from its mean pose, deg
    error_mm     (with cal) distance of the mean from where the calibrated model says the grasp point is"""
    if not visits:
        raise ValueError("no visits to summarize (was the board seen at any pose?)")
    by = {}
    for v in visits:
        by.setdefault(v.pose, []).append(v)
    rows = []
    for pose, vs in by.items():
        P = np.array([kinecal.grasp_in_board(v.T_cam_board, T_5_cam) for v in vs])
        Rs = [np.linalg.inv(np.asarray(v.T_cam_board))[:3, :3] for v in vs]
        mu = P.mean(axis=0)
        d = np.linalg.norm(P - mu, axis=1)
        dirs = {}
        for v, p in zip(vs, P):
            dirs.setdefault(v.direction, []).append(p)
        means = {k: np.mean(x, axis=0) for k, x in dirs.items()}
        keys = list(means)
        hyst = max((np.linalg.norm(means[a] - means[b]) for i, a in enumerate(keys) for b in keys[i + 1:]), default=0.0)
        within = np.sqrt(np.mean([np.sum((p - means[v.direction]) ** 2) for v, p in zip(vs, P)]))
        Rm = Rs[0]
        row = {"pose": pose, "visits": len(vs), "repeat_rms": float(np.sqrt(np.mean(d ** 2))), "repeat_95": float(np.percentile(d, 95)),
               "repeat_max": float(d.max()), "hysteresis": float(hyst), "within_dir": float(within),
               "rot_rms": float(np.sqrt(np.mean([_rot_deg(Rm, R) ** 2 for R in Rs]))), "frame_noise": float(np.mean([v.noise_mm for v in vs])),
               "mean_xyz": mu.tolist()}
        if cal is not None:
            row["error_mm"] = float(np.linalg.norm(mu - kinecal.predicted_grasp_in_board(vs[0].cmd_us[:5], cal)))
        rows.append(row)
    keys = ["repeat_rms", "repeat_95", "repeat_max", "hysteresis", "within_dir", "rot_rms", "frame_noise"] + (["error_mm"] if cal else [])
    overall = {k: {"mean": float(np.mean([r[k] for r in rows])), "worst": float(np.max([r[k] for r in rows]))} for k in keys}
    overall["poses"] = len(rows); overall["visits"] = len(visits)
    return rows, overall


def joint_rotation_check(session, meter, q0, joints=(0, 1, 2, 3), step_deg=6.0, approach_deg=3.0, frames=10, say=print):
    """Each joint's angle against the camera, one joint at a time, with the board standing still in view.

    From pose q0, joint j goes to q0[j] - step and to q0[j] + step, each time arriving from below (from 
    approach_deg further down) so the dead band sits the same way at both ends. The camera's rotation between
    the two pictures is compared with the commanded 2 x step. A joint whose ratio is off 1.000 turns more or
    less than robot_config.h says; if every joint reads low by the same amount, the camera's tilt readings
    are the suspect (the base turns the camera about an axis across the line of sight, as the others do).
    Returns {joint name: ratio} and prints one line per joint."""
    from . import safety
    out = {}
    for j in joints:
        Ts = []
        for sgn in (-1, 1):
            q = list(q0); q[j] = q0[j] + sgn * step_deg
            pre = list(q); pre[j] = q[j] - approach_deg
            try:
                session.go(pre); session.go(q)
            except (safety.Blocked, ValueError) as e:            # ValueError: outside the joint's limits
                say(f"{robot.JOINT_NAMES[j]}: skipped, {e}"); Ts = []; break
            T, info = measure(session.cam, meter, frames)
            if T is None:
                say(f"{robot.JOINT_NAMES[j]}: board not seen at {q[j]:+.1f} deg"); Ts = []; break
            Ts.append(np.linalg.inv(T))
        session.go(q0)
        if len(Ts) == 2:
            R = Ts[1][:3, :3] @ Ts[0][:3, :3].T
            ang = float(np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0])))
            out[robot.JOINT_NAMES[j]] = ang / (2 * step_deg)
            say(f"{robot.JOINT_NAMES[j]:8s}: commanded {2 * step_deg:.1f} deg, camera turned {ang:.2f} deg: ratio {ang / (2 * step_deg):.3f}")
    return out


def deadband_fit(visits, cal):
    """Each joint's half dead band (backlash plus the servo's dead band) from the repeatability visits.

    Arriving from the + pulse side, a joint stops b_j us short on that side, and the grasp point moves by the
    arm's Jacobian times that. Fitted by least squares over every pose and direction, with the grasp point
    from the camera (cal.T_5_cam) in base-frame axes (cal.T_0_board). Returns a dict: half dead band per joint
    (base, shoulder, elbow, wrist) in us and in deg, and the 3D rms scatter of the visits about their pose
    means before and after taking the dead bands out (what is left is the rest: noise, settling, sag)."""
    from rot3u_demo4 import geometry

    def grasp(q):
        return geometry.frames(q)[5][:3, 3]
    R0b = np.asarray(cal.T_0_board, float)[:3, :3]
    A, y = [], []
    by = {}
    for v in visits:
        by.setdefault(v.pose, []).append(v)
    uspd = np.array(robot.USPD[:4], float)
    for vs in by.values():
        q = np.array(geometry.q_from_pulses(vs[0].cmd_us[:5]), float)
        J = np.column_stack([(grasp(q + np.eye(5)[j] * 0.01) - grasp(q)) / 0.01 for j in range(4)])   # mm per deg
        Jus = J / uspd                                                                                   # mm per us
        P = np.array([R0b @ kinecal.grasp_in_board(v.T_cam_board, cal.T_5_cam) for v in vs])
        sg = np.array([DIRECTIONS[v.direction][:4] for v in vs], float)
        sg = sg - sg.mean(0)
        for p, s in zip(P - P.mean(0), sg):
            A.append(Jus * s); y.append(p)
    A = np.vstack(A); y = np.concatenate(y)
    b = np.linalg.lstsq(A, y, rcond=None)[0]
    rms = lambda r: float(np.sqrt(np.mean(r ** 2) * 3))
    return {"half_deadband_us": [float(v) for v in b], "half_deadband_deg": [float(v) for v in b / np.abs(uspd)],
            "scatter_before_mm": rms(y), "scatter_after_mm": rms(y - A @ b), "joints": list(robot.JOINT_NAMES[:4])}


def deadband_text(d):
    j = ", ".join(f"{n} {u:.1f} us ({g:.2f} deg)" for n, u, g in zip(d["joints"], d["half_deadband_us"], d["half_deadband_deg"]))
    return (f"half dead band (backlash + servo dead band) per joint: {j}\n"
            f"scatter about each pose: {d['scatter_before_mm']:.2f} mm; with the dead bands taken out: {d['scatter_after_mm']:.2f} mm")


def table(rows, overall):
    """Plain-text table for the notebook."""
    hdr = f"{'pose':<20}{'n':>4}{'rms':>7}{'95%':>7}{'max':>7}{'hyst':>7}{'1-dir':>7}{'rot°':>7}" + ("  err" if "error_mm" in rows[0] else "")
    out = [hdr]
    for r in rows:
        out.append(f"{r['pose']:<20}{r['visits']:>4}{r['repeat_rms']:7.2f}{r['repeat_95']:7.2f}{r['repeat_max']:7.2f}{r['hysteresis']:7.2f}"
                   f"{r['within_dir']:7.2f}{r['rot_rms']:7.2f}" + (f"{r['error_mm']:7.2f}" if "error_mm" in r else ""))
    out.append("mm at the grasp point; rms/95%/max = scatter of all visits; hyst = gap between arrival directions; "
               "1-dir = scatter when always arriving the same way")
    o = overall
    out.append(f"overall ({o['poses']} poses, {o['visits']} visits): repeatability {o['repeat_rms']['mean']:.2f} mm rms "
               f"(worst pose {o['repeat_rms']['worst']:.2f}), 95% {o['repeat_95']['mean']:.2f} mm, hysteresis {o['hysteresis']['mean']:.2f} mm "
               f"(worst {o['hysteresis']['worst']:.2f}), same-direction {o['within_dir']['mean']:.2f} mm"
               + (f", error vs model {o['error_mm']['mean']:.2f} mm (worst {o['error_mm']['worst']:.2f})" if "error_mm" in o else ""))
    return "\n".join(out)


def find_board(session, meter, center_xy, mount=None, n_poses=40, say=print, pose_fn=None):
    """Look for the board from the pose aimed at center_xy; if it is not in view, look around (base turned,
    gripper tilted). From the first good picture, work out where the board lies and choose the measurement
    poses for that place. Returns (poses, (x, y, yaw_deg), PoseResult, frame); the pose used is stored as
    session.poses["board"]. pose_fn: makes the measurement poses instead of ik.board_view_poses (called with
    no arguments; the play mat's are where the game will work, and do not depend on where the board was found)."""
    from . import ik
    poses = pose_fn() if pose_fn else ik.board_view_poses(center_xy, n=n_poses, mount=mount)
    first = ik.center_view_pose(center_xy, mount)         # camera square over the rough center, whole board in view
    tries = [first] if first else ([poses[len(poses) // 2]] if poses else [])
    for dx in (0, -60, 60, -120):
        for dy in (0, -80, 80, -160, 160):
            p = ik.board_view_poses((center_xy[0] + dx, center_xy[1] + dy), n=3, mount=mount)
            tries += p[1:2]
    res = frame = None
    for name, q in tries:
        try:
            session.go(q, grip_us=SCAN_GRIP_US)
        except safety.Blocked as e:
            say(f"  {name}: skipped, {e}"); continue
        frame = session.frame()
        res = meter.measure(frame)
        n_other = len([i for i in res.ids if i in set(res.foreign)])
        say(f"  looked from {name}: {res.n_tags} tags" + (f" ({n_other} not on this target)" if n_other else ""))
        if res.ok:
            session.poses["board"] = q
            break
        if n_other >= 8 and n_other == res.n_tags:     # plenty of tags, none of them this target's: wrong target set
            say("STOPPED: " + meter.foreign_text(res) + ". The target in use is not the one on the table: check TARGET "
                "in 0.1 (\"grid\" or \"playmat\") and run 0.2 again after changing it")
            return [], None, res, frame
    if res is None or not res.ok:
        return [], None, res, frame
    bx, by, yaw = kinecal.locate_board(robot.pose_us(q)[:5], res.T_cam_board, meter.spec.center_mm(), mount)
    if pose_fn is None and np.hypot(bx - center_xy[0], by - center_xy[1]) > 30:
        poses = ik.board_view_poses((bx, by), n=n_poses, mount=mount)
    r = float(np.hypot(bx, by))
    if pose_fn is None and len(poses) < min(20, n_poses):
        say(f"WARNING: the board's center is {r:.0f} mm from the waist axis; only {len(poses)} poses see it without "
            "coming near the base, the shoulder or the table. Move the board out so its center is 250-300 mm from "
            "the waist axis (its near edge about 150 mm out), then run this section again")
    return poses, (bx, by, yaw), res, frame
