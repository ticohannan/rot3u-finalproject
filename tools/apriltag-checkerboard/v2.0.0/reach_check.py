"""Where the checkers play mat can go in front of a ROT3U arm, and what the gripper camera sees there.

Uses the arm model, joint ranges and collision boxes of studies/arm-precision (armprec 0.6) with a
robot_config.h, and the layout JSON written by checkers_board.py. Writes results/reach_check.json and
figures (top view of the reach, 3D views of picks at the near and far end, simulated camera pictures).

    python reach_check.py                                   # Sir Pinch-a-lot Rev B, defaults below
    python reach_check.py --config ../../../configs/<arm>/robot_config.h --board-z 9.35

Version 2.0.0. Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import argparse, json, math, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "studies" / "arm-precision"))
from rot3u_demo4 import robot, geometry          # noqa: E402
from armprec import ik, safety                   # noqa: E402

# ----------------------------------------------------------------- assumptions (all mm, deg)
A = {
    "board_z": 9.35,          # printed face above the table: 9.25 mm plexiglass + paper
    "grip_above_board": 9.0,  # grasp point (DH o5, 4 mm behind the jaw tips) above the board, in the 12 mm grip band
    "approach_mm": 55.0,      # the same gripper pitch must also reach this far straight above the grasp
                              # (clears a king stack, 34.6 mm, with room for the open jaws)
    "jaw_tip_z5": 4.0,        # jaw tips ahead of o5 along the gripper (ARM_TIP 174 - grasp 170)
    "jaw_x5_low": -6.5,       # jaw plates reach this far to -x5 (CAD fingers -5.5, plus pads)
    "jaw_clear": 1.0,         # lowest jaw point at least this far above the board
    "joint_margin": 2.0,      # stay this far inside every joint range
    "robust_mm": 8.0,         # "robust": the pick also works 8 mm off in each direction (model error 6-8 mm)
    "phis": list(range(-90, -24, 5)),
    "camera_pos5": [34.1, -0.8, -52.0],   # ELP on elp_camera_bracket, measured 2026-11-28
    "camera_f_px": 460.0, "camera_size": [640, 480],   # 448-473 px measured (observations.md)
    "camera_dist": [-0.364, 0.110, 0.0, 0.0, 0.0],
    "min_tag_px": 18.0,       # a tag counts as readable when its shortest side is at least this many pixels
    "look_mm": 110.0,         # look pose: optical axis on the square's center from this far
}


class Arm:
    def __init__(self, config, a):
        robot.load_config(str(config))
        self.a = a
        self.env = safety.Envelope()
        self.beta = 0.0

    # ---- picks
    def jaw_low(self, q):
        T = geometry.frames(q)[5]
        a = self.a
        return min((T @ np.array([x, y, a["jaw_tip_z5"], 1.0]))[2] for x in (a["jaw_x5_low"], 1.5) for y in (-20, 20))

    def pick(self, x, y, margin=None):
        """Feasible gripper pitches (deg) for a pick at base (x, y), steepest first; with the joint angles."""
        a = self.a
        margin = a["joint_margin"] if margin is None else margin
        zg = a["board_z"] + a["grip_above_board"]
        out = []
        for p in a["phis"]:
            q = ik.solve(x, y, zg, p, margin_deg=margin)
            if q is None or not self.env.ok(q) or self.jaw_low(q) < a["board_z"] + a["jaw_clear"]:
                continue
            qa = ik.solve(x, y, zg + a["approach_mm"], p, margin_deg=margin)
            if qa is None or not self.env.ok(qa):
                continue
            out.append((p, q, qa))
        return out

    def robust(self, x, y):
        d = self.a["robust_mm"]
        return all(self.pick(x + dx, y + dy) for dx, dy in ((0, 0), (d, 0), (-d, 0), (0, d), (0, -d)))

    # ---- camera
    def T0c(self, q):
        T = geometry.frames(q)[5]
        R5 = T[:3, :3]
        b = math.radians(self.beta)
        fwd = math.cos(b) * R5[:, 2] - math.sin(b) * R5[:, 0]
        down = -(math.cos(b) * R5[:, 0] + math.sin(b) * R5[:, 2])
        Tc = np.eye(4)
        Tc[:3, :3] = np.column_stack([R5[:, 1], down, fwd])
        Tc[:3, 3] = R5 @ np.array(self.a["camera_pos5"]) + T[:3, 3]
        return Tc

    def K(self):
        f = self.a["camera_f_px"]; w, h = self.a["camera_size"]
        return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])

    def project(self, q, P):
        import cv2
        Tc = self.T0c(q)
        Pc = (np.linalg.inv(Tc) @ np.c_[P, np.ones(len(P))].T)[:3].T
        if (Pc[:, 2] <= 5).any():
            return None
        rn = np.hypot(Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2])
        if (rn > 1.25).any():                       # beyond where the lens model holds
            return None
        uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), self.K(), np.array(self.a["camera_dist"]))
        uv = uv.reshape(-1, 2)
        w, h = self.a["camera_size"]
        if (uv[:, 0] < 4).any() or (uv[:, 0] > w - 4).any() or (uv[:, 1] < 4).any() or (uv[:, 1] > h - 4).any():
            return None
        return uv

    def tag_px(self, q, corners_base):
        uv = self.project(q, corners_base)
        if uv is None:
            return 0.0
        return min(float(np.linalg.norm(uv[i] - uv[(i + 1) % 4])) for i in range(4))

    def look_pose(self, target, D):
        """Steepest pose whose optical axis passes through target (base frame) at distance D."""
        tx, ty, tz = target
        for phi in self.a["phis"]:
            yaw = math.atan2(ty, tx)
            for _ in range(4):
                f, b = math.radians(phi), math.radians(self.beta)
                z5 = np.array([math.cos(f) * math.cos(yaw), math.cos(f) * math.sin(yaw), math.sin(f)])
                x5 = np.array([-math.sin(f) * math.cos(yaw), -math.sin(f) * math.sin(yaw), math.cos(f)])
                R5 = np.column_stack([x5, np.cross(z5, x5), z5])
                cam = np.array(target) - D * (math.cos(b) * z5 - math.sin(b) * x5)
                o5 = cam - R5 @ np.array(self.a["camera_pos5"])
                yaw = math.atan2(o5[1], o5[0])
            q = ik.solve(*o5, phi, margin_deg=self.a["joint_margin"])
            if q is not None and self.env.ok(q):
                return phi, q
        return None


def to_base(XY, d, z):
    return np.array([XY[0] + d, XY[1], z])


def tag_corners_base(t, d, z):
    return np.array([[c[0] + d, c[1], z] for c in t["corners"]])


def analyse(layout, arm: Arm, near_edge):
    a = arm.a
    half = 4 * layout["settings"]["square_mm"]
    d = near_edge + half
    z = a["board_z"]
    res = {"assumptions": a, "near_edge_from_base_mm": near_edge}
    # 1. window for the near edge
    dark = [s for s in layout["squares"] if s["dark"]]
    win = {}
    for e in range(100, 156, 2):
        dd = e + half
        win[e] = {"reach": all(arm.pick(s["center"][0] + dd, s["center"][1]) for s in dark)}
    ok = [e for e, v in win.items() if v["reach"]]
    rob = [e for e in range(min(ok), max(ok) + 1, 2) if all(arm.robust(s["center"][0] + e + half, s["center"][1]) for s in dark)] if ok else []
    res["near_edge_window_mm"] = [min(ok), max(ok)] if ok else None
    res["near_edge_window_robust_mm"] = [min(rob), max(rob)] if rob else None
    # 2. per square and slot at the chosen place
    sq = []
    for s in dark:
        p = arm.pick(s["center"][0] + d, s["center"][1])
        sq.append({"number": s["number"], "row": s["row"], "col": s["col"],
                   "base_xy": [s["center"][0] + d, s["center"][1]],
                   "pitches": [x[0] for x in p], "steepest": p[0][0] if p else None})
    res["squares"] = sq
    sl = []
    for s in layout["slots"]:
        p = arm.pick(s["center"][0] + d, s["center"][1])
        sl.append({"name": s["name"], "base_xy": [s["center"][0] + d, s["center"][1]],
                   "printed_usable": s["usable"], "steepest": p[0][0] if p else None})
    res["slots"] = sl
    # 3. camera: tags readable at the approach pose and from a look pose, for camera tilts
    small = [t for t in layout["tags"] if t["kind"] == "small"]
    cams = {}
    for beta in (0.0, 10.0, 20.0, 25.0):
        arm.beta = beta
        rows = []
        for s in dark:
            x, y = s["center"][0] + d, s["center"][1]
            p = arm.pick(x, y)
            qa = p[0][2]
            uv = arm.project(qa, np.array([[x, y, z + 10]]))
            n_app = sum(arm.tag_px(qa, tag_corners_base(t, d, z)) >= a["min_tag_px"] for t in small)
            lp = arm.look_pose((x, y, z + 10), a["look_mm"])
            n_look = sum(arm.tag_px(lp[1], tag_corners_base(t, d, z)) >= a["min_tag_px"] for t in small) if lp else None
            rows.append({"number": s["number"], "target_in_view_at_approach": uv is not None,
                         "tags_at_approach": int(n_app), "look_pose": lp is not None, "tags_at_look": n_look})
        cams[str(beta)] = {
            "target_in_view_at_approach": sum(r["target_in_view_at_approach"] for r in rows),
            "min_tags_at_approach": min(r["tags_at_approach"] for r in rows),
            "look_pose_found": sum(r["look_pose"] for r in rows),
            "min_tags_at_look": min((r["tags_at_look"] for r in rows if r["tags_at_look"] is not None), default=None),
            "per_square": rows}
    arm.beta = 0.0
    res["camera_tilt"] = cams
    # 4. overview: which corner tags one pose can read at once
    big = [t for t in layout["tags"] if t["kind"] == "big"]
    combos = {}
    for beta in (0.0, 20.0):
        arm.beta = beta
        seen_sets = {}
        for yawd in range(-70, 71, 10):
            yw = math.radians(yawd)
            for rr in range(40, 300, 20):
                for zz in range(60, 330, 20):
                    for phi in range(-90, -4, 10):
                        q = ik.solve(rr * math.cos(yw), rr * math.sin(yw), zz, phi)
                        if q is None or not arm.env.ok(q):
                            continue
                        seen = tuple(sorted(t["id"] for t in big if arm.tag_px(q, tag_corners_base(t, d, z)) >= 25))
                        if seen:
                            seen_sets[str(seen)] = seen_sets.get(str(seen), 0) + 1
        combos[str(beta)] = seen_sets
    arm.beta = 0.0
    res["corner_tags_seen_together"] = combos
    return res


# ----------------------------------------------------------------- figures
def link_boxes(q):
    """(8 corners in the base frame, link) for every CAD box of links 1-5 at q, plus the base cylinder."""
    env = json.loads((REPO / "studies/arm-precision/armprec/data/rot3u_envelope.json").read_text())
    T = geometry.frames(q)
    out = []
    for k, boxes in env["links"].items():
        Tk = T[int(k)]
        for b in boxes:
            lo, hi = np.array(b["lo"]), np.array(b["hi"])
            c = np.array([[x, y, zz] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for zz in (lo[2], hi[2])])
            out.append(((Tk[:3, :3] @ c.T).T + Tk[:3, 3], int(k), b["part"]))
    return out


def piece_mesh(cx, cy, z0, n=28):
    """S40 outline: 25 mm x 12 mm band, 2 mm shoulder, cone to a 4 mm tip at 22.1 mm."""
    prof = [(0, 0), (12.5, 0), (12.5, 12), (10.5, 12), (2.0, 22.13), (0, 22.13)]
    th = np.linspace(0, 2 * np.pi, n)
    return [(np.array([[cx + r0 * np.cos(t), cy + r0 * np.sin(t), z0 + h0] for t in th]),
             np.array([[cx + r1 * np.cos(t), cy + r1 * np.sin(t), z0 + h1] for t in th]))
            for (r0, h0), (r1, h1) in zip(prof[:-1], prof[1:])]


def figures(layout, arm: Arm, res, outdir: Path, board_png: Path | None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    a = arm.a
    S = layout["settings"]["square_mm"]
    half = 4 * S
    d = res["near_edge_from_base_mm"] + half
    z = a["board_z"]
    outdir.mkdir(parents=True, exist_ok=True)

    # top view: steepest pitch over the table, with the mat
    xs, ys = np.arange(40, 401, 5), np.arange(-220, 221, 5)
    M = np.full((len(ys), len(xs)), np.nan)
    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            p = arm.pick(x, y)
            if p:
                M[i, j] = p[0][0]
    fig, ax = plt.subplots(figsize=(7.2, 7.6))
    im = ax.imshow(M, origin="lower", extent=[xs[0] - 2.5, xs[-1] + 2.5, ys[0] - 2.5, ys[-1] + 2.5],
                   cmap="viridis_r", vmin=-90, vmax=-25, alpha=0.85)
    for s in layout["squares"]:
        X, Y = s["center"]
        ax.add_patch(plt.Rectangle((X + d - S / 2, Y - S / 2), S, S, fill=s["dark"], fc="0.15", ec="0.4", lw=0.4, alpha=0.55))
    for s in layout["slots"]:
        X, Y = s["center"]
        ax.add_patch(plt.Circle((X + d, Y), 12.5, fill=False, ec="w" if s["usable"] else "r", lw=0.8, ls="--"))
    for t in layout["tags"]:
        if t["kind"] == "big":
            X, Y = t["center"]; h = t["side_mm"] / 2
            ax.add_patch(plt.Rectangle((X + d - h, Y - h), 2 * h, 2 * h, fc="k", ec="k"))
    ax.add_patch(plt.Circle((0, 0), 72, fc="0.6", ec="0.3"))
    ax.text(0, 0, "base\naxis", ha="center", va="center", fontsize=8)
    for r in (130, 330):
        th = np.linspace(-1.2, 1.2, 100)
        ax.plot(r * np.cos(th), r * np.sin(th), "w:", lw=0.8)
    ax.set_xlabel("base x (mm), toward the human"); ax.set_ylabel("base y (mm), left seen from the robot")
    ax.set_aspect("equal"); ax.set_xlim(-80, 420); ax.set_ylim(-230, 230)
    cb = fig.colorbar(im, ax=ax, shrink=0.7); cb.set_label("steepest usable gripper pitch (deg, -90 = straight down)")
    ax.set_title(f"Pick reach at grasp height {a['grip_above_board']:g} mm, board near edge {res['near_edge_from_base_mm']:g} mm",
                 fontsize=9)
    fig.tight_layout(); fig.savefig(outdir / "reach_top.png", dpi=130); plt.close(fig)

    # 3D views of the near and far picks
    def pose_view(number, fname, title):
        s = next(x for x in res["squares"] if x["number"] == number)
        x, y = s["base_xy"]
        p, q, qa = arm.pick(x, y)[0]
        fig = plt.figure(figsize=(7.5, 6.2))
        ax = fig.add_subplot(111, projection="3d")
        polys, cols = [], []
        for sqr in layout["squares"]:
            X, Y = sqr["center"]
            c = [(X + d - S / 2, Y - S / 2, z), (X + d + S / 2, Y - S / 2, z), (X + d + S / 2, Y + S / 2, z), (X + d - S / 2, Y + S / 2, z)]
            polys.append(c); cols.append("0.15" if sqr["dark"] else "0.97")
        for sl in layout["slots"]:
            X, Y = sl["center"]
            c = [(X + d - S / 2, Y - S / 2, z), (X + d + S / 2, Y - S / 2, z), (X + d + S / 2, Y + S / 2, z), (X + d - S / 2, Y + S / 2, z)]
            polys.append(c); cols.append("0.88")
        for t in layout["tags"]:
            if t["kind"] == "big":
                polys.append([(c0 + d, c1, z + 0.1) for c0, c1 in t["corners"]]); cols.append("k")
        ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="0.5", linewidths=0.2))
        faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
        lc = {0: "0.55", 1: "#4c78a8", 2: "#4c78a8", 3: "#f58518", 4: "#f58518", 5: "#54a24b"}
        for corners, k, part in link_boxes(q):
            ax.add_collection3d(Poly3DCollection([[corners[i] for i in f] for f in faces],
                                                 facecolors=lc[k], edgecolors="k", linewidths=0.15, alpha=0.55))
        th = np.linspace(0, 2 * np.pi, 30)
        for zz in (0, 100):
            ax.plot(72 * np.cos(th), 72 * np.sin(th), zz, color="0.4", lw=0.6)
        for lo, hi in piece_mesh(x, y, z):
            for i in range(len(lo) - 1):
                ax.add_collection3d(Poly3DCollection([[lo[i], lo[i + 1], hi[i + 1], hi[i]]], facecolors="#d62728",
                                                     edgecolors="none", alpha=0.9))
        T = geometry.frames(q)
        pts = np.array([Ti[:3, 3] for Ti in T])
        ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "k-o", ms=3, lw=1.5)
        Tc = arm.T0c(q)
        ax.scatter(*Tc[:3, 3], color="m", s=20)
        ax.quiver(*Tc[:3, 3], *(Tc[:3, 2] * 60), color="m", lw=1)
        o5 = T[5][:3, 3]
        r = math.hypot(o5[0], o5[1])
        ax.text2D(0.02, 0.97, title, transform=ax.transAxes, fontsize=10, weight="bold")
        ax.text2D(0.02, 0.91,
                  f"square {number} (row {s['row']}, col {s['col']}): grasp point x {o5[0]:.0f}, y {o5[1]:.0f}, z {o5[2]:.0f} mm\n"
                  f"{r:.0f} mm from the base axis, gripper pitch {p} deg\n"
                  f"joints: base {q[0]:.0f}, shoulder {q[1]:.0f}, elbow {q[2]:.0f}, wrist {q[3]:.0f} deg",
                  transform=ax.transAxes, fontsize=8, va="top")
        ax.set_xlim(-60, 420); ax.set_ylim(-240, 240); ax.set_zlim(0, 300)
        ax.set_box_aspect((480, 480, 300))
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
        ax.view_init(elev=24, azim=-128)
        fig.tight_layout(); fig.savefig(outdir / fname, dpi=130); plt.close(fig)
        return {"number": number, "pitch": p, "q": [float(v) for v in q], "grasp": [float(v) for v in o5],
                "radius": r, "approach_q": [float(v) for v in qa]}

    near = min(res["squares"], key=lambda s: math.hypot(*s["base_xy"]))
    far = max(res["squares"], key=lambda s: math.hypot(*s["base_xy"]))
    res["showcase"] = {"near": pose_view(near["number"], "pick_near_3d.png", "Near pick"),
                       "far": pose_view(far["number"], "pick_far_3d.png", "Far pick")}

    # simulated camera pictures at the approach pose (camera as mounted, and tilted 20 deg)
    if board_png is not None:
        import cv2
        img = cv2.imread(str(board_png))
        X0, Y0, X1, Y1 = layout["bbox_X0_Y0_X1_Y1"]
        Hp, Wp = img.shape[:2]
        w, h = a["camera_size"]
        K = arm.K()
        dist = np.array(a["camera_dist"])
        mapx, mapy = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        und = cv2.undistortPoints(np.stack([mapx.ravel(), mapy.ravel()], 1).reshape(-1, 1, 2), K, dist).reshape(-1, 2)
        panels = []
        for key in ("near", "far"):
            sc = res["showcase"][key]
            for beta in (0.0, 20.0):
                arm.beta = beta
                Tc = arm.T0c(sc["approach_q"])
                rays = (Tc[:3, :3] @ np.c_[und, np.ones(len(und))].T).T
                o = Tc[:3, 3]
                t = (z - o[2]) / np.where(rays[:, 2] < -1e-6, rays[:, 2], np.nan)
                P = o + t[:, None] * rays
                X = P[:, 0] - d; Y = P[:, 1]
                px = ((-Y) - (-Y1)) / (Y1 - Y0) * Wp
                py = (X1 - X) / (X1 - X0) * Hp
                pic = cv2.remap(img, px.reshape(h, w).astype(np.float32), py.reshape(h, w).astype(np.float32),
                                cv2.INTER_LINEAR, borderValue=(205, 195, 175))
                tgt = arm.project(sc["approach_q"], np.array([[sc["grasp"][0], sc["grasp"][1], z + 10]]))
                if tgt is not None:
                    cv2.circle(pic, tuple(int(v) for v in tgt[0]), 14, (40, 40, 230), 2)
                cv2.putText(pic, f"{key} pick, approach, camera tilt {beta:g} deg", (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (20, 20, 220), 2)
                panels.append(pic)
        arm.beta = 0.0
        grid = np.vstack([np.hstack(panels[0:2]), np.hstack(panels[2:4])])
        cv2.imwrite(str(outdir / "camera_views.png"), grid)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(REPO / "configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"))
    ap.add_argument("--layout", default=str(HERE / "checkers_board_v2.json"))
    ap.add_argument("--board-png", default=None, help="picture of the assembled mat (for simulated camera views)")
    ap.add_argument("--near-edge", type=float, default=None, help="board near edge from the base axis (mm)")
    ap.add_argument("--board-z", type=float, default=None)
    ap.add_argument("--out", default=str(HERE / "results"))
    ap.add_argument("--no-figures", action="store_true")
    args = ap.parse_args()
    a = dict(A)
    if args.board_z is not None:
        a["board_z"] = args.board_z
    layout = json.loads(Path(args.layout).read_text())
    near = args.near_edge if args.near_edge is not None else layout["settings"]["near_edge_from_base_mm"]
    arm = Arm(args.config, a)
    res = analyse(layout, arm, near)
    out = Path(args.out)
    if not args.no_figures:
        figures(layout, arm, res, out, Path(args.board_png) if args.board_png else None)
    out.mkdir(parents=True, exist_ok=True)
    (out / "reach_check.json").write_text(json.dumps(res, indent=1))
    c = res["camera_tilt"]
    print(f"near edge window: {res['near_edge_window_mm']} mm (joint margin {a['joint_margin']} deg); "
          f"robust to {a['robust_mm']} mm: {res['near_edge_window_robust_mm']} mm")
    print("storage slots out of reach:", [s["name"] for s in res["slots"] if s["steepest"] is None])
    for b, v in c.items():
        print(f"camera tilt {b} deg: target in view at approach {v['target_in_view_at_approach']}/32, "
              f"min tags at approach {v['min_tags_at_approach']}, look pose {v['look_pose_found']}/32, "
              f"min tags at look {v['min_tags_at_look']}")
    print("corner tags one pose reads together:", res["corner_tags_seen_together"])


if __name__ == "__main__":
    main()
