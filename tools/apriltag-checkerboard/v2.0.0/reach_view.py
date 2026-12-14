"""Build preview/reach_view.html: the play mat where the game puts it, the arm, and where on the mat a piece can be
picked (the same test as reach_check.py), in a 3D view.

    python reach_view.py [--config <robot_config.h>] [--step 5]

For every point of a grid over the mat: can the gripper grip a piece there (grasp point 9 mm above the board, jaws
clear of it) at some pitch that also reaches 55 mm straight above (the approach), with every joint 2 deg inside its
range and clear of the arm's own parts (armprec.safety)? "Robust": the same also 8 mm off in each direction (the
arm model is 6-8 mm off). The arm is drawn as its collision boxes at the pick or approach pose of a chosen square
or slot, with the camera's field of view for the straight (0 deg) or tilted (20 deg) bracket.

Version 2.0.1. Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import reach_check as rc                          # noqa: E402
from rot3u_demo4 import geometry, robot           # noqa: E402
from armprec import follow, playmat               # noqa: E402


def mat_png(spec, ppm=3.0):
    """The mat's printed face (dark squares, tags, slot circles) as a PNG data URI, in the target frame."""
    import cv2
    img = spec.render(ppm)
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for s in spec.layout["slots"]:
        c = (spec.to_target([s["center"]])[0, :2] * ppm).astype(int)
        cv2.circle(img, tuple(int(v) for v in c), int(12.5 * ppm), (90, 90, 90) if s["usable"] else (60, 60, 200), 2, cv2.LINE_AA)
        if not s["usable"]:
            d = int(9 * ppm)
            cv2.line(img, (c[0] - d, c[1] - d), (c[0] + d, c[1] + d), (60, 60, 200), 2)
            cv2.line(img, (c[0] - d, c[1] + d), (c[0] + d, c[1] - d), (60, 60, 200), 2)
    ok, buf = cv2.imencode(".png", img)
    return "data:image/png;base64," + base64.b64encode(buf.tobytes()).decode()


def frustum(arm, q, beta, z_board, depth=450.0):
    """The camera's field of view as the lens center and the four picture corners' rays, cut at the board's face
    (or at depth mm along the view where a ray misses it). Straight lines: the lens's barrel distortion is left out."""
    arm.beta = beta
    Tc = arm.T0c(q)
    f = arm.a["camera_f_px"]; w, h = arm.a["camera_size"]
    o = Tc[:3, 3]
    pts = [o]
    for u, v in ((0, 0), (w, 0), (w, h), (0, h)):
        d = Tc[:3, :3] @ np.array([(u - w / 2) / f, (v - h / 2) / f, 1.0])
        t = (z_board - o[2]) / d[2] if d[2] < -1e-6 else np.inf
        pts.append(o + d * min(t, depth / np.linalg.norm(d)))
    arm.beta = 0.0
    return np.round(np.array(pts), 1).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(rc.REPO / "configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"))
    ap.add_argument("--step", type=float, default=5.0)
    ap.add_argument("--output", default=str(HERE / "preview" / "reach_view.html"))
    args = ap.parse_args()
    arm = rc.Arm(args.config, rc.A)
    spec = playmat.PlayMatSpec(str(HERE / "checkers_board_v2.json"))
    a = arm.a
    z = a["board_z"]
    d = spec.board_center_in_base()[0]
    X0, Y0, X1, Y1 = spec.layout["bbox_X0_Y0_X1_Y1"]

    # ---- reach grid over the mat (base frame)
    st = args.step
    xs = np.arange(X0 + d + st / 2, X1 + d, st); ys = np.arange(Y0 + st / 2, Y1, st)
    grid = np.zeros((len(ys), len(xs)), np.int8)              # 0 no, 1 reachable, 2 robust
    pitch = np.zeros((len(ys), len(xs)), np.int16)
    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            p = arm.pick(x, y)
            if p:
                grid[i, j] = 1; pitch[i, j] = p[0][0]
    d8 = a["robust_mm"]
    for i in range(len(ys)):
        for j in range(len(xs)):
            if grid[i, j]:
                if all(arm.pick(xs[j] + dx, ys[i] + dy) for dx, dy in ((d8, 0), (-d8, 0), (0, d8), (0, -d8))):
                    grid[i, j] = 2

    # ---- picks: dark squares and slots
    picks = []
    for number, XY in spec.dark_squares():
        picks.append((f"square {number}", XY))
    for s in spec.layout["slots"]:
        picks.append((f"slot {s['name']}" + ("" if s["usable"] else " (crossed out)"), np.array(s["center"], float)))
    P = []
    for name, XY in picks:
        x, y = XY[0] + d, XY[1]
        p = arm.pick(x, y)
        e = {"name": name, "xy": [round(float(x), 1), round(float(y), 1)], "reach": bool(p)}
        if p:
            ph, q, qa = p[0]
            e.update(pitch=ph, q=[round(float(v), 1) for v in q], qa=[round(float(v), 1) for v in qa])
            for key, qq in (("pick", q), ("approach", qa)):
                e[key] = {"boxes": [np.round(c, 1).tolist() for c, k, part in rc.link_boxes(qq)],
                          "links": [int(k) for c, k, part in rc.link_boxes(qq)],
                          "joints": [np.round(T[:3, 3], 1).tolist() for T in geometry.frames(qq)],
                          "cam0": frustum(arm, qq, 0.0, z), "cam20": frustum(arm, qq, 20.0, z)}
        P.append(e)

    n_dark = sum(1 for n, _ in picks if n.startswith("square"))
    data = {
        "mat": {"png": mat_png(spec), "x0": X0 + d, "x1": X1 + d, "y0": Y0, "y1": Y1, "z": z,
                "board": [d - 100, d + 100, -100, 100], "near_edge": spec.near_edge, "center": d},
        "grid": {"x0": float(xs[0] - st / 2), "y0": float(ys[0] - st / 2), "step": st, "nx": len(xs), "ny": len(ys),
                 "cells": grid.ravel().tolist(), "pitch": pitch.ravel().tolist()},
        "picks": P,
        "facts": {"robot": robot.ROBOT_NAME, "config": Path(args.config).name, "near_edge": spec.near_edge,
                  "dark_reach": sum(1 for e in P[:n_dark] if e["reach"]), "n_dark": n_dark,
                  "slot_reach": sum(1 for e in P[n_dark:] if e["reach"]), "n_slots": len(P) - n_dark,
                  "grasp_above": a["grip_above_board"], "approach": a["approach_mm"], "robust": d8},
    }
    html = (HERE / "reach_view_template.html").read_text().replace("__DATA__", json.dumps(data, separators=(",", ":")))
    Path(args.output).write_text(html)
    print(f"{args.output}: {len(html) // 1024} KB; dark squares reachable {data['facts']['dark_reach']}/{n_dark}, "
          f"slots {data['facts']['slot_reach']}/{len(P) - n_dark}; grid {len(xs)} x {len(ys)}, "
          f"{int((grid > 0).sum())} reachable, {int((grid == 2).sum())} robust")


if __name__ == "__main__":
    main()
