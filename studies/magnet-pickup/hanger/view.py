"""Build view/index.html: a 3D view of Sir Pinch-a-lot with the magnet hanger over the play mat, at the pick pose of
any square or storage slot (magnet resting on the piece, or hanging 30 mm above it), with what the gripper camera
sees at that pose drawn beside it.

    python view.py [--layout <play mat JSON>]

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path

import cv2
import numpy as np

import hanger as h
import parts
import t40
from armprec.playmat import PlayMatSpec
from rot3u_demo4 import geometry

NEW_LAYOUT = h.REPO / "tools" / "apriltag-checkerboard" / "v2.1.0" / "checkers_board_v2_1.json"
R4 = lambda M: [round(float(v), 3) for v in np.asarray(M).T.ravel()]      # column-major for three.js Matrix4.fromArray


def mesh_json(m):
    v, f = parts.mesh(m)
    return {"v": np.round(v, 2).ravel().tolist(), "f": f.ravel().tolist()}


def mat_png(spec, ppm=4.0):
    img = spec.render(ppm)
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for s in spec.layout["slots"]:
        c = (spec.to_target([s["center"]])[0, :2] * ppm).astype(int)
        cv2.circle(img, tuple(int(v) for v in c), int(12.5 * ppm), (150, 150, 150), 2, cv2.LINE_AA)
        cv2.putText(img, s["name"], (int(c[0]) - 10, int(c[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".png", img)
    return "data:image/png;base64," + base64.b64encode(buf.tobytes()).decode()


def link_boxes(ds: h.Design):
    env = json.loads((h.REPO / "studies/arm-precision/armprec/data/rot3u_envelope.json").read_text())
    out = []
    for k, boxes in env["links"].items():
        for b in boxes:
            if int(k) == 5 and b["part"].startswith("finger#"):
                continue                           # the CAD's fingers stand at another opening: drawn from the jaw model
            out.append({"link": int(k), "lo": b["lo"], "hi": b["hi"], "part": b["part"]})
    for e in env["extra"]:
        if "camera" in e["part"]:
            out.append({"link": 5, "lo": e["lo"], "hi": e["hi"], "part": "camera and bracket"})
    for (x0, y0, z0), (x1, y1, z1) in ds.jaw.finger_boxes_5(ds.jaw_us):
        out.append({"link": 5, "lo": [min(x0, x1), min(y0, y1), min(z0, z1)], "hi": [max(x0, x1), max(y0, y1), max(z0, z1)],
                    "part": "finger"})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", default=str(NEW_LAYOUT))
    ap.add_argument("--output", default=str(h.HERE / "view" / "index.html"))
    ap.add_argument("--ahead", type=float, default=None, help="axle ahead of the jaw tip, mm (default: as built)")
    ap.add_argument("--up", type=float, default=None, help="axle above the bottom of the finger plates, mm (a boom)")
    ap.add_argument("--hang", type=float, default=None)
    ap.add_argument("--title", default="Magnet hanger 0.3.0 with the cone cup, as built")
    args = ap.parse_args()
    kw = {}
    if args.ahead is not None: kw["ahead"] = args.ahead
    if args.up is not None: kw["below"] = -args.up
    if args.hang is not None: kw["hang"] = args.hang
    ds = h.Design(**kw)
    rig = h.Rig(layout=args.layout)
    spec = PlayMatSpec(args.layout, use=("big", "small", "margin"), near_edge_mm=h.NEAR_EDGE)
    X0, Y0, X1, Y1 = spec.layout["bbox_X0_Y0_X1_Y1"]
    top = h.BOARD_Z + h.PIECE_H
    poses = []
    targets = [(n, xy, True) for n, xy in rig.squares()] + [(n, xy, u) for n, xy, u in rig.slots()]
    for name, xy, usable in targets:
        b = rig.evaluate(ds, xy)
        e = {"name": ("square " + name) if name[0] not in "LR" else ("slot " + name), "xy": [round(float(v), 1) for v in xy],
             "usable": bool(usable), "ok": b is not None}
        if not b:
            e["why"] = rig.why_not(ds, xy)
        if b:
            e.update(phi=b["phi"], q=b["q"], tags=b["tags"], tags_above=b["tags_above"], tag_ids=b["tag_ids"],
                     nb_clear=b["nb_clear"], table=b["table"])
            for key, q, seated in (("on", b["q"], True), ("above", b["qa"], False)):
                F = geometry.frames(q)
                H = rig.hanger_T(ds, q, lift=ds.overtravel if seated else 0.0)
                Tc = F[5] @ rig.T5c
                n, ids = rig.tags_seen(ds, q, top, xy) if seated else (None, None)
                e[key] = {"links": [R4(F[k]) for k in range(6)], "hanger": R4(H), "cam": R4(Tc), "q": [round(float(v), 1) for v in q]}
            e["above"]["tags"] = b["tags_above"]
        bk = rig.evaluate(ds, xy, top_h=h.KING_H)             # the same place with a king on it
        e["kok"] = bk is not None
        if not bk:
            e["kwhy"] = rig.why_not(ds, xy, top_h=h.KING_H)
        if bk:
            e.update(kphi=bk["phi"], ktags=bk["tags"], ktags_above=bk["tags_above"], knb_clear=bk["nb_clear"], ktable=bk["table"])
            for key, q, seated in (("k_on", bk["q"], True), ("k_above", bk["qa"], False)):
                F = geometry.frames(q)
                H = rig.hanger_T(ds, q, lift=ds.overtravel if seated else 0.0)
                e[key] = {"links": [R4(F[k]) for k in range(6)], "hanger": R4(H), "cam": R4(F[5] @ rig.T5c),
                          "q": [round(float(v), 1) for v in q]}
        poses.append(e)
    pieces = [{"xy": [round(float(xy[0]), 1), round(float(xy[1]), 1)], "near": int(n) > 20, "sq": int(n)}
              for n, xy in rig.squares() if int(n) <= 12 or int(n) >= 21]
    data = {
        "mat": {"png": mat_png(spec), "cx": float(rig.d + (X0 + X1) / 2), "cy": float((Y0 + Y1) / 2),
                "w": float(X1 - X0), "h": float(Y1 - Y0), "z": h.BOARD_Z},
        "boxes": link_boxes(ds),
        "tip_bracket": mesh_json(parts.tip_bracket(ds)),
        "hanger": mesh_json(parts.magnet_hanger(ds)),
        "cup": mesh_json(parts.magnet_cup(ds)),
        "magnet": {"y": float(ds.magnet_5()[1] - ds.axle()[1]), "r": h.MAGNET_D / 2, "h": h.MAGNET_H, "hang": ds.hang},
        "axle5": [float(v) for v in ds.axle()],
        "pieces": pieces, "piece": {"d": h.PIECE_D, "h": h.PIECE_H},
        "t40": {"prof": [[round(r, 3), round(z, 3)] for r, z in t40.T40().profile()][3:] ,
                 "head_d": t40.Screw().head_d, "head_h": t40.Screw().head_h, "H": t40.T40().sizes()["H"]},
        "cam": {"f": float(h.CAM_K[0, 0]), "cx": float(h.CAM_K[0, 2]), "cy": float(h.CAM_K[1, 2]), "w": 640, "h": 480},
        "poses": poses,
        "design": {k: v for k, v in ds.to_dict().items()},
        "layout": Path(args.layout).name, "title": args.title, "stack": t40.T40().sizes()["P"],
        "ring": [t40.T40().sizes()["P"] - 2.0, t40.T40().sizes()["P"], t40.T40().sizes()["Rb"], t40.T40().sizes()["R"]],
                                       # the color ring: the band's top 2 mm and the shoulder's flat top
    }
    tpl = (h.HERE / "view_template.html").read_text()
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(tpl.replace("__DATA__", json.dumps(data, separators=(",", ":"))))
    ok = [p for p in poses if p["ok"]]
    print(f"{out}: {out.stat().st_size // 1024} KB, {len(ok)}/{len(poses)} places reachable, "
          f"{sum(1 for p in poses if p['kok'])} with a king")


if __name__ == "__main__":
    main()
