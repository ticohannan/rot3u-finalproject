"""Build preview/index.html: the play mat, its pages, and a 3D view of the arm at the near and far picks.

    python checkers_board.py                       # writes checkers_board_v2.pdf / .json
    python reach_check.py --board-png <png>        # writes results/
    python make_preview.py                         # writes preview/index.html (opens offline except three.js)

Version 2.0.0. Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import base64, io, json, math, subprocess, sys, tempfile
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import reach_check as rc                          # noqa: E402
from rot3u_demo4 import geometry                  # noqa: E402
from armprec import ik                            # noqa: E402


def png_b64(path, max_w=None, quality=None):
    from PIL import Image
    im = Image.open(path).convert("RGB")
    if max_w and im.width > max_w:
        im = im.resize((max_w, round(im.height * max_w / im.width)), Image.LANCZOS)
    buf = io.BytesIO()
    if quality:
        im.save(buf, "JPEG", quality=quality); mime = "jpeg"
    else:
        im.save(buf, "PNG", optimize=True); mime = "png"
    return f"data:image/{mime};base64," + base64.b64encode(buf.getvalue()).decode()


def render_pdf(pdf, png, px_per_mm, crop_in=0.0, page=0):
    import pymupdf
    p = pymupdf.open(str(pdf))[page]
    m = crop_in * 72
    clip = pymupdf.Rect(m, m, p.rect.width - m, p.rect.height - m)
    s = px_per_mm * 25.4 / 72
    p.get_pixmap(matrix=pymupdf.Matrix(s, s), clip=clip).save(str(png))


def pose_data(arm, q, label, extra):
    boxes = [{"c": np.round(c, 1).tolist(), "k": k} for c, k, part in rc.link_boxes(q)]
    T = geometry.frames(q)
    Tc = arm.T0c(q)
    o5 = T[5][:3, 3]
    return {"label": label, "q": [round(float(v), 1) for v in q], "boxes": boxes,
            "joints": [np.round(Ti[:3, 3], 1).tolist() for Ti in T],
            "grasp": np.round(o5, 1).tolist(), "r": round(float(math.hypot(o5[0], o5[1])), 1),
            "cam": np.round(Tc[:3, 3], 1).tolist(), "cam_R": np.round(Tc[:3, :3], 4).tolist(), **extra}


def main():
    work = Path(tempfile.mkdtemp())
    layout = json.loads((HERE / "checkers_board_v2.json").read_text())
    res = json.loads((HERE / "results/reach_check.json").read_text())
    subprocess.run([sys.executable, str(HERE / "checkers_board.py"), "--assembled", "--output",
                    str(work / "full.pdf")], check=True, capture_output=True)
    render_pdf(work / "full.pdf", work / "mat.png", 3.0, crop_in=layout["settings"]["margin_in"])
    import pymupdf
    from PIL import Image
    doc = pymupdf.open(str(HERE / "checkers_board_v2.pdf"))
    ims = []
    for p in doc:
        pix = p.get_pixmap(matrix=pymupdf.Matrix(0.6, 0.6))
        ims.append(Image.open(io.BytesIO(pix.tobytes("png"))).convert("RGB"))
    cols = layout["pages"]["columns"]; rows = layout["pages"]["rows"]
    w, h = ims[0].size; g = 12
    sheet = Image.new("RGB", (cols * w + (cols - 1) * g, rows * h + (rows - 1) * g), (120, 120, 120))
    for i, im in enumerate(ims):
        sheet.paste(im, ((i % cols) * (w + g), (i // cols) * (h + g)))
    sheet.save(work / "pages.png")

    arm = rc.Arm(rc.REPO / "configs/rot3u_sir_pinch_a_lot_revB/robot_config.h", res["assumptions"])
    a = arm.a
    half = 4 * layout["settings"]["square_mm"]
    d = res["near_edge_from_base_mm"] + half
    z = a["board_z"]
    poses = {}
    for key in ("near", "far"):
        sc = res["showcase"][key]
        s = next(x for x in res["squares"] if x["number"] == sc["number"])
        poses[key] = pose_data(arm, sc["q"], f"{key.capitalize()} pick, square {sc['number']}",
                               {"piece": s["base_xy"], "pitch": sc["pitch"], "approach": pose_data(arm, sc["approach_q"], "", {"pitch": sc["pitch"]})})
    slot = max((s for s in res["slots"] if s["steepest"] is not None), key=lambda s: math.hypot(*s["base_xy"]))
    p, q, qa = arm.pick(*slot["base_xy"])[0]
    poses["slot"] = pose_data(arm, q, f"Storage slot {slot['name']}", {"piece": slot["base_xy"], "pitch": p,
                                                                     "approach": pose_data(arm, qa, "", {"pitch": p})})
    big = {t["id"]: t for t in layout["tags"] if t["kind"] == "big"}
    best = None
    for rr in range(60, 260, 10):
        for zz in range(80, 330, 10):
            for phi in range(-90, -4, 5):
                qv = ik.solve(rr, 0, zz, phi)
                if qv is None or not arm.env.ok(qv):
                    continue
                px = [arm.tag_px(qv, rc.tag_corners_base(big[i], d, z)) for i in (0, 1)]
                if min(px) > 25 and (best is None or min(px) > best[0]):
                    best = (min(px), qv, phi)
    poses["view"] = pose_data(arm, best[1], "Look at the far corner tags 0 and 1", {"piece": None, "pitch": best[2]})

    data = {"layout": {"bbox": layout["bbox_X0_Y0_X1_Y1"], "d": d, "z": z,
                       "slots": [{"n": s["name"], "c": s["center"], "u": s["usable"]} for s in layout["slots"]]},
            "poses": poses, "f": a["camera_f_px"], "size": a["camera_size"], "tilt": res["camera_tilt"]}
    for b in data["tilt"].values():
        b.pop("per_square", None)
    html = (HERE / "preview_template.html").read_text()
    html = html.replace("/*DATA*/", json.dumps(data, separators=(",", ":")))
    html = html.replace("IMG_MAT", png_b64(work / "mat.png", 1100))
    html = html.replace("IMG_PAGES", png_b64(work / "pages.png", 1100, quality=82))
    html = html.replace("IMG_CAM", png_b64(HERE / "results/camera_views.png", 1100, quality=80))
    html = html.replace("IMG_REACH", png_b64(HERE / "results/reach_top.png", 900, quality=85))
    for k, v in {"NEAR_EDGE": res["near_edge_from_base_mm"], "WIN_LO": res["near_edge_window_mm"][0],
                 "WIN_HI": res["near_edge_window_mm"][1], "ROB_LO": res["near_edge_window_robust_mm"][0],
                 "ROB_HI": res["near_edge_window_robust_mm"][1]}.items():
        html = html.replace("{{" + k + "}}", f"{v:g}")
    out = HERE / "preview"; out.mkdir(exist_ok=True)
    (out / "index.html").write_text(html)
    print("wrote", out / "index.html", f"{len(html) / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
