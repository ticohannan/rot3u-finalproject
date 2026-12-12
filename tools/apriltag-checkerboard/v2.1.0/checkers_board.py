# Printable checkers play mat for a robot arm: 8 x 8 board, storage columns for captured pieces,
# four large AprilTags outside the board corners and small AprilTags in every square a piece never uses.
# Version 2.1.0: v2.0.0 plus two rows of tags in the far margin (IDs 256 on), so a camera looking at the far
# row from a shallow pitch has tags in view; each dark square's number in small white figures in its far-left corner;
# row numbers 1-8 (1 = the far row) beside the left storage column. Nothing of v2.0.0 moved: its squares, slots, tags
# and IDs are unchanged.
# Copyright (c) 2026 Tico Hannan. BSD-3-Clause (see the LICENSE file of the repository).
# Works as a Jupyter notebook cell (WinPython 3.12) or as a command-line script.
# Install once:  pip install numpy opencv-python reportlab
# Command line:  python checkers_board.py --paper letter
#                python checkers_board.py --assembled            (one big page, for a preview)
# Writes the PDF and a layout JSON (every square, slot and tag corner in board coordinates, with its page).

import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.pdfbase.pdfmetrics import stringWidth
from reportlab.pdfgen import canvas

VERSION = "2.1.0"

# ================================================================= SETTINGS
# The ONE place to change defaults. Command-line options override them for one run.
SETTINGS = {
    "paper": "letter",            # "letter" or "a4"
    "margin_in": 0.5,             # unprintable strip at every page edge (inches)
    "color_1": "#000000",         # dark squares (pieces stand on these)
    "color_2": "#FFFFFF",         # light squares (each carries a small tag)
    "output": "checkers_board_v2_1.pdf",
    "square_mm": 25.0,            # board square side
    "storage_cols": 3,            # storage columns on each side of the board (0 = none)
    "unused_slots": [[0, -3], [0, 9]],  # storage slots (row, col) to cross out: out of reach for Sir Pinch-a-lot
    "big_tag_mm": 40.0,           # corner tags, IDs 0-3, side of the black square
    "big_tag_offset_mm": 40.0,    # corner tag center, from the board corner, along both board edges
    "small_tag_mm": 14.0,         # tags in the light squares and storage cells (0 = none)
    "quiet_cells": 2,             # white border around every tag, in tag cells (tag side / 8)
    "small_tag_first_id": 200,    # board light squares 200-231, then left storage, then right storage
    "margin_tag_mm": 20.0,        # far-margin tags (0 = none), between the board's far edge and the corner tags
    "margin_rows_mm": [117.0, 149.0],   # their centers' distance from the board center toward the far edge (X)
    "margin_pitch_mm": 34.0,      # spacing across the mat (Y), centered on the board's center line
    "margin_count": 6,            # tags per row (an even count: the page seam runs along the center line)
    "margin_tag_first_id": 256,   # far row first, from the left seen from the robot
    "arrows": True,               # orientation arrow beside each corner tag, pointing to the far edge
    "square_numbers": True,       # each dark square's number (1-32) in white, in its far-left corner, clear of a piece
    "square_number_pt": 5.5,      # their size (points)
    "row_numbers": "left",        # row numbers 1-8 (1 = far row) outside the storage columns: "left", "right" or ""
    "row_number_pt": 9.0,
    "near_edge_from_base_mm": 126.0,  # where the board's near edge goes (robot base axis to edge, on the center line)
}

# ----------------------------------------------------------------- fixed spec
CM = 72.0 / 2.54
MM = CM / 10.0
INCH = 72.0
PAPERS = {"letter": (8.5 * INCH, 11.0 * INCH), "a4": (210.0 * MM, 297.0 * MM)}
BIG_IDS = {"far_right": 0, "far_left": 1, "near_right": 2, "near_left": 3}   # Omar's top-right, top-left, ...
ARROW_MM, ARROW_GAP_MM = 20.0, 12.0
FOLD_GRAY = "#696969"
SLOT_GRAY = "#9A9A9A"
STORAGE_FILL = "#EDEDED"
FOLD_LINE_PT = 0.75


def tag_matrix(tag_id):
    """8 x 8 boolean array (True = black) of a tag36h11 tag, upright."""
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    if hasattr(aruco, "generateImageMarker"):
        img = aruco.generateImageMarker(dictionary, tag_id, 8, borderBits=1)
    else:
        img = aruco.drawMarker(dictionary, tag_id, 8, borderBits=1)
    return img < 128


def hex_color(value):
    value = value.strip()
    return HexColor(value if value.startswith("#") else "#" + value)


# ----------------------------------------------------------------- layout (board frame, mm)
# Board frame: origin at the board center on its printed face; +X toward the far edge (the human's side,
# "up" on the paper), +Y to the left as seen from the robot, Z up. Row 0 is the far row, column 0 the left
# column (Omar's square numbering: row 0 at the top of the flattened image, tag 1 top left).
def build_layout(cfg):
    S = cfg["square_mm"]
    half = 4 * S
    nc = int(cfg["storage_cols"])
    q = int(cfg["quiet_cells"])
    st, bt = cfg["small_tag_mm"], cfg["big_tag_mm"]
    lay = {"squares": [], "slots": [], "tags": [], "arrows": [], "cells": []}

    def center(r, c):
        return ((3.5 - r) * S, (3.5 - c) * S)

    def corners(X, Y, side):
        h = side / 2      # upright tag: top = +X, left = +Y; order TL, TR, BR, BL (OpenCV ArUco)
        return [[X + h, Y + h], [X + h, Y - h], [X - h, Y - h], [X - h, Y + h]]

    def add_tag(tid, X, Y, side, kind, where):
        lay["tags"].append({"id": tid, "kind": kind, "where": where, "side_mm": side,
                            "quiet_mm": side / 8 * q, "center": [X, Y], "corners": corners(X, Y, side)})

    sid = int(cfg["small_tag_first_id"])
    num = 0
    for r in range(8):
        for c in range(8):
            X, Y = center(r, c)
            dark = (r + c) % 2 == 1
            sq = {"row": r, "col": c, "center": [X, Y], "dark": dark}
            if dark:
                num += 1
                sq["number"] = num
            lay["squares"].append(sq)
            if not dark and st > 0:
                add_tag(sid, X, Y, st, "small", f"square r{r} c{c}")
                sid += 1
    unused = {tuple(u) for u in cfg["unused_slots"]}
    for side, cols in (("L", range(-1, -nc - 1, -1)), ("R", range(8, 8 + nc))):
        k = 0
        for r in range(8):
            for c in sorted(cols, key=lambda cc: abs(cc - 3.5)):
                X, Y = center(r, c)
                lay["cells"].append({"row": r, "col": c, "center": [X, Y]})
                if (r + c) % 2 == 1:
                    k += 1
                    lay["slots"].append({"name": f"{side}{k}", "row": r, "col": c, "center": [X, Y],
                                         "usable": (r, c) not in unused})
                elif st > 0:
                    add_tag(sid, X, Y, st, "small", f"storage {side} r{r} c{c}")
                    sid += 1
    mt = float(cfg.get("margin_tag_mm", 0.0))
    if mt > 0:
        mid = int(cfg["margin_tag_first_id"])
        n, pitch = int(cfg["margin_count"]), float(cfg["margin_pitch_mm"])
        for X in sorted(cfg["margin_rows_mm"], reverse=True):
            for k in range(n):
                Y = (n - 1) / 2.0 * pitch - k * pitch
                add_tag(mid, X, Y, mt, "margin", f"far margin X{X:g} Y{Y:+g}")
                mid += 1
    off = cfg["big_tag_offset_mm"]
    for name, tid in BIG_IDS.items():
        X = half + off if name.startswith("far") else -(half + off)
        Y = half + off if name.endswith("left") else -(half + off)
        add_tag(tid, X, Y, bt, "big", name)
        if cfg["arrows"]:
            ay = Y + math.copysign(bt / 2 + ARROW_GAP_MM + ARROW_MM / 2, Y)
            lay["arrows"].append({"center": [X, ay], "size_mm": ARROW_MM, "points": "+X"})
    # text and 100 mm scale bar in front of the board, between the near corner tags
    lay["label_box"] = [-half - 38.0, 6.0, -half - 2.0, 106.0]   # X0, Y0, X1, Y1
    # bounding box of everything
    xs, ys = [half, -half], [half, -half]
    for t in lay["tags"]:
        e = t["side_mm"] / 2 + t["quiet_mm"]
        xs += [t["center"][0] - e, t["center"][0] + e]
        ys += [t["center"][1] - e, t["center"][1] + e]
    for a in lay["arrows"]:
        xs += [a["center"][0] - ARROW_MM / 2, a["center"][0] + ARROW_MM / 2]
        ys += [a["center"][1] - ARROW_MM / 2, a["center"][1] + ARROW_MM / 2]
    for c in lay["cells"]:
        ys += [c["center"][1] - S / 2, c["center"][1] + S / 2]
    lay["bbox"] = [min(xs), min(ys), max(xs), max(ys)]
    return lay


# ----------------------------------------------------------------- page split
def split_axis(lo, hi, printable, grid, forbidden):
    """Seams along one axis between lo and hi. Each seam snaps to the grid line nearest the even split
    that leaves every page within the printable size and cuts no tag, slot, arrow or text."""
    total = hi - lo
    n = max(1, math.ceil(total / printable - 1e-9))
    seams = [lo]
    for k in range(1, n):
        a = hi - (n - k) * printable
        b = seams[-1] + printable
        ideal = min(max(lo + total * k / n, a), b)
        cands = [g for g in grid if a - 1e-6 <= g <= b + 1e-6
                 and not any(f0 + 1e-6 < g < f1 - 1e-6 for f0, f1 in forbidden)]
        seams.append(min(cands, key=lambda g: abs(g - ideal)) if cands else ideal)
    seams.append(hi)
    return seams


def choose_pages(cfg, lay, assembled=False):
    m = cfg["margin_in"] * INCH / MM          # mm
    X0, Y0, X1, Y1 = lay["bbox"]
    # paper axes: u = -Y (right on the paper), v = +X (up on the paper)
    U0, U1, V0, V1 = -Y1, -Y0, X0, X1
    if assembled:
        return "assembled", (U1 - U0 + 2 * m) * MM, (V1 - V0 + 2 * m) * MM, [U0, U1], [V0, V1], m
    S = cfg["square_mm"]
    grid = [k * S for k in range(-20, 21)]
    fu, fv = [], []
    for t in lay["tags"]:
        e = t["side_mm"] / 2 + t["quiet_mm"]
        fu.append((-t["center"][1] - e, -t["center"][1] + e)); fv.append((t["center"][0] - e, t["center"][0] + e))
    for a in lay["arrows"]:
        e = ARROW_MM / 2
        fu.append((-a["center"][1] - e, -a["center"][1] + e)); fv.append((a["center"][0] - e, a["center"][0] + e))
    for s in lay["slots"]:
        e = S / 2 - 0.5
        fu.append((-s["center"][1] - e, -s["center"][1] + e)); fv.append((s["center"][0] - e, s["center"][0] + e))
    lb = lay["label_box"]
    fu.append((-lb[3], -lb[1])); fv.append((lb[0], lb[2]))
    pw, ph = PAPERS[cfg["paper"]]
    best = None
    for name, (w, h) in (("portrait", (pw, ph)), ("landscape", (ph, pw))):
        pu, pv = w / MM - 2 * m, h / MM - 2 * m
        us = split_axis(U0, U1, pu, grid, fu)
        vs = split_axis(V0, V1, pv, grid, fv)
        pages = (len(us) - 1) * (len(vs) - 1)
        slack = min(pu * (len(us) - 1) - (U1 - U0), pv * (len(vs) - 1) - (V1 - V0))
        key = (pages, -slack)
        if best is None or key < best[0]:
            best = (key, name, w, h, us, vs)
    return best[1], best[2], best[3], best[4], best[5], m


# ----------------------------------------------------------------- drawing
def make_board_pdf(output=None, assembled=False, **overrides):
    """Write the PDF and the layout JSON. Any keyword overrides SETTINGS for this run."""
    cfg = dict(SETTINGS)
    cfg.update({k: v for k, v in overrides.items() if v is not None})
    if output is None:
        output = cfg["output"]
    cfg["paper"] = {"usletter": "letter"}.get(cfg["paper"].lower().replace(" ", ""), cfg["paper"].lower())
    if cfg["paper"] not in PAPERS:
        raise ValueError("paper must be 'letter' or 'a4'")
    S = cfg["square_mm"]
    q = int(cfg["quiet_cells"])
    if cfg["small_tag_mm"] > 0 and cfg["small_tag_mm"] * (8 + 2 * q) / 8 > S - 1.0:
        raise ValueError("small tag plus its quiet zone does not fit in a square: make small_tag_mm smaller")
    lay = build_layout(cfg)
    c1, c2 = hex_color(cfg["color_1"]), hex_color(cfg["color_2"])
    white, black, gray = HexColor("#FFFFFF"), HexColor("#000000"), HexColor(FOLD_GRAY)
    orient, page_w, page_h, us, vs, m = choose_pages(cfg, lay, assembled)
    ncols, nrows = len(us) - 1, len(vs) - 1
    npages = ncols * nrows
    half = 4 * S

    cv = canvas.Canvas(str(output), pagesize=(page_w, page_h))
    cv.setTitle(f"Checkers play mat v{VERSION}")
    page_of = {}

    def place(page_key, kind, key):
        page_of.setdefault((kind, key), set()).add(page_key)

    page_no = 0
    for row in range(nrows):                    # page rows from the top of the paper (far side) down
        for col in range(ncols):
            page_no += 1
            u0, u1 = us[col], us[col + 1]
            v1, v0 = vs[nrows - row], vs[nrows - row - 1]
            jl, jr = col > 0, col < ncols - 1
            jt, jb = row > 0, row < nrows - 1
            w, h = (u1 - u0), (v1 - v0)
            pw_mm, ph_mm = page_w / MM, page_h / MM
            px = (pw_mm - m - w) if jr else (m if jl else (pw_mm - w) / 2)
            py = (m) if jb else ((ph_mm - m - h) if jt else (ph_mm - h) / 2)   # py = paper y of v0 (bottom)

            def P(X, Y):                         # board frame -> page points
                return ((-Y - u0 + px) * MM, (X - v0 + py) * MM)

            def rect(X, Y, dx, dy, color):        # rectangle centered at (X, Y), dx along X, dy along Y
                x, y = P(X - dx / 2, Y + dy / 2)
                cv.setFillColor(color)
                cv.rect(x, y, dy * MM, dx * MM, stroke=0, fill=1)

            def on_page(X, Y, ex, ey):
                return (-Y + ey > u0 and -Y - ey < u1 and X + ex > v0 and X - ex < v1)

            cv.saveState()
            clip = cv.beginPath()
            cx0, cy0 = P(v0, -u0)
            clip.rect(cx0, cy0, w * MM, h * MM)
            cv.clipPath(clip, stroke=0, fill=0)

            # storage cells (grey) and slots
            for cell in lay["cells"]:
                X, Y = cell["center"]
                if on_page(X, Y, S / 2, S / 2):
                    rect(X, Y, S, S, HexColor(STORAGE_FILL) if (cell["row"] + cell["col"]) % 2 else white)
            cv.setLineWidth(0.6)
            for s in lay["slots"]:
                X, Y = s["center"]
                if not on_page(X, Y, S / 2, S / 2):
                    continue
                place(page_no, "slot", s["name"])
                x, y = P(X, Y)
                cv.setStrokeColor(HexColor(SLOT_GRAY)); cv.setDash(2, 2)
                cv.circle(x, y, 12.5 * MM, stroke=1, fill=0)
                cv.setDash()
                cv.setFillColor(HexColor(SLOT_GRAY)); cv.setFont("Helvetica", 6)
                cv.drawCentredString(x, y - 2, s["name"])
                if not s["usable"]:
                    cv.setStrokeColor(HexColor(SLOT_GRAY))
                    d = 8 * MM
                    cv.line(x - d, y - d, x + d, y + d); cv.line(x - d, y + d, x + d, y - d)
            # board squares
            for sq in lay["squares"]:
                X, Y = sq["center"]
                if on_page(X, Y, S / 2, S / 2):
                    place(page_no, "square", f"r{sq['row']}c{sq['col']}")
                    rect(X, Y, S, S, c1 if sq["dark"] else c2)
            # square numbers: white, in the far-left corner, outside the circle a standing piece covers
            if cfg.get("square_numbers"):
                cv.setFillColor(white); cv.setFont("Helvetica-Bold", cfg["square_number_pt"])
                for sq in lay["squares"]:
                    X, Y = sq["center"]
                    if sq["dark"] and on_page(X, Y, S / 2, S / 2):
                        x, y = P(X + S / 2 - 3.6, Y + S / 2 - 3.4)
                        cv.drawCentredString(x, y, str(sq["number"]))
            # row numbers beside the outer storage column, upright for someone at the near edge
            if cfg.get("row_numbers") in ("left", "right"):
                Yr = (half + int(cfg["storage_cols"]) * S + 8.0) * (1 if cfg["row_numbers"] == "left" else -1)
                cv.setFillColor(black); cv.setFont("Helvetica-Bold", cfg["row_number_pt"])
                for r in range(8):
                    X = (3.5 - r) * S
                    if on_page(X, Yr, 4.0, 4.0):
                        x, y = P(X, Yr)
                        cv.drawCentredString(x, y - cfg["row_number_pt"] * 0.35, str(r + 1))
            # board outline
            cv.setStrokeColor(gray); cv.setLineWidth(0.5)
            x, y = P(-half, half)
            cv.rect(x, y, 2 * half * MM, 2 * half * MM, stroke=1, fill=0)
            # tags with their white quiet zone
            for t in lay["tags"]:
                X, Y = t["center"]
                side = t["side_mm"]
                e = side / 2 + t["quiet_mm"]
                if not on_page(X, Y, e, e):
                    continue
                place(page_no, "tag", t["id"])
                rect(X, Y, 2 * e, 2 * e, white)
                mat = tag_matrix(t["id"])
                cell = side / 8
                for i in range(8):               # i = tag row from its top (+X side)
                    for j in range(8):           # j = tag column from its left (+Y side)
                        if mat[i, j]:
                            rect(X + side / 2 - (i + 0.5) * cell, Y + side / 2 - (j + 0.5) * cell,
                                 cell + 0.02, cell + 0.02, black)
            # arrows (point to +X, the far edge)
            cv.setFillColor(black)
            for a in lay["arrows"]:
                X, Y = a["center"]
                s = a["size_mm"]
                if not on_page(X, Y, s / 2, s / 2):
                    continue
                pts = [(X + s / 2, Y), (X, Y - s / 2), (X, Y - 3.5), (X - s / 2, Y - 3.5),
                       (X - s / 2, Y + 3.5), (X, Y + 3.5), (X, Y + s / 2)]
                p = cv.beginPath()
                for k, (qx, qy) in enumerate(pts):
                    (p.moveTo if k == 0 else p.lineTo)(*P(qx, qy))
                p.close()
                cv.drawPath(p, stroke=0, fill=1)
            # label, center-line mark and 100 mm scale bar in front of the board
            Xl = -half - 10.0
            cv.setStrokeColor(gray); cv.setLineWidth(0.5)
            x0p, y0p = P(-half, 0); x1p, y1p = P(-half - 8, 0)
            cv.line(x0p, y0p, x1p, y1p)
            if on_page(Xl - 25, 56, 30, 50):
                cv.setFillColor(gray); cv.setFont("Helvetica", 6.5)
                lines = [f"Checkers play mat v{VERSION}   squares {S:g} mm   print at 100 % (actual size)",
                         f"Robot base axis on this center line, {cfg['near_edge_from_base_mm']:g} mm from the board's near edge",
                         "Scale check: the bar below is 100 mm"]
                for k, text in enumerate(lines):
                    x, y = P(Xl - 6 - 4 * k, 56)
                    cv.drawCentredString(x, y - 2, text)
                cv.setStrokeColor(black); cv.setLineWidth(0.8)
                xa, ya = P(Xl - 22, 106.0); xb, yb = P(Xl - 22, 6.0)
                cv.line(xa, ya, xb, yb)
                for yy in (106.0, 56.0, 6.0):
                    xa, ya = P(Xl - 20, yy); xb, yb = P(Xl - 24, yy)
                    cv.line(xa, ya, xb, yb)
            # page label in an outer corner of the printable area
            if not assembled:
                label = f"Page {page_no}/{npages}  row {row + 1}, col {col + 1}"
                cv.setFillColor(gray); cv.setFont("Helvetica", 6)
                lx = (m + 1) * MM if not jl else (page_w / MM - m - 1) * MM - stringWidth(label, "Helvetica", 6)
                ly = (page_h / MM - m - 3) * MM if not jt else (m + 1) * MM
                cv.drawString(lx, ly, label)
            cv.restoreState()

            # fold lines 0.5 in (the margin) from every edge that joins another page
            if not assembled:
                cv.setStrokeColor(gray); cv.setLineWidth(FOLD_LINE_PT); cv.setDash(4, 3)
                lw = FOLD_LINE_PT / 2
                Mp = m * MM
                if jl: cv.line(Mp + lw, Mp, Mp + lw, page_h - Mp)
                if jr: cv.line(page_w - Mp - lw, Mp, page_w - Mp - lw, page_h - Mp)
                if jt: cv.line(Mp, page_h - Mp - lw, page_w - Mp, page_h - Mp - lw)
                if jb: cv.line(Mp, Mp + lw, page_w - Mp, Mp + lw)
                cv.setDash()
            cv.showPage()
    cv.save()

    # layout JSON
    for t in lay["tags"]:
        t["pages"] = sorted(page_of.get(("tag", t["id"]), []))
    for s in lay["slots"]:
        s["pages"] = sorted(page_of.get(("slot", s["name"]), []))
    d = cfg["near_edge_from_base_mm"] + half
    info = {
        "format": "checkers-playmat 1", "version": VERSION, "units": "mm",
        "frame": "board: origin at the board center on its printed face; +X toward the far edge (human side, up on "
                 "the paper), +Y to the left seen from the robot, Z up. Row 0 = far row, column 0 = left column; dark "
                 "squares numbered 1-32 in reading order (row 0 first). Tag corners: TL, TR, BR, BL of the upright tag",
        "robot_frame": f"with the board centered on the base x axis and its near edge {cfg['near_edge_from_base_mm']:g} mm "
                       f"from the base axis: base x = X + {d:g}, base y = Y, base z = board face height",
        "board_center_in_base_mm": [d, 0.0],
        "settings": cfg, "pages": {"count": npages, "orientation": orient, "columns": ncols, "rows": nrows,
                                   "seams_u_mm": us, "seams_v_mm": vs,
                                   "note": "u = -Y, v = +X; page 1 is the far-left page"},
        "bbox_X0_Y0_X1_Y1": lay["bbox"],
        "squares": lay["squares"], "slots": lay["slots"], "tags": lay["tags"], "arrows": lay["arrows"],
    }
    json_path = Path(str(output)).with_suffix(".json")
    json_path.write_text(json.dumps(info, indent=1))
    X0, Y0, X1, Y1 = lay["bbox"]
    print(f"Wrote {output}: {npages} page(s), {orient} {cfg['paper'].upper() if not assembled else ''}, "
          f"{ncols} column(s) x {nrows} row(s); layout {json_path.name}")
    print(f"Assembled size {X1 - X0:.0f} mm (toward the far edge) x {Y1 - Y0:.0f} mm (across); "
          f"{sum(t['kind'] == 'small' for t in lay['tags'])} small tags, "
          f"{sum(t['kind'] == 'margin' for t in lay['tags'])} far-margin tags, "
          f"{sum(s['usable'] for s in lay['slots'])} usable storage slots.")
    if not assembled:
        print("Print at 100 % / Actual size (Adobe Reader). Fold the strip outside each dashed line to the back, "
              "butt the folded edges together and tape on the back.")
    return Path(output), json_path


# ----------------------------------------------------------------- run
if "ipykernel" in sys.modules:
    # Notebook: edit SETTINGS at the top of this cell, then run it.
    pdf_path, json_path = make_board_pdf()
    try:
        from IPython.display import FileLink, display
        display(FileLink(str(pdf_path)))
    except Exception:
        pass
elif __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Defaults come from SETTINGS at the top of the file.")
    ap.add_argument("--paper", choices=["letter", "a4"])
    ap.add_argument("--margin-in", type=float)
    ap.add_argument("--color-1"); ap.add_argument("--color-2")
    ap.add_argument("--output")
    ap.add_argument("--square-mm", type=float)
    ap.add_argument("--storage-cols", type=int)
    ap.add_argument("--big-tag-mm", type=float)
    ap.add_argument("--big-tag-offset-mm", type=float)
    ap.add_argument("--small-tag-mm", type=float)
    ap.add_argument("--margin-tag-mm", type=float, help="far-margin tags; 0 = none (the v2.0.0 layout)")
    ap.add_argument("--arrows", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--assembled", action="store_true", help="one page with the whole mat, no margins split")
    a = ap.parse_args()
    make_board_pdf(output=a.output, assembled=a.assembled, paper=a.paper, margin_in=a.margin_in,
                   color_1=a.color_1, color_2=a.color_2, square_mm=a.square_mm, storage_cols=a.storage_cols,
                   big_tag_mm=a.big_tag_mm, big_tag_offset_mm=a.big_tag_offset_mm,
                   small_tag_mm=a.small_tag_mm, margin_tag_mm=a.margin_tag_mm, arrows=a.arrows)
