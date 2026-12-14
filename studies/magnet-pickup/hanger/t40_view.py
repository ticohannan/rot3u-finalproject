"""Build t40_view/index.html: half-sections and a 3D cutaway of the T40 piece, its truss-head screw, a king stack
and the magnet with its cup, beside today's S40 with a screw in it.

    python t40_view.py

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import parts
import t40
import hanger as h

HERE = Path(__file__).resolve().parent
PX = 9.0                                    # px per mm in the sections


def s40_profile():
    """Today's S40 (stackable-pieces study, as in magpick.parts.shoulder_profile)."""
    R, rt, ta = 12.5, 2.0, math.tan(math.radians(40))
    Rb = R - 2.0
    hh = (Rb - rt) / ta
    H = 12.0 + hh
    Rm = Rb + 0.5
    hs = hh + 0.5
    rs = Rm - hs * ta
    return [(0, hs), (rs, hs), (Rm, 0), (R, 0), (R, 12.0), (Rb, 12.0), (rt, H), (0, H)], dict(H=H, roof=hs, P=12.0)


def full_section(prof):
    """Mirror a half-section (r, z) into a closed outline of the whole section (two polygons, left and right)."""
    right = [(r, z) for r, z in prof]
    left = [(-r, z) for r, z in prof]
    return right, left


def svg_poly(pts, ox, oy, fill, stroke="#1d1d1b", sw=1.2, op=1.0):
    d = " ".join(f"{ox + x * PX:.1f},{oy - z * PX:.1f}" for x, z in pts)
    return f'<polygon points="{d}" fill="{fill}" fill-opacity="{op}" stroke="{stroke}" stroke-width="{sw}"/>'


def screw_shapes(sc: t40.Screw, z_seat):
    """Section of the screw: shank (end at z_seat - shank) and the truss head sitting on z_seat."""
    r = sc.thread_d / 2
    shank = [(-r, z_seat - sc.shank), (r, z_seat - sc.shank), (r, z_seat), (-r, z_seat)]
    hr, hh = sc.head_d / 2, sc.head_h
    head = [(-hr, z_seat), (hr, z_seat), (hr, z_seat + 0.5)]
    for i in range(1, 13):
        a = i / 12 * math.pi
        head.append((hr * math.cos(a), z_seat + 0.5 + (hh - 0.5) * math.sin(a)))
    return shank, head


def magnet_cup_section(z_face):
    """Magnet (20 x 15) and the cup's section, the magnet's face at z_face."""
    R = h.MAGNET_D / 2
    mag = [(-R, z_face), (R, z_face), (R, z_face + h.MAGNET_H), (-R, z_face + h.MAGNET_H)]
    pole = [(-4.0, z_face), (4.0, z_face), (4.0, z_face + 0.4), (-4.0, z_face + 0.4)]
    right = parts.cup_section(z_face)
    left = [(-x, z) for x, z in right]
    return mag, pole, right, left


def label(x, y, text, anchor="start", size=12, color="#1d1d1b"):
    return f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" fill="{color}">{text}</text>'


def dim(x0, y0, x1, y1, text, side=1):
    """A dimension line with a label beside its middle."""
    xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
    return (f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x1:.1f}" y2="{y1:.1f}" stroke="#b3261e" stroke-width="1" '
            f'marker-start="url(#a)" marker-end="url(#a)"/>' + label(xm + 6 * side, ym + 4, text, "start" if side > 0 else "end", 11, "#b3261e"))


def panel(title, w_mm, h_mm, body, note):
    w, hgt = w_mm * PX + 40, h_mm * PX + 40
    return (f'<figure><figcaption>{title}</figcaption><svg viewBox="0 0 {w:.0f} {hgt:.0f}" width="{w:.0f}" '
            f'height="{hgt:.0f}"><defs><marker id="a" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="5" markerHeight="5" '
            f'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#b3261e"/></marker></defs>{body}</svg>'
            f'<p>{note}</p></figure>')


def main():
    sc = t40.Screw()
    p = t40.T40()
    z = p.sizes()
    PLA, STEEL, MAG, CUP = "#c62828", "#9aa3ab", "#d0d4d8", "#e08a1e"
    panels = []

    # 1. today's S40 with the screw head up
    prof, s40 = s40_profile()
    ox, oy = 20 + 34 * PX, 20 + 40 * PX
    b = "".join(svg_poly(q, ox, oy, PLA) for q in full_section(prof))
    sh, hd = screw_shapes(sc, s40["H"])
    b += svg_poly(sh, ox, oy, STEEL) + svg_poly(hd, ox, oy, STEEL)
    b += dim(ox + 14 * PX, oy - s40["H"] * PX, ox + 14 * PX, oy - (s40["H"] - sc.shank) * PX, f"shank {sc.shank:.2f}")
    b += dim(ox - 14 * PX, oy - s40["roof"] * PX, ox - 14 * PX, oy - (s40["H"] - sc.shank) * PX,
             f"{s40['H'] - sc.shank - s40['roof']:.2f} short of the roof", -1)
    panels.append(panel("Today's S40, drilled, screw head up (tonight's bench test)", 68, 40, b,
                        f"Drill 3.4 mm down the axis from the tip. The head ({sc.head_d} mm) overhangs the 4 mm tip flat; the shank "
                        f"stops {s40['H'] - sc.shank - s40['roof']:.2f} mm above the socket roof, so a stack has no steel contact "
                        f"and rests on the head, not the shoulder. Good enough to test lift and release."))

    # 2. T40 single, with the magnet and cup landing on the head
    ox, oy = 20 + 34 * PX, 20 + 46 * PX
    b = "".join(svg_poly(q, ox, oy, PLA) for q in full_section(p.profile()))
    hole = [(-p.hole_d / 2, z["z_roof"]), (p.hole_d / 2, z["z_roof"]), (p.hole_d / 2, z["H"]), (-p.hole_d / 2, z["H"])]
    b += svg_poly(hole, ox, oy, "#ffffff", sw=0.6)
    sh, hd = screw_shapes(sc, z["H"])
    b += svg_poly(sh, ox, oy, STEEL) + svg_poly(hd, ox, oy, STEEL)
    mag, pole, cr, cl = magnet_cup_section(z["head_top"])
    b += svg_poly(mag, ox, oy, MAG) + svg_poly(pole, ox, oy, "#555") + svg_poly(cr, ox, oy, CUP, op=0.85) + svg_poly(cl, ox, oy, CUP, op=0.85)
    b += dim(ox + 16 * PX, oy, ox + 16 * PX, oy - z["P"] * PX, f"band {z['P']:.2f}")
    b += dim(ox + 16 * PX, oy - z["P"] * PX, ox + 16 * PX, oy - z["H"] * PX, f"cone to the tip flat {z['H'] - z['P']:.2f}")
    b += dim(ox - z["rt"] * PX, oy - (z["H"] - 0.0) * PX - 40, ox + z["rt"] * PX, oy - z["H"] * PX - 40, "")
    b += label(ox, oy - z["H"] * PX - 46, f"tip flat {2 * z['rt']:.2f}", "middle", 11, "#b3261e")
    b += dim(ox - 16 * PX, oy, ox - 16 * PX, oy - z["z_roof"] * PX, f"roof {z['z_roof']:.2f}", -1)
    b += label(ox + 12 * PX, oy - (z["head_top"] + 9) * PX, "magnet, cup over it", "start", 11)
    panels.append(panel("T40 with its screw, the magnet's cup on the head", 68, 46, b,
                        f"Tip flat {2 * z['rt']:.2f} mm for the {sc.head_d} mm head; 3.5 mm hole down the axis into the socket; the "
                        f"socket's top is a {2 * z['r_rec']:.2f} mm recess for the head below. Thread in plastic {z['thread_len']:.2f} mm. "
                        f"Head top {z['head_top']:.2f} mm above the mat (S40 tip: 22.13). The cup's pocket takes the head and its inner "
                        f"cone fits the piece's cone with {parts.CONE_CLR} mm of play: the magnet pulls the head onto the pole and the "
                        f"cone holds the piece square; a piece up to about 5 mm off center is led in."))

    # 3. king: two T40, the upper one resting on the lower one's head
    ox, oy = 20 + 34 * PX, 20 + 64 * PX
    lift = max(p.interference, 0.0)
    zu = z["P"] + lift
    b = ""
    for base in (0.0, zu):
        b += "".join(svg_poly([(r, zz + base) for r, zz in q], ox, oy, PLA) for q in full_section(p.profile()))
        sh, hd = screw_shapes(sc, z["H"] + base)
        b += svg_poly(sh, ox, oy, STEEL) + svg_poly(hd, ox, oy, STEEL)
    b += label(ox + 14 * PX, oy - z["P"] * PX, "on the shoulder", "start", 11, "#b3261e")
    b += label(ox - 14 * PX, oy - (z["head_top"] + 0.5) * PX, f"shank end {-p.interference:.2f} mm", "end", 11, "#b3261e")
    b += label(ox - 14 * PX, oy - (z["head_top"] - 1.2) * PX, "above the lower head", "end", 11, "#b3261e")
    panels.append(panel("King: two T40 rev B, on the shoulders", 68, 64, b,
                        f"The band ({z['P']:.2f} mm) is the screw's overall length ({sc.total} mm) plus {-p.interference:.2f} mm, so "
                        f"the upper piece stands flat on the lower one's shoulder and its shank end stops {-p.interference:.2f} mm above "
                        f"the lower head. Lifted by the magnet, the lower head is pulled up onto the shank end: steel to steel. The "
                        f"cones keep it centered: {p.clr:.2f} mm all round. King height {zu + z['head_top']:.2f} mm."))

    # 3D cutaway data: half sections to turn, 270 degrees
    data = {"t40": p.profile(), "H": z["H"], "zu": zu, "sc": {"r": sc.thread_d / 2, "shank": sc.shank, "hr": sc.head_d / 2,
                                                               "hh": sc.head_h},
            "hole": p.hole_d / 2, "roof": z["z_roof"], "ring": [z["P"] - 2.0, z["P"]], "R": z["R"], "Rb": z["Rb"],
            "cup": {"face": zu + z["head_top"], "section": parts.cup_section(zu + z["head_top"]), "mag_r": h.MAGNET_D / 2,
                    "mag_h": h.MAGNET_H}}
    _, s40 = s40_profile()
    s40_cone = s40["H"] - 12.0
    cmp = [("Diameter", 25.0, z["R"] * 2), ("Cone angle (deg from the axis)", 40.0, p.alpha),
           ("Band = stack pitch", 12.0, z["P"]), ("Cone height", s40_cone, z["H"] - z["P"]),
           ("Tip flat", 4.0, 2 * z["rt"]), ("Height to the tip flat", s40["H"], z["H"]),
           ("Height to the top (head top for T40)", s40["H"], z["head_top"]), ("Socket roof", s40["roof"], z["z_roof"]),
           ("Stack catch: socket mouth less tip flat (radius)", 11.0 - 2.0, z["Rm"] - z["rt"]),
           ("King height", 12.0 + s40["H"], z["P"] + max(p.interference, 0.0) + z["head_top"])]
    rows = ("<tr><td><b>S40 against T40</b></td><td><b>S40</b></td><td><b>T40</b></td></tr>"
            + "".join(f"<tr><td>{k}</td><td>{a:.2f}</td><td>{b:.2f}</td></tr>" for k, a, b in cmp)
            + "<tr><td colspan=3>&nbsp;</td></tr><tr><td><b>T40 fit checks</b></td><td></td><td></td></tr>"
            + "".join(f"<tr><td>{k}</td><td>{v:.2f}</td><td>{'ok' if ok else 'CHECK'}</td></tr>" for k, (v, ok) in p.checks().items()))
    tpl = (HERE / "t40_view_template.html").read_text()
    out = HERE / "t40_view" / "index.html"
    out.parent.mkdir(exist_ok=True)
    out.write_text(tpl.replace("__PANELS__", "".join(panels)).replace("__ROWS__", rows)
                   .replace("__DATA__", json.dumps(data)))
    print(out)


if __name__ == "__main__":
    main()
