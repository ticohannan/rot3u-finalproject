"""The two printed parts of the magnet hanger as solids, from a hanger.Design: STL files for printing and meshes for
the 3D view.

    tip_bracket(ds)     in DH frame 5 (where it sits on the gripper)
    magnet_hanger(ds)   in its hanging frame: origin at the axle when the hanger hangs free (the slot's upper end),
                        Z up, Y along the axle (= frame 5 y), X = Y x Z; the magnet's face is at Z = -hang
    magnet(ds)          the P20/15, same frame
    write_stl(...)      both parts turned to print flat on their big face

    python parts.py [--out DIR]

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from manifold3d import Manifold

import hanger as h

HOLE_M3 = 3.4          # clearance for an M3 screw (prints a little small)
AXLE_HOLE = 3.3        # the axle: M3, snug in the tab
SLOT_W = 3.6           # the hanger's slot slides on the M3 axle
MAG_HOLE = 4.4         # M4 clearance; an M3 screw with a washer also fits
HEAD_D = 9.66          # #8-32 truss head, measured (Tico, 2026-12-12)
MAGNET_OD = 19.94      # the P20/15 as measured (Tico, 2026-12-12; nominal 20.0)
HOLE_SHRINK = 0.20     # a hole prints this much smaller in diameter on the X2D (cup 0.3.0: drawn 20.60, printed 20.40)
SLEEVE_PLAY = 0.20     # diameter play of the magnet in the sleeve as printed: a snug slide, no shims
CUP_SLEEVE = 5.0       # how far the sleeve reaches up the magnet's side: the leads leave the side 7.5 mm up
HEAD_CLR = 0.6         # radial play around the screw head in its pocket under the pole
CONE_CLR = 0.35        # radial play between the piece's 40 deg cone and the cup's inner cone, as printed
CUP_ABOVE_SHOULDER = 0.6   # the cup's rim stops this far above the piece's shoulder (the band never touches it)
CUP_WALL = 1.6
FOOT_T = 3.0           # the foot the magnet screws to (3 mm x 9 mm PLA carries the 23 g magnet with room to spare)
SEG = 48


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_y(x, z, r, y0, y1):
    """Cylinder along y."""
    return Manifold.cylinder(y1 - y0, r, r, SEG).rotate([-90, 0, 0]).translate([x, y0, z])


def cyl_x(y, z, r, x0, x1):
    return Manifold.cylinder(x1 - x0, r, r, SEG).rotate([0, 90, 0]).translate([x0, y, z])


def cyl_z(x, y, r, z0, z1):
    return Manifold.cylinder(z1 - z0, r, r, SEG).translate([x, y, z0])


def tip_bracket(ds: h.Design):
    """Plate under the jaw tip (held by the tip's screw, a longer one of the same size) and a tab along the jaw's
    outer face that reaches ahead of the tip to the axle. The tab bears on the outer face behind and ahead of the
    screw, so the part cannot turn about the screw."""
    if ds.side != -1:
        raise NotImplementedError("drawn for the left jaw (-y5); mirror in y for the right")
    j = ds.jaw
    t = ds.plate_t
    c = ds.tip_center()                       # screw center on the plates' bottom face
    a = ds.axle()
    out_y = ds.outer_y()                      # jaw's outer face
    top_x = j.stack_mid_x5 + j.stack_mm / 2.0 # top of the upper finger plate
    z_back = c[2] - 7.0
    z_front = ds.tip_front()
    inner_y = -(PIECE_HALF := 12.5) - 0.5     # stop 0.5 short of the rubber pad's face (jaws 25 mm apart)
    plate = box(c[0] - t, c[0], out_y, inner_y, z_back, z_front)
    plate = plate - cyl_x(c[1], c[2], HOLE_M3 / 2, c[0] - t - 1, c[0] + 1)
    y0, y1 = out_y - t, out_y
    r_boss = 5.5
    tab = Manifold.batch_hull([box(min(a[0] - r_boss, c[0] - t), top_x, y0, y1, z_back, z_front),   # (a boom: axle above)
                               cyl_y(a[0], a[2], r_boss, y0, y1)])
    tab = tab - cyl_y(a[0], a[2], AXLE_HOLE / 2, y0 - 1, y1 + 1)
    return plate + tab


def magnet_hanger(ds: h.Design):
    """Strip with the slot, and a foot bar out to the magnet's axis with the magnet's screw hole."""
    t = ds.plate_t
    sy = ds.strip_y() - ds.axle()[1]          # strip's middle plane, in Y of the hanging frame
    my = ds.magnet_5()[1] - ds.axle()[1]      # magnet axis
    zf = -(ds.hang - h.MAGNET_H)              # magnet's back face (the foot's underside)
    w = 4.5                                   # half width of the strip
    ys0, ys1 = sorted([sy - t / 2, sy + t / 2])
    strip = Manifold.batch_hull([cyl_y(0.0, 0.0, w, ys0, ys1), box(-w, w, ys0, ys1, zf, zf + 1)])
    slot = Manifold.batch_hull([cyl_y(0.0, 0.0, SLOT_W / 2, ys0 - 1, ys1 + 1),
                                cyl_y(0.0, -ds.slot, SLOT_W / 2, ys0 - 1, ys1 + 1)])
    strip = strip - slot
    if zf + FOOT_T > -ds.slot - SLOT_W / 2 - 1.5:
        raise ValueError("hang too short for the slot: lengthen hang or shorten slot")
    ft = FOOT_T
    if zf + ft > -ds.slot - 5.5 - 0.5:
        raise ValueError("at full slot travel the foot would reach the bracket's axle boss: lengthen hang")
    fy0, fy1 = sorted([ys0, my + 6.5]) if my > sy else sorted([ys1, my - 6.5])
    foot = box(-w, w, fy0, fy1, zf, zf + ft)
    foot = foot - cyl_z(0.0, my, MAG_HOLE / 2, zf - 1, zf + ft + 1)
    return strip + foot       # no gusset: it would meet the axle boss when the magnet rides up the slot


def cup_fit(piece=None):
    """Heights below the magnet's face and radii of the cup's inside, for a T40 whose screw head touches the pole."""
    import t40
    z = (piece or t40.T40()).sizes()
    cone_h = z["H"] - z["P"]                                  # the piece's cone, tip flat to shoulder
    h = HOLE_SHRINK / 2
    return dict(head_h=z["head_top"] - z["H"], r_head=HEAD_D / 2 + HEAD_CLR + h,
                r_tip=z["rt"] + CONE_CLR + h, r_shoulder=z["Rb"] + CONE_CLR + h, cone_h=cone_h,
                skirt=z["head_top"] - z["H"] + cone_h - CUP_ABOVE_SHOULDER, Rb=z["Rb"], R=z["R"], ta=z["ta"])


def cup_section(z_face, piece=None):
    """The cup's half-section (r, z), the magnet's face at z_face: a closed polygon to draw or turn."""
    f = cup_fit(piece)
    r_in = (MAGNET_OD + SLEEVE_PLAY + HOLE_SHRINK) / 2
    r_mouth = f["r_tip"] + (f["skirt"] - f["head_h"]) * f["ta"]
    r_out = max(r_in, r_mouth) + CUP_WALL
    zf = z_face
    return [(f["r_head"], zf), (r_in, zf), (r_in, zf + CUP_SLEEVE), (r_out, zf + CUP_SLEEVE), (r_out, zf - f["skirt"]),
            (r_mouth, zf - f["skirt"]), (f["r_tip"], zf - f["head_h"]), (f["r_head"], zf - f["head_h"])]


def magnet_cup(ds: h.Design, piece=None):
    """A snug sleeve over the magnet and, under its face, a pocket for the screw head and an inner cone that fits the
    T40's 40 deg cone with CONE_CLR of play. The magnet pulls the head onto its pole and the piece's own cone holds it
    square and centered; the cone's mouth (radius of the piece's shoulder) leads in a piece up to about 5 mm off
    center. Prints mouth-down without support (the inner cone leans 40 deg from upright). Hanging frame, like
    magnet()."""
    my = ds.magnet_5()[1] - ds.axle()[1]
    face = -ds.hang
    f = cup_fit(piece)
    r_in = (MAGNET_OD + SLEEVE_PLAY + HOLE_SHRINK) / 2
    mouth_z = face - f["skirt"]
    r_mouth = f["r_tip"] + (f["skirt"] - f["head_h"]) * f["ta"]          # the inner cone at the rim
    r_out = max(r_in, r_mouth) + CUP_WALL
    if r_out > f["R"] + 1.5:
        raise ValueError("cup wider than the piece")
    sleeve = cyl_z(0.0, my, r_out, face, face + CUP_SLEEVE) - cyl_z(0.0, my, r_in, face - 1, face + CUP_SLEEVE + 1)
    body = cyl_z(0.0, my, r_out, mouth_z, face)
    pocket = cyl_z(0.0, my, f["r_head"], face - f["head_h"] - 0.01, face + 0.01)
    cone_len = f["skirt"] - f["head_h"]
    cone = Manifold.cylinder(cone_len + 0.02, r_mouth, f["r_tip"], SEG).translate([0.0, my, mouth_z - 0.01])
    return sleeve + (body - pocket - cone)


def magnet(ds: h.Design):
    my = ds.magnet_5()[1] - ds.axle()[1]
    return cyl_z(0.0, my, h.MAGNET_D / 2, -ds.hang, -ds.hang + h.MAGNET_H)


def mesh(m: Manifold):
    mm = m.to_mesh()
    return np.asarray(mm.vert_properties)[:, :3].astype(float), np.asarray(mm.tri_verts).astype(int)


def write_stl(m: Manifold, path, lay_flat=None):
    """lay_flat: 3 x 3 rotation applied before writing, so the part's big face is on the bed (z = 0)."""
    import trimesh
    v, f = mesh(m)
    if lay_flat is not None:
        v = v @ np.asarray(lay_flat).T
    v = v - [v[:, 0].mean(), v[:, 1].mean(), v[:, 2].min()]
    trimesh.Trimesh(v, f).export(str(path))
    return v.max(0) - v.min(0)


def build(ds: h.Design, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    tb, hg = tip_bracket(ds), magnet_hanger(ds)
    # tip bracket: tab's outer face (y5 = outer - t) down on the bed: new z = -(y5)
    R_tb = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)      # x' = z5, y' = x5, z' = y5: tab's outer face on the bed
    R_hg = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float)     # x' = -X, y' = Z, z' = Y (a rotation): strip's outer face on the bed
    s1 = write_stl(tb, out / "magnet_tip_bracket.stl", R_tb)
    s2 = write_stl(hg, out / "magnet_hanger.stl", R_hg)
    write_stl(magnet_cup(ds), out / "magnet_cup.stl", np.eye(3))   # cone's mouth on the bed: its 40 deg wall prints without support
    return {"magnet_tip_bracket.stl": [round(float(v), 1) for v in s1], "magnet_hanger.stl": [round(float(v), 1) for v in s2],
            "volume_mm3": {"tip_bracket": round(tb.volume(), 0), "hanger": round(hg.volume(), 0)}}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(h.HERE / "stl"))
    print(build(h.Design(), Path(ap.parse_args().out)))
