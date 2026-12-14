"""build123d reference for sw-parts:elp_camera_bracket_20: the spec's native steps (partspec) plus the
three Mode 2 steps (Bosses, CamHoles, NutPockets on the tilted plate), reference bodies for the
clearance checks, and the per-tilt report numbers (request requirements 1, 9, 12, 13).

    python full_model.py                      # TILT 15, 20, 25 at LZ 23: volumes per step, box, bed, camera
    python full_model.py --tilt 20 --lz 21    # one case
    python full_model.py --step out/          # also write <name>_t<TILT>.step of the full part

Frames: SolidWorks (X, Y, Z) as in the request; spec (x, y, z) = (X, -Z, Y). Plate coordinates u (up the
plate) and n (out of its front face) from the line where the front face meets the bed:
X = XF + u*SIN_T + n*COS_T, Y = u*COS_T - n*SIN_T.

Kit location: KIT env var, default four folders up (kit/workspaces/sw-parts/drafts/<part>/).
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SPEC = HERE.parents[1] / "specs" / "elp_camera_bracket_20.json"
KIT = Path(os.environ.get("KIT", HERE.parents[3]))   # kit/workspaces/sw-parts/drafts/<part>/
sys.path.insert(0, str(KIT))

from build123d import Cylinder, Plane, Pos, RegularPolygon, extrude  # noqa: E402

from partspec import b3d, spec as specmod  # noqa: E402

MODE2 = ("Bosses", "CamHoles", "NutPockets")


class Geo:
    """Spec values at one TILT / LZ and the plate-coordinate helpers (SW and spec frames)."""

    def __init__(self, **over):
        self.spec = specmod.load(SPEC, over or None)
        self.v = v = self.spec.env
        self.st, self.ct = v["SIN_T"], v["COS_T"]
        self.xf = v["XF"]

    def sw(self, u, n, z=0.0):
        """Plate coordinates -> SolidWorks (X, Y, Z)."""
        return (self.xf + u * self.st + n * self.ct, u * self.ct - n * self.st, z)

    def plane(self, u, n, z):
        """build123d plane (spec frame) at plate point (u, n, Z): z_dir = n, x_dir = SW +Z."""
        X, Y, Z = self.sw(u, n, z)
        return Plane(origin=(X, -Z, Y), x_dir=(0, -1, 0), z_dir=(self.ct, 0, -self.st))

    def rows(self):
        """(u, Z) of the four hole centres."""
        v = self.v
        return [(v["LZ"] + s * v["HP_Y"] / 2, t * v["HP_Z"] / 2) for s in (-1, 1) for t in (-1, 1)]


def build(stage=3, **over):
    """Cumulative part after `stage` Mode 2 steps (0 = native spec only). Returns (solid, steps, geo)."""
    g = Geo(**over)
    v = g.v
    res = b3d.build(g.spec)
    part = res.solid
    steps = [{"id": s.id, "volume_mm3": round(s.volume, 4)} for s in res.steps]
    for i, name in enumerate(MODE2[:stage]):
        tools = []
        for u, z in g.rows():
            if name == "Bosses":
                tools.append(g.plane(u, 0, z).location * Pos(0, 0, v["BOSS_L"] / 2)
                             * Cylinder(v["BOSS_D"] / 2, v["BOSS_L"]))
            elif name == "CamHoles":
                depth = v["PT"] + v["BOSS_L"] + v["LEDGE_H"]
                tools.append(g.plane(u, -v["PT"], z).location * Pos(0, 0, depth / 2)
                             * Cylinder(v["CAM_HOLE"] / 2, depth))
            else:
                hexf = g.plane(u, -v["PT"], z) * RegularPolygon(v["NUT_AF"] / math.sqrt(3), 6)
                tools.append(extrude(hexf, v["NUT_D"]))
        for t in tools:
            part = part + t if name == "Bosses" else part - t
        steps.append({"id": name, "volume_mm3": round(part.volume, 4)})
    return part, steps, g


def bed_contact(part, tol=1e-6):
    return sum(f.area for f in part.faces()
               if abs(f.center().Z) < tol and f.normal_at().Z < -0.999 and f.bounding_box().max.Z < tol)


def camera(g):
    """Board, connector and lens points (SW) for this tilt; lens axis = n."""
    v = g.v
    nb, nf = v["BOSS_L"], v["BOSS_L"] + v["PCB_T"]         # board back / front along n
    lu = v["LU"]
    return {
        "board_front_centre": g.sw(v["LZ"] - v["HP_Y"] / 2 - v["HOLE_EDGE"] + v["BH"] / 2, nf),
        "hole_pattern_centre_front": g.sw(v["LZ"], nf),
        "lens_front_centre": g.sw(v["LZ"], nf + v["LENS_FWD"]),
        "lens_front_lowest_d16p5": g.sw(v["LZ"] - 8.25, nf + v["LENS_FWD"]),
        "board_lower_front_edge": g.sw(lu, nf),
        "board_upper_front_edge": g.sw(lu + v["BH"], nf),
        "lens_axis": (g.ct, -g.st, 0.0),
        "nb": nb, "nf": nf,
    }


REV14 = {"board_front_centre": (19.73, 20.925, 0), "hole_pattern_centre_front": (19.73, 21.0, 0),
         "lens_front_centre": (35.89, 21.0, 0), "lens_front_lowest_d16p5": (35.89, 12.75, 0),
         "board_lower_front_edge": (19.73, 1.925, 0), "board_upper_front_edge": (19.73, 39.925, 0)}


def report(tilt, lz=23.0, step_dir=None):
    part, steps, g = build(TILT=tilt, LZ=lz)
    bb = part.bounding_box()
    cam = camera(g)
    out = {"TILT": tilt, "LZ": lz, "XF": round(g.xf, 4), "solids": len(part.solids()), "valid": part.is_valid,
           "steps": steps, "volume_mm3": round(part.volume, 3), "mass_g_pla": round(part.volume * 1.24e-3, 2),
           "bbox_sw": {"X": [round(bb.min.X, 3), round(bb.max.X, 3)], "Y": [round(bb.min.Z, 3), round(bb.max.Z, 3)],
                       "Z": [round(-bb.max.Y, 3), round(-bb.min.Y, 3)]},
           "bed_contact_mm2": round(bed_contact(part), 2),
           "camera_sw": {k: [round(c, 3) for c in cam[k]] for k in REV14},
           "camera_change_from_rev14": {k: [round(cam[k][i] - REV14[k][i], 3) for i in range(2)] for k in REV14},
           "lens_axis_sw": [round(c, 5) for c in cam["lens_axis"]]}
    if step_dir:
        from build123d import export_step
        Path(step_dir).mkdir(parents=True, exist_ok=True)
        export_step(part, str(Path(step_dir) / f"elp_camera_bracket_20_t{tilt:g}.step"))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tilt", type=float, action="append")
    ap.add_argument("--lz", type=float, default=23.0)
    ap.add_argument("--step")
    a = ap.parse_args()
    print(json.dumps([report(t, a.lz, a.step) for t in (a.tilt or [15.0, 20.0, 25.0])], indent=1))
