"""Print plates of the magnet hanger parts and T40 pieces as 3MF (mm, parts already in print orientation), for the
lab's Bambu Lab X2D (single filament: left head, 256 x 256 x 260 mm).

    python plate.py                 plates/first_print.3mf: tip bracket, hanger, cup 0.3.0 and two T40 rev A
                                    (from the files of release v0.3.0)
    python plate.py second          plates/second_print.3mf: cone cup 0.4.0 and two T40 rev B
    python plate.py colors          plates/colors_print.3mf: one T40 rev B for the red set and one for the white set,
                                    to be given their color ring and 12 instances each in Bambu Studio (DESIGN.md)

Each part is a separate object, placed side by side with 10 mm between footprints, the group centered on the bed.
Run `python parts.py` and `python t40.py` first if the parts changed.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import json
import zipfile
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
BED = (256.0, 256.0, 260.0)          # X2D, left head
GAP = 10.0
NS = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"

FIRST = [("magnet_tip_bracket", "magnet_tip_bracket.stl"), ("magnet_hanger", "magnet_hanger.stl"),
         ("magnet_cup", "magnet_cup.stl"), ("t40_1", "t40.stl"), ("t40_2", "t40.stl")]


def layout(parts):
    """[(name, Trimesh)] -> placed copies: one row along +X, each on z = 0, GAP apart, centered on the bed."""
    placed, x = [], 0.0
    for name, m in parts:
        m = m.copy()
        lo, hi = m.bounds
        m.apply_translation([x - lo[0], -(lo[1] + hi[1]) / 2, -lo[2]])
        placed.append((name, m))
        x += (hi[0] - lo[0]) + GAP
    lo = np.min([m.bounds[0] for _, m in placed], axis=0)
    hi = np.max([m.bounds[1] for _, m in placed], axis=0)
    for _, m in placed:
        m.apply_translation([BED[0] / 2 - (lo[0] + hi[0]) / 2, BED[1] / 2 - (lo[1] + hi[1]) / 2, 0.0])
    return placed


def check(placed):
    lo = np.min([m.bounds[0] for _, m in placed], axis=0)
    hi = np.max([m.bounds[1] for _, m in placed], axis=0)
    inside = bool((lo >= -1e-6).all() and (hi <= np.array(BED) + 1e-6).all())
    gaps = []
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            a, b = placed[i][1].bounds, placed[j][1].bounds
            gaps.append(max(b[0][0] - a[1][0], a[0][0] - b[1][0], b[0][1] - a[1][1], a[0][1] - b[1][1]))
    return {"inside_bed": inside, "size_mm": [round(float(v), 1) for v in hi - lo], "closest_gap_mm": round(min(gaps), 2),
            "all_watertight": all(m.is_watertight for _, m in placed),
            "volumes_mm3": {n: round(float(m.volume), 1) for n, m in placed}}


def write_3mf(placed, path, title):
    meta = {"Title": title, "Designer": "Tico Hannan", "Copyright": "Tico Hannan", "LicenseTerms": "BSD-3-Clause",
            "Application": "rot3u-robots"}
    out = ['<?xml version="1.0" encoding="UTF-8"?>', f'<model unit="millimeter" xml:lang="en-US" xmlns="{NS}">']
    out += [f' <metadata name="{k}">{v}</metadata>' for k, v in meta.items()]
    out.append(' <resources>')
    for i, (name, m) in enumerate(placed, 1):
        m.merge_vertices()
        out += [f'  <object id="{i}" type="model" name="{name}">', '   <mesh>', '    <vertices>']
        out += [f'     <vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in m.vertices]
        out += ['    </vertices>', '    <triangles>']
        out += [f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces]
        out += ['    </triangles>', '   </mesh>', '  </object>']
    out += [' </resources>', ' <build>'] + [f'  <item objectid="{i}"/>' for i in range(1, len(placed) + 1)]
    out += [' </build>', '</model>']
    ct = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
          '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
          '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ct)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", "\n".join(out) + "\n")
    return path


SECOND = [("magnet_cup", "magnet_cup.stl"), ("t40b_1", "t40.stl"), ("t40b_2", "t40.stl")]
COLORS = [("T40B red body, white ring", "t40.stl"), ("T40B white body, red ring", "t40.stl")]
PLATES = {"colors": (COLORS, HERE / "stl", "T40 rev B, two-color set: one of each"),
          "first": (FIRST, HERE / "releases" / "v0.3.0", "magnet hanger and T40: first print"),
          "second": (SECOND, HERE / "stl", "cone cup and T40 rev B: second print")}


def main(which="first"):
    names, src, title = PLATES[which]
    parts = [(n, trimesh.load(next(src.glob(f.replace(".stl", "*.stl"))) if which == "first" else src / f)) for n, f in names]
    placed = layout(parts)
    res = check(placed)
    path = write_3mf(placed, HERE / "plates" / f"{which}_print.3mf", title)
    back = trimesh.load(path, force="scene")
    res["objects_read_back"] = len(back.geometry)
    (HERE / "plates" / f"{which}_print.json").write_text(json.dumps(res, indent=1) + "\n")
    print(path, json.dumps(res))


if __name__ == "__main__":
    import sys
    main(sys.argv[1] if len(sys.argv) > 1 else "first")
