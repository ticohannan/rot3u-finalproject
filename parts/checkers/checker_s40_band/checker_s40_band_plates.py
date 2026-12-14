"""Print plates of sw-parts:checker_s40_band (checker_s40 test pieces with a color band).

The geometry is checker_s40 unchanged, built from specs/checker_s40.json with build123d (spec
origin, no SolidWorks). The color bands are not geometry: they are filament changes by
height, set in Bambu Studio with a height range modifier per piece (see the request and
report). This script writes the plates and the numbers the report quotes:

  results/checker_s40_band/plate1_AAB.3mf   pieces A, A, B (red body)
  results/checker_s40_band/plate2_C.3mf     piece C (white body, red band)
  results/checker_s40_band/plate3_D.3mf     piece D (white, no band)
  results/checker_s40_band/plates.json      volumes, band volumes, layers, plate checks
  results/checker_s40_band/preview.png      the five pieces in their colors

Run from the kit folder:
  kit workspaces/sw-parts/scripts/checker_s40_band_plates.py
(or with the kit on PYTHONPATH: python scripts/checker_s40_band_plates.py --kit <kit folder>)
"""
import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
WS = HERE.parent
ap = argparse.ArgumentParser()
ap.add_argument("--kit", default=str(HERE.parents[2]), help="sw-claude-kit folder")
ap.add_argument("--layer", type=float, default=0.2, help="layer height, mm")
ap.add_argument("--first", type=float, default=0.2, help="first layer height, mm")
args = ap.parse_args()
sys.path.insert(0, args.kit)

from build123d import Box, Pos  # noqa: E402

from partspec import b3d, fab  # noqa: E402
from partspec import spec as specmod  # noqa: E402

SPEC = WS / "specs" / "checker_s40.json"
OUT = WS / "results" / "checker_s40_band"
CAD_VOLUME = 5659.463          # checker_s40 report (SolidWorks = build123d)
GAP = 10.0
ENVELOPE = (235.5, 256, 256)   # x2d: a two-material print uses the right head's envelope

# piece: body color, band color, band z range (mm, from the bottom face)
PIECES = {
    "A": ("red", "white", (10.0, 12.0)),
    "B": ("red", "white", (11.0, 12.0)),
    "C": ("white", "red", (10.0, 12.0)),
    "D": ("white", None, None),
}
PLATES = [("plate1_AAB", ["A1", "A2", "B"]), ("plate2_C", ["C"]), ("plate3_D", ["D"])]
FILAMENT = {"red": 1, "white": 2}


def layer_of(z):
    """1-based number of the layer whose top is at z (first layer 0..first)."""
    return 1 + round((z - args.first) / args.layer)


def band_volume(solid, z0, z1):
    return (solid & Pos(0, 0, (z0 + z1) / 2) * Box(40, 40, z1 - z0)).volume


sp = specmod.load(SPEC)
res = b3d.build(sp)
solid = res.solid
verts, faces = solid.tessellate(0.01, math.radians(5.0))
tris = [tuple(tuple(verts[i]) for i in f) for f in faces]
tris = fab.print_frame(tris, "-Z", 0, "min")
mesh = fab.mesh_report(tris)
top = mesh["max"][2]

pieces = {}
for key, (body, band, rng) in PIECES.items():
    info = {"body": body, "band": band, "filament_body": FILAMENT[body]}
    if rng:
        z0, z1 = rng
        info.update({
            "band_z_mm": [z0, z1],
            "band_layers": [layer_of(z0) + 1, layer_of(z1)],
            "body_again_from_layer": layer_of(z1) + 1,
            "filament_band": FILAMENT[band],
            "band_volume_mm3": round(band_volume(solid, z0, z1), 3),
        })
    pieces[key] = info

plates = []
OUT.mkdir(parents=True, exist_ok=True)
for name, items in PLATES:
    placed = fab.plate_layout([(n, tris) for n in items], ENVELOPE[:2], GAP)
    path = fab.write_3mf_objects(placed, OUT / f"{name}.3mf", name,
                                 {"Designer": "Tico Hannan", "Copyright": "Tico Hannan",
                                  "LicenseTerms": "BSD-3-Clause", "Application": "sw-parts"})
    back = fab.read_3mf_objects(path)
    checks = fab.check_plate(back, ENVELOPE, GAP)
    plates.append({"file": path.name, "objects": [n for n, _ in back],
                   "volumes_mm3": [round(fab.mesh_report(t)["volume_mm3"], 3) for _, t in back],
                   "checks": checks})

summary = {
    "origin": "spec", "spec": "specs/checker_s40.json",
    "layer_mm": args.layer, "first_layer_mm": args.first,
    "solid_volume_mm3": round(solid.volume, 3), "cad_volume_mm3": CAD_VOLUME,
    "mesh": mesh, "top_layer": layer_of(top), "shoulder_layer": layer_of(12.0),
    "pieces": pieces, "plates": plates,
}
(OUT / "plates.json").write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")

# preview: profile of each piece, colored by height
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

V = sp.env
R, HC, SH, CT, CB, CH, TIP = V["D"] / 2, V["HC"], V["SH"], V["CT"], V["CB"], V["CONE_H"], V["TIP_D"] / 2
SL, MO, SK, RF = V["SLOPE"], V["MOUTH_D"] / 2, V["SOCK_H"], V["ROOF_D"] / 2
outer = [(MO, 0), (R - CB, 0), (R, CB), (R, HC - CT), (R - CT, HC), (R - SH, HC), (TIP, HC + CH),
         (-TIP, HC + CH), (-(R - SH), HC), (-(R - CT), HC), (-R, HC - CT), (-R, CB), (-(R - CB), 0),
         (-MO, 0), (-RF, SK), (RF, SK)]
COL = {"red": "#c62828", "white": "#f2f2f2"}
fig, ax = plt.subplots(figsize=(10, 3.4))
for i, key in enumerate(["A", "A", "B", "C", "D"]):
    body, band, rng = PIECES[key]
    x0 = i * 32
    poly = [(x + x0, z) for x, z in outer]
    ax.add_patch(Polygon(poly, closed=True, fc=COL[body], ec="#333", lw=0.8))
    if rng:
        clip = Polygon(poly, closed=True, transform=ax.transData)
        bar = ax.fill_between([x0 - 14, x0 + 14], rng[0], rng[1], color=COL[band], lw=0)
        bar.set_clip_path(clip)
        ax.add_patch(Polygon(poly, closed=True, fc="none", ec="#333", lw=0.8))
    ax.text(x0, -2.2, key, ha="center", va="top", fontsize=11)
for z in (10, 11, 12):
    ax.axhline(z, color="#999", lw=0.5, ls=":")
ax.text(-18, 11, "z 10 to 12: layers 51-60 (A, C)\nz 11 to 12: layers 56-60 (B)\nbody color again from layer 61",
        ha="right", va="center", fontsize=8, color="#444")
ax.set_xlim(-70, 4 * 32 + 16)
ax.set_ylim(-5, 24)
ax.set_aspect("equal")
ax.axis("off")
ax.set_title("checker_s40_band: section through the axis, colors by layer", fontsize=10)
fig.tight_layout()
fig.savefig(OUT / "preview.png", dpi=150, bbox_inches="tight")

print(json.dumps({k: summary[k] for k in ("solid_volume_mm3", "top_layer", "shoulder_layer")}))
print(json.dumps(pieces, indent=1))
for p in plates:
    print(p["file"], p["volumes_mm3"], [c["detail"] for c in p["checks"]], all(c["ok"] for c in p["checks"]))
