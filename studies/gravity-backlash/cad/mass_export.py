"""Per-link mass export (format "gravbacklash-massexport 1", design DD-GRAV GB-12).

A mass export holds, for links 1-5, the mass, the center of mass and the inertia about the center of mass,
each in that link's own DH frame at the home pose, in g, mm and g*mm^2. Two tools write it:

* the SolidWorks route (sw-parts `scripts/rot3u_mass_model.py`, Mass Properties per link relative to one
  coordinate system per DH frame), and
* this module, offline, from the placements file and the source STL files (`python cad/mass_export.py
  <STL folder> <out.json>`), which gives the values the SolidWorks route should reproduce.

`cad/arm_from_export.py` turns an export into an arm file.

Offline method: every closed STL is a uniform solid (volume x density; center of mass and inertia by signed
tetrahedra). A part with a mass override (the MG996R, whose STL is not closed) is a uniform box with the override mass,
centred at the override's center of mass: the servo case, 19.7 x 40.7 x 42.9 mm along the STL's x, y, z
(the size the arm file's inertias were made with; the STL's bounding box, 20 x 52 x 43.25, adds the ears). Point masses carry no
inertia of their own. Needs numpy only; the STL files are not part of this repository.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import check_placements as cp  # noqa: E402

FORMAT = "gravbacklash-massexport 1"
OVERRIDE_BOX_MM = {"mg996r_servo.stl": (19.7, 40.7, 42.9)}   # servo case, STL axes


def solid_props(tri):
    """Volume (mm^3), center of mass (mm) and inertia about it per unit density (mm^5) of a closed mesh."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))           # 6 x signed tetra volume
    vol = det.sum() / 6.0
    com = (det[:, None] * (a + b + c)).sum(0) / (24.0 * vol)
    # second moments about the origin: integral of x_i x_j over each tetra (origin, a, b, c)
    s = a + b + c
    P = np.einsum("n,ni,nj->ij", det, s, s) + sum(np.einsum("n,ni,nj->ij", det, v, v) for v in (a, b, c))
    P /= 120.0
    P -= vol * np.outer(com, com)                            # about the center of mass
    inertia = np.trace(P) * np.eye(3) - P
    return vol, com, inertia


def box_inertia(mass, size):
    x, y, z = size
    return mass / 12.0 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])


def part_props(placements, stl_dir, src, cache):
    """(mass g, COM mm, inertia about COM g*mm^2) of one source part in its own STL coordinates."""
    if src not in cache:
        tri = cp.read_stl(Path(stl_dir) / src)
        over = placements["mass_overrides"].get(src)
        if over:
            pts = tri.reshape(-1, 3)
            size = OVERRIDE_BOX_MM.get(src, pts.max(0) - pts.min(0))
            m = over["mass_g"]
            cache[src] = (m, np.array(over["com_stl_mm"], float), box_inertia(m, size))
        else:
            vol, com, J = solid_props(tri)
            rho = placements["materials"][src] / 1000.0      # g/mm^3
            cache[src] = (vol * rho, com, J * rho)
    return cache[src]


def combine(items):
    """items: (mass, COM, inertia about COM) in one frame -> the same for the sum."""
    m = sum(x[0] for x in items)
    c = sum(x[0] * x[1] for x in items) / m
    J = np.zeros((3, 3))
    for mi, ci, Ji in items:
        d = ci - c
        J += Ji + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, c, J


def to_frame(T, items):
    """Carry (mass, COM, inertia) items by the rigid transform T (4x4)."""
    R, t = T[:3, :3], T[:3, 3]
    return [(m, R @ c + t, R @ J @ R.T) for m, c, J in items]


def export_from_stl(placements, stl_dir):
    T0 = cp.link_frames(placements)
    cache, per_link, names = {}, {}, {}
    for inst in placements["instances"]:
        m, c, J = part_props(placements, stl_dir, inst["source"], cache)
        per_link.setdefault(inst["link"], []).extend(to_frame(np.array(inst["T"], float), [(m, c, J)]))
        names.setdefault(inst["link"], []).append(inst["source"].rsplit(".", 1)[0])
    for pm in placements["point_masses"]:
        per_link.setdefault(pm["link"], []).extend(
            to_frame(T0[pm["link"]], [(pm["mass_g"], np.array(pm["position_mm"], float), np.zeros((3, 3)))]))
        names.setdefault(pm["link"], []).append(pm["name"])
    links = []
    for L in range(1, 6):
        m, c0, J0 = combine(per_link[L])
        (_, c, J), = to_frame(np.linalg.inv(T0[L]), [(m, c0, J0)])
        parts = sorted({n: names[L].count(n) for n in names[L]}.items())
        links.append({"link": L, "mass_g": round(m, 4), "com_mm": [round(v, 4) for v in c],
                      "inertia_about_com_gmm2": [[round(v, 1) for v in row] for row in J],
                      "parts": [f"{n} x{k}" for n, k in parts]})
    return {
        "format": FORMAT,
        "arm": placements["arm"], "rev": placements["rev"],
        "units": {"mass": "g", "length": "mm", "inertia": "g*mm^2"},
        "frames": "each link in its own DH frame at the home pose (all theta* = 0); inertia about the center "
                  "of mass, axes parallel to that frame",
        "source": "offline: placements file + source STL files (cad/mass_export.py)",
        "method": "closed STL = uniform solid, volume x density; MG996R = uniform 19.7 x 40.7 x 42.9 mm box of "
                  "the override mass; point masses without inertia",
        "excluded": ["link 0 (base)"],
        "links": links,
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("stl_dir")
    ap.add_argument("out")
    ap.add_argument("--placements", default=str(HERE / "sir_pinch_a_lot_revB_placements.json"))
    a = ap.parse_args(argv)
    ex = export_from_stl(json.loads(Path(a.placements).read_text()), a.stl_dir)
    Path(a.out).write_text(json.dumps(ex, indent=2) + "\n")
    for L in ex["links"]:
        print(f"link {L['link']}: {L['mass_g']:9.3f} g  COM {L['com_mm']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
