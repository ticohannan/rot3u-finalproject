"""Make an arm file from a mass export (design DD-GRAV GB-12).

    python cad/arm_from_export.py <export.json> arms/<new arm file>.json
    python cad/arm_from_export.py <export.json> <out> --base arms/rot3u_sir_pinch_a_lot_revB.json

`dh`, `calibration` and `backlash` (and the arm's identity, units and gravity) are copied from the base arm
file; `links` come from the export (g, mm, g*mm^2 converted to kg, m, kg*m^2); `method`, `source_geometry`
and `excluded` say where the new masses came from. The export is refused if its format, links or inertias are
wrong. Needs only the standard library and numpy.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
EXPORT_FORMAT = "gravbacklash-massexport 1"
DEFAULT_BASE = HERE.parent / "arms" / "rot3u_sir_pinch_a_lot_revB.json"
COPIED = ["format", "arm", "rev", "wrist_camera", "units", "gravity_frame0", "dh", "calibration", "backlash"]


def sha256_lf(raw: bytes) -> str:
    """SHA-256 of a text file with CRLF line endings read as LF: the same on Windows and Linux checkouts."""
    return hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()


def check_export(ex):
    """Raise ValueError if the export is not usable."""
    if ex.get("format") != EXPORT_FORMAT:
        raise ValueError(f"format is {ex.get('format')!r}, expected {EXPORT_FORMAT!r}")
    u = ex.get("units", {})
    if (u.get("mass"), u.get("length"), u.get("inertia")) != ("g", "mm", "g*mm^2"):
        raise ValueError(f"units must be g, mm, g*mm^2, got {u}")
    links = sorted(L["link"] for L in ex.get("links", []))
    if links != [1, 2, 3, 4, 5]:
        raise ValueError(f"links must be 1..5 once each, got {links}")
    for L in ex["links"]:
        n = L["link"]
        if not L["mass_g"] > 0:
            raise ValueError(f"link {n}: mass must be positive")
        if len(L["com_mm"]) != 3:
            raise ValueError(f"link {n}: com_mm needs 3 values")
        J = np.array(L["inertia_about_com_gmm2"], float)
        if J.shape != (3, 3) or not np.allclose(J, J.T, rtol=1e-6, atol=1e-3 * max(1.0, abs(J).max())):
            raise ValueError(f"link {n}: inertia must be a symmetric 3x3")
        ev = np.linalg.eigvalsh(J)
        tol = 1e-6 * ev.max()
        if ev.min() <= 0 or ev[2] > ev[0] + ev[1] + tol:
            raise ValueError(f"link {n}: inertia is not a rigid body's (principal moments {ev.round(1)})")


def arm_from_export(ex, base, export_sha256="", export_name=""):
    check_export(ex)
    arm = {k: base[k] for k in COPIED if k in base}
    if (ex.get("arm"), ex.get("rev")) != (base.get("arm"), base.get("rev")):
        raise ValueError(f"export is for {ex.get('arm')!r} rev {ex.get('rev')!r}, base arm file for "
                         f"{base.get('arm')!r} rev {base.get('rev')!r}")
    names = {L["link"]: L for L in base["links"]}
    arm["links"] = []
    for L in sorted(ex["links"], key=lambda x: x["link"]):
        n = L["link"]
        entry = {
            "link": n,
            "name": names.get(n, {}).get("name", f"link {n}"),
            "mass": round(L["mass_g"] / 1000.0, 8),
            "com_in_frame": [round(v / 1000.0, 8) for v in L["com_mm"]],
            "frame": f"DH frame {n}",
            "inertia_about_com": [[float(f"{v * 1e-9:.6g}") for v in row] for row in L["inertia_about_com_gmm2"]],
            "parts": list(L.get("parts", [])),
            "confidence": L.get("confidence", ex.get("source", "")),
        }
        arm["links"].append(entry)
    arm["excluded"] = list(ex.get("excluded") or base.get("excluded", []))
    arm["source_geometry"] = base.get("source_geometry", "")
    arm["method"] = ex.get("method", "")
    arm["mass_export"] = {"file": export_name, "sha256": export_sha256, "source": ex.get("source", "")}
    return arm


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("export")
    ap.add_argument("out")
    ap.add_argument("--base", default=str(DEFAULT_BASE), help="arm file to copy dh, calibration, backlash from")
    a = ap.parse_args(argv)
    raw = Path(a.export).read_bytes()
    try:
        arm = arm_from_export(json.loads(raw), json.loads(Path(a.base).read_text()),
                              sha256_lf(raw), Path(a.export).name)
    except ValueError as e:
        print(f"refused: {a.export}: {e}", file=sys.stderr)
        return 2
    Path(a.out).write_text(json.dumps(arm, indent=2) + "\n")
    print(f"wrote {a.out} ({len(arm['links'])} links, base {Path(a.base).name})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
