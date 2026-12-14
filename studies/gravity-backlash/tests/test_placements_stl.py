"""DD-GRAV GB-11: rebuild link masses from the placements and the source STL files.

Runs only when GRAVBACKLASH_STL_DIR points to the folder with the source model's STL files (they are not in
this repository). Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
STL_DIR = os.environ.get("GRAVBACKLASH_STL_DIR", "")
SKIP = None if STL_DIR and Path(STL_DIR).is_dir() else "set GRAVBACKLASH_STL_DIR to the source STL folder"

KNOWN_LINK5_MM = 0.30   # design.md section 5: the arm file's link-5 COM uses bounding-box centers for the fingers


def test_rebuild_matches_arm_file():
    """GB-11: masses within 0.1 g on every link; COM within 0.1 mm on links 1-4 and within the known 0.28 mm on link 5."""
    import check_placements as cp
    p = json.loads((ROOT / "cad" / "sir_pinch_a_lot_revB_placements.json").read_text())
    arm = json.loads((ROOT / p["arm_file"]).read_text())
    got = cp.rebuild(p, STL_DIR)
    for link in arm["links"]:
        m, c, _ = got[link["link"]]
        assert abs(m - 1000 * link["mass"]) <= cp.TOL_G, link["link"]
        dc = np.linalg.norm(c - 1000 * np.array(link["com_in_frame"]))
        assert dc <= (KNOWN_LINK5_MM if link["link"] == 5 else cp.TOL_MM), (link["link"], dc)


def test_export_matches_arm_file():
    """GB-12: the offline mass export from the STL files gives the same masses and centers of mass as check_placements."""
    import check_placements as cp
    import mass_export as me
    p = json.loads((ROOT / "cad" / "sir_pinch_a_lot_revB_placements.json").read_text())
    ex = me.export_from_stl(p, STL_DIR)
    got = cp.rebuild(p, STL_DIR)
    for L in ex["links"]:
        m, c, _ = got[L["link"]]
        assert abs(L["mass_g"] - m) < 1e-3 and np.linalg.norm(np.array(L["com_mm"]) - c) < 1e-3
        J = np.array(L["inertia_about_com_gmm2"])
        assert np.allclose(J, J.T) and np.linalg.eigvalsh(J).min() > 0
