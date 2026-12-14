"""DD-GRAV GB-12: mass export, arm file from an export, comparison (no STL files needed).
Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import copy
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
import arm_from_export as afe  # noqa: E402
import compare_arms as ca  # noqa: E402
import mass_export as me  # noqa: E402

from gravbacklash import ArmModel  # noqa: E402

BASE = ROOT / "arms" / "rot3u_sir_pinch_a_lot_revB.json"


def _box_mesh(size, offset):
    v = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return (v * size + offset)[np.array(f)]


def _export_from_arm(arm):
    """An export holding exactly the arm file's links (what a perfect CAD export would give)."""
    return {"format": me.FORMAT, "arm": arm["arm"], "rev": arm["rev"],
            "units": {"mass": "g", "length": "mm", "inertia": "g*mm^2"},
            "source": "test", "method": "test",
            "links": [{"link": L["link"], "mass_g": 1000 * L["mass"],
                       "com_mm": [1000 * v for v in L["com_in_frame"]],
                       "inertia_about_com_gmm2": (np.array(L["inertia_about_com"]) * 1e9).tolist(),
                       "parts": L["parts"]} for L in arm["links"]]}


def test_tetra_inertia_of_a_box():
    """GB-12: volume, center of mass and inertia of a closed mesh equal the closed form for a box."""
    size, off = np.array([2.0, 3.0, 4.0]), np.array([5.0, -1.0, 7.0])
    vol, com, J = me.solid_props(_box_mesh(size, off))
    assert abs(vol - 24) < 1e-9 and np.allclose(com, off + size / 2)
    assert np.allclose(J, me.box_inertia(24.0, size))
    # carried by a rotation: J' = R J R^T, and combine() of two halves gives the whole
    a = (12.0, np.array([1.0, 0, 0]), me.box_inertia(12.0, [2, 2, 2]))
    b = (12.0, np.array([3.0, 0, 0]), me.box_inertia(12.0, [2, 2, 2]))
    m, c, Jc = me.combine([a, b])
    assert m == 24 and np.allclose(c, [2, 0, 0]) and np.allclose(Jc, me.box_inertia(24.0, [4, 2, 2]))


def test_arm_from_export_round_trip():
    """GB-12: an export of the arm file's own links gives back the same links; dh, calibration and backlash are copied."""
    base = json.loads(BASE.read_text())
    arm = afe.arm_from_export(_export_from_arm(base), base, "0" * 64, "x.json")
    for k in ("dh", "calibration", "backlash", "gravity_frame0", "format"):
        assert arm[k] == base[k]
    for a, b in zip(arm["links"], base["links"]):
        assert np.allclose(a["com_in_frame"], b["com_in_frame"], atol=1e-9)
        assert abs(a["mass"] - b["mass"]) < 1e-9
        assert np.allclose(a["inertia_about_com"], b["inertia_about_com"], rtol=1e-5)
    p = Path(__file__).resolve().parent / "_tmp_arm.json"
    try:
        p.write_text(json.dumps(arm))
        m1, m0 = ArmModel(p), ArmModel(BASE)
        q = [10, 60, -70, -60, 0]
        assert np.allclose(m1.gravity_torque(q), m0.gravity_torque(q), atol=1e-9)
    finally:
        p.unlink(missing_ok=True)


def test_arm_from_export_refuses_bad_exports():
    """GB-12: wrong format, a missing link and a non-physical inertia are refused."""
    base = json.loads(BASE.read_text())
    good = _export_from_arm(base)
    bad = []
    e = copy.deepcopy(good); e["format"] = "other"; bad.append(e)
    e = copy.deepcopy(good); e["links"] = e["links"][:4]; bad.append(e)
    e = copy.deepcopy(good); e["links"][2]["inertia_about_com_gmm2"] = [[1, 0, 0], [0, 1, 0], [0, 0, 5]]; bad.append(e)
    e = copy.deepcopy(good); e["links"][1]["inertia_about_com_gmm2"][0][1] += 500; bad.append(e)
    e = copy.deepcopy(good); e["units"]["mass"] = "kg"; bad.append(e)
    for e in bad:
        try:
            afe.arm_from_export(e, base)
        except ValueError:
            continue
        raise AssertionError("accepted a bad export")


def test_compare_flags():
    """GB-12: a 3.5 mm center-of-mass move and a 2.5 deg flip move are flagged; small ones are not."""
    base = json.loads(BASE.read_text())
    moved = copy.deepcopy(base)
    moved["links"][3]["com_in_frame"][0] += 0.0035
    moved["links"][1]["com_in_frame"][1] += 0.001
    s = json.loads((ROOT / "results" / "reference" / "summary.json").read_text())
    s2 = copy.deepcopy(s)
    s2["tau4_flip_approach_deg"]["roll_A"] = [s["tau4_flip_approach_deg"]["roll_A"][0] + 2.5]
    s2["test_sweep_flips_deg"]["C1_tau2"] = [s["test_sweep_flips_deg"]["C1_tau2"][0] + 0.5]
    links, flips, flags = ca.compare(base, moved, s, s2)
    assert len(flags) == 2 and flags[0].startswith("link 4") and "roll A" in flags[1]
    assert abs(links[3]["dist_mm"] - 3.5) < 1e-6
    assert ca.compare(base, base, s, s)[2] == []
    assert "Flags: none" in ca.report("a", "b", *ca.compare(base, base, s, s))


def test_hash_ignores_line_endings():
    """GB-9, GB-12: the recorded SHA-256 is the same for a CRLF and an LF copy of a file."""
    lf = BASE.read_bytes().replace(b"\r\n", b"\n")
    assert afe.sha256_lf(lf) == afe.sha256_lf(lf.replace(b"\n", b"\r\n"))
