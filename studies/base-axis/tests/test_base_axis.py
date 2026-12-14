"""Tests for base_axis.py. Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import json
import os
import re
from pathlib import Path

import base_axis as ba

HERE = Path(__file__).resolve().parent.parent


def test_design_axis():
    axis, _ = ba.design_axis()
    assert abs(axis[0] - (-1.75)) < 1e-9 and abs(axis[1] - (-9.5)) < 1e-9


def test_references_are_consistent():
    axis, _ = ba.design_axis()
    r = ba.references(axis)
    assert abs(r["seam_x"] - 1.75) < 1e-9
    assert abs(r["open_half_8mm_holes_x"] - 31.25) < 1e-9
    assert r["open_half_8mm_holes_y"] == [-25.5, 9.5, 44.5]
    assert abs(r["end_edge_far_y"] - r["end_edge_near_shaft_y"] - 90.0) < 1e-9
    assert abs(r["outer_edge_open_half_x"] - r["outer_edge_tower_half_x"] - 84.0) < 1e-9


def test_committed_results_match_design():
    out = json.loads((HERE / "results" / "base_axis_refs.json").read_text())
    axis, _ = ba.design_axis()
    assert out["axis_P"] == axis.tolist()
    assert out["references_G"] == json.loads(json.dumps(ba.references(axis)))


def test_viewer_uses_the_same_numbers():
    html = (HERE / "viewer" / "index.html").read_text(encoding="utf-8")
    m = re.search(r"const AX = \[([-\d.]+), ([-\d.]+)\]", html)
    assert m and (float(m.group(1)), float(m.group(2))) == (-1.75, -9.5)
    for n in ["+1.75", "+31.25", "−25.5", "+44.5", "−35.5", "+54.5", "−40.25", "+43.75"]:
        assert n in html, n


def test_committed_cad_route_agrees_with_design():
    cad = json.loads((HERE / "results" / "base_axis_refs.json").read_text())["cad"]
    for p in cad["axis_P_snapped_at_ends"]:
        assert abs(p[0] + 1.75) < 0.5 and abs(p[1] + 9.5) < 0.5
    for j in cad["bolted_joints"].values():
        assert j["coaxial_holes"] >= 4 and j["max_spread_mm"] < 0.3
    for c in cad["part_checks"].values():
        assert abs(c["volume_mm3"] / c["volume_brep_mm3"] - 1) < 0.005


SW = os.environ.get("BASE_AXIS_SW_PARTS", "")
PL = HERE.parent / "gravity-backlash" / "cad" / "sir_pinch_a_lot_revB_placements.json"


def test_cad_route_rerun():
    if not (SW and Path(SW).is_dir()):
        print("  (skipped: set BASE_AXIS_SW_PARTS to an sw-parts checkout)")
        return
    cad = ba.cad_route(SW, PL)
    ref = json.loads((HERE / "results" / "base_axis_refs.json").read_text())["cad"]
    assert cad["axis_P_snapped"] == ref["axis_P_snapped"]
