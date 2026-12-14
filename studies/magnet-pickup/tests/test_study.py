"""Study-level checks against the reference run (DD-MAG MP-7, MP-11). Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import json
from pathlib import Path

from magpick import parts, report, study

ROOT = Path(__file__).resolve().parent.parent
C = study.load_constraints(ROOT / "constraints" / "checkers_magnet.json")
REF = json.loads((ROOT / "results" / "reference" / "results.json").read_text(encoding="utf-8"))
MAGS = parts.load_magnets(C)
MAT = study.screw_material(C)


def _ref(magnet, screw):
    return [h for h in REF["hold"] if h["magnet"] == magnet and h["screw"] == screw][0]


def test_quick_grid_reproduces_reference_within_8_percent():
    for magnet, name in (("P20_15_5V", ("M3", 10, "grub")), ("relay_coil_core", ("M2", 10, "grub")),
                         ("mini_P10_10_6V", ("M3", 8, "pan"))):
        s = parts.make_screw(*name, MAT)
        at = study.ampere_turn_cases(C, MAGS[magnet], C["supply"]["volts"])["nominal"]
        F = study.hold_force(MAGS[magnet], s, C["requirement"]["contact_gap_mm"], at, grid="quick")["F"]
        ref = _ref(magnet, s.name)["F_contact_nominal"]
        assert abs(F - ref) < 0.08 * ref, (magnet, s.name, F, ref)


def test_conclusions_of_the_reference_run():
    req = REF["requirement"]
    # voice coils: under 5 % of the weight at a current they survive, with or without an iron core
    for k in ("earbud_coil", "earbud_coil_on_pin", "speaker_coil", "speaker_coil_on_bolt"):
        assert all(h["margin_heaviest_low"] < 0.05 for h in REF["hold"] if h["magnet"] == k)
    # the open relay core does not carry the heaviest piece; the pot magnet meets the factor with M3 x 10
    assert all(h["F_contact_nominal"] < req["weight_single_N"][1] for h in REF["hold"] if h["magnet"] == "relay_coil_core")
    assert _ref("P20_15_5V", "M3x10 grub")["meets"]
    assert "P20_15_5V" in REF["magnets_meeting_single"]


def test_king_needs_the_screws_almost_touching():
    rows = [s for s in REF["stack"] if s["magnet"] == "P20_15_5V" and s["screw"] == "M3 pan"]
    by_gap = {round(s["gap_between_screws_mm"], 2): s for s in rows}
    assert by_gap[0.1]["ok"] and by_gap[0.1]["margin_lower"] > 3
    assert by_gap[0.5]["margin_lower"] < 1.0 and by_gap[2.0]["margin_lower"] < 0.2


def test_stack_force_quick():
    up = parts.make_screw("M3", 11.9 - 2.4, "pan", MAT)
    at = study.ampere_turn_cases(C, MAGS["P20_15_5V"], C["supply"]["volts"])["nominal"]
    f = study.hold_force(MAGS["P20_15_5V"], up, 0.05, at, lower=up, pitch=12.0, grid="quick")
    ref = [s for s in REF["stack"] if s["magnet"] == "P20_15_5V" and s["screw"] == "M3 pan" and s["total_length_mm"] == 11.9][0]
    assert abs(f["F_lower"] - ref["F_lower"]) < 0.10 * ref["F_lower"]
    assert f["F_both"] > f["F_lower"] > 0


def test_soft_screw_lets_go_hard_screw_may_not():
    soft = [r for r in REF["release"] if r["steel"].startswith("zinc")]
    hard = [r for r in REF["release"] if r["steel"].startswith("hardened") and r["contact"] == "bare"]
    light = REF["requirement"]["weight_single_N"][0]
    assert max(r["F_residual"] for r in soft) < 0.05 * light
    assert max(r["F_residual"] for r in hard) > 0.25 * light


def test_report_and_compare():
    md = report.markdown(REF)
    assert "Holding force on one checker" in md and "P20_15_5V" in md
    assert report.compare(REF, REF) == 0
