"""Checker, screw and coil checks (DD-MAG MP-1..MP-3). Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import dataclasses
import math
from pathlib import Path

from magpick import parts, study

C = study.load_constraints(Path(__file__).resolve().parent.parent / "constraints" / "checkers_magnet.json")


def test_s40_volume_and_height():
    prof, z = parts.shoulder_profile(**{k: v for k, v in C["checker"].items() if not k.startswith("_")})
    V, Vs = parts.piece_volumes(prof, 1.2)
    assert abs(V - 5659.5) < 0.005 * 5659.5          # stackable-pieces value (with chamfers)
    assert abs(z["H"] - 22.13) < 0.01 and abs(z["solid_axis"] - 11.5) < 0.01
    assert 0.3 * V < Vs < 0.6 * V


def test_mass_range_is_plausible():
    W = study.weight_table(C)
    assert 2.5 < W["lightest_g"] < 3.5 and 7.0 < W["heaviest_g"] < 8.0
    solid = [r for r in W["rows"] if r["infill"] == 1.0 and r["screw"] == "none"][0]
    assert abs(solid["mass_g"] - 5675.3 * 0.00124) < 0.02


def test_screw_masses():
    assert abs(parts.make_screw("M3", 10, "grub").mass - 0.395) < 0.01
    assert abs(parts.make_screw("M2", 10, "grub").mass - 0.162) < 0.01
    assert parts.make_screw("M3", 8, "pan").total_length == 10.4


def test_tip_fit_rules():
    fit = {t["screw"]: t for t in study.tip_fit(C)}
    assert fit["M2x10 grub"]["unchanged_piece"] and fit["M2x8 pan"]["unchanged_piece"]
    assert not fit["M3x8 pan"]["unchanged_piece"] and abs(fit["M3x8 pan"]["lower_tip_by_mm"] - 0.6) < 0.05
    assert all(t["length_ok"] for t in fit.values())


def test_ampere_turns_depend_on_power_not_wire_gauge():
    w = parts.Winding(2.9, 5.6, 10.5, 70.0, fill=0.5)
    thick = dataclasses.replace(w, resistance=7.0)          # same window, 10 x less resistance
    v2 = 5.0 / math.sqrt(10)                                # same power
    assert abs(w.ampere_turns(5.0) - thick.ampere_turns(v2)) < 1e-6 * w.ampere_turns(5.0)
    assert abs(w.ampere_turns(5.0) - 105.0) < 3.0


def test_voice_coil_cannot_take_the_supply():
    mags = parts.load_magnets(C)
    assert mags["earbud_coil"].winding.heating_rate(5.6) > 100      # K/s
    assert mags["speaker_coil"].winding.heating_rate(5.6) > 50
    assert mags["P20_15_5V"].winding.heating_rate(5.6) < 1
