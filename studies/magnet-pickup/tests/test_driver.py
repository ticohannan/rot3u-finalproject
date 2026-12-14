"""Magnet driver board: the perfboard layout makes the schematic's nets (driver/drawings.py).
Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import importlib.util
from pathlib import Path

_p = Path(__file__).resolve().parent.parent / "driver" / "drawings.py"
_spec = importlib.util.spec_from_file_location("drawings", _p)
drawings = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(drawings)


def test_layout_matches_schematic():
    assert drawings.check() == []


def test_every_schematic_pin_has_a_hole():
    pins = set().union(*drawings.NETS.values())
    assert pins == set(drawings.PINS)


def test_a_wrong_bridge_is_caught():
    saved = drawings.TRACES["GND"]
    try:
        drawings.TRACES["GND"] = saved + [["5C", "6C"]]        # bridge GND to V+
        assert any("joins" in p for p in drawings.check())
    finally:
        drawings.TRACES["GND"] = saved


def test_drawings_are_current():
    d = _p.parent
    assert (d / "layout.svg").read_text(encoding="utf-8") == drawings.layout_svg()
    assert (d / "schematic.svg").read_text(encoding="utf-8") == drawings.schematic_svg()
