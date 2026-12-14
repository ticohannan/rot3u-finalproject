"""Print template: page size, 1:1 scale, and the same base numbers as DD-BASE.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import importlib.util
import json
import re
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
TPL = HERE.parent / "print-template"

try:
    import reportlab  # noqa: F401
    SKIP = None
except ImportError:
    SKIP = "reportlab not installed"


def _module():
    spec = importlib.util.spec_from_file_location("make_servo0_template", TPL / "make_servo0_template.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_template_uses_base_axis_numbers():
    m = _module()
    ref = json.loads((HERE.parent / "results" / "base_axis_refs.json").read_text())["references_G"]
    assert m.SEAM_X == ref["seam_x"]
    assert (m.NEAR_END, m.FAR_END) == (ref["end_edge_near_shaft_y"], ref["end_edge_far_y"])
    assert (m.BACK_HALF[0], m.FRONT_HALF[2]) == (ref["outer_edge_tower_half_x"], ref["outer_edge_open_half_x"])
    assert [h[0] for h in m.HOLES] == [ref["open_half_8mm_holes_x"]] * 3
    assert [h[1] for h in m.HOLES] == ref["open_half_8mm_holes_y"]


def _labels(pdf):
    """Centre x (pt) of each text label, read from the PDF content stream."""
    data = Path(pdf).read_bytes()
    import zlib
    out = []
    for raw in re.findall(rb"stream\r?\n(.*?)endstream", data, re.S):
        try:
            text = zlib.decompress(raw)
        except zlib.error:
            text = raw
        out.append(text.decode("latin-1"))
    return "\n".join(out)


def test_page_letter_and_1_to_1():
    m = _module()
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "t.pdf"
        m.main(["--out", str(out)])
        data = out.read_bytes()
        assert b"/MediaBox [ 0 0 612 792 ]" in data
        assert b"/Rotate" not in data or b"/Rotate 0" in data
    # mapping: 100 mm in G is 100 mm on the page, origin 10 mm from the 1 in margin, mid-height
    x0, y0 = m.P(0, 0)
    x1, y1 = m.P(100, 100)
    assert abs((x1 - x0) - 100 * 72 / 25.4) < 1e-6 and abs((y1 - y0) - 100 * 72 / 25.4) < 1e-6
    assert abs(m.OX - 35.4) < 1e-9 and abs(m.OY - 139.7) < 1e-9


def test_prescale_written():
    from reportlab import rl_config
    rl_config.pageCompression = 0        # plain content stream, so the scale can be read
    rl_config.useA85 = 0
    m = _module()
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "t.pdf"
        m.main(["--out", str(out), "--measured-x", "96", "--measured-y", "96"])
        ops = re.findall(r"([-\d.]+) 0 0 ([-\d.]+) [-\d.]+ [-\d.]+ cm", _labels(out))
        assert any(abs(float(a) - 100 / 96) < 1e-4 and abs(float(b) - 100 / 96) < 1e-4 for a, b in ops), ops
