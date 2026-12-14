"""Magnet driver board: netlist, perfboard layout, and the two drawings (schematic.svg, layout.svg).

    python drawings.py            check the layout against the schematic and rewrite both SVGs
    python drawings.py --check    check only

The layout is a 7 x 10 hole patch of 0.1 in perfboard: columns 1-7 left to right, rows A-J top to
bottom, seen from the component side. The check joins every hole a solder-side path runs through,
then compares the resulting nets with the schematic's netlist, and lists neighbouring holes that belong
to different nets (the places where a solder bridge would short two nets).
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROWS = "ABCDEFGHIJ"
COLS = range(1, 8)

# ---------------------------------------------------------------- schematic netlist
NETS = {
    "PWM": {"J1.1", "R1.1"},
    "GATE": {"R1.2", "R2.1", "Q1.G"},
    "GND": {"J1.3", "R2.2", "Q1.S"},
    "V+": {"J1.2", "D1.K", "J2.1"},
    "DRAIN": {"Q1.D", "D1.A", "J2.2"},
}

PARTS = {
    "J1": "3-pin male header, 0.1 in: 1 PWM, 2 V+, 3 GND (PCA9685 channel order)",
    "R1": "220 ohm, 1/4 W (gate series resistor)",
    "R2": "100 k, 1/4 W (gate pull-down)",
    "Q1": "IRLB3813PBF logic-level N-MOSFET, TO-220: G, D, S",
    "D1": "1N4007 (K = stripe, to V+; A to drain)",
    "J2": "2-pin header or the magnet's leads: 1 M+, 2 M-",
}

# ---------------------------------------------------------------- layout (component side)
PINS = {
    "J1.1": "1B", "J1.2": "2B", "J1.3": "3B",
    "R1.1": "1C", "R1.2": "1G",
    "R2.1": "1H", "R2.2": "5H",
    "Q1.G": "1I", "Q1.D": "2I", "Q1.S": "3I",
    "D1.K": "6D", "D1.A": "6H",
    "J2.1": "7E", "J2.2": "7F",
}

# solder-side paths: corner holes, joined by straight runs through every hole between them
TRACES = {
    "PWM": [["1B", "1C"]],
    "GATE": [["1G", "1H", "1I"]],
    "GND": [["3B", "3C", "5C", "5I", "3I"]],
    "V+": [["2B", "2A", "6A", "6D", "7D", "7E"]],
    "DRAIN": [["2I", "2J", "6J", "6H", "7H", "7F"]],
}


def hole(s):
    c, r = int(s[0]), s[1]
    if c not in COLS or r not in ROWS:
        raise ValueError(f"hole {s} is off the board")
    return c, ROWS.index(r)


def name(h):
    return f"{h[0]}{ROWS[h[1]]}"


def expand(corners):
    """Every hole along a path of horizontal and vertical runs."""
    out = [hole(corners[0])]
    for a, b in zip(corners[:-1], corners[1:]):
        (c0, r0), (c1, r1) = hole(a), hole(b)
        if c0 != c1 and r0 != r1:
            raise ValueError(f"{a}-{b} is not a straight run")
        n = max(abs(c1 - c0), abs(r1 - r0))
        for k in range(1, n + 1):
            out.append((c0 + (c1 - c0) * k // n, r0 + (r1 - r0) * k // n))
    return out


def layout_nets():
    """Nets made by the layout: groups of pins joined through pads and solder-side paths."""
    parent = {}

    def find(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def join(a, b):
        parent[find(a)] = find(b)

    for paths in TRACES.values():
        for p in paths:
            hs = expand(p)
            for a, b in zip(hs[:-1], hs[1:]):
                join(a, b)
    groups = {}
    for pin, h in PINS.items():
        groups.setdefault(find(hole(h)), set()).add(pin)
    return list(groups.values()), parent, find


def check():
    """Return a list of problems (empty when the layout matches the schematic)."""
    problems = []
    used = [hole(h) for h in PINS.values()]
    if len(set(used)) != len(used):
        problems.append("two pins share a hole")
    got, _, _ = layout_nets()
    want = list(NETS.values())
    for g in got:
        if g not in want:
            problems.append(f"layout joins {sorted(g)}, which the schematic does not")
    for net, pins in NETS.items():
        if pins not in got:
            problems.append(f"net {net} {sorted(pins)} is not made by the layout")
    return problems


def neighbours():
    """Pairs of neighbouring holes (side by side) that carry different nets."""
    owner = {}
    for net, paths in TRACES.items():
        for p in paths:
            for h in expand(p):
                owner[h] = net
    for pin, h in PINS.items():
        owner.setdefault(hole(h), next(n for n, ps in NETS.items() if pin in ps))
    pairs = []
    for (c, r), n in owner.items():
        for dc, dr in ((1, 0), (0, 1)):
            o = owner.get((c + dc, r + dr))
            if o and o != n:
                pairs.append((name((c, r)), n, name((c + dc, r + dr)), o))
    return sorted(pairs)


# ---------------------------------------------------------------- drawings
INK, FAINT, BODY, TXT = "#333333", "#9a9a9a", "#e4e4e4", "#333333"
COLOR = {"PWM": "#BA7517", "GATE": "#BA7517", "V+": "#E24B4A", "GND": "#6f6f6f", "DRAIN": "#378ADD"}
FONT = 'font-family="Helvetica, Arial, sans-serif"'


def _t(x, y, s, size=12, anchor="middle", weight="normal"):
    s = s.replace("&", "&amp;").replace("<", "&lt;")
    return (f'<text x="{x}" y="{y}" {FONT} font-size="{size}" font-weight="{weight}" fill="{TXT}" '
            f'text-anchor="{anchor}" dominant-baseline="central">{s}</text>')


def layout_svg():
    P = 28
    yr = lambda r: 74 + ROWS.index(r) * P
    xl = lambda c: 90 + (c - 1) * P
    xr = lambda c: 420 + (7 - c) * P
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="680" height="430" viewBox="0 0 680 430">',
         '<rect width="680" height="430" fill="#ffffff"/>',
         _t(174, 22, "Component side", 14, weight="bold"), _t(504, 22, "Solder side (board flipped left to right)", 14, weight="bold")]
    for xf, rx in ((xl, 64), (xr, 396)):
        for r in ROWS:
            for c in COLS:
                o.append(f'<circle cx="{xf(c)}" cy="{yr(r)}" r="2.5" fill="none" stroke="{FAINT}" stroke-width="0.8"/>')
            o.append(_t(rx, yr(r), r))
        for c in COLS:
            o.append(_t(xf(c), 58, str(c)))
        for c, s in ((1, "PWM"), (2, "V+"), (3, "GND")):
            o.append(_t(xf(c), 40, s))
        for c, s in ((1, "G"), (2, "D"), (3, "S")):
            o.append(_t(xf(c), 346, s))
    L = lambda s: (xl(int(s[0])), yr(s[1]))
    line = lambda a, b, w=1: f'<line x1="{L(a)[0]}" y1="{L(a)[1]}" x2="{L(b)[0]}" y2="{L(b)[1]}" stroke="{INK}" stroke-width="{w}"/>'
    o += [f'<rect x="78" y="91" width="80" height="22" rx="3" fill="none" stroke="{INK}"/>', _t(44, 102, "J1", anchor="end"),
          line("1C", "1G"), f'<rect x="84" y="164" width="12" height="44" rx="3" fill="{BODY}" stroke="{INK}" stroke-width="0.6"/>',
          _t(102, 200, "R1 220", anchor="start"),
          line("1H", "5H"), f'<rect x="124" y="264" width="44" height="12" rx="3" fill="{BODY}" stroke="{INK}" stroke-width="0.6"/>',
          _t(178, 284, "R2 100k", anchor="start"),
          f'<rect x="80" y="282" width="76" height="24" rx="2" fill="{BODY}" stroke="{INK}" stroke-width="0.6"/>',
          f'<line x1="80" y1="282" x2="156" y2="282" stroke="{INK}" stroke-width="3"/>',
          _t(162, 314, "Q1, tab toward J1", anchor="start"),
          line("6D", "6H"), f'<rect x="224" y="186" width="12" height="56" rx="3" fill="{BODY}" stroke="{INK}" stroke-width="0.6"/>',
          f'<rect x="224" y="186" width="12" height="7" fill="{INK}"/>', _t(220, 228, "D1", anchor="end"),
          f'<rect x="250" y="176" width="16" height="48" rx="3" fill="none" stroke="{INK}"/>',
          _t(272, 186, "M+", anchor="start"), _t(272, 214, "M-", anchor="start"), _t(272, 240, "J2", anchor="start")]
    for xf in (xl, xr):
        for h in PINS.values():
            o.append(f'<circle cx="{xf(int(h[0]))}" cy="{yr(h[1])}" r="4" fill="{INK}"/>')
    for net, paths in TRACES.items():
        for p in paths:
            pts = " ".join(f"{xr(int(h[0]))},{yr(h[1])}" for h in p)
            o.append(f'<polyline points="{pts}" fill="none" stroke="{COLOR[net]}" stroke-width="4" '
                     'stroke-linecap="round" stroke-linejoin="round" opacity="0.85"/>')
    for (lbl, col), x in zip((("PWM, gate", COLOR["PWM"]), ("V+ to magnet +", COLOR["V+"]), ("GND", COLOR["GND"]),
                              ("Drain to magnet -", COLOR["DRAIN"])), (60, 200, 360, 450)):
        o += [f'<line x1="{x}" y1="384" x2="{x + 24}" y2="384" stroke="{col}" stroke-width="4" stroke-linecap="round"/>',
              _t(x + 32, 384, lbl, anchor="start")]
    o.append(_t(340, 412, "0.1 in grid. Filled holes: part leads. Colored paths: solder bridges or bare wire on the back."))
    o.append("</svg>")
    return "\n".join(o)


def schematic_svg():
    W, H = 640, 390
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
         f'<rect width="{W}" height="{H}" fill="#ffffff"/>']
    ln = lambda *pts: ('<polyline points="' + " ".join(f"{x},{y}" for x, y in pts)
                       + f'" fill="none" stroke="{INK}" stroke-width="1.6" stroke-linejoin="round"/>')
    dot = lambda x, y: f'<circle cx="{x}" cy="{y}" r="3.5" fill="{INK}"/>'

    def gnd(x, y):
        return "".join(f'<line x1="{x - w}" y1="{y + k * 5}" x2="{x + w}" y2="{y + k * 5}" stroke="{INK}" stroke-width="1.6"/>'
                       for k, w in enumerate((10, 6, 2)))

    def zig_h(x0, x1, y):
        n, pts = 6, [(x0, y)]
        step = (x1 - x0) / n
        for k in range(n):
            pts.append((x0 + step * (k + 0.5), y + (-6 if k % 2 == 0 else 6)))
        pts.append((x1, y))
        return ln(*pts)

    def zig_v(x, y0, y1):
        n, pts = 6, [(x, y0)]
        step = (y1 - y0) / n
        for k in range(n):
            pts.append((x + (-6 if k % 2 == 0 else 6), y0 + step * (k + 0.5)))
        pts.append((x, y1))
        return ln(*pts)

    # J1
    o += [f'<rect x="26" y="200" width="60" height="110" rx="3" fill="none" stroke="{INK}" stroke-width="1.6"/>',
          _t(56, 188, "J1", weight="bold")]
    for y, num, lbl in ((230, 1, "PWM"), (255, 2, "V+"), (280, 3, "GND")):
        o += [_t(34, y, str(num), anchor="start"), _t(80, y, lbl, 11, anchor="end")]
    o.append(_t(56, 345, "from PCA9685", 11))
    o.append(_t(56, 359, "channel 6", 11))
    # PWM -> R1 -> gate node
    o += [ln((86, 230), (140, 230)), zig_h(140, 210, 230), ln((210, 230), (330, 230)), _t(175, 210, "R1 220"),
          dot(260, 230), zig_v(260, 250, 300), ln((260, 230), (260, 250)), ln((260, 300), (260, 315)), gnd(260, 315),
          _t(272, 275, "R2 100k", anchor="start")]
    # J1-2 V+ label, J1-3 GND
    o += [ln((86, 255), (110, 255)), _t(114, 255, "V+", anchor="start"),
          ln((86, 280), (110, 280), (110, 315)), gnd(110, 315)]
    # MOSFET
    o += [f'<line x1="330" y1="208" x2="330" y2="252" stroke="{INK}" stroke-width="2"/>',
          f'<line x1="340" y1="205" x2="340" y2="255" stroke="{INK}" stroke-width="2.5"/>',
          ln((340, 212), (400, 212), (400, 170)), ln((340, 248), (400, 248), (400, 315)), gnd(400, 315),
          '<polygon points="342,248 352,243 352,253" fill="' + INK + '"/>',
          _t(316, 222, "G", 11), _t(412, 200, "D", 11, anchor="start"), _t(412, 262, "S", 11, anchor="start"),
          _t(430, 222, "Q1", anchor="start", weight="bold"), _t(430, 238, "IRLB3813PBF", 11, anchor="start")]
    # V+ rail, magnet, diode
    o += [ln((360, 40), (520, 40)), _t(356, 40, "V+ (5.6 V)", anchor="end"), dot(400, 40),
          ln((400, 40), (400, 70)), dot(400, 170), ln((400, 150), (400, 170)), ln((400, 170), (520, 170), (520, 125)),
          ln((520, 40), (520, 85))]
    # coil (off board) between J2 pins
    coil = [f'<path d="M400 76 ' + " ".join(f"a 8 8 0 0 1 0 16" for _ in range(4)) + f'" fill="none" stroke="{INK}" stroke-width="1.6"/>']
    o += coil + [ln((400, 140), (400, 150)), f'<circle cx="400" cy="72" r="3" fill="#ffffff" stroke="{INK}"/>',
                 f'<circle cx="400" cy="144" r="3" fill="#ffffff" stroke="{INK}"/>',
                 _t(392, 72, "J2-1 M+", 11, anchor="end"), _t(392, 144, "J2-2 M-", 11, anchor="end"),
                 _t(392, 100, "magnet", 11, anchor="end"), _t(392, 114, "(off board)", 11, anchor="end")]
    # diode: cathode up (bar at y=85), anode down (y=125)
    o += ['<polygon points="508,121 532,121 520,97" fill="none" stroke="' + INK + '" stroke-width="1.6"/>',
          f'<line x1="508" y1="95" x2="532" y2="95" stroke="{INK}" stroke-width="2"/>',
          ln((520, 85), (520, 95)), ln((520, 121), (520, 125)),
          _t(540, 102, "D1", anchor="start", weight="bold"), _t(540, 118, "1N4007", 11, anchor="start")]
    o.append(_t(330, 378, "All parts on the board except the magnet. Pin order of J1 matches the PCA9685 header.", 11))
    o.append("</svg>")
    return "\n".join(o)


def main(argv):
    problems = check()
    for p in problems:
        print("PROBLEM:", p)
    print("layout matches the schematic" if not problems else f"{len(problems)} problem(s)")
    for a, na, b, nb in neighbours():
        print(f"neighbouring holes on different nets: {a} ({na}) and {b} ({nb})")
    if "--check" not in argv and not problems:
        (HERE / "layout.svg").write_text(layout_svg(), encoding="utf-8")
        (HERE / "schematic.svg").write_text(schematic_svg(), encoding="utf-8")
        print("wrote layout.svg and schematic.svg")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
