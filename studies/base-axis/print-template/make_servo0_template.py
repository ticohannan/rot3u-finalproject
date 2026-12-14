"""Servo 0 axis template for Sir Pinch-a-lot (ROT3U arm A, Rev B).

Makes a 1:1 US Letter page: top view of the base mounting, the servo 0 axis Z0, the x0 and y0
axes and a 1 cm grid. Every number comes from README.md (section in brackets).

Usage:
  python make_servo0_template.py [--out servo0_template.pdf] [--margin-in 1.0]
                                 [--measured-x 100] [--measured-y 100]
--measured-x/--measured-y: what the printed 100 mm check bars measured (mm) on a print made with
the same printer and settings. The page is then pre-scaled about its centre by 100/measured to
cancel a printer driver that shrinks to fit. Leave both at 100 when the printer prints at 100 %.
Needs: reportlab (pure-Python wheel).

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
from reportlab.lib.colors import Color, black, white
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

# ---- Page layout [5] (mm) ----
PAGE_W, PAGE_H = 215.9, 279.4          # US Letter portrait
ORIGIN_FROM_LEFT_MARGIN = 10.0
GRID = 10.0                                    # 1 cm


def set_margin(margin_mm):
    """Printable area and origin from the margin [5]."""
    global MARGIN, PR_X0, PR_Y0, PR_X1, PR_Y1, OX, OY
    MARGIN = margin_mm
    PR_X0, PR_Y0 = MARGIN, MARGIN
    PR_X1, PR_Y1 = PAGE_W - MARGIN, PAGE_H - MARGIN
    OX = PR_X0 + ORIGIN_FROM_LEFT_MARGIN       # 35.4 with 1 in margins
    OY = (PR_Y0 + PR_Y1) / 2                   # 139.7


set_margin(25.4)

# ---- Base mounting in frame G (x_G = x0, y_G = y0, origin on Z0) [2], [3] ----
NEAR_END, FAR_END = -35.5, 54.5
SEAM_X = 1.75
BACK_HALF = (-40.25, NEAR_END, SEAM_X, FAR_END)          # x_min, y_min, x_max, y_max
FRONT_HALF = (SEAM_X, NEAR_END, 43.75, FAR_END)
TOWER = (-42.0, NEAR_END, -13.5, FAR_END)                # third U channel, above the table
SERVO_BRACKET = (-13.5, -19.5, 11.5, 38.5)
SERVO_BODY = (-9.85, -10.85, 9.85, 29.85)
SERVO_EARS = (-10.0, -16.5, 10.0, 35.5)
HORN_DIA = 20.0
HOLE_DIA = 8.0
HOLES = [(31.25, y) for y in (-25.5, 9.5, 44.5)]          # front half, both flanges
FOOTPRINT = (BACK_HALF[0], NEAR_END, FRONT_HALF[2], FAR_END)

GREY = Color(0.62, 0.62, 0.62)
PART = Color(0.05, 0.20, 0.55)


def P(x, y):
    """Frame G (mm) -> page points."""
    return (OX + x) * mm, (OY + y) * mm


def line(c, x0, y0, x1, y1):
    c.line(*P(x0, y0), *P(x1, y1))


def rect(c, r):
    x0, y0, x1, y1 = r
    c.rect(*P(x0, y0), (x1 - x0) * mm, (y1 - y0) * mm, stroke=1, fill=0)


def circle(c, x, y, d):
    c.circle(*P(x, y), d / 2 * mm, stroke=1, fill=0)


def sub_text(c, x, y, base, sub, size, anchor="left"):
    """Text with a subscript, e.g. x0; (x, y) in G (mm)."""
    w = c.stringWidth(base, "Helvetica", size) + c.stringWidth(sub, "Helvetica", size * 0.7)
    px, py = P(x, y)
    if anchor == "center":
        px -= w / 2
    elif anchor == "right":
        px -= w
    c.setFont("Helvetica", size)
    c.drawString(px, py, base)
    c.setFont("Helvetica", size * 0.7)
    c.drawString(px + c.stringWidth(base, "Helvetica", size), py - size * 0.25, sub)


def in_footprint_x(x):
    return FOOTPRINT[0] <= x <= FOOTPRINT[2]


def in_footprint_y(y):
    return FOOTPRINT[1] <= y <= FOOTPRINT[3]


def clip_to_printable(c):
    p = c.beginPath()
    p.rect(PR_X0 * mm, PR_Y0 * mm, (PR_X1 - PR_X0) * mm, (PR_Y1 - PR_Y0) * mm)
    c.clipPath(p, stroke=0, fill=0)


def draw_grid(c):
    """1 cm grid through the origin, outside the base footprint [5]."""
    xg0, xg1 = PR_X0 - OX, PR_X1 - OX            # -10 ... 180.5
    yg0, yg1 = PR_Y0 - OY, PR_Y1 - OY            # -127 ... 127
    c.setStrokeColor(GREY)
    c.setLineWidth(0.25)
    for i in range(int(xg0 // GRID), int(xg1 // GRID) + 1):
        x = i * GRID
        if not xg0 <= x <= xg1:
            continue
        if in_footprint_x(x):
            line(c, x, yg0, x, FOOTPRINT[1])
            line(c, x, FOOTPRINT[3], x, yg1)
        else:
            line(c, x, yg0, x, yg1)
    for j in range(int(yg0 // GRID), int(yg1 // GRID) + 1):
        y = j * GRID
        if not yg0 <= y <= yg1:
            continue
        if in_footprint_y(y):
            line(c, max(xg0, FOOTPRINT[2]), y, xg1, y)
        else:
            line(c, xg0, y, xg1, y)


def draw_wireframe(c):
    """Top view of the base mounting at 1:1 [2], clipped to the printable area."""
    c.setStrokeColor(PART)
    # parts on the table: solid
    c.setLineWidth(0.6)
    c.setDash()
    rect(c, BACK_HALF)
    rect(c, FRONT_HALF)
    c.setLineWidth(0.9)
    line(c, SEAM_X, NEAR_END, SEAM_X, FAR_END)
    # O8 holes in the front half (top and bottom flanges line up)
    c.setLineWidth(0.5)
    for x, y in HOLES:
        circle(c, x, y, HOLE_DIA)
        line(c, x - 2, y, x + 2, y)
        line(c, x, y - 2, x, y + 2)
    # parts above the table: dashed
    c.setLineWidth(0.5)
    c.setDash(2.5, 1.5)
    rect(c, TOWER)
    rect(c, SERVO_BRACKET)
    rect(c, SERVO_EARS)
    rect(c, SERVO_BODY)
    circle(c, 0, 0, HORN_DIA)
    c.setDash()
    # labels
    c.setFillColor(PART)
    c.setFont("Helvetica", 7)
    c.drawString(*P(14.0, 49.0), "front U channel")
    c.drawString(*P(14.0, 45.5), "(on the table)")
    c.drawString(*P(23.0, 2.0), "Ø8 holes")
    c.drawString(*P(-8.5, 49.0), "back")
    c.drawString(*P(-8.5, 32.5), "servo 0")
    px, py = P(SEAM_X + 0.8, -31.0)
    c.saveState()
    c.translate(px, py)
    c.rotate(90)
    c.drawString(0, 0, "seam")
    c.restoreState()


def arrow(c, x, y, dx, dy, size=3.0):
    """Filled arrowhead at (x, y) pointing along (dx, dy) (unit, axis-aligned)."""
    nx, ny = -dy, dx
    p = c.beginPath()
    p.moveTo(*P(x, y))
    p.lineTo(*P(x - dx * size + nx * size / 3, y - dy * size + ny * size / 3))
    p.lineTo(*P(x - dx * size - nx * size / 3, y - dy * size - ny * size / 3))
    p.close()
    c.drawPath(p, stroke=0, fill=1)


def draw_axes(c):
    """x0 right, y0 up, through Z0 [4], [5]."""
    xg0, xg1 = PR_X0 - OX, PR_X1 - OX
    yg0, yg1 = PR_Y0 - OY, PR_Y1 - OY
    c.setStrokeColor(black)
    c.setFillColor(black)
    c.setLineWidth(0.8)
    c.setDash()
    line(c, xg0, 0, xg1 - 1.0, 0)
    line(c, 0, yg0, 0, yg1 - 1.0)
    arrow(c, xg1 - 1.0, 0, 1, 0)
    arrow(c, 0, yg1 - 1.0, 0, 1)
    sub_text(c, xg1 - 3.0, 2.5, "x", "0", 14, anchor="right")
    sub_text(c, 2.5, yg1 - 7.0, "y", "0", 14)
    # origin mark: z0 out of the paper
    c.setLineWidth(0.4)
    circle(c, 0, 0, 4.0)
    c.circle(*P(0, 0), 0.5 * mm, stroke=0, fill=1)
    # scale labels, cm, 10 pt, outside the base footprint
    c.setFont("Helvetica", 10)
    for i in range(int(xg0 // GRID), int(xg1 // GRID) + 1):
        x = i * GRID
        if i == 0 or not xg0 < x < xg1 - 6 or in_footprint_x(x):
            continue
        c.setLineWidth(0.6)
        line(c, x, -1.5, x, 1.5)
        px, py = P(x, -5.0)
        c.drawCentredString(px, py, str(i))
    for j in range(int(yg0 // GRID), int(yg1 // GRID) + 1):
        y = j * GRID
        if j == 0 or not yg0 < y < yg1 - 8 or in_footprint_y(y):
            continue
        c.setLineWidth(0.6)
        line(c, -1.5, y, 1.5, y)
        px, py = P(-2.0, y - 1.2)
        c.drawRightString(px, py, str(j))
    # Z0 label below the near end edge, with a leader to the origin
    lx, ly = 12.0, NEAR_END - 8.0
    c.setFillColor(white)
    c.rect(*P(lx - 1.0, ly - 2.0), 50 * mm, 6.5 * mm, stroke=0, fill=1)
    c.setFillColor(black)
    sub_text(c, lx, ly, "Z", "0", 10)
    c.setFont("Helvetica", 8)
    c.drawString(*P(lx + 4.5, ly), "= servo 0 axis, at the origin")
    c.setLineWidth(0.4)
    line(c, lx - 1.0, ly + 1.5, 1.2, -1.2)


def check_bar(c, x, y, horizontal, label):
    """100 mm bar with 1 mm ticks, on a white strip; starts at (x, y) in G (mm)."""
    L = 100.0
    c.setFillColor(white)
    if horizontal:
        c.rect(*P(x - 3, y - 8), (L + 6) * mm, 13 * mm, stroke=0, fill=1)
    else:
        c.rect(*P(x - 8, y - 3), 13 * mm, (L + 6) * mm, stroke=0, fill=1)
    c.setStrokeColor(black)
    c.setFillColor(black)
    c.setLineWidth(0.3)
    for k in range(101):
        t = 4.0 if k % 10 == 0 else (2.5 if k % 5 == 0 else 1.5)
        if horizontal:
            line(c, x + k, y, x + k, y + t)
        else:
            line(c, x, y + k, x + t, y + k)
    c.setLineWidth(0.6)
    if horizontal:
        line(c, x, y, x + L, y)
        c.setFont("Helvetica", 8)
        for k in (0, 50, 100):
            c.drawCentredString(*P(x + k, y - 4.0), f"{k}")
        c.drawString(*P(x + 8, y - 4.0), label)
    else:
        line(c, x, y, x, y + L)
        c.setFont("Helvetica", 8)
        for k in (0, 50, 100):
            c.drawRightString(*P(x - 1.5, y + k - 1.2), f"{k}")
        c.saveState()
        c.translate(*P(x - 4.0, y + 56))
        c.rotate(90)
        c.drawString(0, 0, label)
        c.restoreState()


def draw_info(c):
    lines = [
        ("Helvetica-Bold", "Sir Pinch-a-lot (ROT3U arm A, Rev B): servo 0 axis template"),
        ("Helvetica", "Scale 1:1, labels in cm. Print from Adobe Acrobat Reader at Scale 100 %."),
        ("Helvetica", "Both check bars must measure 100 mm."),
        ("Helvetica", "Solid: parts on the table. Dashed: tower, servo bracket, servo, horn."),
        ("Helvetica", "Z0 is 1.75 mm from the seam toward the back half, 35.5 mm from the near end."),
        ("Helvetica", "Base from CAD (rot3u-robots studies/base-axis, DD-BASE 0.1.0);"),
        ("Helvetica", "not yet checked on the arm. Spec: studies/base-axis/print-template 0.3.0."),
    ]
    size, lead, pad = 7.0, 3.3, 2.0
    w = max(c.stringWidth(t, f, size) for f, t in lines) / mm + 2 * pad
    h = len(lines) * lead + 2 * pad
    x1, y0 = PR_X1 - OX - 1.0, PR_Y0 - OY + 1.0
    x0, y1 = x1 - w, y0 + h
    c.setFillColor(white)
    c.setStrokeColor(black)
    c.setLineWidth(0.4)
    c.rect(*P(x0, y0), w * mm, h * mm, stroke=1, fill=1)
    c.setFillColor(black)
    for k, (f, t) in enumerate(lines):
        c.setFont(f, size)
        c.drawString(*P(x0 + pad, y1 - pad - (k + 1) * lead + 0.8, ), t)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default="servo0_template.pdf")
    ap.add_argument("--margin-in", type=float, default=1.0, help="margin on every side, inches")
    ap.add_argument("--measured-x", type=float, default=100.0, help="printed x0 check bar, mm")
    ap.add_argument("--measured-y", type=float, default=100.0, help="printed y0 check bar, mm")
    a = ap.parse_args(argv)
    set_margin(a.margin_in * 25.4)
    sx, sy = 100.0 / a.measured_x, 100.0 / a.measured_y
    out = a.out
    c = canvas.Canvas(out, pagesize=(PAGE_W * mm, PAGE_H * mm))
    c.setTitle("Sir Pinch-a-lot servo 0 axis template, 1:1")
    c.setAuthor("Tico Hannan")
    c.saveState()
    if (sx, sy) != (1.0, 1.0):          # cancel the driver's shrink, about the page centre
        cx, cy = PAGE_W / 2 * mm, PAGE_H / 2 * mm
        c.translate(cx, cy)
        c.scale(sx, sy)
        c.translate(-cx, -cy)
    clip_to_printable(c)
    draw_grid(c)
    draw_wireframe(c)
    draw_axes(c)
    check_bar(c, 40.0, -70.0, True, "mm: x0 check bar")
    check_bar(c, 140.0, 8.0, False, "mm: y0 check bar")
    draw_info(c)
    c.restoreState()
    c.showPage()
    c.save()
    print(f"wrote {out}: margin {MARGIN:.1f} mm, origin at ({OX:.1f}, {OY:.1f}) mm from the "
          f"bottom-left paper corner, pre-scale x {sx:.4f}, y {sy:.4f}")


if __name__ == "__main__":
    main()
