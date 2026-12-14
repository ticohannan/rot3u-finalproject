# Servo 0 axis print template: page specification

**Version:** 0.3.0
**Status:** ACTIVE. Printed at true scale (Adobe Acrobat Reader, 100 %); base layout NOT YET CHECKED ON THE ARM
**Updated:** 2026-11-20
**Applies to:** Sir Pinch-a-lot (ROT3U arm A), Rev B
**Files:** `README.md` (this page), `make_servo0_template.py`, `servo0_template.pdf`
**Changes in 0.3.0:** printer setting that prints at true scale (§7).
**Changes in 0.2.0:** 1 in margins; two 100 mm check bars; optional pre-scale from measured bars (§7).
Reason: Windows prints of 0.1.0 measured 96 mm per 100 mm, from driver fit-to-page scaling.

A printed 1:1 top view of the base mounting with the servo 0 (waist) axis Z0 marked. Lay the
robot on the outline, line it up with the printed seam, edges and Ø8 holes, and the printed
origin sits under Z0. The x0 and y0 axes and the 1 cm grid then give table coordinates in base
frame 0.

## 1. Sources

| Source | What it gives |
| --- | --- |
| [`../README.md`](../README.md) and [`../results/base_axis_refs.json`](../results/base_axis_refs.json) (DD-BASE 0.1.0) | part sizes, hole pattern, Z0 position (design route and CAD route) |
| [`studies/gravity-backlash/cad/sir_pinch_a_lot_revB_placements.json`](../../gravity-backlash/cad/sir_pinch_a_lot_revB_placements.json) | Rev B CAD placements; footprints of the servo bracket and servo (§2 check column), and the x0, y0 directions (§4) |
| [`docs/robots/rot3u.md`](../../../docs/robots/rot3u.md) §1–2 | DH frame 0: x0 = reach direction at home, θ1 counter-clockwise seen from above (so z0 up, y0 = z0 × x0); `FRAME_ROT_DEG = 0` means paper +x is the base x axis |
| ROT3U kinematics notes, DH model v1.4 (Rev B) | frame 0 definition (z0 through the base-rotation shaft, x0 the reach direction) |
| SolidWorks parts in the private `sw-parts` repo (through DD-BASE §5) | `u_type_robot_waist_bracket`, `multi_functional_servo_bracket`, `mg996r_servo` sizes |

**Data not used**
- The Demo 3 base-axis fit (−5.2, −1.1 cm, `configs/tasks/demo3_task_config.h`): it belongs to the
  old paper, which has moved.
- The external project's model of a related robot (`final_robotic_arm_6dof-…`): differs from Sir Pinch-a-lot.

## 2. Base mounting dimensions (mm)

Frame G: origin on Z0 at table level; x_G = x0, y_G = y0 (see §4). Footprint = top-view outline.

| # | Part | CAD part | Size | Footprint x_G | Footprint y_G | Height z | Check: CAD placements |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1a | U channel on the table, front | `u_type_robot_waist_bracket` #2 (open half) | 90 long, 28.5 outer web width, flanges 42 from the web's outer face, sheet 1.5 | +1.75 … +43.75 | −35.5 … +54.5 | 0 … 28.5 | x +2.05 … +44.35, y −34.8 … +55.4 |
| 1b | U channel on the table, back | `u_type_robot_waist_bracket` #1 (tower half) | same | −40.25 … +1.75 | −35.5 … +54.5 | 0 … 28.5 | equal (reference part) |
| 2 | Third U channel, on top of the back one | `u_type_robot_waist_bracket` #3 (servo tower) | same, standing, web on the back half's top flange | −42.0 … −13.5 | −35.5 … +54.5 | 28.5 … 70.5 | x −42.1 … −13.0 |
| 3 | Servo mounting bracket | `multi_functional_servo_bracket` #5 | 25 × 36.5 × 58 | −13.5 … +11.5 | −19.5 … +38.5 | 44.3 … 80.8 | x −13.4 … +12.0, y −19.2 … +39.0 |
| 4 | Waist servo, channel 0 | `mg996r_servo` #4 (MG996R) | body 19.7 × 40.7 (datasheet), 20 × 52 over the ears (CAD part box) | body −9.85 … +9.85 × −10.85 … +29.85; ears x −10 … +10, y −16.5 … +35.5 | (see left) | 49.8 … 93 | x −10.0 … +10.6, y −16.2 … +36.0 |
| 4a | Servo horn | `aluminum_servo_horn` | Ø20 (viewer value) | centred on Z0 | | ≈ 91.6 | |

Design route from DD-BASE §3. The CAD check column is the Rev B placements file before the bolted
joints are snapped (the platform halves carry a 0.86 mm fit offset, so ≤ 1 mm differences are
expected).

Reference features on the base (DD-BASE §1):

| Feature | x_G | y_G |
| --- | --- | --- |
| Seam (where the two webs touch) | +1.75 | — |
| Ø8 hole centres, front (open) half, on both flanges, one above the other | +31.25 | −25.5, +9.5, +44.5 |
| End edges (near Z0 / far) | — | −35.5 / +54.5 |
| Outer side edges (back / front) | −40.25 / +43.75 | — |

## 3. Position of Z0 relative to the base mounting

- Platform frame P (origin on the seam at mid-length): Z0 at **x_P = −1.75, y_P = −9.5**.
- In words: **1.75 mm from the seam toward the back (tower) half; 35.5 mm from the end edge
  nearer the servo shaft (54.5 mm from the other end).**
- Design chain: tower centre line −29.5 → tower inner flange face −15.25 → +13.5 to the servo
  centre line = −1.75; servo bracket on the tower's middle Ø8 hole (y 0), shaft 9.5 from the servo
  centre: −9.5.
- CAD route, joints snapped: (−1.77, −9.55) at the case bottom to (−1.48, −9.68) at the horn.
- Expected scatter on the real arm: ±0.5 mm, ±1 mm worst.
- **Not yet checked on Arm A** (DD-BASE open item 1): the base is the public model's layout.

## 4. Directions of x0 and y0

- **z0:** up, along the servo 0 shaft (θ1 counter-clockwise seen from above, `docs/robots/rot3u.md` §2).
- **x0:** the arm's reach direction at home (θ1 = 0). In the Rev B CAD placements, x0 is
  perpendicular to the seam, pointing **from the back (tower) half across the seam to the front
  (open) half** (x0 in P = (1.000, −0.005, −0.004)).
- **y0 = z0 × x0:** along the seam, pointing **toward the end farther from Z0** (y0 in P =
  (0.005, 1.000, 0.001)). G = P shifted to Z0 is right-handed with z up, so x_G = x0 and y_G = y0.
- On the real arm, the servo pulse for θ1 = 0 is a calibration value; with `FRAME_ROT_DEG = 0`
  the paper's +x0 is by definition the base x axis.

## 5. Page layout

| Item | Value |
| --- | --- |
| Paper | US Letter 215.9 × 279.4 mm (8.5 × 11 in), portrait |
| Printable area | 25.4 mm (1 in) margin on every side: 165.1 × 228.6 mm (`--margin-in` to change) |
| Scale | 1:1. Print at "Actual size" / 100 % with fit-to-page off in the driver; both check bars must measure 100 mm |
| Page direction of x0 | **to the right** (toward the grid) |
| Page direction of y0 | **up the page** (z0 out of the paper, looking down on the robot) |
| Origin (Z0) | 10 mm right of the left margin: page (35.4, 139.7) mm from the bottom-left paper corner |
| Origin vertical | middle of the printable height: 25.4 + 228.6 / 2 = 139.7 mm from the bottom |
| Wireframe | top view of parts 1–4 at 1:1, left side of the page; clipped at the printable-area border |
| Line styles | parts on the table (1a, 1b): solid 0.6 pt; parts above the table (2, 3, 4, horn): dashed 0.5 pt; seam: solid 0.9 pt; Ø8 holes: circle + centre cross |
| Grid | 1 cm lines through the origin, 0.25 pt grey, over the printable area outside the base footprint (1a + 1b) |
| Axes | x0 and y0 through the origin, 0.8 pt black, arrowheads, labels "x₀" and "y₀"; both run through the footprint as alignment lines |
| Origin mark | circle Ø4 with a dot (z0 out of the page) at the axes crossing; label "Z₀ = servo 0 axis, at the origin" below the base outline, with a leader line |
| Scale labels | cm values, 10 pt Helvetica, every 1 cm along both axes, outside the base footprint (inside it the robot covers them) |
| Check bars | 100 mm, 1 mm ticks (5 and 10 mm longer), on white strips: x0 bar at y_G = −70 from x_G = 40 to 140; y0 bar at x_G = 140 from y_G = 8 to 108 |
| Info block | bottom-right corner of the printable area: robot, scale, print instruction, sources |

Coordinate mapping: page X = 35.4 + x_G, page Y = 139.7 + y_G (mm), before any pre-scale (§7).

Grid extent: x_G −10 … +155.1 mm (lines at −1 … +15 cm), y_G −114.3 … +114.3 mm (lines at −11 … +11 cm).

## 6. Open items (proposed defaults used in this draft)

1. **Paper size and orientation:** US Letter portrait, as asked.
2. **Origin vertical position:** middle of the printable height (y = 139.7 mm from the bottom edge).
3. **Page directions:** x0 right, y0 up. The alternative x0 right, y0 down would mean the paper is
   seen from below, so it is not offered.
4. **Wireframe outside the printable area:** clipped at the left margin. With Z0 1 cm from the
   1 in margin, the back half reaches x_G = −40.25, 30.25 mm past the margin and 4.85 mm past the paper
   edge; the whole servo tower (x_G −42.0 … −13.5) is off the printable area. The back half stands
   partly on the paper, partly on the table (paper thickness, about 0.1 mm, is negligible).
   Alternative: move Z0 to 45 mm right of the margin so the whole base fits (grid to x0 = +12 cm).
5. **Base not checked on Arm A** (DD-BASE open item 1): confirm the servo bracket uses the tower's
   middle Ø8 hole, and check the printed origin with the `PTXY` jaw-tip circle fit (expect within
   about 1 mm).

## 7. Printing at true scale

- The PDF is exact: MediaBox 612 × 792 pt (Letter), no rotation, and the "5" to "15" labels are
  100.0 mm apart in the file.
- The 0.1.0 prints measured 96 mm per 100 mm. 0.960 = (8.5 − 2 × 0.17) / 8.5: the driver shrinks the
  whole page into its own unprintable border (about 0.17 in). That scaling happens after the PDF, so
  the margin size does not cause it. The 1 in margins leave room for the pre-scale below.
- **Works (Windows, 2026-11-20): Adobe Acrobat Reader, Scale 100 %, no other setting changed.**
  Both check bars measure 100 mm. Use this first.
- Printing from the Windows default viewer, with or without "Actual size", gave 96 mm.
- If another setup shrinks the page, fix it in the printer driver (Printer properties → Preferences): turn off "Fit to page", "Scale to
  fit", "Print document on…" scaling; paper size Letter (not A4); scaling 100 %.
- In the viewer: Adobe Reader "Actual size"; Edge "Scale: Actual size"; Chrome "Scale: Custom 100".
- If the driver cannot be stopped: print once, measure both bars (mm), then run
  `python make_servo0_template.py --measured-x <x> --measured-y <y>`. The page is enlarged by 100/x and
  100/y about its centre; print it with exactly the same settings and check the bars again. The
  correction holds only for that printer and those settings.

**Rerun:** `python make_servo0_template.py` (needs `reportlab`, wheels only). Tests: `python ../tests/run_tests.py template`.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause (see [`LICENSE`](../LICENSE)).
