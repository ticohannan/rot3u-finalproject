# Servo 0 axis on the base platform (DD-BASE)

**Version:** 0.1.0
**Status:** PROPOSED. Numbers from CAD and design arithmetic; NOT YET CHECKED ON THE ARM
**Updated:** 2026-11-18
**Applies to:** Sir Pinch-a-lot (ROT3U arm A), Rev B

Where the waist servo's (servo 0) rotation axis is, measured from features on the metal base
platform that anyone can find with a ruler: the seam between the two halves, the 8 mm holes and the
platform edges. With marks on the frame at those positions, grid paper taped to the table can be
aligned so that its origin sits on the axis.

| File | What it is |
| --- | --- |
| `viewer/index.html` | 3D view (rotate in the browser) with the axis, seam, reference holes, frame marks, dimensions and a 10 mm grid. Open it locally; it loads three.js r128 from cdnjs and jsDelivr |
| `base_axis.py` | Reproduces every number: design route (NumPy only) and CAD route (needs the SolidWorks parts, below) |
| `results/base_axis_refs.json` | Output of `python base_axis.py --sw-parts … --placements …`: design values, references, CAD checks |
| `tests/` | `python tests/run_tests.py` |
| `print-template/` | 1:1 Letter page with the base outline, Z0, the x0 and y0 axes and a 1 cm grid, for aligning the robot on the table ([spec](print-template/README.md), `servo0_template.pdf`) |

## 1. Result

**Frames.** P: origin at table level on the seam, mid-length of the platform; +x across the seam toward
the **open half** (the half without the servo tower); +y along the seam toward the end farther from the
servo shaft; z up. **G:** P moved to the servo 0 shaft axis, same directions. The grid paper uses G.

Servo 0 shaft axis in P: **x = −1.75, y = −9.5** (mm).

| Reference on the platform | x_G | y_G |
| --- | --- | --- |
| Seam (contact plane of the two webs) | +1.75 | — |
| Centres of the three 8 mm holes on the open half | +31.25 | −25.5, +9.5, +44.5 |
| End edge nearer the shaft / far end edge | — | −35.5 / +54.5 |
| Outer edge, tower half / open half | −40.25 / +43.75 | — |

**Marks for the frame** (on the bottom flanges, which sit on the paper):
- both end edges: x_G = 0, **1.75 mm from the seam on the tower side**;
- both outer side edges: y_G = 0, **35.5 mm from the end nearer the shaft** (54.5 mm from the other).

The line through the two end marks is the y_G axis on the paper; the line through the two side marks is
the x_G axis. The seam itself is the quickest guide: the axis is 1.75 mm off it.

The marks give the axis **position**. The direction of θ1 = 0 on the paper is a calibration value
(`FRAME_ROT_DEG`, `docs/robots/rot3u.md` §2), not a property of the base. In the CAD home pose the arm
reaches along +x_G, across the seam toward the open half.

## 2. How the base is built (CAD, link 0)

- **Platform:** two `u_type_robot_waist_bracket` U channels (90 long, 28.5 outer width, flanges 42 from
  the web's outer face, sheet 1.5) lying on their sides, webs back to back, joined by 12 M3 bolts through
  the webs (three 4-bolt crosses). The bottom flanges stand on the table, the top flanges form the
  platform. The seam is where the webs touch.
- **Servo tower:** a third `u_type_robot_waist_bracket` standing on the top flange of one half, its web
  holes coaxial with that flange's holes, 12 bolts. Its centre line is on the 8 mm holes, 29.5 from the
  seam.
- **Servo bracket:** `multi_functional_servo_bracket`, heart wall bolted to the outer face of the tower's
  seam-side flange through the middle 8 mm hole and its cross (4 bolts).
- **Servo 0:** MG996R in the servo bracket, 4 ear bolts, shaft up.

Each flange carries three 8 mm holes on a line 29.5 from the web's outer face, at −35, 0 and +35 along
the length, each with a cross of four 3 mm holes at 7.5, plus two 3 mm holes at (37, ±14). Top and bottom
flanges have the same pattern, one above the other.

## 3. Method

**Design route** (`design_axis()`), along the bolted chain:

1. Tower centre line x = −29.5 (its web holes are coaxial with the flange's 8 mm holes).
2. Seam-side tower flange outer face x = −29.5 + 28.5 / 2 = −15.25.
3. Servo ear-hole centre x = −15.25 + 13.5 = **−1.75** (servo bracket: heart-wall outer face to the ear-hole
   centre line is 13.5).
4. The servo bracket's cross sits on the tower's middle 8 mm hole (y = 0); the MG996R shaft is 9.5 from the
   ear-hole centre along the servo's long axis: y = **−9.5**.

**CAD route** (`cad_route()`), independent of steps 1–4:

1. Read each part's display tessellation from its SolidWorks file (triangle strips, float32, metres).
2. Place the parts with the Rev B placements file (4 × 4 transforms to DH frame 0).
3. Find every hole (circle fit to each cylindrical face) and, for each pair of neighboring parts, the
   holes that are coaxial: these are the bolted joints.
4. Snap each joint (remove the mean hole offset, carried down the chain) and express the servo shaft line
   in P, built from the tower-half bracket's own geometry.

## 4. Checks

| Check | Result |
| --- | --- |
| Tessellation against the SolidWorks B-rep (`parts_log.json`) | volume: u bracket 13,640.0 vs 13,629.6 mm³, servo bracket 3,014.2 vs 3,012.4, MG996R 28,544 vs 28,547; bounding boxes equal (servo within 0.01) |
| Platform halves | 15 coaxial holes, common offset 0.86 mm, spread 0.10: a fit offset, not a different hole |
| Tower on its half | 15 coaxial holes, offset 0.57, spread 0.22 |
| Servo bracket on the tower | 5 coaxial holes (8 mm + cross), offset 0.07, spread 0.02 |
| Servo in its bracket | 4 coaxial ear holes, offset 0.03, spread 0.01 |
| CAD route, snapped | (−1.77, −9.55) at the servo case bottom to (−1.48, −9.68) at the horn; mean (−1.62, −9.62); design (−1.75, −9.5) |
| CAD route, not snapped | mean (−1.50, −9.11) |
| Shaft against the placements' DH frame 0 axis | 0.76 mm apart: frame 0 came from fitting the servo horns in the public assembly. The grid uses the shaft |

The 0.3 mm spread along the shaft comes from a 0.42° tilt the placement fit leaves (rotations are not
snapped); the real servo is bolted square.

**Expected scatter on the real arm:** the 3 mm holes take M3 bolts with up to about 0.2–0.4 mm play per
joint, three joints in the chain, plus MG996R case and spline tolerance: about ±0.5 mm, ±1 mm worst.

## 5. Source data

| Data | Where | Used for |
| --- | --- | --- |
| SolidWorks parts `u_type_robot_waist_bracket`, `multi_functional_servo_bracket`, `mg996r_servo` (`.SLDPRT`, SolidWorks 2025 SP3) | private repo `ticohannan/sw-parts`, `results/rot3u_armA_mass_model/parts/`, main at `20c5dc0` | hole positions and diameters, plate sizes, servo shaft offset (§2, design numbers in `base_axis.py`) |
| Part log with B-rep volumes and boxes | same repo, `results/rot3u_armA_mass_model/parts_log.json` | tessellation check (§4) |
| Rev B part placements, link 0 instances (`u_type_robot_waist_bracket#1–#3`, `multi_functional_servo_bracket#5`, `mg996r_servo#4`) | this repo, `studies/gravity-backlash/cad/sir_pinch_a_lot_revB_placements.json` (sha256 `10b14b99…c4079e5`, main at `dbf247a`) | CAD route (§3) |
| Public CAD model the parts and link 0 placements come from | Addison Sears-Collins, 6-DOF robotic arm (2020), automaticaddison.com; Creo parts through 3D Interconnect | base layout, which holes are bolted |
| Rev B measurements (d1 = 113, wrist rebuilt, gripper 5.06 shorter) | `studies/gravity-backlash`, design DD-GRAV | not used: none of them changes link 0 |
| PTXY base-axis circle fit, Demo 3 paper (−5.2, −1.1 cm) | `configs/tasks/demo3_task_config.h` | not used: that paper and the base's place on it are gone |

The public model states no license, so no geometry from it is stored here: only derived numbers, with
credit. The viewer draws the base from the numbers in §2 (square bends, no bend radii); the tower, servo
bracket and servo are simplified shapes.

**Rerun:** `python base_axis.py` (design only), or
`python base_axis.py --sw-parts <sw-parts checkout> --placements ../gravity-backlash/cad/sir_pinch_a_lot_revB_placements.json`
(both routes; writes `results/base_axis_refs.json`). `BASE_AXIS_SW_PARTS=<sw-parts checkout> python tests/run_tests.py`
also reruns the CAD route.

## 6. Open items

1. **Link 0 is the public model's base, not checked on Arm A.** The placements file places link 0 "for a
   complete model only". Check on the arm: the tower stands on one half; the servo bracket uses the
   tower's **middle** 8 mm hole (another hole moves y by ±35); the shaft is toward the end 35.5 from the
   platform edge. A caliper from the horn screw to the seam should read about 1.75 toward the tower side.
2. **End-to-end check:** tape the paper, align it to the marks, run `servo_tester` `PTXY` (jaw tips at three
   or more base pulses). The circle centre should land within about 1 mm of the grid origin.

## 7. Tests

| Test | Checks |
| --- | --- |
| `test_design_axis` | (−1.75, −9.5) from the chain |
| `test_references_are_consistent` | references in G; platform 90 × 84 |
| `test_committed_results_match_design` | `results/base_axis_refs.json` matches the code |
| `test_viewer_uses_the_same_numbers` | the viewer's axis and table match |
| `test_committed_cad_route_agrees_with_design` | stored CAD route within 0.5 mm; joints ≥ 4 holes, spread < 0.3; volumes within 0.5 % |
| `test_cad_route_rerun` | reruns the CAD route when `BASE_AXIS_SW_PARTS` is set (skipped otherwise) |

Copyright (c) 2026, Tico Hannan. BSD-3-Clause (see `LICENSE`).
