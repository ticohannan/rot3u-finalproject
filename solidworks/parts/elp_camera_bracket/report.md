# elp_camera_bracket: report, rev 1.4 (kit 0.17.2)

Bracket that mounts the ELP-USBFHD01M-L21 USB camera board (38 × 38 with its breakaway frame,
PCB 1.58) on the MG996R gripper servo, mounted the same way as gripper_camera_bracket rev 2.1.
Built from `specs/elp_camera_bracket.json` (request rev 1.4, Release block as `release`), MMGS,
Top base plane, in the request's frame (origin on the ear top between the cable-end screws; SW
+X toward the fingertips, +Y up, +Z away from the servo). The spec is gripper_camera_bracket rev
2.1's with the new board: hole pattern `HP_Z` × `HP_Y` 28.15, `HOLE_EDGE` 5.0, plate 35.2 × 38.6,
window 21.5 × 27.6, ledge full plate width with no reliefs, `LZ` 21.
**All must-have requirements met.**
Deliverables: `elp_camera_bracket.3mf` (print orientation), `.step`, `.SLDPRT`, spec,
`preview.png`, `elp_camera_bracket_print.json`. No drawing.

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X −9..+19.53, Y 0..+38.6, Z ±17.6; every downward face at Y = 0 | yes | SolidWorks bbox X −9.000..19.530, Y 0.000..38.600, Z −17.600..17.600; edges on Y = 0 at the tab (X −9..12.15, Z −3.4..9), the plate (X 12.15, Z ±17.6) and the ledge (to X 19.53, Z ±17.6): one flat bottom face; bed contact **503.90 mm²** (independent check 503.88); nothing lower in the 3MF |
| 2 | `Tab` X −9..+14.55, Y 0..3, Z −3.4..+9; flat bottom | yes | 876.06 mm³; SW edges on Y = 0: Z −3.400..9.000; −X end 0.265 inside the ear |
| 3 | `Holes` 2 × Ø3.4 at (X, Z) = (±5, 0) | yes | −54.48 mm³ (step 4,066.733) |
| 4 | `Plate` X 12.15..14.55, Y 0..38.6, Z ±17.6 | yes | side-plane extrude, +3,171.65 mm³ (4,047.708 − 876.06) |
| 5 | `CableSlot` window Z ±10.75, Y 11..38.6, plate only (X 12.15..14.55), open at the top | yes | −1,424.16 mm³ (exactly 2.4 × 27.6 × 21.5); blind `PT` back from the plate front face, so it can never reach the gusset (see req. 9 at `LZ` 17); U plate, rails Z ±10.75..±17.6 |
| 6 | `Gusset` (5.15, 3), (12.15, 3), (12.15, 10), Z +6..+9 | yes | +73.50 mm³; SW hypotenuse edges at **Z +6 and +9**, X 5.15..12.15, Y 3..10 |
| 7 | `Bosses` 4 × Ø5, X 14.55..18.15, at (Y, Z) = (6.925 / 35.075, ±14.075); margins | yes | +282.74 mm³; SW rims at X 18.15 exactly there; 8/8 position checks; boss to plate edge: bottom 4.425, top 1.025, side 1.025, **window 0.825 (minimum)** |
| 8 | `CamHoles` 4 × Ø2.6 X 12.15..18.15 on the boss centres, not reaching the ledge | yes | −127.42 mm³; SW rims at X 13.95 (pocket bottom) and 18.15, (Y, Z) as the bosses; 8/8 position checks; hole bottom Y 5.625 vs ledge top 1.925 |
| 8a | `NutPockets` 4 × hex 4.3 AF, 1.8 deep, flats horizontal; margins | yes | −77.07 mm³; 16/16 position checks; SW pocket corners: lower flats Y 4.775..9.075, upper 32.925..37.225, corners Z ±11.592..±16.558: **1.925 below the window bottom, 1.375 below the plate top, 0.842 from the window edge, 1.042 inside the plate edge, 2.592 from the gusset**, 1.775 above the tab top; 0.6 of plate in front of each nut |
| 8b | `Ledge` X 14.55..19.53, Y 0..+1.925, Z ±17.6, flat top; `LEDGE_H` = `PCB_T` − 0.2 | yes | +337.45 mm³; SW ledge front face X 19.53 has horizontal edges at Y 0 and **1.925**; front face 0.200 behind the board front (X 19.73); no reliefs (lower washers 2.5 above the ledge top) |
| 9 | Handedness, positions and the `LZ` = 17 sign-change check | yes | Gusset Z +6..+9, tab Z −3.4..+9, plate and bosses at +X, bbox as req. 1, min Y 0 at tab, plate and ledge. **`LZ` = 17** (`scripts/elp_bracket_checks.py sw 17`): boss, hole and nut-pocket centres **Y 2.925 / 31.075**, ledge top **−2.075**, plate and ledge bottom **−4.000**, plate top **34.600**, tab bottom edges gone from the lowest plane as expected, gusset edges unchanged (Z 6 / 9, Y 3..10: the window, bottom at Y 7, doesn't touch it); SolidWorks volume 3,060.290 and centre of mass = build123d at `LZ` 17; equations clean; restored to 21 (identical part) and saved. The kit's flex test also crossed zero on `LZ` and `PL_BELOW` (ledge centre) and 6 other params: all ok |
| 10 | Global Variables as listed, plus the recorded ones | yes | all 29 in the table (`PX0`, `LEDGE_H` as equations) + `FIL`; `BW`, `BH`, `PCB_HOLE`, `CONN_H`, `CONN_L`, `CONN_W`, `LENS_FWD` drive nothing; 35 Global Variables, 107 equations, all ok |
| 11 | Expected volume 3,058.27 mm³ (no fillet), 3,060.29 with it | yes | build123d = SolidWorks **3,058.273** after `NutPockets` (independent check 3,058.273), **3,060.290** with the fillet (+2.017); every step equals the hand figures |
| 12 | Print 3MF, every check ok, extents x −9..19.53, y ±17.6, z 0..38.6; STEP | yes | 3MF in millimeter, 3,132 triangles, **x −9..19.53, y −17.6..17.6, z 0..38.6**, volume 3,060.123 vs SolidWorks 3,060.290 (−0.005 %), X2D left-head envelope ok, `ok: true`; STEP exported from SolidWorks |

Nice-to-have:
- **R1 fillet** (`FIL`) on the tab-top / plate-back edge, Z −3.4..+6: done (+2.017 mm³).
- 0.5 chamfer: skipped, as asked.
- **Material:** SolidWorks' libraries have no PLA (`assign_material.py`: closest PVAL, PMMA); no
  stand-in picked. Mass from volume × 1.24 g/cm³ = **3.79 g**.
- **Clearance check:** done offline (below).

## Mating parts and clearances

From `scripts/elp_bracket_checks.py offline` (build123d, reference solids in SW coordinates):

| Against | Expected | Measured |
|---|---|---|
| Servo front face (plate) | 2.105 | 2.105 |
| Servo end face (tab) | 1.0 | 1.000 |
| Servo ear | 0 (contact on Y = 0) | 0.000, overlap 0 |
| Board (on bosses and ledge, holes Ø2.32) | 0 | 0.000, overlap 0 |
| USB connector (X 8.75..18.15, Y 31.585..36.285, Z 0.12..10.16) | 0.59 | **0.590** to the +Z window edge; 4.52 from the servo body in Z (4.558 in 3D, it is also 0.585 above the servo top) |
| Lens holder 18.6 sq *(est.)* | 4.54 | 4.537 |
| Lens-holder screw heads *(est.)* | 2.1 | 2.100 |
| Camera washers (Ø5 × 0.3) / heads | 1.58 | 1.580 / 1.880 |
| Ear washers Ø7 × 0.5 | 0 (on the tab top) | 0.000; tab −X edge 0.500; plate back face 3.650 (2.695 to the R1 fillet); gusset 2.502; overhang past the tab inboard edge 0.100, 0.900 from the servo end face |

- **Screwdriver:** +X ear screw 7.150 from the plate back face: anything wider than Ø14.3 on the
  driver stays above Y 38.6, so **at least 38.6 mm of shaft below the handle**.
- **Camera screws, M2 × 8 with washers on all four:** washer face X 20.03, tip **X 12.03**: 0.32
  past the nut (X 12.35..13.95), 0.12 behind the plate back face, **1.985 clear of the servo front
  face** (11.73 without the washer). **M2 × 6 too short** (tip X 14.03, doesn't reach the nut);
  **M2 × 12 hits the servo** at the lower −Z hole (tip X 8.03 vs servo face 10.045).
- Mirrored board (connector on −Z, Z −10.16..−0.12): with the request's reference boxes it would
  sit only 0.585 above the servo top (Y 31) over the servo body, instead of 4.52 outboard of it.
  The servo top height is a reference value, so a mirrored board must be avoided as the request
  says.

## Assumptions
- Spec is gripper_camera_bracket rev 2.1's with the new numbers; `CableSlot` is a blind cut of
  `PT` from the plate front face (the request: "X 12.15 to 14.55 only"), not through all, so it
  stays off the gusset at low `LZ`.
- `CamHoles` stays a through-all cut from the boss faces, as in rev 2.1 (nothing else lies on
  those axes; 6.0 deep as asked).
- Lens axis on the hole-pattern centre (`LZ`), as the request.
- Part number and revision: unset (defaulted, as requested). Description `ELP CAMERA BRACKET`
  set with the kit's `scripts/set_description.py` (no part script needed).
- `after_build.leave_open` `part`: the part is left open in SolidWorks.

## Build checks
- `partspec_build_native`: `ok: true`; 10/10 steps match build123d (Tab 876.060, Plate 4,047.708,
  Gusset 4,121.208, Holes 4,066.733, CableSlot 2,642.573, Bosses 2,925.316, Ledge 3,262.761,
  CamHoles 3,135.338, NutPockets 3,058.273, Fillet 3,060.290 mm³); every sketch fully defined;
  position checks 32/32.
- `flex_test`: 33/33 params ok (`PX0`, `LEDGE_H` derived); 10 sign-change cases: 8 ok, 2 skipped
  (`PL_ABOVE` 1.1 and `SLOT_D` ≥ 44.1 split the part into 3 bodies: range limits, not errors).
  Four flex cases re-pick the fillet edge in build123d (verified up to `NutPockets`).
- `equation_health`: no bad equations, no drifted dimensions, What's Wrong 0; no feature errors.
- Notes: 4.3 AF is not a wrench size (expected: it is a nut pocket).

## Print notes
- Slice in Bambu Studio, X2D left head, PLA, preset `kit 0.20 functional`, **no supports**;
  the 3MF is already oriented (SW −Y down).
- Before printing: try one M2 nut (3.9 AF) in a 4.3 pocket. After: (1) nuts drop in and don't
  turn; (2) the board's lower edge sits on the ledge with all four screws entering; (3) the
  connector passes the window; (4) the tab sits flat on the ear. Camera holes printing under Ø2.0:
  drill 3/32 in.
- The image comes out upside down (connector up): rotate 180° in software (accepted).

## Open questions (Tico's, from the request)
1. Lateral offset of the lens from Z = 0 to the true midpoint between the fingers: unmeasured.
2. Carried over: ear washer Ø (Ø7 assumed), `GAP` if the plate touches the servo, nut fit
   (`NUT_AF` ±0.2), servo cable route vs the tab and gusset; later lens tilt and a zip-tie slot.
3. Part number and revision: unset.
