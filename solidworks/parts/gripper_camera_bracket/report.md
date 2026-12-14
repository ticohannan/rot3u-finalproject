# gripper_camera_bracket: report, rev 2.1 (kit 0.17.1)

Camera bracket for the MG996R gripper servo (HBVCAM 3M1917 V22 bare-PCB camera), second fit
print. Built from `specs/gripper_camera_bracket.json` (request rev 2.1, Release block as `release`),
MMGS, Top base plane, in the request's frame (origin on the ear top between the cable-end
screws; SW +X toward the fingertips, +Y up, +Z away from the servo). Rev 2 changes: plate 2.105
from the measured servo, M2 nuts in back-face hex pockets, Ø2.6 camera holes, a ledge under the
PCB, support-free at `LZ` 15.5, a U plate (window joined to the cable slot), 2.4 plate, 31.15
wide. **Rev 2.1** (2026-11-04, rev 2 was built but not printed): the PCB measures 0.97 thick, not
1.6, so `PCB_T` 0.97 is a new Global Variable, the ledge is `LEDGE_H` = `PCB_T` − 0.2 = 0.77 proud
of the boss faces (was 1.4), `LedgeRelief` cuts 2 × Ø6 (`RELIEF_D`) out of the ledge at the lower
washers, and `BOSS_L` is 3.6 (was 3.0) so the M2 × 8 stack keeps its margins. **All must-have
requirements met**; requirement 9 with the part script (kit gap below).
Deliverables: `gripper_camera_bracket.3mf` (print orientation), `.step`, `.SLDPRT`, spec,
`preview.png`. No drawing. The rev 1 STL is gone (rev 2 prints from the 3MF; rev 1 files are in
git history).

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X −9..+18.92, Y 0..+31.5, Z ±15.575; every downward face at Y = 0 | yes | SolidWorks bbox X −9.000..18.920, Y 0.000..31.500, Z −15.575..15.575; one flat bottom face at Y = 0 (tab, plate full width, ledge), **424.067 mm²** on the bed (hand figure: rev 2's 425.25 − 0.725 for the shorter ledge − 0.461 where the Ø6 reliefs, reaching Y −0.015, nick the ledge's bottom edge = 424.06); nothing lower in the 3MF |
| 2 | `Tab` X −9..+14.55, Y 0..3, Z −3.4..+9, follows `PX0` + `PT`; flat bottom | yes | 876.06 mm³; SW edges on Y = 0 at mid X < 12.15: Z −3.400..9.000; −X end 0.265 inside the ear (−9 vs −9.265) |
| 3 | `Holes` 2 × Ø3.4 at (X, Z) = (±5, 0) through the tab | yes | −54.48 mm³; vertical through the tab (see Build checks for a one-off plane problem in the first build) |
| 4 | `Plate` X 12.15..14.55 (`PT` 2.4), Y 0..31.5, Z ±15.575 (`PL_W` 31.15), `PX0` = 10.045 + 2.105 | yes | side-plane extrude, +2,265.66 mm³ (2,354.94 − 89.28 overlap); back face X 12.15 spans Y 0..31.5, Z ±15.575; plate bottom level with the tab bottom (Y 0) |
| 5 | `CableSlot` window Z ±8, Y 11..31.5 (`SLOT_D` 20.5), open at the top | yes | −787.20 mm³; the plate is a U: bottom bar Y 0..11, rails Z ±8..±15.575 |
| 6 | `Gusset` (5.15, 3), (12.15, 3), (12.15, 10), Z +6..+9 | yes | +73.50 mm³; SW body: hypotenuse edges at **Z +6 and +9** (+Z side) |
| 7 | `Bosses` 4 × Ø5, X 14.55..18.15 (`BOSS_L` 3.6), at (Y, Z) = (2.985 / 28.015, ±12.09); margins | yes | +282.74 mm³; SolidWorks rims at X 14.55 and 18.15 at exactly those centres; boss to plate edge: **bottom 0.485** (minimum), top 0.985, side 0.985, window 1.590 |
| 8 | `CamHoles` 4 × Ø2.6 through boss, plate and ledge (X 12.15..18.92) | yes | −129.47 mm³ (127.42 + 2.04 through the ledge); 11/11 rim pieces found on the SolidWorks body |
| 8a | `NutPockets` 4 × hex 4.3 AF, 1.8 deep from the back face, a pair of flats horizontal; margins | yes | −77.07 mm³; 16/16 edges found on the body (so the orientation is right); measured on the solid: across flats 4.300 (flats horizontal), lower pockets Y 0.835..5.135, upper 25.865..30.165, corners Z ±9.607..±14.573: **flats to plate bottom 0.835, to plate top 1.335, corners 1.002 inside the plate edge, 1.607 from the window, 0.607 from the tab's outboard edge** (as the request) |
| 8b | `Ledge` X 14.55..18.92, Y 0..2.985, Z ±12.09, top flat; `LEDGE_H` = `PCB_T` − 0.2 | yes | +280.07 mm³ (315.42 − 35.34 boss overlap); top face at Y 2.985 (the PCB's lower edge), no edge break; `LEDGE_H` is the equation `"PCB_T" - 0.2mm` (0.77): front face X 18.92, **0.200 behind the PCB's front face** (X 19.12), so the washers clamp the PCB; the PCB edge rests on the ledge top for **Z −9.09..+9.09 (18.18)**, between the reliefs; 4/4 position checks |
| 8c | `LedgeRelief` 2 × Ø6 (`RELIEF_D`) blind from the ledge front face (X 18.92) to the boss-face plane (X 18.15, depth `LEDGE_H`), on the lower screw axes (Y 2.985, Z ±12.09) | yes | −8.837 mm³ (request 8.84); SolidWorks relief rims at X 18.15, (Y, Z) = (2.985, ±12.09); 6/6 position checks; the bosses are untouched (it stops at the boss face). **Lower washers + heads to the part: gap 0.539, overlap 0** with the 0.97 PCB, and no overlap for PCB 1.0 / 1.2 / 1.4 / 1.6 either (gaps 0.550 / 0.659 / 0.804 / 0.969) |
| 9 | Handedness / positions from the SolidWorks body; `LZ` = 10 sign-change check | yes | gusset Z +6..+9, tab Z −3.4..+9, plate and bosses at +X, bbox as req. 1, minimum Y 0 at tab, plate and ledge. **`LZ` = 10:** lower boss, hole and **relief** centres **Y −2.515**, body bottom (plate and ledge) **Y −5.5**, tab unchanged; SolidWorks volume 2,702.758 mm³ and centre of mass = build123d at `LZ` 10 (which covers the nut pockets, the ledge and the reliefs); equations clean; `LZ` restored to 15.5 (part identical, 2,723.008 mm³). See "Kit gap: sign change" |
| 10 | Global Variables as listed; `BW`, `NOTCH_R`, `EAR_W` if possible | yes | all 27 (new `PCB_T` 0.97, `RELIEF_D` 6.0; `BOSS_L` 3.6; `LEDGE_H` = `PCB_T` − 0.2) + `FIL`; `BW` 30.15, `NOTCH_R` 1.45, `EAR_W` 18.53 as Global Variables driving nothing (the kit allows it; flex-tested) |
| 11 | Expected volume 2,720.99 mm³ (no fillet), 2,723.01 with it | yes | build123d = SolidWorks **2,720.991** after `NutPockets` (the request's independent model: 2,720.991), **2,723.008** with the fillet (+2.017); every step equals the request's hand calculation (table under Build checks) |
| 12 | Print 3MF (mm, 0.01 mm / 5°), every check ok, extents x −9..18.92, y ±15.575, z 0..31.5, nothing below the bed; STEP | yes | `kit scripts/print_export.py`: 3MF in millimeter, 3,144 triangles, **x −9..18.92, y −15.575..15.575, z 0..31.5**, volume 2,722.901 vs SolidWorks 2,723.008 (−0.004 %), X2D left-head envelope ok, `ok: true`; bed contact as req. 1; STEP from SolidWorks |

Nice-to-have:
- **R1 fillet** (`FIL`) on the tab-top / plate-back edge, Z −3.4..+6: done (+2.017 mm³). Nothing on
  the bottom face.
- **0.5 mm chamfer** (`BRK`): skipped, as the request says.
- **Material:** this seat's libraries have no PLA (as on rev 1), so nothing is assigned; mass from
  volume: 2,723.008 mm³ × 1.24 g/cm³ = **3.377 g** (rev 2: 3.353 g; rev 1: 4.44 g).
- **Clearance check:** done, below.

## Kit gap: sign change (requirement 9)
partspec dimensions positions from the origin as `abs(expr)`. Here the lower row (bosses, camera
holes, nut pockets, ledge reliefs) sits at `LZ` − `BH`/2 and the ledge centre at `LZ` − `PL_BELOW` + (`PL_BELOW` −
`BH`/2)/2: both change sign between `LZ` 15.5 and 10. `scripts/gripper_bracket_datums.py fix`
(extended for rev 2 and 2.1; values from the spec) re-dimensions:
- each lower centre from the upper one above it (= `BH`) in `Bosses_sketch`, `CamHoles_sketch` and
  `NutPockets_sketch` (found by their `− BH` equations);
- the ledge's top edge (the PCB's lower edge) from a sketch point at the plate top (point at
  `LZ` + `PL_ABOVE` from the origin, edge at `PL_ABOVE` + `BH`/2 = 28.515 below it);
- rev 2.1: the two relief centres the same way (a lower row with no upper partner in its sketch:
  each centre `PL_ABOVE` + `BH`/2 below a plate-top point in `LedgeRelief_sketch`).

Every new dimension is driving, every sketch fully defined, What's Wrong 0 after save and
reopen. The plate is located by its centre (`LZ` + 0.25) in rev 2, which doesn't cross, so it
needs nothing. **A rebuild from the spec undoes the fix: rerun `kit
workspaces/sw-parts/scripts/gripper_bracket_datums.py fix` after any rebuild** (then `check 10`).

## Kit gap: p01 (custom properties)
Description `GRIPPER CAMERA BRACKET` written by `scripts/set_description.py` (read back, saved),
as on rev 1. Part number and revision unset (defaulted, as requested).

## Mating parts and clearances
Measured on the build123d solid (`scripts/gripper_bracket_checks.py`), SW coordinates.

| Item | Measured | Request |
|---|---|---|
| Servo front face to plate back face | **2.105** | 2.105 |
| Servo end face to tab inboard edge | 1.000 | 1.0 |
| Servo ear | 0.000, overlap 0 (contact on Y = 0 only) | 0 |
| Camera PCB 0.97 (X 18.15..19.12, lower edge on the ledge) | 0.000, overlap 0 | 0 |
| USB connector (X 14.65..18.15), Z −0.5..7.5 / mirrored | 0.510 / 0.510 (in the window) | ≥ 0.5 |
| Lens holder / barrel / flange | 4.406 / 8.601 / 13.385 | (clear) |
| Ledge front face behind the PCB front face | **0.200** | 0.2 |
| Camera washers (Ø5 × 0.3) and heads to the part (closest: lower washers beside the reliefs) | **0.539**, overlap 0 | 0 overlap, ≥ 0.2 |
| Ear washers (Ø7 × 0.5): to tab −X edge / plate back face / gusset | 0.500 / **3.650** / 2.502 | 0.5 / 3.65 / 2.5 |
| Ear washers to the R1 fillet (nice-to-have) | 2.695 | (fillet not in the estimate) |
| Ear washer overhang past the tab inboard edge / clear of the servo end face | 0.100 / 0.900 | 0.1 / 0.9 |
| +X ear-screw axis to gusset | 6.0 (4.3 from the hole edge) | 4.3 from the hole edge |
| +X ear-screw axis to the plate back face / to the fillet | 7.150 / 6.194 | 7.15 |
| M2 nut (3.9 AF, corners 4.503) in the 4.3 pocket (corners 4.965) | 0.200 per flat, 0.231 per corner | |
| Plate left in front of each nut | 0.600 (backed by the 3 mm boss) | 0.6 |

Screwdriver: anything wider than Ø14.3 (2 × 7.15) must stay above the plate top, Y 31.5, so the
driver needs at least 31 mm of shaft below the handle (rev 1: 25).

**Camera screw stack, 0.97 PCB** (M2 × 8 pan head on an M2 washer on the PCB front; washer 0.3 +
PCB 0.97 + boss 3.6 + plate 2.4; nut against the pocket bottom X 13.95, nut X 12.35..13.95): washer
face X 19.42, **shank tip X 11.42: 0.730 behind the plate back face, 1.375 clear of the servo front
face**, through the whole nut. Without the washer: 1.030 behind, 1.075 clear. **M2 × 6 is too
short** (tip X 13.42, only 0.53 into the nut); **M2 × 12 would hit the servo** (tip X 7.42, servo
face X 10.045). Use M2 × 8 with the washers. (Rev 2 with the assumed 1.6 PCB: tip 11.45, 1.405
clear; the longer bosses keep it within 0.03.)

## Assumptions
- Frame `base_plane: "top"`, spec (x, y, z) = SW (X, −Z, Y); every check above in SW coordinates.
- `PX0` = `SERVO_FRONT` + `GAP` is a derived Global Variable: the plate, bosses, holes, pockets,
  ledge, window, gusset and the tab's +X end follow it (flex-tested through both).
- Boss, hole and pocket grids start at the upper row (`LZ` + `BH`/2, step −`BH`); the lower row is
  re-dimensioned from it (above).
- The camera holes are one through-all cut from the ledge front, so they also pass the ledge where
  it overlaps (requirement 8).
- `LedgeRelief` comes after `CamHoles` in the tree (the request names no order; the volume is the
  same either way, and `CamHoles` stays as rev 2 built and checked it). Its sketch is on the ledge
  front face plane, cutting −X by `LEDGE_H`, so it follows `PCB_T` and always stops at the boss face.
- `LEDGE_H`'s 0.2 is a literal in its equation, as the request writes it (not a Global Variable).
- Reference geometry exactly as the request lists it; ear washer Ø7 × 0.5 (open question 1).

## Build checks
| Step | build123d = SolidWorks (mm³) | Change | Hand calculation |
|---|---|---|---|
| Tab | 876.060 | 876.06 | 876.06 |
| Plate | 3,141.720 | +2,265.66 | 2,354.94 − 89.28 |
| Gusset | 3,215.220 | +73.50 | 73.5 |
| Holes | 3,160.745 | −54.48 | −54.48 |
| CableSlot | 2,373.545 | −787.20 | −787.2 |
| Bosses | 2,656.288 | +282.74 | 282.74 |
| Ledge | 2,936.360 | +280.07 | 315.42 − 35.34 |
| CamHoles | 2,806.893 | −129.47 | −127.42 − 2.04 |
| LedgeRelief | 2,798.056 | −8.84 | −8.84 |
| NutPockets | **2,720.991** | −77.07 | −77.07 → 2,720.99 |
| Fillet | **2,723.008** | +2.02 | +2.02 → 2,723.01 |

- Position checks: bosses 8/8, ledge 4/4, camera holes 11/11, ledge reliefs 6/6, nut pockets 16/16.
  Flex test 29/29 (every literal parameter; `PX0` and `LEDGE_H` derived). Equation health clean,
  What's Wrong 0, all 10 sketches fully defined (also after the datum fix). The rev 2.1 build ran
  clean the first time.
- **Rev 2 build, two kit problems on the way** (both in kit `docs/KNOWN_ISSUES.md`):
  - First build: the `Holes` sketch landed on the Front Plane instead of its own plane (Y 3), cutting
    two half-round grooves along Z in the tab's bottom (112.6 mm³ instead of 54.5); the build's
    volume check caught it, and the next builds put it on the right plane. Intermittent: not
    reproduced.
  - The camera-hole position check missed 2 rim pieces: SolidWorks keeps one rim beside the ledge as
    one 270° arc where build123d has 180° + 90°. Fixed in the kit (`find_edges` accepts an arc
    inside a longer arc on the same circle; kit commits 711fb03, 7827d16).
- Left open in SolidWorks for review (`after_build.leave_open: part`): `gripper_camera_bracket.SLDPRT`.

## Print notes
Slice in Bambu Studio with printer `Bambu Lab X2D 0.4 nozzle`, process `kit 0.20 functional`, left
head, PLA, **no supports**, part as it comes (the 3MF is already in print orientation; Bambu's
"load geometry data only" dialog is expected: click OK). Before printing, check that an **M2 nut
(3.9 across flats) fits the 4.3 pockets** (one test nut is enough), and after printing the
request's three checks: a nut drops into each pocket and doesn't turn, the PCB's lower edge sits on
the ledge with the board square, the tab sits flat on the ear. Use **M2 × 8 screws with the
washers**: the washers land on the PCB, clear of the ledge (0.2 in front of it, Ø6 reliefs behind
the lower ones).

## Open questions (from the request, still Tico's)
1. Ear washer diameter (Ø7 assumed).
2. Lateral offset of the lens from the screw line (Z = 0 assumed).
3. `GAP` 2.105 from the measured servo: increase it if the plate still touches.
4. Nut fit: `NUT_AF` 4.3 for 3.9 nuts is a guess at shrinkage (±0.2 next time).
5. Hole compensation by hand (`CAM_HOLE` 2.6, `NUT_AF` 4.3) until a proper coupon exists.
6. Part number and revision (unset).
7. Servo cable route vs the tab and gusset.
8. Later: lens tilt, zip-tie slot.
9. PCB side-to-side location only by the screw shanks (about ±0.45 mm).
10. The stepped-boss and moved-screw alternatives: not built.
