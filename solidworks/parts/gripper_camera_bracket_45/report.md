# gripper_camera_bracket_45: build report

Built 2026-11-11 with kit 0.17.3 (SolidWorks 2025, Student edition) from `specs/gripper_camera_bracket_45.json`
as written (unchanged) plus four Mode 2 features (`scripts/gripper45_tilted.py`).
Status: **built, ready to print** (not printed yet). Left open in SolidWorks (`after_build.leave_open: part`).

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X −9..43.92, Y 0..28.224, Z ±15.575; nothing below Y = 0 | met | SolidWorks bbox X −9..43.9203, Y 0..28.2242, Z −15.575..15.575; bed contact 499.29 mm² (`print_export`) |
| 2 | Tab polygon, Z −3.4..+9, flush with the plate front face | met | spec step `Tab`, 968.841 mm³ as requested |
| 3 | 2 × Ø3.4 ear holes at X ±5 | met | `Holes` 3,767.291 |
| 4 | Plate 2.4 at 45°, Z ±15.575, back face X − Y = 12.15 | met | `Plate` 3,736.913 |
| 5 | Window / cable slot Z ±8 to u = 17.015, open at the top | met | `CableSlot` 2,980.091 |
| 6 | Gusset on +Z only (Z 6..9) | met | `Gusset` 3,821.766; Z extent from the build position check |
| 7 | 4 bosses Ø5 × 3.6 along n | met | `Bosses` 3,947.609 (+247.400) |
| 8 | 4 × Ø2.6 camera holes to n = 4.37 | met | `CamHoles` 3,809.301 (−127.423) |
| 8a | 4 hex nut pockets 4.3 AF × 1.8, flats ∥ Z | met | `NutPockets` 3,732.235 (−77.065) |
| 8b | PCB ledge, top face u = 9.0 | met | spec step `Ledge` 3,700.209 |
| 8c | 2 × Ø6 ledge reliefs | met | `LedgeRelief` 3,936.724 (−10.886) |
| 9 | Camera position (reported) | by construction | boss end faces at n = 3.6, board centre at u = `UC` = 21.515 (33.99, 11.98); not measured separately in SolidWorks |
| 10 | Handedness and position checks | met | bbox as 1; min Y = 0; gusset +Z; plate, bosses, ledge at +X (rims at X 19..39); sign-change check below |
| 11 | Global Variables | met | all variables of the table written as Global Variables, `What's Wrong` 0, no bad or drifted equations |
| 12 | Volume 3,732.235 mm³ | met | SolidWorks 3,732.235 after every step as listed above (all 10 steps within 0.001) |
| 13 | Print file and STEP | met | `gripper_camera_bracket_45.3mf` + `_print.json`, every check ok: x −9..43.9203, y −15.575..15.575, z 0..28.2242, mesh 3,732.122 mm³ (−0.003 %) |

Mass: 3,732.235 mm³ × 1.24 g/cm³ = **4.63 g** PLA (no material assigned, see Assumptions).

## Build checks
- Native steps: 6/6 equal to build123d (`partspec_build_native`), all sketches fully defined.
- Mode 2 steps: 4/4 equal to the request's cumulative volumes; their four sketches are fully defined, every
  dimension linked by an equation (`D…@Bosses_sketch` etc. to `BOSS_D`, `NOTCH_PITCH`, `LU`, `BH`, `XF`, `H45`,
  `RELIEF_D`, `CAM_HOLE`, `NUT_AF`, `LEDGE_N`, `LEDGE_H`, `PT`, `NUT_D`); three datum planes `T45_front`,
  `T45_ledge` (n = `LEDGE_N`), `T45_back` (n = −`PT`) taken from the plate front face.
- `equation_health`: clean (0 bad, 0 drifted, What's Wrong 0).
- **`flex_test`: 2 failed sign-change cases, both at extreme negative values** (`BH` = −119.36 and `PL_ABOVE` = −59.03: SolidWorks
  3,402 / 2,208 mm³ against build123d 4,122 / 2,928). All other ±5 % cases and the other sign-change cases that were run are ok (`PT`, `TAB_IN_GAP`, `H45`, `SLOT_BELOW` sign cases skipped: build123d rejects those values); the flex test
  covers the native steps only. Not a range anyone would use, but `ok` is `false` in the build output because of them.
- **Sign-change check (requirement 10):** `LU` = 5, rebuilt: boss end discs at u = 5 and 30.03 at (X, Y) = (21.625, 0.990)
  and (39.324, 18.689), exactly the expected positions; What's Wrong 0. Volume 3,018.270 against build123d 3,015.390: the
  2.880 mm³ difference is the lower bosses poking below Y = 0 at `LU` = 5 (their lowest point is below the bed, the offline
  model clips at Y = 0). `LU` restored to 9.0 (part reloaded from disk; 3,732.235 mm³).
- Print check: no supports, SW −Y down, 499.29 mm² on the bed.

## Drawing review
No drawing requested.

## Assumptions
- Mode 2 features use the request's numbers: 45° fixed, ledge reliefs cut from n = 4.37 back to the boss faces (depth `LEDGE_H`), camera
  holes from the back face to n = 4.37 (depth `PT` + `LEDGE_N`), hexagons with a pair of flats parallel to Z.
- Spec built as written; nothing changed.
- **Material not assigned:** PLA is not in the SolidWorks libraries and no `material_map` stand-in was given (never guessed). Mass by volume × 1.24 g/cm³.
- Description property set to `GRIPPER CAMERA BRACKET 45`; part number and revision unset (defaulted).
- R1 fillet and 0.5 mm chamfer skipped, as the request says.
- Offline clearance checks from Nice-to-have (servo, screw tips, lens) were not rerun here.

## Open questions
1. **PLA stand-in.** Name a `material_map` entry if SolidWorks should carry a material.
2. All request open questions (aim, lens clearance, weight and stiffness, cable route, 45° overhangs at the printer rule's limit,
   name, ear screws) are unchanged and non-blocking; inspect the front face and bosses on the first print.
3. Below `LU` ≈ 6.1 the lower bosses dip below the bed (lowest point s·(`LU` − 3.6) − 1.77 < 0, 2.05 at 9); keep `LU` ≥ 6.1.
