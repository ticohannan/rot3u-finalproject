# pinch_bracket_clip: report, rev 1 (kit 0.17.2)

J-clip that holds `pinch_bracket_frame` on the robot plate's top edge; **quantity 2, identical**
(no mirror). Built from `specs/pinch_bracket_clip.json` (request rev 1, Release block as
`release`), MMGS, profile on the **Right plane** extruded mid-plane along X.
**Coordinate frame: shifted in Z (Tico's choice, 2026-11-05).** Native partspec has no sketch
planes below z = 0 and the nut pockets are sketched on the back face (request Z −6.5), so the
clip is modelled with its **back face at SW Z = 0: SW Z = request Z + 6.5**. X and Y are the
request's (X = 0 the clip's centre plane, Y = 0 the plate's top edge); the request's origin O
is at SW (0, 0, +6.5). Every Z below is given as request Z (SW Z in brackets).
**All must-have requirements met**, with that shift. Deliverables: `pinch_bracket_clip.3mf` +
`_print.json` (print orientation), `.step`, `.SLDPRT`, spec, `preview.png`. No drawing.

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X −5..+5, Y −30..+10.3, Z −6.5..+3.3 | yes (Z shifted) | SolidWorks bbox X −5..5, Y −30..10.3, SW Z 0..9.8 (= request −6.5..+3.3) |
| 2 | `ClipBody`: one closed 14-vertex polygon in the YZ plane, extruded X ±5 | yes | one polygon sketch on the Right plane, mid-plane `CLIP_W`, the request's vertices in order (each + 6.5 in Z): 2,205.000 mm³ = 220.5 mm² × 10. Head Z −6.5..+3.3 Y 0.3..10.3; leg Z 0.3..3.3; slot Z −2.3..+0.3 (2.6) Y −11..0.3; 1 × 45° lead-in; lip Z −6.5..−2.3; tongue Z 0.3..2.3 Y −30..−11; bump to Z −1.1, Y −30..−26, 1.2 flat |
| 3 | `ScrewHoles` 2 × Ø3.6 along Z on X = 0 at Y +5.3 and −5.76 | yes | joint = `ScrewHoles` (−71.251), lock = `ScrewLockHole` (−44.786: through leg and lip only, the slot is empty there); see Assumptions |
| 4 | `NutPockets` 2 hex 5.9 AF, 2.8 deep in the back face, flats ⊥ X; margins | yes | −168.820 mm³; measured on the solid: flats at **X ±2.950** (side walls **2.050**), joint corners **Y 1.894..8.706** (**1.594** inside the head), lock corners **Y −9.166..−2.354** (**1.834** above the lip bottom), floor Z −3.7 [2.8]: **1.40** of lip in front of the lock nut, **7.00** of head behind the joint nut |
| 5 | Volume 1,920.143 mm³, one solid; steps | yes | build123d **1,920.143** = SolidWorks **1,920.143**; steps profile 2,205.000, − pockets 2,036.180, − holes 1,920.143 (= request); PLA ≈ 2.38 g each |
| 6 | 3MF, SW −X down: 40.3 × 9.8 in the bed plane, 10.0 high, side face (220.5 mm²) on the bed; STEP | yes | `print_export.py` (orient −X, which the kit takes as is): **40.30 × 9.80 × 10.00**, mesh 1,920.290 mm³ (+0.01 %), bed contact **220.50 mm²**, checks ok. **The 3MF holds one copy**: add it twice in Bambu Studio (Clone, 1 copy). STEP from SolidWorks |
| 7 | Global Variables as listed | yes | all 16 (`PLATE_T` drives nothing) + derived `YTOP`, `YBOT`, `SB`, `SF`, `ZFRONT` (`EDGE_GAP + HEAD_H`, `EDGE_GAP − SLOT_D`, `LIP_T`, `LIP_T + SLOT_W`, `+ LEG_T`) |

Nice-to-have: material: no PLA in this seat's libraries, nothing assigned; mass 1,920.143 mm³ ×
1.24 g/cm³ = **2.38 g** each (4.76 g for two).

## Assumptions
- **Z origin on the back face** (above). Installed, the clip sits at X = ±34.88 and request
  Z = SW Z − 6.5; the offline check in the frame report places it that way.
- The slot is set from the lip, not from `PLATE_T` (which drives nothing): lip back Z −6.5,
  slot back −6.5 + `LIP_T`, slot front + `SLOT_W`, leg front + `LEG_T`. Changing `SLOT_W`
  therefore moves the front leg (and so the frame gap), as the request's `LEG_T` note says.
- Joint and lock holes are two features (`ScrewHoles`, `ScrewLockHole`) for the same reason as
  the frame's clip holes: in one sketch, sign-change values of `JOINT_Y` / `LOCK_DROP` would
  overlap the circles.
- Description `PINCH BRACKET CLIP (QTY 2)`. Part number and revision unset.

## Build checks
- **The build's flex test aborted:** SolidWorks refuses some Global Variable values in this part
  (the Equation put is ignored): **`LIP_T` 4.41 and `TONGUE_T` 2.1 (the +5 % flex values) are
  refused**, as are e.g. `LIP_T` 4.401 / 5.5 and `HEAD_H` 9.81, while neighbouring values work
  (`LIP_T` 4.0 / 4.39 / 4.405 / 4.6, `TONGUE_T` 1.9 / 2.2 / 2.4). Cause not found (kit
  KNOWN_ISSUES, "SolidWorks refuses some Global Variable values on side-plane sketches").
  **If you type one of those values in Tools > Equations it may not take: check the value
  after OK.**
- Flex coverage instead, with `kit scripts/param_check.py` (per step, SolidWorks vs build123d,
  volume, centre of mass, box; restores the part): nominal steps ok; **ok** at `CLIP_W` 10.5,
  `PLATE_T` 2.1, `SLOT_W` 2.73, `SLOT_D` 11.865, `EDGE_GAP` 0.315, `HEAD_H` 10.5, `LEG_T` 3.15,
  `LIP_T` 4.6 and 4.0, `TONGUE_T` 2.4 and 1.9, `TONGUE_END` 31.5, `BUMP` 1.47, `M3_CLR` 3.78,
  `NUT_AF` 6.195, `NUT_D` 2.94, `JOINT_Y` 5.565, `LOCK_DROP` 6.048, and the sign change
  **`EDGE_GAP` −0.3** (slot ceiling below Y = 0: 1,908.143 both). Negative `JOINT_Y` /
  `LOCK_DROP` aren't checked: they put the two hex pockets into each other (not a valid part).
- What's Wrong 0 after publish. The sketches' definition state wasn't reported (the build stops
  before its report when the flex test aborts); every dimension is linked and `param_check`
  follows each parameter, so nothing is left free in practice.
- Preview note: "across flats 5.9 is not a listed wrench size": expected, the pocket is
  deliberately 0.4 over the M3 nut's 5.5.

## Mating parts
Measured offline (frame report, nice-to-have): clip ∩ frame 0 at both positions (contact on the
frame's back face only), clip ∩ robot plate 25.3 mm³ (the bump) before the lip seats, 16.0
seated (0.8 preload). Screws and nuts as the request (M3 × 16, nut 5.5 AF × 2.4).

## Open questions
1. Bump landing at Y −26..−30 on the plate face (request question 1).
2. Tongue preload 0.8 (request question 2).
3. Part number and revision: unset.
