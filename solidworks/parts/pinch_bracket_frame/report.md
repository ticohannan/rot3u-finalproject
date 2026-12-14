# pinch_bracket_frame: report, rev 2.1 (kit 0.17.3)

Flat frame of the three-part pinch bracket (Design B): carries the Mega 2560 on four M2 screws
into back-face nut pockets and the PCA9685 on four press-fit pins on the ROT3U front plate.
Built from `specs/pinch_bracket_frame.json` (request rev 2.1, Release block as `release`),
MMGS, **Front base plane**, in the request's frame: origin O on the robot plate's front face at
its top edge, SW +X right seen from the boards, +Y up, +Z toward the boards (spec = SW
coordinates). **All must-have requirements met.** Deliverables: `pinch_bracket_frame.3mf` +
`_print.json` (print orientation), `pinch_bracket_plate.3mf` (frame + 2 clips), `.step`,
`.SLDPRT`, spec, `preview.png`. No drawing.

Changes from rev 1: `PIN_D` 2.70 → 2.50; Mega holes at (−36.605, −61.265), (−35.545, −13.035),
(+39.355, −13.045), (+45.575, −61.225); Mega standoffs 4.0 high (Ø6.0 base, Ø4.4 × 2.5 neck);
`MegaPilots` (Ø2.7) → `MegaHoles` Ø2.6 + `MegaNutPockets` (hex 4.3 AF × 2.5 from the back face,
flats parallel to X); left edge −39.88 → −40.8; lower rail 8.0 → 8.5 wide (`LOWER_RAIL_W`).
`MEGA_PILOT` removed.

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X −40.8..+50.28, Y −65.3..+24.5, Z +3.3..+14.2; flat back face Z = 3.3 except the pocket openings | yes | SolidWorks bbox exactly that; every member starts on the `FRAME_GAP` plane, the four pockets open on it, nothing behind it |
| 2 | Members Z 3.3..6.3: upper rail X −40.8..+43.37, lower rail X −40.8..+50.28 Y −65.3..−56.8, left upright X −40.8..−31.88, right strut, columns (left from −40.8), top tie | yes | 7 extrudes on the `FRAME_GAP` plane, depth `FRAME_T`; lower rail height `LOWER_RAIL_W` with its bottom edge fixed at Y −65.3; members **10,137.863 mm³** (= request) |
| 3 | Clip holes 4 × Ø3.6 at X ±`HX`, Y +`JOINT_Y` / −`LOCK_DROP` | yes | unchanged: `ClipHoles` (joint) + `ClipLockHoles` (lock), one sketch each (rev 1 assumption) |
| 4 | Mega standoffs at the four new holes: base Ø6.0 Z 6.3..7.8, neck Ø4.4 Z 7.8..10.3; M2 holes Ø2.6 Z 3.3..10.3; hex pockets 4.3 AF Z 3.3..5.8, flats parallel to X | yes | `MegaStandoffs` (depth `MEGA_SO_H − MEGA_NECK_H`) + `MegaNecks` (from Z `FRAME_GAP + FRAME_T + MEGA_SO_H − MEGA_NECK_H`, depth `MEGA_NECK_H`); `MegaHoles` through all from the neck tops; `MegaNutPockets` blind `M2_NUT_D` from the `FRAME_GAP` plane toward +Z, hex `flat: u` (flats parallel to X, corners on ±X); position check 16/16 pocket rims found on the SolidWorks body |
| 5 | PCA standoffs as rev 1; pins Ø`PIN_D` 2.50 Z 11.3..14.2, 0.6 × 45° chamfer | yes | `PcaStandoffs` +392.699, `PcaPins` +56.941, `PinChamfer` −4.750 (the four pin tips only) |
| 6 | Margins on the body | yes | measured on the build123d solid (`scripts/pinch_bracket_checks.py`, section at Z 6.05, above the pockets): every standoff wholly on a member (0.000 mm² off). **Mega standoff base edge to the nearest frame edge: 1.035 / 2.255 / 1.015 / 1.075** (lower left, upper left, upper right, lower right; = request). The lower-left 1.035 is to the lower rail's **bottom** edge (Y −65.3); the request names its top edge Y −56.8, which is 1.465 away. **Nut-pocket corners to the nearest frame edge: 1.712 / 2.772 / 1.533 / 1.925**; the request's 1.552 / 2.772 / 1.533 / 1.592 are the circumscribed-circle bound (pocket treated as a Ø4.965 circle), which the script also prints and which agrees. The real hex shows a flat, not a corner, to the rail bottoms, so two values are larger. PCA standoff margins unchanged (0.94 / 0.62). |
| 7 | Volume 10,526.612 mm³, one solid; steps | yes | build123d **10,526.612** = SolidWorks **10,526.612**; steps: members 10,137.863, + Mega standoffs 10,459.562 (base 10,307.509 + neck), + PCA standoffs 10,852.261, + pins (chamfered) 10,904.452, − clip holes 10,782.307, − M2 holes 10,633.647, − nut pockets 10,526.612 (all = request) |
| 8 | 3MF, SW −Z down, extents x −40.8..50.28, y −65.3..24.5, z 0..10.9; plate 3MF; STEP | yes | `print_export.py`: **x −40.80..50.28, y −65.30..24.50, z 0..10.90**, mesh 10,525.918 mm³ (−0.007 %), bed contact **3,274.57 mm²**, X2D left-head checks ok. `pinch_bracket_plate.3mf` rebuilt: 3 objects (frame 10,525.918, clips 1,920.290 each, = their sources), **141.38 × 89.80 × 10.90**, footprint gaps 10.00, ok. STEP from SolidWorks (`export_active`) |
| 9 | Global Variables: new / changed per the table; `MEGA_PILOT` removed; `PCA_HOLE`, `PLATE_T`, `MEGA_HOLE`, `MEGA_W`, `MEGA_H` drive nothing; Mega hole positions fixed sketch dimensions | yes | 28 Global Variables: `PIN_D` 2.5, `MEGA_SO_H` 4, `MEGA_SO_D` 6, `MEGA_NECK_D` 4.4, `MEGA_NECK_H` 2.5, `M2_CLR` 2.6, `M2_NUT_AF` 4.3, `M2_NUT_D` 2.5, `LOWER_RAIL_W` 8.5, `MEGA_HOLE` 3.43, `MEGA_W` 101.79, `MEGA_H` 53.49 + the rev 1 names (`SO_H` 5 stays for the PCA); no `MEGA_PILOT` |

Nice-to-have:
- **Material:** no PLA in this seat's SolidWorks libraries (`assign_material.py`: closest PVAL,
  PMMA; no stand-in picked), nothing assigned, as rev 1; mass 10,526.612 mm³ × 1.24 g/cm³ =
  **13.05 g**.
- **Offline clearance check** (build123d, request frame; `scripts/pinch_bracket_checks.py`
  updated for rev 2.1): Mega board box X −51.07..+50.72, Y −63.91..−10.42, Z 10.3..11.9 with
  four Ø3.43 holes: **Mega ∩ frame 0.000 mm³, gap 0.000** (contact at the neck tops only).
  Each **M2 × 8 shank** (Ø2.0, Z 3.9..11.9) ∩ frame **0.0000 mm³**, 0.300 radial gap in the
  Ø2.6 hole. Each **nut** (3.9 AF × 1.6, Z 4.2..5.8, flats parallel to X) ∩ frame **0.0000 mm³**
  (0.2 per side across flats). USB / jack box (rev 1's, moved with the board) 5.612 clear of the
  frame. PCA ∩ frame **31.416 mm³** = the four Ø2.50 pins through its 1.6 board (its holes
  aren't modelled). Clips ∩ frame 0.000 (contact on Z 3.3); clips ∩ robot plate 25.300 mm³ each
  before the lip seats (the bump; 16.000 seated), as rev 1. Boards 7.0 (Mega) / 8.0 (PCA) in
  front of the clips.

## Assumptions
- The Mega standoff is two features: `MegaStandoffs` (Ø`MEGA_SO_D`, height `MEGA_SO_H −
  MEGA_NECK_H`) and `MegaNecks` (Ø`MEGA_NECK_D`, height `MEGA_NECK_H`), so `MEGA_SO_H` and
  `MEGA_NECK_H` are both editable and the neck height is kept when the total changes.
- `LOWER_RAIL_W` grows the lower rail upward (bottom edge fixed at Y −65.3, the envelope
  bottom); other members keep their outlines as fixed sketch dimensions, as rev 1. The left
  upright is 8.92 wide (X −40.8..−31.88) as a fixed dimension, no longer `MEMBER_W`.
- `MEGA_HOLE`, `MEGA_W`, `MEGA_H` are Global Variables that drive nothing, like `PCA_HOLE` and
  `PLATE_T`.
- The build notes "across flats 4.3 is not a listed wrench size": expected, the pocket is a nut
  pocket with clearance, not a wrench flat.
- Description `PINCH BRACKET FRAME` (set_description.py). Part number and revision unset.

## Build checks
- Every step build123d = SolidWorks (16 steps). All 15 sketches fully defined. Nut-pocket
  position check 16/16.
- `flex_test` ok, 35 cases: 28 params at +5 % plus 7 sign-change cases (`LOWER_RAIL_W` 252.7,
  `HX` −34.88, `JOINT_Y` −5.3, `LOCK_DROP` −5.76, `PCA_HP_X` −55.88, `PCA_HP_Y` 28.37,
  `PCA_CY` 7.195). `equation_health` clean (0 bad, 0 drifted, What's Wrong 0).

## Mating parts
As the request: 4 × M2 × 8 socket head, no washer, through the board into M2 nuts pressed into
the back-face pockets (**nuts in before the clips go on**); M3 × 16 joint and lock screws
unchanged; PCA9685 pressed onto the Ø2.50 pins.

## Print checks (after printing; from the request)
1. An M2 nut presses into each pocket and doesn't turn. 2. An M2 × 8 passes the board and
threads into each nut. 3. The Mega sits flat on the four necks. 4. The PCA9685 presses on and
stays put.

## Open questions
1. Rev 1 print data (Ø2.7 holes printed 2.33-2.44; Ø2.50 pin fits a Ø2.49 hole, Ø2.60 needs a
   hard press) is recorded under Open items in the workspace `PROJECT_STATE.md`, not in
   `fab/coupons/`: `fab.py coupon add` takes only the calibration coupon's readings (one value
   per hole size, pegs Ø5 / Ø10, no fit results) and its file feeds `fab.py comp`.
2. Room below the robot plate: unchanged, the frame reaches Y −65.3.
3. Part number and revision: unset.
